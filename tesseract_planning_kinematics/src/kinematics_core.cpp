#include "tesseract_planning_kinematics/kinematics_core.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>

#include <tesseract/collision/continuous_contact_manager.h>
#include <tesseract/collision/discrete_contact_manager.h>
#include <tesseract/common/kinematic_limits.h>
#include <tesseract/common/resource_locator.h>
#include <tesseract/environment/environment.h>
#include <tesseract/environment/utils.h>
#include <tesseract/geometry/geometries.h>
#include <tesseract/kinematics/joint_group.h>
#include <tesseract/kinematics/kinematic_group.h>
#include <tesseract/kinematics/utils.h>
#include <tesseract/scene_graph/graph.h>
#include <tesseract/scene_graph/link.h>
#include <tesseract/scene_graph/scene_state.h>
#include <tesseract/srdf/kinematics_information.h>
#include <tesseract/state_solver/state_solver.h>

namespace tesseract_planning_kinematics
{
namespace
{
constexpr std::size_t MAX_CONTACTS = 10;

std::shared_ptr<const tesseract::kinematics::JointGroup> jointGroup(const tesseract::environment::Environment& env,
                                                                    const std::string& group)
{
  if (env.getGroupNames().count(group) == 0)
    throw std::invalid_argument("unknown group '" + group + "'");
  auto joint_group = env.getJointGroup(group);
  if (!joint_group)
    throw std::invalid_argument("group '" + group + "' has no joints");
  return joint_group;
}

/** @brief Group joint values in group order, from a possibly reordered and partial request. */
Eigen::VectorXd groupPositions(const tesseract::kinematics::JointGroup& group,
                               const std::vector<std::string>& joint_names,
                               const Eigen::VectorXd& positions)
{
  const auto group_joints = group.getJointNames();
  if (joint_names.empty())
  {
    if (static_cast<std::size_t>(positions.size()) != group_joints.size())
      throw std::invalid_argument("expected " + std::to_string(group_joints.size()) + " positions, got " +
                                  std::to_string(positions.size()));
    return positions;
  }
  if (joint_names.size() != static_cast<std::size_t>(positions.size()))
    throw std::invalid_argument("joint_names and positions differ in length");
  Eigen::VectorXd out(static_cast<Eigen::Index>(group_joints.size()));
  for (std::size_t i = 0; i < group_joints.size(); ++i)
  {
    auto it = std::find(joint_names.begin(), joint_names.end(), group_joints[i]);
    if (it == joint_names.end())
      throw std::invalid_argument("missing joint '" + group_joints[i] + "'");
    out[static_cast<Eigen::Index>(i)] = positions[std::distance(joint_names.begin(), it)];
  }
  return out;
}

void requireLink(const tesseract::environment::Environment& env, const std::string& link)
{
  if (!env.getLink(link))
    throw std::invalid_argument("unknown link '" + link + "'");
}

CollisionReport checkCollision(const tesseract::environment::Environment& env,
                               const std::vector<std::string>& active_links,
                               const tesseract::scene_graph::SceneState& state,
                               double contact_distance)
{
  auto manager = env.getDiscreteContactManager();
  manager->setActiveCollisionObjects(active_links);
  manager->setDefaultCollisionMargin(std::max(contact_distance, 0.0));
  manager->setCollisionObjectsTransform(state.link_transforms);

  tesseract::collision::ContactResultMap results;
  manager->contactTest(results, tesseract::collision::ContactRequest(tesseract::collision::ContactTestType::ALL));
  tesseract::collision::ContactResultVector flat;
  results.flattenMoveResults(flat);

  CollisionReport report;
  report.min_distance = std::max(contact_distance, 0.0);
  for (const auto& contact : flat)
  {
    report.contacts.push_back({ contact.link_names[0], contact.link_names[1], contact.distance });
    report.in_collision = report.in_collision || contact.distance <= 0.0;
    report.min_distance = std::min(report.min_distance, contact.distance);
  }
  std::sort(report.contacts.begin(), report.contacts.end(), [](const ContactPair& a, const ContactPair& b) {
    return a.distance < b.distance;
  });
  if (report.contacts.size() > MAX_CONTACTS)
    report.contacts.resize(MAX_CONTACTS);
  return report;
}

/** @brief The IK tip link for a TCP frame and the fixed offset tip -> TCP. */
std::pair<std::string, Eigen::Isometry3d> tipAndOffset(const tesseract::environment::Environment& env,
                                                       const std::vector<std::string>& tips,
                                                       const std::string& tcp_frame)
{
  if (tips.empty())
    throw std::invalid_argument("the group has no tip link");
  if (tcp_frame.empty() || std::find(tips.begin(), tips.end(), tcp_frame) != tips.end())
    return { tcp_frame.empty() ? tips.front() : tcp_frame, Eigen::Isometry3d::Identity() };
  requireLink(env, tcp_frame);
  // Assumes the TCP is rigidly attached to the tip, as a ManipulatorInfo tcp_frame is.
  return { tips.front(), env.getRelativeLinkTransform(tips.front(), tcp_frame) };
}
/** @brief base_link and tip_link of the group's default IK plugin config (empty when not set). */
std::pair<std::string, std::string> pluginFrames(const tesseract::srdf::KinematicsInformation& kin_info,
                                                 const std::string& group)
{
  auto inv = kin_info.kinematics_plugin_info.inv_plugin_infos.find(group);
  if (inv == kin_info.kinematics_plugin_info.inv_plugin_infos.end())
    return {};
  auto plugin = inv->second.plugins.find(inv->second.default_plugin);
  if (plugin == inv->second.plugins.end() && !inv->second.plugins.empty())
    plugin = inv->second.plugins.begin();
  if (plugin == inv->second.plugins.end())
    return {};
  const auto& config = plugin->second.config;
  auto read = [&](const char* key) { return config[key] ? config[key].as<std::string>() : std::string(); };
  return { read("base_link"), read("tip_link") };
}

/** @brief Working frame and TCP frame a request uses when it leaves them empty. */
Frames defaultFrames(const tesseract::environment::Environment& env, const std::string& group)
{
  auto [base, tip] = pluginFrames(env.getKinematicsInformation(), group);
  auto joint_group = env.getJointGroup(group);
  if (base.empty())
    base = joint_group->getBaseLinkName();
  if (tip.empty())
    tip = joint_group->getLinkNames().back();
  return { base, tip };
}

Frames resolve(const tesseract::environment::Environment& env, const std::string& group, const Frames& frames)
{
  const Frames defaults = defaultFrames(env, group);
  Frames out{ frames.working_frame.empty() ? defaults.working_frame : frames.working_frame,
              frames.tcp_frame.empty() ? defaults.tcp_frame : frames.tcp_frame };
  requireLink(env, out.working_frame);
  requireLink(env, out.tcp_frame);
  return out;
}
}  // namespace

KinematicsCore::KinematicsCore(std::shared_ptr<const tesseract::environment::Environment> env) : env_(std::move(env))
{
  if (!env_ || !env_->isInitialized())
    throw std::invalid_argument("environment is not initialized");
}

std::vector<GroupInfo> KinematicsCore::groups() const
{
  const auto kin_info = env_->getKinematicsInformation();
  std::vector<GroupInfo> out;
  for (const auto& name : env_->getGroupNames())
  {
    GroupInfo info;
    info.name = name;
    auto group = env_->getJointGroup(name);
    if (!group)
      continue;
    info.joint_names = group->getJointNames();
    const auto limits = group->getLimits();
    for (Eigen::Index i = 0; i < limits.joint_limits.rows(); ++i)
    {
      info.lower_limits.push_back(limits.joint_limits(i, 0));
      info.upper_limits.push_back(limits.joint_limits(i, 1));
    }
    info.base_link = group->getBaseLinkName();
    info.active_links = group->getActiveLinkNames();

    auto inv = kin_info.kinematics_plugin_info.inv_plugin_infos.find(name);
    if (inv != kin_info.kinematics_plugin_info.inv_plugin_infos.end())
    {
      for (const auto& plugin : inv->second.plugins)
        info.ik_solvers.push_back(plugin.first);
      info.default_ik_solver = inv->second.default_plugin;
      if (info.default_ik_solver.empty() && !info.ik_solvers.empty())
        info.default_ik_solver = info.ik_solvers.front();
      try
      {
        auto kin = env_->getKinematicGroup(name, info.default_ik_solver);
        if (kin)
          info.tip_links = kin->getAllPossibleTipLinkNames();
      }
      catch (const std::exception&)
      {
        // Group without working IK: listed for FK only.
      }
    }

    const Frames defaults = defaultFrames(*env_, name);
    info.base_link = defaults.working_frame;
    auto tip = std::find(info.tip_links.begin(), info.tip_links.end(), defaults.tcp_frame);
    if (tip != info.tip_links.end())
      std::rotate(info.tip_links.begin(), tip, tip + 1);
    else
      info.tip_links.insert(info.tip_links.begin(), defaults.tcp_frame);

    auto states = kin_info.group_states.find(name);
    if (states != kin_info.group_states.end())
      for (const auto& state : states->second)
        info.named_states.push_back({ state.first, { state.second.begin(), state.second.end() } });
    out.push_back(std::move(info));
  }
  return out;
}

FKResult KinematicsCore::fk(const std::string& group,
                            const std::vector<std::string>& joint_names,
                            const Eigen::VectorXd& positions,
                            const Frames& frames,
                            bool check_collision,
                            double contact_distance,
                            bool link_poses,
                            bool all_links) const
{
  auto joint_group = jointGroup(*env_, group);
  const Eigen::VectorXd q = groupPositions(*joint_group, joint_names, positions);
  const Frames resolved = resolve(*env_, group, frames);
  const std::string& working_frame = resolved.working_frame;
  const std::string& tcp_frame = resolved.tcp_frame;

  const auto state = env_->getState(joint_group->getJointNames(), q);
  FKResult result;
  result.tcp_pose = state.link_transforms.at(working_frame).inverse() * state.link_transforms.at(tcp_frame);
  if (link_poses)
  {
    const auto links = all_links ? env_->getLinkNames() : joint_group->getActiveLinkNames();
    for (const auto& link : links)
    {
      auto pose = state.link_transforms.find(link);
      if (pose == state.link_transforms.end())
        continue;
      result.link_names.push_back(link);
      result.link_poses.push_back(pose->second);
    }
  }
  if (check_collision)
    result.collision = checkCollision(*env_, joint_group->getActiveLinkNames(), state, contact_distance);
  return result;
}

IKResult KinematicsCore::ik(const IKRequest& request) const
{
  jointGroup(*env_, request.group);
  std::string solver = request.ik_solver;
  if (solver.empty())
  {
    const auto kin_info = env_->getKinematicsInformation();
    auto inv = kin_info.kinematics_plugin_info.inv_plugin_infos.find(request.group);
    if (inv == kin_info.kinematics_plugin_info.inv_plugin_infos.end())
      throw std::invalid_argument("group '" + request.group + "' has no IK solver");
    solver = inv->second.default_plugin;
  }
  auto kin = env_->getKinematicGroup(request.group, solver);
  if (!kin)
    throw std::invalid_argument("IK solver '" + solver + "' is not available for group '" + request.group + "'");

  const auto joint_names = kin->getJointNames();
  const auto dof = static_cast<Eigen::Index>(joint_names.size());
  Eigen::VectorXd seed = request.seed.size() == 0 ? Eigen::VectorXd::Zero(dof) : request.seed;
  if (seed.size() != dof)
    throw std::invalid_argument("seed must have " + std::to_string(dof) + " values");

  const Frames resolved = resolve(*env_, request.group, request.frames);
  const std::string& working_frame = resolved.working_frame;
  const auto [tip, tcp_offset] = tipAndOffset(*env_, kin->getAllPossibleTipLinkNames(), resolved.tcp_frame);

  // As getClosestJointSolution and the OMPL goal states do: TCP pose -> tip pose.
  const Eigen::Isometry3d tip_pose = request.pose * tcp_offset.inverse();
  const auto ik_solutions = kin->calcInvKin(tesseract::kinematics::KinGroupIKInput(tip_pose, working_frame, tip), seed);

  const auto limits = kin->getLimits();
  const auto redundancy = kin->getRedundancyCapableJointIndices();
  IKResult result;
  result.ik_solver = solver;
  result.joint_names = joint_names;
  for (std::size_t i = 0; i < ik_solutions.size(); ++i)
  {
    IKSolution solution;
    solution.positions = ik_solutions[i];
    solution.within_limits = tesseract::common::satisfiesLimits<double>(solution.positions, limits.joint_limits);
    solution.source_index = result.solutions.size();
    const std::size_t source = solution.source_index;
    result.solutions.push_back(solution);
    if (request.include_redundant)
    {
      for (const auto& copy :
           tesseract::kinematics::getRedundantSolutions<double>(ik_solutions[i], limits.joint_limits, redundancy))
      {
        IKSolution extra;
        extra.positions = copy;
        extra.within_limits = true;  // getRedundantSolutions only returns solutions within limits
        extra.redundant = true;
        extra.source_index = source;
        result.solutions.push_back(extra);
      }
    }
  }

  double best = std::numeric_limits<double>::max();
  for (std::size_t i = 0; i < result.solutions.size(); ++i)
  {
    auto& solution = result.solutions[i];
    if (request.check_collision)
    {
      const auto state = env_->getState(joint_names, solution.positions);
      solution.collision = checkCollision(*env_, kin->getActiveLinkNames(), state, request.contact_distance);
    }
    const double distance = (solution.positions - seed).norm();
    if (solution.within_limits && distance < best)
    {
      best = distance;
      result.closest_to_seed = static_cast<int>(i);
    }
  }
  return result;
}

std::vector<LinkVisualInfo> KinematicsCore::visuals(const std::vector<std::string>& link_names) const
{
  std::vector<std::string> names = link_names;
  if (names.empty())
    for (const auto& link : env_->getSceneGraph()->getLinks())
      names.push_back(link->getName());

  std::vector<LinkVisualInfo> out;
  for (const auto& name : names)
  {
    auto link = env_->getLink(name);
    if (!link)
      throw std::invalid_argument("unknown link '" + name + "'");
    for (const auto& visual : link->visual)
    {
      if (!visual || !visual->geometry)
        continue;
      LinkVisualInfo info;
      info.link_name = name;
      info.origin = visual->origin;
      using tesseract::geometry::GeometryType;
      switch (visual->geometry->getType())
      {
        case GeometryType::MESH:
        case GeometryType::POLYGON_MESH:
        case GeometryType::CONVEX_MESH:
        case GeometryType::SDF_MESH:
        {
          const auto& mesh = static_cast<const tesseract::geometry::PolygonMesh&>(*visual->geometry);
          if (!mesh.getResource() || !mesh.getResource()->isFile())
            continue;
          info.type = LinkVisualInfo::Type::MESH;
          info.mesh_path = mesh.getResource()->getFilePath();
          info.dimensions = mesh.getScale();
          break;
        }
        case GeometryType::COMPOUND_MESH:
        {
          // A mesh file with several meshes (e.g. the UR .dae files): one entry for the file.
          const auto& compound = static_cast<const tesseract::geometry::CompoundMesh&>(*visual->geometry);
          auto resource = compound.getResource();
          if ((!resource || !resource->isFile()) && !compound.getMeshes().empty())
            resource = compound.getMeshes().front()->getResource();
          if (!resource || !resource->isFile())
            continue;
          info.type = LinkVisualInfo::Type::MESH;
          info.mesh_path = resource->getFilePath();
          info.dimensions = compound.getMeshes().empty() ? Eigen::Vector3d::Ones() :
                                                            compound.getMeshes().front()->getScale();
          break;
        }
        case GeometryType::BOX:
        {
          const auto& box = static_cast<const tesseract::geometry::Box&>(*visual->geometry);
          info.type = LinkVisualInfo::Type::BOX;
          info.dimensions = Eigen::Vector3d(box.getX(), box.getY(), box.getZ());
          break;
        }
        case GeometryType::CYLINDER:
        {
          const auto& cylinder = static_cast<const tesseract::geometry::Cylinder&>(*visual->geometry);
          info.type = LinkVisualInfo::Type::CYLINDER;
          info.dimensions = Eigen::Vector3d(cylinder.getRadius(), cylinder.getLength(), 0.0);
          break;
        }
        case GeometryType::SPHERE:
        {
          const auto& sphere = static_cast<const tesseract::geometry::Sphere&>(*visual->geometry);
          info.type = LinkVisualInfo::Type::SPHERE;
          info.dimensions = Eigen::Vector3d(sphere.getRadius(), 0.0, 0.0);
          break;
        }
        default:
          continue;
      }
      out.push_back(std::move(info));
    }
  }
  return out;
}

TrajectoryCheck KinematicsCore::checkTrajectory(const std::string& group,
                                                const std::vector<std::string>& joint_names,
                                                const Eigen::MatrixXd& trajectory,
                                                const tesseract::collision::ContactManagerConfig& manager_config,
                                                const tesseract::collision::CollisionCheckConfig& check_config,
                                                std::size_t max_contacts) const
{
  using tesseract::collision::CollisionEvaluatorType;
  // One copy for the whole check: the environment follows the planning server meanwhile, and
  // the revision reported has to be the one that was checked.
  const std::shared_ptr<const tesseract::environment::Environment> env = env_->clone();
  const auto joint_group = jointGroup(*env, group);
  const auto group_joints = joint_group->getJointNames();
  if (std::set<std::string>(joint_names.begin(), joint_names.end()) !=
          std::set<std::string>(group_joints.begin(), group_joints.end()) ||
      joint_names.size() != group_joints.size())
    throw std::invalid_argument("joint_names must be the joints of group '" + group + "'");
  if (trajectory.rows() == 0 || trajectory.cols() != static_cast<Eigen::Index>(joint_names.size()))
    throw std::invalid_argument("the trajectory needs one column per joint and at least one state");
  if (!trajectory.allFinite())
    throw std::invalid_argument("the trajectory has a value that is not a number");

  // A tiny segment length would otherwise keep the service busy and fill the memory.
  double checked = static_cast<double>(trajectory.rows());
  if (check_config.type == CollisionEvaluatorType::LVS_DISCRETE ||
      check_config.type == CollisionEvaluatorType::LVS_CONTINUOUS)
  {
    const double length = check_config.longest_valid_segment_length;
    if (!(length > 0.0))
      throw std::invalid_argument("longest_valid_segment_length must be positive");
    for (Eigen::Index row = 1; row < trajectory.rows(); ++row)
      checked += std::ceil((trajectory.row(row) - trajectory.row(row - 1)).norm() / length);
  }
  if (!(checked <= MAX_CHECKED_STATES))
    throw std::invalid_argument("the check would look at more than " +
                                std::to_string(static_cast<long>(MAX_CHECKED_STATES)) +
                                " states: use a longer longest_valid_segment_length");

  const tesseract::common::TrajArray states = trajectory.array();
  const auto state_solver = env->getStateSolver();
  const auto active_links = joint_group->getActiveLinkNames();
  std::vector<tesseract::collision::ContactResultMap> maps;
  tesseract::collision::ContactTrajectoryResults results;
  if (check_config.type == CollisionEvaluatorType::DISCRETE ||
      check_config.type == CollisionEvaluatorType::LVS_DISCRETE)
  {
    auto manager = env->getDiscreteContactManager();
    if (!manager)
      throw std::runtime_error("the environment has no discrete contact manager");
    manager->setActiveCollisionObjects(active_links);
    manager->applyContactManagerConfig(manager_config);
    results = tesseract::environment::checkTrajectory(maps, *manager, *state_solver, joint_names, states, check_config);
  }
  else if (check_config.type == CollisionEvaluatorType::CONTINUOUS ||
           check_config.type == CollisionEvaluatorType::LVS_CONTINUOUS)
  {
    if (trajectory.rows() < 2)
      throw std::invalid_argument("a continuous check needs at least two states");
    auto manager = env->getContinuousContactManager();
    if (!manager)
      throw std::runtime_error("the environment has no continuous contact manager");
    manager->setActiveCollisionObjects(active_links);
    manager->applyContactManagerConfig(manager_config);
    results = tesseract::environment::checkTrajectory(maps, *manager, *state_solver, joint_names, states, check_config);
  }
  else
  {
    throw std::invalid_argument("the check type is NONE");
  }

  TrajectoryCheck check;
  check.environment_id = env->getName();
  check.revision = env->getRevision();
  check.summary = results.condensedSummary().str();
  for (const auto& step : results.steps)
  {
    for (const auto& substep : step.substeps)
    {
      for (const auto& [pair, contacts] : substep.contacts)
      {
        static_cast<void>(pair);
        for (const auto& contact : contacts)
        {
          TrajectoryContact out;
          out.step = step.step;
          out.substep = substep.substep;
          out.substeps = step.total_substeps;
          out.state0 = substep.state0;
          out.state1 = substep.state1;
          out.link_names = contact.link_names;
          out.distance = contact.distance;
          out.nearest_points = contact.nearest_points;
          out.normal = contact.normal;
          out.cc_time = contact.cc_time;
          check.contacts.push_back(std::move(out));
        }
      }
    }
  }
  check.total_contacts = check.contacts.size();
  const auto in_order = [](const TrajectoryContact& a, const TrajectoryContact& b) {
    return std::make_pair(a.step, a.substep) < std::make_pair(b.step, b.substep);
  };
  if (check.contacts.size() > max_contacts)
  {
    std::stable_sort(check.contacts.begin(),
                     check.contacts.end(),
                     [](const TrajectoryContact& a, const TrajectoryContact& b) { return a.distance < b.distance; });
    check.contacts.resize(max_contacts);
  }
  std::stable_sort(check.contacts.begin(), check.contacts.end(), in_order);
  return check;
}

}  // namespace tesseract_planning_kinematics
