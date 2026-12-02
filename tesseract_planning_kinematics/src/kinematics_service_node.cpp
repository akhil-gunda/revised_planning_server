// ROS adapter of KinematicsCore (and of resolveProfiles, which needs no environment). Keeps a copy of the planning server's environment (as the RViz
// Workbench does) and answers group information, FK, IK and link visual requests on it.
//
// The copy follows scene changes through the environment monitor. The monitor does not follow a
// restarted server (another robot, other xacro arguments, or the same robot with its scene objects
// gone): it only builds the copy once. A restart is seen here as a new publisher of the environment
// topic (or another environment id), and the copy is rebuilt.
#include <functional>
#include <memory>
#include <mutex>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

#include <tesseract/environment/environment.h>
#include <tesseract_monitoring/environment_monitor.h>
#include <tesseract_msgs/msg/environment_state.hpp>

#include <tesseract_planning_kinematics_msgs/srv/check_trajectory.hpp>
#include <tesseract_planning_kinematics_msgs/srv/compute_fk.hpp>
#include <tesseract_planning_kinematics_msgs/srv/compute_ik.hpp>
#include <tesseract_planning_kinematics_msgs/srv/get_kinematics_info.hpp>
#include <tesseract_planning_kinematics_msgs/srv/get_link_visuals.hpp>
#include <tesseract_planning_kinematics_msgs/srv/resolve_profiles.hpp>

#include "tesseract_planning_kinematics/kinematics_core.hpp"
#include "tesseract_planning_kinematics/profile_resolver.hpp"

namespace tesseract_planning_kinematics
{
namespace msgs = tesseract_planning_kinematics_msgs;

namespace
{
void toMsg(const CollisionReport& report, bool& in_collision, double& min_distance, std::vector<msgs::msg::Contact>& out)
{
  in_collision = report.in_collision;
  min_distance = report.min_distance;
  for (const auto& contact : report.contacts)
  {
    msgs::msg::Contact msg;
    msg.link_a = contact.link_a;
    msg.link_b = contact.link_b;
    msg.distance = contact.distance;
    out.push_back(msg);
  }
}

Eigen::VectorXd toEigen(const std::vector<double>& values)
{
  return Eigen::Map<const Eigen::VectorXd>(values.data(), static_cast<Eigen::Index>(values.size()));
}

std::vector<double> toVector(const Eigen::VectorXd& values) { return { values.data(), values.data() + values.size() }; }
}  // namespace

class KinematicsServiceNode : public rclcpp::Node
{
public:
  explicit KinematicsServiceNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
    : Node("planning_kinematics", options)
  {
    monitored_namespace_ = declare_parameter("monitored_namespace", "revised_planning_server");

    using std::placeholders::_1;
    using std::placeholders::_2;
    info_service_ = create_service<msgs::srv::GetKinematicsInfo>(
        "~/get_kinematics_info", std::bind(&KinematicsServiceNode::onInfo, this, _1, _2));
    fk_service_ = create_service<msgs::srv::ComputeFK>("~/compute_fk", std::bind(&KinematicsServiceNode::onFK, this, _1, _2));
    ik_service_ = create_service<msgs::srv::ComputeIK>("~/compute_ik", std::bind(&KinematicsServiceNode::onIK, this, _1, _2));
    visuals_service_ = create_service<msgs::srv::GetLinkVisuals>(
        "~/get_link_visuals", std::bind(&KinematicsServiceNode::onVisuals, this, _1, _2));
    check_service_ = create_service<msgs::srv::CheckTrajectory>(
        "~/check_trajectory", std::bind(&KinematicsServiceNode::onCheckTrajectory, this, _1, _2));
    profiles_service_ = create_service<msgs::srv::ResolveProfiles>(
        "~/resolve_profiles", std::bind(&KinematicsServiceNode::onResolveProfiles, this, _1, _2));

    // Same topic as the monitor; only used to notice a restarted server.
    environment_subscription_ = create_subscription<tesseract_msgs::msg::EnvironmentState>(
        "/" + monitored_namespace_ + "/tesseract_published_environment",
        rclcpp::ParameterEventsQoS(),
        [this](const tesseract_msgs::msg::EnvironmentState::ConstSharedPtr& msg, const rclcpp::MessageInfo& info) {
          onEnvironmentState(*msg, info);
        });

    startMirror();
  }

private:
  void startMirror()
  {
    std::scoped_lock lock(mutex_);
    monitor_.reset();  // stops the old copy first
    env_ = std::make_shared<tesseract::environment::Environment>();
    monitor_ = std::make_shared<tesseract_monitoring::ROSEnvironmentMonitor>(
        get_node_base_interface(), env_, std::string(get_name()) + "_mirror");
    monitor_->startMonitoringEnvironment(monitored_namespace_);
    RCLCPP_INFO(get_logger(), "Copying the environment of '/%s'", monitored_namespace_.c_str());
  }

  void onEnvironmentState(const tesseract_msgs::msg::EnvironmentState& msg, const rclcpp::MessageInfo& info)
  {
    const auto& gid = info.get_rmw_message_info().publisher_gid;
    const std::string publisher(reinterpret_cast<const char*>(gid.data), sizeof(gid.data));
    std::string current;
    bool initialized = false;
    {
      std::scoped_lock lock(mutex_);
      initialized = env_->isInitialized();
      current = initialized ? env_->getName() : "";
    }
    const bool restarted = !publisher_.empty() && publisher != publisher_;
    publisher_ = publisher;
    if (restarted || (initialized && msg.id != current))
    {
      RCLCPP_WARN(get_logger(),
                  "The planning server was restarted (environment '%s'): rebuilding the copy",
                  msg.id.c_str());
      startMirror();
    }
  }

  /** @brief The core on the current copy, or nullptr with a message when not ready. */
  std::unique_ptr<KinematicsCore> core(std::string& message) const
  {
    std::shared_ptr<const tesseract::environment::Environment> env;
    {
      std::scoped_lock lock(mutex_);
      env = env_;
    }
    if (!env || !env->isInitialized())
    {
      message = "waiting for the environment of '/" + monitored_namespace_ + "' (is the planning server running?)";
      return nullptr;
    }
    return std::make_unique<KinematicsCore>(env);
  }

  template <typename Response, typename Function>
  void guarded(Response& res, Function&& function) const
  {
    try
    {
      auto kinematics = core(res.message);
      if (!kinematics)
        return;
      function(*kinematics);
      res.success = true;
    }
    catch (const std::exception& e)
    {
      res.success = false;
      res.message = e.what();
    }
  }

  void onInfo(msgs::srv::GetKinematicsInfo::Request::SharedPtr /*req*/,
              msgs::srv::GetKinematicsInfo::Response::SharedPtr res) const
  {
    guarded(*res, [&](const KinematicsCore& kinematics) {
      std::shared_ptr<const tesseract::environment::Environment> env;
      {
        std::scoped_lock lock(mutex_);
        env = env_;
      }
      res->environment_id = env->getName();
      res->revision = static_cast<uint64_t>(env->getRevision());
      res->root_link = env->getRootLinkName();
      for (const auto& group : kinematics.groups())
      {
        msgs::msg::KinematicGroupInfo msg;
        msg.name = group.name;
        msg.joint_names = group.joint_names;
        msg.lower_limits = group.lower_limits;
        msg.upper_limits = group.upper_limits;
        msg.base_link = group.base_link;
        msg.tip_links = group.tip_links;
        msg.active_links = group.active_links;
        msg.ik_solvers = group.ik_solvers;
        msg.default_ik_solver = group.default_ik_solver;
        for (const auto& state : group.named_states)
        {
          msgs::msg::NamedJointState named;
          named.name = state.name;
          for (const auto& [joint, value] : state.positions)
          {
            named.joint_names.push_back(joint);
            named.positions.push_back(value);
          }
          msg.named_states.push_back(named);
        }
        res->groups.push_back(msg);
      }
    });
  }

  void onFK(msgs::srv::ComputeFK::Request::SharedPtr req, msgs::srv::ComputeFK::Response::SharedPtr res) const
  {
    guarded(*res, [&](const KinematicsCore& kinematics) {
      const auto result = kinematics.fk(req->group,
                                        req->joint_names,
                                        toEigen(req->positions),
                                        { req->working_frame, req->tcp_frame },
                                        req->check_collision,
                                        req->contact_distance,
                                        req->return_link_poses,
                                        req->all_links);
      res->tcp_pose = tf2::toMsg(result.tcp_pose);
      res->link_names = result.link_names;
      for (const auto& pose : result.link_poses)
        res->link_poses.push_back(tf2::toMsg(pose));
      toMsg(result.collision, res->in_collision, res->min_distance, res->contacts);
    });
  }

  void onIK(msgs::srv::ComputeIK::Request::SharedPtr req, msgs::srv::ComputeIK::Response::SharedPtr res) const
  {
    guarded(*res, [&](const KinematicsCore& kinematics) {
      IKRequest request;
      request.group = req->group;
      request.ik_solver = req->ik_solver;
      request.frames = { req->working_frame, req->tcp_frame };
      tf2::fromMsg(req->pose, request.pose);
      request.seed = toEigen(req->seed);
      request.include_redundant = req->include_redundant;
      request.check_collision = req->check_collision;
      request.contact_distance = req->contact_distance;
      const auto result = kinematics.ik(request);
      res->ik_solver = result.ik_solver;
      res->joint_names = result.joint_names;
      res->closest_to_seed = result.closest_to_seed;
      for (const auto& solution : result.solutions)
      {
        msgs::msg::IKSolution msg;
        msg.positions = toVector(solution.positions);
        msg.within_limits = solution.within_limits;
        msg.redundant = solution.redundant;
        msg.source_index = static_cast<uint32_t>(solution.source_index);
        toMsg(solution.collision, msg.in_collision, msg.min_distance, msg.contacts);
        res->solutions.push_back(msg);
      }
    });
  }

  void onVisuals(msgs::srv::GetLinkVisuals::Request::SharedPtr req,
                 msgs::srv::GetLinkVisuals::Response::SharedPtr res) const
  {
    guarded(*res, [&](const KinematicsCore& kinematics) {
      for (const auto& visual : kinematics.visuals(req->link_names))
      {
        msgs::msg::LinkVisual msg;
        msg.link_name = visual.link_name;
        msg.type = static_cast<uint8_t>(visual.type);
        msg.origin = tf2::toMsg(visual.origin);
        msg.mesh_path = visual.mesh_path;
        msg.dimensions = { visual.dimensions.x(), visual.dimensions.y(), visual.dimensions.z() };
        res->visuals.push_back(msg);
      }
    });
  }

  void onCheckTrajectory(msgs::srv::CheckTrajectory::Request::SharedPtr req,
                         msgs::srv::CheckTrajectory::Response::SharedPtr res) const
  {
    constexpr std::size_t DEFAULT_MAX_CONTACTS = 200;
    guarded(*res, [&](const KinematicsCore& kinematics) {
      const std::size_t joints = req->joint_names.size();
      if (joints == 0 || req->positions.size() % joints != 0)
        throw std::invalid_argument("positions must hold whole states of the named joints");
      const auto states = static_cast<Eigen::Index>(req->positions.size() / joints);
      Eigen::MatrixXd trajectory(states, static_cast<Eigen::Index>(joints));
      for (Eigen::Index row = 0; row < states; ++row)
        for (Eigen::Index column = 0; column < trajectory.cols(); ++column)
          trajectory(row, column) = req->positions[static_cast<std::size_t>(row * trajectory.cols() + column)];

      tesseract::collision::ContactManagerConfig manager_config;
      tesseract::collision::CollisionCheckConfig check_config;
      contactCheckSettings(req->profile, manager_config, check_config);
      const auto check =
          kinematics.checkTrajectory(req->group,
                                     req->joint_names,
                                     trajectory,
                                     manager_config,
                                     check_config,
                                     req->max_contacts == 0 ? DEFAULT_MAX_CONTACTS : req->max_contacts);
      res->environment_id = check.environment_id;
      res->revision = static_cast<uint64_t>(check.revision);
      res->summary = check.summary;
      res->total_contacts = static_cast<uint32_t>(check.total_contacts);
      for (const auto& contact : check.contacts)
      {
        msgs::msg::TrajectoryContact msg;
        msg.step = static_cast<uint32_t>(std::max(contact.step, 0));
        msg.substep = static_cast<uint32_t>(std::max(contact.substep, 0));
        msg.substeps = static_cast<uint32_t>(std::max(contact.substeps, 0));
        msg.state0 = toVector(contact.state0);
        msg.state1 = toVector(contact.state1);
        for (std::size_t i = 0; i < 2; ++i)
        {
          msg.link_names[i] = contact.link_names[i];
          msg.nearest_points[i] = tf2::toMsg(contact.nearest_points[i]);
          msg.cc_time[i] = contact.cc_time[i];
        }
        msg.distance = contact.distance;
        msg.normal.x = contact.normal.x();
        msg.normal.y = contact.normal.y();
        msg.normal.z = contact.normal.z();
        res->contacts.push_back(msg);
      }
    });
  }

  void onResolveProfiles(msgs::srv::ResolveProfiles::Request::SharedPtr req,
                         msgs::srv::ResolveProfiles::Response::SharedPtr res) const
  {
    try
    {
      res->effective = resolveProfiles(req->profiles);
      res->success = true;
    }
    catch (const std::exception& e)
    {
      res->success = false;
      res->message = e.what();
    }
  }

  std::string monitored_namespace_;
  std::string publisher_;  // gid of the server publishing the environment
  mutable std::mutex mutex_;
  std::shared_ptr<tesseract::environment::Environment> env_;
  std::shared_ptr<tesseract_monitoring::ROSEnvironmentMonitor> monitor_;

  rclcpp::Service<msgs::srv::GetKinematicsInfo>::SharedPtr info_service_;
  rclcpp::Service<msgs::srv::ComputeFK>::SharedPtr fk_service_;
  rclcpp::Service<msgs::srv::ComputeIK>::SharedPtr ik_service_;
  rclcpp::Service<msgs::srv::GetLinkVisuals>::SharedPtr visuals_service_;
  rclcpp::Service<msgs::srv::ResolveProfiles>::SharedPtr profiles_service_;
  rclcpp::Service<msgs::srv::CheckTrajectory>::SharedPtr check_service_;
  rclcpp::Subscription<tesseract_msgs::msg::EnvironmentState>::SharedPtr environment_subscription_;
};

}  // namespace tesseract_planning_kinematics

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<tesseract_planning_kinematics::KinematicsServiceNode>());
  rclcpp::shutdown();
  return 0;
}
