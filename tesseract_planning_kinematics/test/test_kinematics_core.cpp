// KinematicsCore on the simple_ur_cell (UR5e + EGU 50 on the tool changer), loaded as the planning
// server loads it. Skipped when the description packages are not installed.
#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <sstream>
#include <string>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <tesseract/common/resource_locator.h>
#include <tesseract/environment/environment.h>

#include "tesseract_planning_kinematics/kinematics_core.hpp"

using tesseract_planning_kinematics::Frames;
using tesseract_planning_kinematics::IKRequest;
using tesseract_planning_kinematics::KinematicsCore;

namespace
{
const std::string GROUP = "ur_arm";

std::string run(const std::string& command)
{
  std::string out;
  std::unique_ptr<FILE, int (*)(FILE*)> pipe(popen(command.c_str(), "r"), pclose);
  if (!pipe)
    return out;
  std::array<char, 4096> buffer{};
  while (fgets(buffer.data(), buffer.size(), pipe.get()) != nullptr)
    out += buffer.data();
  return out;
}

/** @brief The cell as the server builds it: xacro with the tool changer, make_convex on the URDF. */
std::shared_ptr<tesseract::environment::Environment> loadCell()
{
  std::string description, config;
  try
  {
    description = ament_index_cpp::get_package_share_directory("simple_ur_cell_description");
    config = ament_index_cpp::get_package_share_directory("simple_ur_cell_moveit_config");
  }
  catch (const std::exception&)
  {
    return nullptr;
  }
  const std::string urdf = run("python3 -c \"import sys, xacro; r = xacro.process_file(sys.argv[1], "
                               "mappings={'use_tool_changer': 'true'}).documentElement; "
                               "r.setAttribute('xmlns:tesseract', 'https://github.com/tesseract-robotics/tesseract'); "
                               "r.setAttribute('tesseract:make_convex', 'true'); print(r.toxml())\" " +
                               description + "/urdf/simple_ur_cell.urdf.xacro 2>/dev/null");
  const std::string srdf =
      run("xacro " + config + "/config/simple_ur_cell_tesseract.srdf.xacro use_tool_changer:=true 2>/dev/null");

  // package:// URLs resolve against the share directories of AMENT_PREFIX_PATH.
  std::stringstream prefixes(std::getenv("AMENT_PREFIX_PATH") ? std::getenv("AMENT_PREFIX_PATH") : "");
  std::string prefix, shares;
  while (std::getline(prefixes, prefix, ':'))
    shares += (shares.empty() ? "" : ":") + prefix + "/share";
  setenv("TESSERACT_RESOURCE_PATH", shares.c_str(), 1);

  auto env = std::make_shared<tesseract::environment::Environment>();
  auto locator = std::make_shared<tesseract::common::GeneralResourceLocator>();
  if (urdf.empty() || srdf.empty() || !env->init(urdf, srdf, locator))
    return nullptr;
  return env;
}

Eigen::VectorXd ready()
{
  Eigen::VectorXd q(6);
  q << 0.0, -M_PI_2, M_PI_2, -M_PI_2, -M_PI_2, 0.0;  // pan, lift, elbow, wrist 1-3
  return q;
}

double wrappedDistance(const Eigen::VectorXd& a, const Eigen::VectorXd& b)
{
  double max = 0.0;
  for (Eigen::Index i = 0; i < a.size(); ++i)
    max = std::max(max, std::fabs(std::remainder(a[i] - b[i], 2.0 * M_PI)));
  return max;
}

class KinematicsCoreTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { env_ = loadCell(); }
  void SetUp() override
  {
    if (!env_)
      GTEST_SKIP() << "simple_ur_cell description packages not found";
    core_ = std::make_unique<KinematicsCore>(env_);
  }
  static std::shared_ptr<tesseract::environment::Environment> env_;
  std::unique_ptr<KinematicsCore> core_;
};
std::shared_ptr<tesseract::environment::Environment> KinematicsCoreTest::env_;

IKRequest requestFor(const Eigen::Isometry3d& pose)
{
  IKRequest request;
  request.group = GROUP;
  request.pose = pose;
  return request;
}
}  // namespace

TEST_F(KinematicsCoreTest, EveryAnalyticSolutionReachesThePoseAndOneIsTheStart)
{
  const auto fk = core_->fk(GROUP, {}, ready(), {}, false, 0.0, false);
  auto request = requestFor(fk.tcp_pose);
  request.include_redundant = false;
  request.check_collision = false;
  const auto ik = core_->ik(request);

  EXPECT_EQ(ik.ik_solver, "URInvKin");
  ASSERT_FALSE(ik.solutions.empty());
  EXPECT_LE(ik.solutions.size(), 8U);
  bool found_start = false;
  for (const auto& solution : ik.solutions)
  {
    const auto check = core_->fk(GROUP, ik.joint_names, solution.positions, {}, false, 0.0, false);
    EXPECT_TRUE(check.tcp_pose.isApprox(fk.tcp_pose, 1e-6));
    found_start = found_start || wrappedDistance(solution.positions, ready()) < 1e-6;
  }
  EXPECT_TRUE(found_start);
}

TEST_F(KinematicsCoreTest, RedundantCopiesAreTwoPiShiftsWithinLimits)
{
  const auto fk = core_->fk(GROUP, {}, ready(), {}, false, 0.0, false);
  auto request = requestFor(fk.tcp_pose);
  request.check_collision = false;
  const auto ik = core_->ik(request);

  std::size_t copies = 0;
  for (const auto& solution : ik.solutions)
  {
    if (!solution.redundant)
      continue;
    ++copies;
    EXPECT_TRUE(solution.within_limits);
    const auto& source = ik.solutions.at(solution.source_index);
    EXPECT_FALSE(source.redundant);
    EXPECT_LT(wrappedDistance(solution.positions, source.positions), 1e-9);
    EXPECT_GT((solution.positions - source.positions).norm(), 1.0);
  }
  EXPECT_GT(copies, 0U);  // the UR5e joints turn +-2 pi
}

TEST_F(KinematicsCoreTest, TcpFrameBelowTheTipIsSolvedThroughTheTip)
{
  const Frames frames{ "", "egu50_base_link" };
  const auto fk = core_->fk(GROUP, {}, ready(), frames, false, 0.0, false);
  auto request = requestFor(fk.tcp_pose);
  request.frames = frames;
  request.check_collision = false;
  const auto ik = core_->ik(request);
  ASSERT_FALSE(ik.solutions.empty());
  for (const auto& solution : ik.solutions)
  {
    const auto check = core_->fk(GROUP, ik.joint_names, solution.positions, frames, false, 0.0, false);
    EXPECT_TRUE(check.tcp_pose.isApprox(fk.tcp_pose, 1e-6));
  }
}

TEST_F(KinematicsCoreTest, CollisionReportSeesTheTable)
{
  const auto free = core_->fk(GROUP, {}, ready(), {}, true, 0.0, false);
  EXPECT_FALSE(free.collision.in_collision);

  // Tool pointing down with tool0 2 cm above the table top: the jaws are inside the table.
  Eigen::Isometry3d low = Eigen::Isometry3d::Identity();
  low.translation() << 0.0, 0.4, 0.02;
  low.linear() = Eigen::Quaterniond(0.0, 0.0, 1.0, 0.0).toRotationMatrix();
  auto request = requestFor(low);
  request.contact_distance = 0.0;
  const auto ik = core_->ik(request);
  ASSERT_FALSE(ik.solutions.empty());
  for (const auto& solution : ik.solutions)
  {
    EXPECT_TRUE(solution.collision.in_collision);
    ASSERT_FALSE(solution.collision.contacts.empty());
    EXPECT_LE(solution.collision.contacts.front().distance, 0.0);
  }
}

namespace
{
std::vector<std::string> armJoints()
{
  return { "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
           "wrist_1_joint",      "wrist_2_joint",       "wrist_3_joint" };
}

/** @brief From ready, the tool turns down into the table and out again on the other side. */
Eigen::MatrixXd throughTheTable()
{
  Eigen::MatrixXd trajectory(3, 6);
  trajectory.row(0) = ready();
  trajectory.row(1) = ready();
  trajectory(1, 1) = -0.35;  // shoulder lift: the arm leans down, the tool goes below the table
  trajectory.row(2) = ready();
  return trajectory;
}

tesseract::collision::CollisionCheckConfig checkConfig(tesseract::collision::CollisionEvaluatorType type)
{
  tesseract::collision::CollisionCheckConfig config;
  config.type = type;
  config.longest_valid_segment_length = 0.05;
  config.exit_condition = tesseract::collision::CollisionCheckExitType::ALL;
  return config;
}
}  // namespace

TEST_F(KinematicsCoreTest, TrajectoryCheckReportsContactsWithTheirStates)
{
  using tesseract::collision::CollisionEvaluatorType;
  const auto names = armJoints();
  tesseract::collision::ContactManagerConfig margins;
  margins.default_margin = 0.0;

  // The ends are free: a check of those states alone finds nothing between them.
  Eigen::MatrixXd ends(2, 6);
  ends.row(0) = ready();
  ends.row(1) = ready();
  const auto free = core_->checkTrajectory(
      GROUP, names, ends, margins, checkConfig(CollisionEvaluatorType::DISCRETE), 50);
  EXPECT_EQ(free.total_contacts, 0U);

  for (const auto type : { CollisionEvaluatorType::DISCRETE,
                           CollisionEvaluatorType::LVS_DISCRETE,
                           CollisionEvaluatorType::CONTINUOUS,
                           CollisionEvaluatorType::LVS_CONTINUOUS })
  {
    const auto check = core_->checkTrajectory(GROUP, names, throughTheTable(), margins, checkConfig(type), 50);
    ASSERT_FALSE(check.contacts.empty()) << static_cast<int>(type);
    EXPECT_GE(check.total_contacts, check.contacts.size());
    EXPECT_EQ(check.revision, env_->getRevision());
    EXPECT_EQ(check.environment_id, env_->getName());
    EXPECT_LE(check.contacts.size(), 50U);
    EXPECT_FALSE(check.summary.empty());
    for (const auto& contact : check.contacts)
    {
      EXPECT_LE(contact.distance, 0.0);
      EXPECT_EQ(contact.state0.size(), 6);
      EXPECT_EQ(contact.state1.size(), 6);
      EXPECT_FALSE(contact.link_names[0].empty());
    }
  }
}

TEST_F(KinematicsCoreTest, TrajectoryCheckRefusesBadInput)
{
  using tesseract::collision::CollisionEvaluatorType;
  const auto names = armJoints();
  const auto config = checkConfig(CollisionEvaluatorType::CONTINUOUS);
  auto too_fine = checkConfig(CollisionEvaluatorType::LVS_DISCRETE);
  too_fine.longest_valid_segment_length = 1e-9;
  EXPECT_THROW(core_->checkTrajectory(GROUP, names, throughTheTable(), {}, too_fine, 10), std::invalid_argument);
  EXPECT_THROW(core_->checkTrajectory(GROUP, { "a" }, throughTheTable(), {}, config, 10), std::invalid_argument);
  EXPECT_THROW(core_->checkTrajectory(GROUP, names, throughTheTable().topRows(1), {}, config, 10),
               std::invalid_argument);
  EXPECT_THROW(core_->checkTrajectory(
                   GROUP, names, throughTheTable(), {}, checkConfig(CollisionEvaluatorType::NONE), 10),
               std::invalid_argument);
}

TEST_F(KinematicsCoreTest, LinkPosesAndVisualsCoverTheMovingLinks)
{
  const auto fk = core_->fk(GROUP, {}, ready(), {}, false, 0.0, true);
  EXPECT_EQ(fk.link_names.size(), fk.link_poses.size());
  EXPECT_FALSE(fk.link_names.empty());
  const auto all = core_->fk(GROUP, {}, ready(), {}, false, 0.0, true, true);
  EXPECT_GT(all.link_names.size(), fk.link_names.size());
  EXPECT_NE(std::find(all.link_names.begin(), all.link_names.end(), "table"), all.link_names.end());
  const auto visuals = core_->visuals(fk.link_names);
  EXPECT_FALSE(visuals.empty());
  // Every arm link has a mesh (the UR .dae files load as compound meshes).
  for (const std::string link : { "shoulder_link", "upper_arm_link", "forearm_link", "wrist_1_link", "wrist_2_link" })
  {
    EXPECT_TRUE(std::any_of(visuals.begin(), visuals.end(), [&](const auto& v) { return v.link_name == link; }))
        << link;
  }
  for (const auto& visual : visuals)
  {
    if (visual.type == tesseract_planning_kinematics::LinkVisualInfo::Type::MESH)
    {
      EXPECT_FALSE(visual.mesh_path.empty());
    }
  }
}
