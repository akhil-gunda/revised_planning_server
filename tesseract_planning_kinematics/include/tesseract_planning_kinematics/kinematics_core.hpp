// Kinematics queries on a Tesseract environment: group information, FK, IK (all solutions) and
// collision checks. Plain Tesseract, no ROS: the node in kinematics_service_node.cpp adapts it.
#pragma once

#include <Eigen/Geometry>
#include <array>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <tesseract/collision/types.h>

namespace tesseract::environment
{
class Environment;
}

namespace tesseract_planning_kinematics
{
struct ContactPair
{
  std::string link_a;
  std::string link_b;
  double distance{ 0.0 };  // m, negative = penetration
};

struct CollisionReport
{
  bool in_collision{ false };
  double min_distance{ 0.0 };         // m; contact_distance when no pair is closer
  std::vector<ContactPair> contacts;  // closest first
};

struct NamedState
{
  std::string name;
  std::map<std::string, double> positions;
};

struct GroupInfo
{
  std::string name;
  std::vector<std::string> joint_names;
  std::vector<double> lower_limits;
  std::vector<double> upper_limits;
  std::string base_link;
  std::vector<std::string> tip_links;
  std::vector<std::string> active_links;
  std::vector<std::string> ik_solvers;
  std::string default_ik_solver;
  std::vector<NamedState> named_states;
};

struct Frames
{
  std::string working_frame;  // empty = group base link
  std::string tcp_frame;      // empty = first tip link
};

struct FKResult
{
  Eigen::Isometry3d tcp_pose{ Eigen::Isometry3d::Identity() };  // in working_frame
  std::vector<std::string> link_names;                           // active links of the group (or all)
  std::vector<Eigen::Isometry3d> link_poses;                     // in the root link
  CollisionReport collision;
};

struct IKRequest
{
  std::string group;
  std::string ik_solver;  // empty = default
  Frames frames;
  Eigen::Isometry3d pose{ Eigen::Isometry3d::Identity() };  // TCP in working_frame
  Eigen::VectorXd seed;                                       // empty = zeros
  bool include_redundant{ true };
  bool check_collision{ true };
  double contact_distance{ 0.0 };
};

struct IKSolution
{
  Eigen::VectorXd positions;
  bool within_limits{ false };
  bool redundant{ false };
  std::size_t source_index{ 0 };
  CollisionReport collision;
};

struct IKResult
{
  std::string ik_solver;
  std::vector<std::string> joint_names;
  std::vector<IKSolution> solutions;
  int closest_to_seed{ -1 };  // within limits, by joint-space distance; -1 = none
};

/** @brief One contact of a trajectory check, with where along the trajectory it was found. */
struct TrajectoryContact
{
  int step{ 0 };
  int substep{ 0 };
  int substeps{ 0 };
  Eigen::VectorXd state0;  // in the order of the checked joint names
  Eigen::VectorXd state1;
  std::array<std::string, 2> link_names;
  double distance{ 0.0 };
  std::array<Eigen::Vector3d, 2> nearest_points;
  Eigen::Vector3d normal{ Eigen::Vector3d::Zero() };
  std::array<double, 2> cc_time{ -1.0, -1.0 };
};

/** @brief The most states one check may look at (the LVS types add states between those given). */
constexpr double MAX_CHECKED_STATES = 100000;

struct TrajectoryCheck
{
  std::string environment_id;  // of the copy that was checked
  int revision{ 0 };
  std::string summary;                      // Tesseract's condensedSummary()
  std::size_t total_contacts{ 0 };          // all that Tesseract reported
  std::vector<TrajectoryContact> contacts;  // the closest max_contacts, in trajectory order
};

struct LinkVisualInfo
{
  enum class Type
  {
    MESH,
    BOX,
    CYLINDER,
    SPHERE
  };
  std::string link_name;
  Type type{ Type::MESH };
  Eigen::Isometry3d origin{ Eigen::Isometry3d::Identity() };
  std::string mesh_path;
  Eigen::Vector3d dimensions{ Eigen::Vector3d::Ones() };
};

/** @brief Queries on one environment. Invalid input throws std::invalid_argument. */
class KinematicsCore
{
public:
  explicit KinematicsCore(std::shared_ptr<const tesseract::environment::Environment> env);

  std::vector<GroupInfo> groups() const;

  /** @brief Joint values default to the environment's current state for joints not given. */
  FKResult fk(const std::string& group,
              const std::vector<std::string>& joint_names,
              const Eigen::VectorXd& positions,
              const Frames& frames,
              bool check_collision,
              double contact_distance,
              bool link_poses,
              bool all_links = false) const;

  IKResult ik(const IKRequest& request) const;

  std::vector<LinkVisualInfo> visuals(const std::vector<std::string>& link_names) const;

  /**
   * @brief tesseract::environment::checkTrajectory with the group's active links, a discrete or a
   * continuous contact manager as the config's type asks, set up as DiscreteContactCheckTask does.
   * @param joint_names the group's joints, in the column order of trajectory
   * @param trajectory one state per row
   */
  TrajectoryCheck checkTrajectory(const std::string& group,
                                  const std::vector<std::string>& joint_names,
                                  const Eigen::MatrixXd& trajectory,
                                  const tesseract::collision::ContactManagerConfig& manager_config,
                                  const tesseract::collision::CollisionCheckConfig& check_config,
                                  std::size_t max_contacts) const;

private:
  std::shared_ptr<const tesseract::environment::Environment> env_;
};

}  // namespace tesseract_planning_kinematics
