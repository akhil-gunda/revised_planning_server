#include "tesseract_planning_kinematics/profile_resolver.hpp"

#include <stdexcept>
#include <string>

#include <tesseract/common/profile.h>
#include <tesseract/task_composer/planning/profiles/contact_check_profile.h>
#include <tesseract_planning_conversions/profile_conversions.hpp>

namespace tesseract_planning_kinematics
{
tesseract_planning_profile_msgs::msg::ProfileDictionary
resolveProfiles(const tesseract_planning_profile_msgs::msg::ProfileDictionary& profiles)
{
  tesseract_planning_profile_msgs::msg::ProfileDictionary effective;
  for (const auto& entry : profiles.entries)
  {
    try
    {
      auto resolved = entry;
      resolved.profile =
          tesseract_planning_conversions::toMsg(*tesseract_planning_conversions::fromMsg(entry.profile));
      effective.entries.push_back(std::move(resolved));
    }
    catch (const std::exception& e)
    {
      throw std::invalid_argument(entry.profile_namespace + "/" + entry.profile_name + ": " + e.what());
    }
  }
  return effective;
}

void contactCheckSettings(const tesseract_planning_profile_msgs::msg::ContactCheckProfile& profile,
                          tesseract::collision::ContactManagerConfig& manager_config,
                          tesseract::collision::CollisionCheckConfig& check_config)
{
  const auto converted = tesseract_planning_conversions::fromMsg(profile);
  manager_config = converted->contact_manager_config;
  check_config = converted->collision_check_config;
}
}  // namespace tesseract_planning_kinematics
