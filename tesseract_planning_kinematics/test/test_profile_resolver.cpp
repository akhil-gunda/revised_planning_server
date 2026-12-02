// The effective settings are those of the server's converters. The last two tests pin down what a
// planning UI has to know: setting one field of a nested block can change the others.
#include <gtest/gtest.h>

#include "tesseract_planning_kinematics/profile_resolver.hpp"

namespace msgs = tesseract_planning_profile_msgs::msg;
using tesseract_planning_kinematics::resolveProfiles;

namespace
{
msgs::ProfileDictionary one(const msgs::ProfilePoly& poly)
{
  msgs::ProfileEntry entry;
  entry.profile_namespace = "SomeTask";
  entry.profile_name = "NAME";
  entry.profile = poly;
  msgs::ProfileDictionary dictionary;
  dictionary.entries.push_back(entry);
  return dictionary;
}

msgs::ContactCheckProfile contactCheck(const msgs::ContactCheckProfile& request)
{
  msgs::ProfilePoly poly;
  poly.contact_check.push_back(request);
  return resolveProfiles(one(poly)).entries.at(0).profile.contact_check.at(0);
}
}  // namespace

TEST(ProfileResolver, OneFieldOfTheContactCheckBlockResetsTheOthers)
{
  msgs::ContactCheckProfile request;
  msgs::CollisionCheckConfig block;
  block.longest_valid_segment_length.push_back(0.02);
  request.collision_check_config.push_back(block);
  const auto check = contactCheck(request).collision_check_config.at(0);
  EXPECT_DOUBLE_EQ(check.longest_valid_segment_length.at(0), 0.02);
  // The block replaces the profile's, so its own default applies.
  EXPECT_EQ(check.evaluator_type.at(0), msgs::CollisionCheckConfig::EVALUATOR_DISCRETE);
}

TEST(ProfileResolver, ACartesianCostConfigTurnsTheCostOn)
{
  msgs::ProfilePoly poly;
  poly.trajopt_default_move.emplace_back();
  EXPECT_FALSE(resolveProfiles(one(poly))
                   .entries.at(0)
                   .profile.trajopt_default_move.at(0)
                   .cartesian_cost_config.at(0)
                   .enabled.at(0));
  poly.trajopt_default_move.front().cartesian_cost_config.emplace_back();
  EXPECT_TRUE(resolveProfiles(one(poly))
                  .entries.at(0)
                  .profile.trajopt_default_move.at(0)
                  .cartesian_cost_config.at(0)
                  .enabled.at(0));
}
