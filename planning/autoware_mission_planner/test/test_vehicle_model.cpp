// Copyright 2026 Autoware contributors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "../src/lanelet2_plugins/default_planner.hpp"

#include <autoware/vehicle_info_utils/vehicle_model.hpp>
#include <autoware_test_utils/autoware_test_utils.hpp>

#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>

namespace
{
class ModelPlanner : public autoware::mission_planner::lanelet2::DefaultPlanner
{
public:
  using DefaultPlanner::check_goal_footprints_inside_lanes;
  using DefaultPlanner::DefaultPlanner;
  using DefaultPlanner::is_goal_valid;
  void load_map() { route_handler_.setMap(autoware::test_utils::makeMapBinMsg()); }
};

void expect_bits(double actual, double expected)
{
  std::uint64_t a{}, e{};
  std::memcpy(&a, &actual, sizeof(a));
  std::memcpy(&e, &expected, sizeof(e));
  EXPECT_EQ(a, e);
}

TEST(MissionPlannerVehicleModel, AckermannGoalFootprintPreservesBits)
{
  const auto info = autoware::vehicle_info_utils::createVehicleInfo(
    0.383, 0.235, 2.79, 1.64, 1.0, 1.1, 0.128, 0.128, 2.5, 0.70);
  const autoware::mission_planner::lanelet2::DefaultPlannerParameters param{
    45.0, false, false, true};
  ModelPlanner planner(param, info, autoware::vehicle_kinematics::create_vehicle_model(info));
  planner.load_map();
  geometry_msgs::msg::Pose goal;
  goal.position.x = 3810.24951171875;
  goal.position.y = 73769.2578125;
  goal.orientation.z = 0.23908402523702438;
  goal.orientation.w = 0.9709988820160721;
  const auto result = planner.is_goal_valid(goal);
  ASSERT_TRUE(result.is_valid);
  ASSERT_TRUE(result.goal_footprints);
  ASSERT_EQ(result.goal_footprints->size(), 1U);
  const auto expected = info.createFootprint(0.0, goal);
  const auto & actual = result.goal_footprints->front().outer();
  ASSERT_EQ(actual.size(), expected.size());
  for (std::size_t i = 0; i < expected.size(); ++i) {
    expect_bits(actual[i].x(), expected[i].x());
    expect_bits(actual[i].y(), expected[i].y());
  }
  const auto markers = ModelPlanner::visualize_debug_footprints(*result.goal_footprints);
  ASSERT_EQ(markers.markers.size(), 1U);
  EXPECT_EQ(markers.markers.front().points.size(), expected.size());
}

TEST(MissionPlannerVehicleModel, EveryBodyMustBeInsideLanes)
{
  const auto info = autoware::vehicle_info_utils::createVehicleInfo(
    0.383, 0.235, 2.79, 1.64, 1.0, 1.1, 0.128, 0.128, 2.5, 0.70);
  ModelPlanner planner({45.0, false, false, true}, info);
  planner.load_map();
  lanelet::LineString3d left(
    lanelet::InvalId,
    {lanelet::Point3d{lanelet::InvalId, -1, -1}, lanelet::Point3d{lanelet::InvalId, 1, -1}});
  lanelet::LineString3d right(
    lanelet::InvalId,
    {lanelet::Point3d{lanelet::InvalId, -1, 1}, lanelet::Point3d{lanelet::InvalId, 1, 1}});
  const lanelet::ConstLanelet lane(lanelet::InvalId, left, right);
  autoware_utils_geometry::Polygon2d inside, outside;
  inside.outer() = {{0, 0}, {0, 0.5}, {0.5, 0.5}, {0.5, 0}, {0, 0}};
  outside.outer() = {{0, 2}, {0, 3}, {0.5, 3}, {0.5, 2}, {0, 2}};
  EXPECT_TRUE(planner.check_goal_footprints_inside_lanes({lane}, {inside, inside}));
  EXPECT_FALSE(planner.check_goal_footprints_inside_lanes({lane}, {inside, outside}));
  EXPECT_FALSE(planner.check_goal_footprints_inside_lanes({lane}, {outside, inside}));
}

TEST(MissionPlannerVehicleModel, VisualizesEveryPolygonWithoutFixedVertexIndices)
{
  autoware_utils_geometry::Polygon2d polygon;
  polygon.outer() = {{0, 0}, {0, 1}, {1, 0}, {0, 0}};
  const auto result = ModelPlanner::visualize_debug_footprints({polygon, polygon});
  ASSERT_EQ(result.markers.size(), 2U);
  EXPECT_NE(result.markers[0].id, result.markers[1].id);
  EXPECT_EQ(result.markers[0].points.size(), 4U);
  EXPECT_TRUE(ModelPlanner::visualize_debug_footprints({}).markers.empty());
}
}  // namespace
