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

#include "autoware/velocity_smoother/smoother/jerk_filtered_smoother.hpp"
#include "autoware/velocity_smoother/trajectory_utils.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <autoware/vehicle_kinematics/vehicle_model.hpp>
#include <rclcpp/rclcpp.hpp>

#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>
#include <memory>

namespace
{
namespace k = autoware::vehicle_kinematics;
namespace v = autoware::velocity_smoother;
void expect_bits(float actual, float expected)
{
  std::uint32_t a{}, e{};
  std::memcpy(&a, &actual, sizeof(a));
  std::memcpy(&e, &expected, sizeof(e));
  EXPECT_EQ(a, e);
}

TEST(SmootherVehicleModel, InjectedModelAndWheelBaseFallback)
{
  rclcpp::init(0, nullptr);
  const auto test_utils_share = ament_index_cpp::get_package_share_directory("autoware_test_utils");
  const auto share = ament_index_cpp::get_package_share_directory("autoware_velocity_smoother");
  rclcpp::NodeOptions options;
  options.append_parameter_override("algorithm_type", "JerkFiltered");
  options.append_parameter_override("publish_debug_trajs", false);
  options.arguments(
    {"--ros-args", "--params-file", test_utils_share + "/config/test_common.param.yaml",
     "--params-file", test_utils_share + "/config/test_nearest_search.param.yaml", "--params-file",
     test_utils_share + "/config/test_vehicle_info.param.yaml", "--params-file",
     share + "/config/default_velocity_smoother.param.yaml", "--params-file",
     share + "/config/default_common.param.yaml", "--params-file",
     share + "/config/JerkFiltered.param.yaml"});
  {
    auto node = std::make_shared<rclcpp::Node>("smoother_vehicle_model_test", options);
    // ScopedTimeTrack publishes when the steering-rate filter returns.
    const auto publisher = node->create_publisher<autoware_utils_debug::ProcessingTimeDetail>(
      "~/debug/processing_time_detail_ms", 1);
    ASSERT_NE(publisher, nullptr);
    auto timer = std::make_shared<autoware_utils_debug::TimeKeeper>(publisher);
    v::JerkFilteredSmoother smoother(*node, timer);
    auto param = smoother.getBaseParam();
    param.curvature_calculation_distance = 1.0;
    smoother.SmootherBase::setParam(param);
    v::TrajectoryPoints input(20);
    for (std::size_t i = 0; i < input.size(); ++i) {
      const double x = static_cast<double>(i);
      input[i].pose.position.x = x;
      input[i].pose.position.y = 0.02 * x * x;
      input[i].pose.orientation.w = 1.0;
      input[i].longitudinal_velocity_mps = 10.0F;
    }
    for (double wheel_base : {2.7, 4.0}) {
      smoother.setVehicleModel(nullptr);
      smoother.setWheelBase(wheel_base);
      const auto legacy = smoother.applySteeringRateLimit(input, false);
      smoother.setVehicleModel(std::make_shared<k::AckermannModel>(k::AckermannParams{wheel_base}));
      smoother.setWheelBase(wheel_base + 1.0);
      const auto injected = smoother.applySteeringRateLimit(input, false);
      const auto curvature = v::trajectory_utils::calcTrajectoryCurvatureFrom3Points(input, 1);
      ASSERT_EQ(injected.size(), legacy.size());
      for (std::size_t i = 0; i < injected.size(); ++i) {
        expect_bits(injected[i].longitudinal_velocity_mps, legacy[i].longitudinal_velocity_mps);
        expect_bits(injected[i].front_wheel_angle_rad, legacy[i].front_wheel_angle_rad);
        expect_bits(
          injected[i].front_wheel_angle_rad,
          static_cast<float>(k::steer_angle_from_curvature({wheel_base}, curvature[i])));
      }
    }
  }
  rclcpp::shutdown();
}
}  // namespace
