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

#include <autoware/vehicle_info_utils/vehicle_kinematics.hpp>
#include <autoware/vehicle_info_utils/vehicle_model.hpp>

#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>
#include <limits>

namespace
{
namespace k = autoware::vehicle_kinematics;
void expect_bits(double actual, double expected)
{
  std::uint64_t a{}, e{};
  std::memcpy(&a, &actual, sizeof(a));
  std::memcpy(&e, &expected, sizeof(e));
  EXPECT_EQ(a, e);
}

TEST(VehicleModelFactory, VehicleInfoMatchesFreeFunctions)
{
  for (double wheel_base : {2.7, -2.7, 0.0, std::numeric_limits<double>::infinity()}) {
    autoware::vehicle_info_utils::VehicleInfo info{};
    info.wheel_base_m = wheel_base;
    info.max_steer_angle_rad = 0.6;
    info.wheel_tread_m = 1.5;
    info.front_overhang_m = 0.8;
    info.rear_overhang_m = 0.9;
    info.left_overhang_m = 0.1;
    info.right_overhang_m = 0.2;
    const auto p = k::from_vehicle_info(info);
    const auto model = k::create_vehicle_model(info);
    ASSERT_NE(dynamic_cast<const k::AckermannModel *>(model.get()), nullptr);
    expect_bits(model->max_curvature(), k::max_curvature(p));
    expect_bits(model->min_turning_radius(), k::min_turning_radius(p));
    for (double v : {-0.6, -0.0, 0.0, 0.6, std::numeric_limits<double>::quiet_NaN()}) {
      expect_bits(model->curvature_from_steer_angle(v), k::curvature_from_steer_angle(p, v));
      expect_bits(model->steer_angle_from_curvature(v), k::steer_angle_from_curvature(p, v));
      expect_bits(
        model->turning_radius_from_steer_angle(v), k::turning_radius_from_steer_angle(p, v));
      expect_bits(
        model->steer_angle_from_turning_radius(v), k::steer_angle_from_turning_radius(p, v));
      expect_bits(model->yaw_rate_from_steer_angle(v, v), k::yaw_rate_from_steer_angle(p, v, v));
      expect_bits(
        model->lateral_acceleration_from_steer_angle(v, v),
        k::lateral_acceleration_from_steer_angle(p, v, v));
      expect_bits(
        model->steer_angle_from_lateral_acceleration(v, v),
        k::steer_angle_from_lateral_acceleration(p, v, v));
    }
    const auto actual = model->footprints(k::State{});
    const auto expected = k::footprints(p, k::State{});
    ASSERT_EQ(actual.size(), expected.size());
    for (std::size_t i = 0; i < expected.front().outer().size(); ++i) {
      expect_bits(actual.front().outer()[i].x(), expected.front().outer()[i].x());
      expect_bits(actual.front().outer()[i].y(), expected.front().outer()[i].y());
    }
  }
}
}  // namespace
