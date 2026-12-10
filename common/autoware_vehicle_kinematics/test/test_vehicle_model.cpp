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

#include <autoware/vehicle_kinematics/vehicle_model.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>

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

void expect_state(const k::State & actual, const k::State & expected)
{
  expect_bits(actual.pose.x, expected.pose.x);
  expect_bits(actual.pose.y, expected.pose.y);
  expect_bits(actual.pose.yaw, expected.pose.yaw);
  ASSERT_EQ(actual.joint_angles.size(), expected.joint_angles.size());
  for (std::size_t i = 0; i < actual.joint_angles.size(); ++i) {
    expect_bits(actual.joint_angles[i], expected.joint_angles[i]);
  }
}

TEST(VehicleModel, AllRelationsMatchBitsThroughBase)
{
  const double inf = std::numeric_limits<double>::infinity();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const std::vector<double> values{-inf,  -3.0, -1.5707963267948966, -0.0, 0.0,
                                   1e-12, 0.6,  1.5707963267948966,  inf,  nan};
  for (double wheel_base : {-3.0, -0.0, 0.0, 2.7, inf, nan}) {
    for (double value : values) {
      const k::AckermannParams p{wheel_base, value, 1.5, 0.8, 0.9, 0.1, 0.2};
      const k::AckermannModel ackermann(p);
      const k::VehicleModel * model = &ackermann;
      expect_bits(ackermann.params().wheel_base, p.wheel_base);
      expect_bits(ackermann.params().max_steer_angle, p.max_steer_angle);
      expect_bits(model->max_curvature(), k::max_curvature(p));
      expect_bits(model->min_turning_radius(), k::min_turning_radius(p));
      expect_bits(
        model->curvature_from_steer_angle(value), k::curvature_from_steer_angle(p, value));
      expect_bits(
        model->steer_angle_from_curvature(value), k::steer_angle_from_curvature(p, value));
      expect_bits(
        model->turning_radius_from_steer_angle(value),
        k::turning_radius_from_steer_angle(p, value));
      expect_bits(
        model->steer_angle_from_turning_radius(value),
        k::steer_angle_from_turning_radius(p, value));
      for (double velocity : values) {
        expect_bits(
          model->yaw_rate_from_steer_angle(velocity, value),
          k::yaw_rate_from_steer_angle(p, velocity, value));
        expect_bits(
          model->lateral_acceleration_from_steer_angle(velocity, value),
          k::lateral_acceleration_from_steer_angle(p, velocity, value));
        expect_bits(
          model->steer_angle_from_lateral_acceleration(velocity, value),
          k::steer_angle_from_lateral_acceleration(p, velocity, value));
        for (double dt : {-0.2, 0.0, 0.2}) {
          const k::State state{{1.2, -0.3, 0.7}, {0.1, -0.0}};
          expect_state(
            model->step(state, velocity, value, dt), k::step(p, state, velocity, value, dt));
        }
      }
    }
  }
}

TEST(VehicleModel, PropagationAndFootprints)
{
  for (double wheel_base : {0.0, -2.7, 2.7, std::numeric_limits<double>::infinity()}) {
    const k::AckermannParams p{wheel_base, 0.6, 1.5, 0.8, 0.9, 0.1, 0.2};
    const k::AckermannModel ackermann(p);
    const k::VehicleModel & model = ackermann;
    const k::State initial{{1.2, -0.3, 0.7}, {0.2}};
    const std::vector<k::Input> inputs{{2.0, 0.3}, {-1.0, -0.2}, {0.0, 0.0}};
    const std::vector<double> dts{0.1, -0.3, 0.0};
    const auto uniform = model.propagate(initial, inputs, 0.2);
    const auto expected_uniform = k::propagate(p, initial, inputs, 0.2);
    const auto varying = model.propagate(initial, inputs, dts);
    const auto expected_varying = k::propagate(p, initial, inputs, dts);
    ASSERT_EQ(uniform.size(), inputs.size() + 1);
    ASSERT_EQ(varying.size(), inputs.size() + 1);
    for (std::size_t i = 0; i < uniform.size(); ++i) {
      expect_state(uniform[i], expected_uniform[i]);
      expect_state(varying[i], expected_varying[i]);
    }
    EXPECT_TRUE(model.propagate(initial, inputs, std::vector<double>{}).empty());
    ASSERT_EQ(model.propagate(initial, {}, 0.2).size(), 1U);
    expect_state(model.propagate(initial, {}, std::vector<double>{}).front(), initial);
    for (const auto & state : {initial, k::State{}}) {
      for (const auto margin : {k::FootprintMargin{}, k::FootprintMargin{0.2, 0.3}}) {
        const auto actual = model.footprints(state, margin);
        const auto expected = k::footprints(p, state, margin);
        ASSERT_EQ(actual.size(), expected.size());
        for (std::size_t i = 0; i < actual.front().outer().size(); ++i) {
          expect_bits(actual.front().outer()[i].x(), expected.front().outer()[i].x());
          expect_bits(actual.front().outer()[i].y(), expected.front().outer()[i].y());
        }
      }
      const auto expected = k::footprints(p, state);
      for (std::size_t i = 0; i < expected.front().outer().size(); ++i) {
        expect_bits(
          model.footprints(state).front().outer()[i].x(), expected.front().outer()[i].x());
        expect_bits(
          ackermann.footprints(state).front().outer()[i].y(), expected.front().outer()[i].y());
      }
    }
  }
}
}  // namespace
