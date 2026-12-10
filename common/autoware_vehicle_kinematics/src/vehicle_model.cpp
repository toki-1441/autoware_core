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

#include "autoware/vehicle_kinematics/vehicle_model.hpp"

#include <cstddef>
#include <vector>

namespace autoware::vehicle_kinematics
{
AckermannModel::AckermannModel(const AckermannParams & params) : params_(params)
{
}

const AckermannParams & AckermannModel::params() const noexcept
{
  return params_;
}

double AckermannModel::max_curvature() const
{
  return vehicle_kinematics::max_curvature(params_);
}

double AckermannModel::min_turning_radius() const
{
  return vehicle_kinematics::min_turning_radius(params_);
}

double AckermannModel::curvature_from_steer_angle(double steer_angle) const
{
  return vehicle_kinematics::curvature_from_steer_angle(params_, steer_angle);
}

double AckermannModel::steer_angle_from_curvature(double curvature) const
{
  return vehicle_kinematics::steer_angle_from_curvature(params_, curvature);
}

double AckermannModel::turning_radius_from_steer_angle(double steer_angle) const
{
  return vehicle_kinematics::turning_radius_from_steer_angle(params_, steer_angle);
}

double AckermannModel::steer_angle_from_turning_radius(double radius) const
{
  return vehicle_kinematics::steer_angle_from_turning_radius(params_, radius);
}

double AckermannModel::yaw_rate_from_steer_angle(double velocity, double steer_angle) const
{
  return vehicle_kinematics::yaw_rate_from_steer_angle(params_, velocity, steer_angle);
}

double AckermannModel::lateral_acceleration_from_steer_angle(
  double velocity, double steer_angle) const
{
  return vehicle_kinematics::lateral_acceleration_from_steer_angle(params_, velocity, steer_angle);
}

double AckermannModel::steer_angle_from_lateral_acceleration(
  double velocity, double lateral_acceleration) const
{
  return vehicle_kinematics::steer_angle_from_lateral_acceleration(
    params_, velocity, lateral_acceleration);
}

State AckermannModel::step(
  const State & state, double velocity, double steer_angle, double dt) const
{
  return vehicle_kinematics::step(params_, state, velocity, steer_angle, dt);
}

std::vector<autoware_utils_geometry::Polygon2d> AckermannModel::footprints(
  const State & state, const FootprintMargin & margin) const
{
  return vehicle_kinematics::footprints(params_, state, margin);
}

std::vector<State> VehicleModel::propagate(
  const State & initial, const std::vector<Input> & inputs, double dt) const
{
  std::vector<State> states;
  states.reserve(inputs.size() + 1);
  states.push_back(initial);
  for (const auto & input : inputs) {
    states.push_back(step(states.back(), input.velocity, input.steer_angle, dt));
  }
  return states;
}

std::vector<State> VehicleModel::propagate(
  const State & initial, const std::vector<Input> & inputs, const std::vector<double> & dts) const
{
  if (inputs.size() != dts.size()) {
    return {};
  }
  std::vector<State> states;
  states.reserve(inputs.size() + 1);
  states.push_back(initial);
  for (std::size_t i = 0; i < inputs.size(); ++i) {
    states.push_back(step(states.back(), inputs[i].velocity, inputs[i].steer_angle, dts[i]));
  }
  return states;
}

std::vector<autoware_utils_geometry::Polygon2d> VehicleModel::footprints(const State & state) const
{
  return footprints(state, FootprintMargin{});
}
}  // namespace autoware::vehicle_kinematics
