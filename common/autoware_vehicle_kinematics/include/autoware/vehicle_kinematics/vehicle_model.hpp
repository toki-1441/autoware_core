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

#ifndef AUTOWARE__VEHICLE_KINEMATICS__VEHICLE_MODEL_HPP_
#define AUTOWARE__VEHICLE_KINEMATICS__VEHICLE_MODEL_HPP_

#include "autoware/vehicle_kinematics/ackermann.hpp"
#include "autoware/vehicle_kinematics/footprint.hpp"

#include <vector>

namespace autoware::vehicle_kinematics
{
/// Model-independent capabilities, steady-state relations, prediction and body footprints.
/// Steering input is in radians; poses and footprints refer to the model's base frame.
class VehicleModel
{
public:
  virtual ~VehicleModel() = default;
  [[nodiscard]] virtual double max_curvature() const = 0;
  [[nodiscard]] virtual double min_turning_radius() const = 0;
  [[nodiscard]] virtual double curvature_from_steer_angle(double steer_angle) const = 0;
  [[nodiscard]] virtual double steer_angle_from_curvature(double curvature) const = 0;
  [[nodiscard]] virtual double turning_radius_from_steer_angle(double steer_angle) const = 0;
  [[nodiscard]] virtual double steer_angle_from_turning_radius(double radius) const = 0;
  [[nodiscard]] virtual double yaw_rate_from_steer_angle(
    double velocity, double steer_angle) const = 0;
  [[nodiscard]] virtual double lateral_acceleration_from_steer_angle(
    double velocity, double steer_angle) const = 0;
  [[nodiscard]] virtual double steer_angle_from_lateral_acceleration(
    double velocity, double lateral_acceleration) const = 0;
  [[nodiscard]] virtual State step(
    const State & state, double velocity, double steer_angle, double dt) const = 0;
  [[nodiscard]] virtual std::vector<autoware_utils_geometry::Polygon2d> footprints(
    const State & state, const FootprintMargin & margin) const = 0;

  /// Return the initial state followed by one state per input.
  [[nodiscard]] std::vector<State> propagate(
    const State & initial, const std::vector<Input> & inputs, double dt) const;
  /// Return an empty vector if inputs and dts have different sizes.
  [[nodiscard]] std::vector<State> propagate(
    const State & initial, const std::vector<Input> & inputs,
    const std::vector<double> & dts) const;
  [[nodiscard]] std::vector<autoware_utils_geometry::Polygon2d> footprints(
    const State & state) const;
};

/// Adapter preserving the results of the Ackermann free functions.
class AckermannModel final : public VehicleModel
{
public:
  explicit AckermannModel(const AckermannParams & params);
  [[nodiscard]] const AckermannParams & params() const noexcept;
  using VehicleModel::footprints;
  [[nodiscard]] double max_curvature() const override;
  [[nodiscard]] double min_turning_radius() const override;
  [[nodiscard]] double curvature_from_steer_angle(double steer_angle) const override;
  [[nodiscard]] double steer_angle_from_curvature(double curvature) const override;
  [[nodiscard]] double turning_radius_from_steer_angle(double steer_angle) const override;
  [[nodiscard]] double steer_angle_from_turning_radius(double radius) const override;
  [[nodiscard]] double yaw_rate_from_steer_angle(
    double velocity, double steer_angle) const override;
  [[nodiscard]] double lateral_acceleration_from_steer_angle(
    double velocity, double steer_angle) const override;
  [[nodiscard]] double steer_angle_from_lateral_acceleration(
    double velocity, double lateral_acceleration) const override;
  [[nodiscard]] State step(
    const State & state, double velocity, double steer_angle, double dt) const override;
  [[nodiscard]] std::vector<autoware_utils_geometry::Polygon2d> footprints(
    const State & state, const FootprintMargin & margin) const override;

private:
  AckermannParams params_;
};
}  // namespace autoware::vehicle_kinematics

#endif  // AUTOWARE__VEHICLE_KINEMATICS__VEHICLE_MODEL_HPP_
