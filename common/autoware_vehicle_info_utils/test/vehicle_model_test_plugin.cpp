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

#include <autoware/vehicle_info_utils/vehicle_model.hpp>
#include <pluginlib/class_list_macros.hpp>

#include <memory>
#include <stdexcept>
#include <string>

namespace autoware::vehicle_info_utils::test
{
class AckermannPlugin : public VehicleModelPlugin
{
public:
  std::shared_ptr<const vehicle_kinematics::VehicleModel> create(
    const VehicleInfo & info, const VehicleModelParameterReader & parameters) override
  {
    parameters_ = parameters;
    const auto mode = parameters.get_string("test_plugin_mode");
    if (mode == "null") {
      return nullptr;
    }
    if (mode == "throw") {
      throw std::runtime_error("test creation failure");
    }
    auto model_info = info;
    model_info.wheel_base_m = parameters.get_double("test_wheel_base");
    return vehicle_kinematics::create_vehicle_model(model_info);
  }

private:
  VehicleModelParameterReader parameters_;
};
}  // namespace autoware::vehicle_info_utils::test

PLUGINLIB_EXPORT_CLASS(
  autoware::vehicle_info_utils::test::AckermannPlugin,
  autoware::vehicle_info_utils::VehicleModelPlugin)
