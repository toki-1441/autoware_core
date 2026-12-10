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

#include "autoware/vehicle_info_utils/vehicle_model.hpp"

#include "autoware/vehicle_info_utils/vehicle_kinematics.hpp"

#include <pluginlib/class_loader.hpp>

#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace autoware::vehicle_kinematics
{
std::shared_ptr<const VehicleModel> create_vehicle_model(
  const vehicle_info_utils::VehicleInfo & info)
{
  return std::make_shared<AckermannModel>(from_vehicle_info(info));
}

namespace detail
{
std::shared_ptr<const VehicleModel> create_vehicle_model(
  const vehicle_info_utils::VehicleInfo & info, const std::string & name,
  const vehicle_info_utils::VehicleModelParameterReader & parameters,
  const std::vector<std::string> & plugin_xml_paths)
{
  if (name.empty()) {
    return vehicle_kinematics::create_vehicle_model(info);
  }
  using Plugin = vehicle_info_utils::VehicleModelPlugin;
  using Loader = pluginlib::ClassLoader<Plugin>;
  // Reverse member destruction keeps the library loaded through both destructors.
  struct Owner
  {
    std::shared_ptr<Loader> loader;
    std::shared_ptr<Plugin> plugin;
    std::shared_ptr<const VehicleModel> model;
  };
  try {
    auto owner = std::make_shared<Owner>();
    owner->loader = std::make_shared<Loader>(
      "autoware_vehicle_info_utils", "autoware::vehicle_info_utils::VehicleModelPlugin", "plugin",
      plugin_xml_paths);
    owner->plugin = owner->loader->createSharedInstance(name);
    owner->model = owner->plugin->create(info, parameters);
    if (!owner->model) {
      throw std::runtime_error("create returned nullptr");
    }
    return std::shared_ptr<const VehicleModel>(owner, owner->model.get());
  } catch (const std::exception & error) {
    throw std::runtime_error("vehicle_model_plugin '" + name + "': " + error.what());
  }
}
}  // namespace detail

}  // namespace autoware::vehicle_kinematics
