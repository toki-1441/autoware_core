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

#ifndef VEHICLE_MODEL_DETAIL_HPP_
#define VEHICLE_MODEL_DETAIL_HPP_

#include <autoware/vehicle_info_utils/vehicle_model.hpp>

#include <memory>
#include <string>
#include <vector>

namespace autoware::vehicle_kinematics::detail
{
// Internal seam for testing plugins without installing their manifests or libraries.
template <typename NodeT>
std::shared_ptr<const VehicleModel> create_vehicle_model(
  NodeT & node, const std::vector<std::string> & plugin_xml_paths)
{
  const auto info = vehicle_info_utils::VehicleInfoUtils(node).getVehicleInfo();
  const auto name = node.has_parameter("vehicle_model_plugin")
                      ? node.get_parameter("vehicle_model_plugin").as_string()
                      : node.template declare_parameter<std::string>("vehicle_model_plugin", "");
  return create_vehicle_model(info, name, make_parameter_reader(node), plugin_xml_paths);
}
}  // namespace autoware::vehicle_kinematics::detail

#endif  // VEHICLE_MODEL_DETAIL_HPP_
