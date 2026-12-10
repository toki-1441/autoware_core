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

#ifndef AUTOWARE__VEHICLE_INFO_UTILS__VEHICLE_MODEL_HPP_
#define AUTOWARE__VEHICLE_INFO_UTILS__VEHICLE_MODEL_HPP_

#include "autoware/vehicle_info_utils/vehicle_info.hpp"
#include "autoware/vehicle_info_utils/vehicle_info_utils.hpp"

#include <autoware/vehicle_kinematics/vehicle_model.hpp>
#include <autoware_utils_rclcpp/parameter.hpp>

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <type_traits>
#include <vector>

namespace autoware::vehicle_info_utils
{
/// Reads node parameters by name, declaring them when needed. Throws when a parameter is not set.
struct VehicleModelParameterReader
{
  std::function<double(const std::string &)> get_double;
  std::function<std::int64_t(const std::string &)> get_int;  // NOLINT(readability/casting)
  std::function<bool(const std::string &)> get_bool;
  std::function<std::string(const std::string &)> get_string;
  std::function<std::vector<double>(const std::string &)> get_double_array;
};

/// Base class of a plugin that builds a vehicle model which is not built in.
class VehicleModelPlugin
{
public:
  virtual ~VehicleModelPlugin() = default;
  [[nodiscard]] virtual std::shared_ptr<const vehicle_kinematics::VehicleModel> create(
    const VehicleInfo & vehicle_info, const VehicleModelParameterReader & parameters) = 0;
};
}  // namespace autoware::vehicle_info_utils

namespace autoware::vehicle_kinematics
{
/// The built-in Ackermann model for the given vehicle information.
[[nodiscard]] std::shared_ptr<const VehicleModel> create_vehicle_model(
  const vehicle_info_utils::VehicleInfo & info);

namespace detail
{
// Non-template loader; explicit manifest paths support build-only test plugins.
std::shared_ptr<const VehicleModel> create_vehicle_model(
  const vehicle_info_utils::VehicleInfo & info, const std::string & name,
  const vehicle_info_utils::VehicleModelParameterReader & parameters,
  const std::vector<std::string> & plugin_xml_paths = {});

template <typename NodeT>
vehicle_info_utils::VehicleModelParameterReader make_parameter_reader(NodeT & node)
{
  using autoware_utils_rclcpp::get_or_declare_parameter;
  return {
    [&node](const std::string & name) { return get_or_declare_parameter<double>(node, name); },
    [&node](const std::string & name) {
      return get_or_declare_parameter<std::int64_t>(node, name);
    },
    [&node](const std::string & name) { return get_or_declare_parameter<bool>(node, name); },
    [&node](const std::string & name) { return get_or_declare_parameter<std::string>(node, name); },
    [&node](const std::string & name) {
      return get_or_declare_parameter<std::vector<double>>(node, name);
    }};
}
}  // namespace detail

/// Select once at initialization using vehicle_model_plugin (empty means Ackermann).
/// The returned pointer retains the plugin and loader for the model's entire lifetime.
/// Parameter readers refer to node and must not be invoked after node is destroyed.
// Exclude VehicleInfo so mutable information still selects the built-in overload.
template <
  typename NodeT,
  std::enable_if_t<!std::is_same_v<std::decay_t<NodeT>, vehicle_info_utils::VehicleInfo>, int> = 0>
[[nodiscard]] std::shared_ptr<const VehicleModel> create_vehicle_model(NodeT & node)
{
  const auto info = vehicle_info_utils::VehicleInfoUtils(node).getVehicleInfo();
  const auto name = node.has_parameter("vehicle_model_plugin")
                      ? node.get_parameter("vehicle_model_plugin").as_string()
                      : node.template declare_parameter<std::string>("vehicle_model_plugin", "");
  return detail::create_vehicle_model(info, name, detail::make_parameter_reader(node));
}
}  // namespace autoware::vehicle_kinematics

#endif  // AUTOWARE__VEHICLE_INFO_UTILS__VEHICLE_MODEL_HPP_
