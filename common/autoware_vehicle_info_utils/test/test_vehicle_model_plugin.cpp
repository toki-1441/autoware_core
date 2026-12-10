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

#include <gtest/gtest.h>

#include <memory>
#include <stdexcept>
#include <string>

namespace
{
namespace k = autoware::vehicle_kinematics;
namespace info_utils = autoware::vehicle_info_utils;

TEST(VehicleModelPlugin, ParameterReadingAndLifetime)
{
  info_utils::VehicleInfo info{};
  info.wheel_base_m = 2.7;
  info.max_steer_angle_rad = 0.6;
  auto lifetime = std::make_shared<int>(0);
  std::weak_ptr<int> weak = lifetime;
  info_utils::VehicleModelParameterReader reader;
  reader.get_string = [](const std::string & name) {
    EXPECT_EQ(name, "test_plugin_mode");
    return "normal";
  };
  reader.get_double = [lifetime](const std::string & name) {
    EXPECT_EQ(name, "test_wheel_base");
    ++*lifetime;
    return 3.4;
  };
  auto model = k::detail::create_vehicle_model(info, "test/Ackermann", reader, {TEST_PLUGIN_XML});
  EXPECT_EQ(*lifetime, 1);
  EXPECT_EQ(model->max_curvature(), k::max_curvature({3.4, 0.6}));
  reader = {};
  lifetime.reset();
  auto retained = model;
  model.reset();
  EXPECT_FALSE(weak.expired());
  EXPECT_EQ(retained->steer_angle_from_curvature(0.1), k::steer_angle_from_curvature({3.4}, 0.1));
  retained.reset();
  EXPECT_TRUE(weak.expired());
}

TEST(VehicleModelPlugin, NullAndThrowingPluginReportName)
{
  for (const auto & mode : {"null", "throw"}) {
    info_utils::VehicleModelParameterReader reader;
    reader.get_string = [mode](const std::string &) { return mode; };
    auto lifetime = std::make_shared<int>(0);
    std::weak_ptr<int> weak = lifetime;
    reader.get_double = [lifetime](const std::string &) { return 2.7 + *lifetime; };
    try {
      (void)k::detail::create_vehicle_model({}, "test/Ackermann", reader, {TEST_PLUGIN_XML});
      FAIL() << "Expected a creation error";
    } catch (const std::runtime_error & error) {
      EXPECT_NE(std::string(error.what()).find("test/Ackermann"), std::string::npos);
    }
    reader = {};
    lifetime.reset();
    EXPECT_TRUE(weak.expired());
  }
}

TEST(VehicleModelPlugin, MutableVehicleInfoStillUsesBuiltInOverload)
{
  info_utils::VehicleInfo info{};
  info.wheel_base_m = 2.7;
  EXPECT_EQ(
    k::create_vehicle_model(info)->steer_angle_from_curvature(0.1),
    k::steer_angle_from_curvature({2.7}, 0.1));
}
}  // namespace
