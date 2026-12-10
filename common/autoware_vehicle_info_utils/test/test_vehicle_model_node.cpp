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

#include "vehicle_model_detail.hpp"

#include <autoware/vehicle_info_utils/vehicle_model.hpp>
#include <rclcpp/rclcpp.hpp>

#include <gtest/gtest.h>

#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{
namespace k = autoware::vehicle_kinematics;
class VehicleModelNode : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
  std::shared_ptr<rclcpp::Node> make_node(const std::vector<rclcpp::Parameter> & extra = {})
  {
    std::vector<rclcpp::Parameter> parameters{{"wheel_radius", 0.3},   {"wheel_width", 0.2},
                                              {"wheel_base", 2.7},     {"wheel_tread", 1.5},
                                              {"front_overhang", 0.8}, {"rear_overhang", 0.9},
                                              {"left_overhang", 0.1},  {"right_overhang", 0.2},
                                              {"vehicle_height", 1.8}, {"max_steer_angle", 0.6}};
    parameters.insert(parameters.end(), extra.begin(), extra.end());
    return std::make_shared<rclcpp::Node>(
      "vehicle_model_test", rclcpp::NodeOptions().parameter_overrides(parameters));
  }
};

TEST_F(VehicleModelNode, DefaultAndExplicitEmpty)
{
  for (bool declared : {false, true}) {
    auto node = make_node();
    if (declared) {
      node->declare_parameter<std::string>("vehicle_model_plugin", "");
    }
    auto model = k::create_vehicle_model(*node);
    ASSERT_NE(dynamic_cast<const k::AckermannModel *>(model.get()), nullptr);
    EXPECT_EQ(node->get_parameter("vehicle_model_plugin").as_string(), "");
    EXPECT_EQ(model->steer_angle_from_curvature(0.1), k::steer_angle_from_curvature({2.7}, 0.1));
  }
}

TEST_F(VehicleModelNode, MissingPluginReportsName)
{
  auto node = make_node({{"vehicle_model_plugin", "test/Missing"}});
  try {
    (void)k::create_vehicle_model(*node);
    FAIL() << "Expected a loading error";
  } catch (const std::runtime_error & error) {
    EXPECT_NE(std::string(error.what()).find("test/Missing"), std::string::npos);
  }
}

TEST_F(VehicleModelNode, PluginReadsNodeParameter)
{
  auto node = make_node(
    {{"vehicle_model_plugin", "test/Ackermann"},
     {"test_plugin_mode", "normal"},
     {"test_wheel_base", 3.4}});
  const auto model = k::detail::create_vehicle_model(*node, {TEST_PLUGIN_XML});
  EXPECT_EQ(model->max_curvature(), k::max_curvature({3.4, 0.6}));
  EXPECT_EQ(node->get_parameter("test_wheel_base").as_double(), 3.4);
}

TEST_F(VehicleModelNode, ReaderDeclaresAndReadsAllTypes)
{
  auto node = make_node(
    {{"model.double", 1.2},
     {"model.int", std::int64_t{7}},
     {"model.bool", true},
     {"model.string", "value"},
     {"model.array", std::vector<double>{1.0, 2.0}}});
  const auto reader = k::detail::make_parameter_reader(*node);
  for (int i = 0; i < 2; ++i) {
    EXPECT_DOUBLE_EQ(reader.get_double("model.double"), 1.2);
    EXPECT_EQ(reader.get_int("model.int"), 7);
    EXPECT_TRUE(reader.get_bool("model.bool"));
    EXPECT_EQ(reader.get_string("model.string"), "value");
    EXPECT_EQ(reader.get_double_array("model.array"), (std::vector<double>{1.0, 2.0}));
  }
  EXPECT_ANY_THROW(reader.get_double("model.unset"));
  EXPECT_ANY_THROW(reader.get_double("model.string"));
}
}  // namespace
