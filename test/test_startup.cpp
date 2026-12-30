#include <gtest/gtest.h>
#include "eskf_localizer/ros/eskf_node.hpp"

TEST(Deployment, JazzyParameterFiles)
{
  rclcpp::init(0, nullptr);
  for (const auto* file : {"eskf_localizer.yaml", "simulation.yaml"}) {
    SCOPED_TRACE(file);
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "--params-file", std::string(CONFIG_DIR) + "/" + file});
    auto node = std::make_shared<eskf_localizer::EskfNode>(options);
    const auto& overrides = node->get_node_parameters_interface()->get_parameter_overrides();
    EXPECT_GT(overrides.count("topics.lidar_pose"), 0u);
    for (const auto& [name, value] : overrides) {
      ASSERT_TRUE(node->has_parameter(name)) << name;
      EXPECT_EQ(node->get_parameter(name).get_parameter_value(), value) << name;
    }
    rclcpp::spin_some(node);
  }
  rclcpp::shutdown();
}
