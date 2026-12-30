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

TEST(Deployment, ContinuousOutputSwitchAndLegacyMigration)
{
  rclcpp::init(0, nullptr);
  const auto create = [](std::vector<rclcpp::Parameter> parameters) {
    rclcpp::NodeOptions options;
    options.parameter_overrides(parameters);
    return std::make_shared<eskf_localizer::EskfNode>(options);
  };
  {
    const auto node = create({});
    EXPECT_FALSE(node->get_parameter("output.continuous_enabled").as_bool());
    EXPECT_FALSE(node->has_parameter("shadow.d_enabled"));
  }
  {
    const auto node = create({rclcpp::Parameter("output.continuous_enabled", true)});
    EXPECT_TRUE(node->get_parameter("output.continuous_enabled").as_bool());
    EXPECT_FALSE(node->has_parameter("shadow.d_enabled"));
  }
  {
    const auto node = create({rclcpp::Parameter("shadow.d_enabled", true)});
    EXPECT_TRUE(node->get_parameter("output.continuous_enabled").as_bool());
    EXPECT_TRUE(node->get_parameter("shadow.d_enabled").as_bool());
  }
  {
    const auto node = create({rclcpp::Parameter("shadow.d_enabled", true),
                              rclcpp::Parameter("output.continuous_enabled", true)});
    EXPECT_TRUE(node->get_parameter("output.continuous_enabled").as_bool());
  }
  EXPECT_THROW(create({rclcpp::Parameter("shadow.d_enabled", true),
                       rclcpp::Parameter("output.continuous_enabled", false)}), std::invalid_argument);
  rclcpp::shutdown();
}
