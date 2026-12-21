#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "v2x_recognition_converter/object_converter_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ObjectConverterNode>());
  rclcpp::shutdown();
  return 0;
}
