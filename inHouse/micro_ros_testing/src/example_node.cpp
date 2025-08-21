#include "rclcpp/rclcpp.hpp"

class ExampleNode : public rclcpp::Node {
public:
  ExampleNode() : Node("example_node") {
    RCLCPP_INFO(this->get_logger(), "ExampleNode started.");
  }
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ExampleNode>());
  rclcpp::shutdown();
  return 0;
}
