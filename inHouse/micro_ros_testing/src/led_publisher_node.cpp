#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32.hpp"

class LedPublisherNode : public rclcpp::Node {
public:
  LedPublisherNode() : Node("led_publisher_node") {
    publisher_ = this->create_publisher<std_msgs::msg::Int32>("micro_ros_arduino_subscriber", 10);
    timer_ = this->create_wall_timer(
      std::chrono::seconds(1),
      std::bind(&LedPublisherNode::timer_callback, this));
  }

private:
  void timer_callback() {
    auto message = std_msgs::msg::Int32();
    message.data = (toggle_ ? 1 : 0);
    publisher_->publish(message);
    RCLCPP_INFO(this->get_logger(), "Publishing: %d", message.data);
    toggle_ = !toggle_;
  }

  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  bool toggle_ = false;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LedPublisherNode>());
  rclcpp::shutdown();
  return 0;
}
