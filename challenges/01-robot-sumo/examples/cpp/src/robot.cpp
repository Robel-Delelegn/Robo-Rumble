// The smallest useful C++ entry: answers every /lowstate with one /lowcmd that keeps the robot standing.
#include <array>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <unitree_go/msg/low_cmd.hpp>
#include <unitree_go/msg/low_state.hpp>

using unitree_go::msg::LowCmd;
using unitree_go::msg::LowState;

class Robot : public rclcpp::Node {
public:
  Robot() : Node("robot") {
    publisher_ = create_publisher<LowCmd>("/lowcmd", 10);
    subscription_ = create_subscription<LowState>("/lowstate", 10, [this](const LowState & state) { answer(state); });
  }

private:
  void answer(const LowState & state) {
    if (state.tick == 0) RCLCPP_INFO(get_logger(), "a new round");
    const std::array<float, 3> stand{0.0f, 0.9f, -1.8f};    // hip, thigh, calf
    LowCmd command;
    for (int i = 0; i < 12; i++) {
      auto & motor = command.motor_cmd[i];
      motor.mode = 1;
      motor.q = stand[i % 3];
      motor.kp = 100.0f;
      motor.kd = 2.0f;
    }
    publisher_->publish(command);
  }

  rclcpp::Publisher<LowCmd>::SharedPtr publisher_;
  rclcpp::Subscription<LowState>::SharedPtr subscription_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Robot>());
  rclcpp::shutdown();
}
