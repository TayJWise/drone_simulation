#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <termios.h>
#include <unistd.h>
#include <fcntl.h>
#include <iostream>

class TeleopKeyboardNode : public rclcpp::Node {
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  geometry_msgs::msg::Twist cmd_;
  double lin_base_ = 0.6;   // m/s
  double ang_base_ = 1.2;   // rad/s

  termios oldt_{}, newt_{};

  int kbhit_nonblock() {
    int flags = fcntl(STDIN_FILENO, F_GETFL, 0);
    fcntl(STDIN_FILENO, F_SETFL, flags | O_NONBLOCK);
    int c = getchar();
    fcntl(STDIN_FILENO, F_SETFL, flags);
    return c;
  }

public:
  TeleopKeyboardNode() : Node("teleop_keyboard_node") {
    pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/av1/cmd_vel", 10);
    timer_ = this->create_wall_timer(std::chrono::milliseconds(20), std::bind(&TeleopKeyboardNode::onTick, this));

    tcgetattr(STDIN_FILENO, &oldt_);
    newt_ = oldt_;
    newt_.c_lflag &= ~(ICANON | ECHO);
    tcsetattr(STDIN_FILENO, TCSANOW, &newt_);

    RCLCPP_INFO(this->get_logger(),
      "WASD: planar translation | Q/E: up/down | J/L: yaw | Space: stop | '>' boost\n"
      "Publishing Twist to /av1/cmd_vel @50Hz. Ctrl+C to exit.");
  }

  ~TeleopKeyboardNode() override {
    tcsetattr(STDIN_FILENO, TCSANOW, &oldt_);
  }

  void onTick() {
    // decay for smoother stop
    cmd_.linear.x  *= 0.85;
    cmd_.linear.y  *= 0.85;
    cmd_.linear.z  *= 0.85;
    cmd_.angular.z *= 0.85;

    bool boost = false;
    int c;
    while ((c = kbhit_nonblock()) != EOF) {
      if (c == '\n' || c == '\r') continue;
      if (c == '>') { boost = true; continue; }

      double lin = lin_base_ * (boost ? 2.0 : 1.0);
      double ang = ang_base_ * (boost ? 2.0 : 1.0);

      switch (c) {
        case 'w': cmd_.linear.x += lin; break;
        case 's': cmd_.linear.x -= lin; break;
        case 'a': cmd_.linear.y += lin; break;
        case 'd': cmd_.linear.y -= lin; break;
        case 'q': cmd_.linear.z += lin; break;
        case 'e': cmd_.linear.z -= lin; break;
        case 'j': cmd_.angular.z += ang; break;
        case 'l': cmd_.angular.z -= ang; break;
        case ' ': cmd_ = geometry_msgs::msg::Twist(); break;
        default: break;
      }
    }
    pub_->publish(cmd_);
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TeleopKeyboardNode>());
  rclcpp::shutdown();
  return 0;
}
