#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <cmath>
#include <memory>

class FramesPublisherNode : public rclcpp::Node {
  rclcpp::Time t0_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tfb_;
  rclcpp::TimerBase::SharedPtr timer_;

  // Tunables
  const double a_ = 1.0;        // size of lemniscate (meters)
  const double omega_ = 0.7;    // angular speed (rad/s)
  const double z1_ = 0.3;       // AV1 altitude
  const double z2_ = 0.3;       // AV2 altitude
  const double phase2_ = M_PI;  // AV2 half-cycle behind AV1

public:
  FramesPublisherNode() : Node("frames_publisher_node") {
    tfb_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);
    t0_ = now();
    timer_ = create_wall_timer(std::chrono::milliseconds(20),
                               std::bind(&FramesPublisherNode::tick, this));
  }

private:
  void tick() {
    const auto stamp = now();
    const double t = (stamp - t0_).seconds() * omega_;

    // AV1 baseline infinity
    publishInfinity("world", "av1", t, z1_, stamp);

    // AV2 same inf, half a period behind AV1
    publishInfinity("world", "av2", t + phase2_, z2_, stamp);
  }

  void publishInfinity(const std::string& parent, const std::string& child,
                       double t, double z, const rclcpp::Time& stamp) {
    // Gerono lemniscate
    const double x  = a_ * std::sin(t);
    const double y  = a_ * std::sin(t) * std::cos(t);
    const double dx = a_ * std::cos(t) * omega_;
    const double dy = a_ * std::cos(2.0 * t) * omega_;
    const double yaw = std::atan2(dy, dx);

    geometry_msgs::msg::TransformStamped T;
    T.header.stamp = stamp;
    T.header.frame_id = parent;
    T.child_frame_id  = child;
    T.transform.translation.x = x;
    T.transform.translation.y = y;
    T.transform.translation.z = z;

    tf2::Quaternion q; q.setRPY(0,0,yaw);
    T.transform.rotation.x = q.x();
    T.transform.rotation.y = q.y();
    T.transform.rotation.z = q.z();
    T.transform.rotation.w = q.w();

    tfb_->sendTransform(T);
  }
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FramesPublisherNode>());
  rclcpp::shutdown();
  return 0;
}
