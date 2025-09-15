#include <tf2/LinearMath/Quaternion.h>
#include <tf2/exceptions.h>
#include <tf2/time.h>
#include <tf2_ros/buffer_interface.h>
#include <tf2_ros/transform_broadcaster.h>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <iostream>
#include <list>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/timer.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

// distance readout
#include <cmath>
#include <sstream>
#include <iomanip>

class PlotsPublisherNode : public rclcpp::Node {
  rclcpp::Time startup_time;
  rclcpp::TimerBase::SharedPtr heartbeat;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub;

  std::shared_ptr<tf2_ros::TransformListener> tf_listener_{nullptr};
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;

  int num_trails;

  class TrajTrail {
    PlotsPublisherNode* parent;
    static int id;
    std::list<geometry_msgs::msg::Point> poses;
    std::string ref_frame, dest_frame;
    size_t buffer_size;

    std::string ns;

    visualization_msgs::msg::Marker marker_out;

    void update() {
      geometry_msgs::msg::TransformStamped transform;
      try {
        if (parent->tf_buffer_->canTransform(ref_frame, dest_frame, tf2::TimePointZero)) {
          transform = parent->tf_buffer_->lookupTransform(ref_frame, dest_frame, tf2::TimePointZero);
          while (poses.size() >= buffer_size) poses.pop_front();

          geometry_msgs::msg::Point tmp;
          tmp.x = transform.transform.translation.x;
          tmp.y = transform.transform.translation.y;
          tmp.z = transform.transform.translation.z;
          poses.push_back(tmp);
        }
      } catch (const tf2::TransformException& ex) {
        RCLCPP_ERROR_STREAM(parent->get_logger(),
                            "Transform lookup failed: " << ex.what());
      }
    }

   public:
    TrajTrail() : parent(nullptr){};

    TrajTrail(PlotsPublisherNode* parent_,
              const std::string& ref_frame_,
              const std::string& dest_frame_,
              int buffer = 160)
        : parent(parent_),
          ref_frame(ref_frame_),
          dest_frame(dest_frame_),
          buffer_size(buffer) {
      marker_out.header.frame_id = ref_frame;
      marker_out.ns = "trails";
      marker_out.id = parent->num_trails++;
      marker_out.type = visualization_msgs::msg::Marker::LINE_STRIP;
      marker_out.action = visualization_msgs::msg::Marker::ADD;
      marker_out.color.a = 0.8;
      marker_out.scale.x = 0.02;
      marker_out.lifetime = rclcpp::Duration::from_seconds(1.0);
    }

    void setColor(float r_, float g_, float b_) {
      marker_out.color.r = r_;
      marker_out.color.g = g_;
      marker_out.color.b = b_;
    }

    void setNamespace(const std::string& ns_) { marker_out.ns = ns_; }

    void setDashed() { marker_out.type = visualization_msgs::msg::Marker::LINE_LIST; }

    visualization_msgs::msg::Marker getMarker() {
      update();
      marker_out.header.stamp = parent->now();
      marker_out.points.clear();
      for (auto& p : poses) marker_out.points.push_back(p);

      if (marker_out.type == visualization_msgs::msg::Marker::LINE_LIST &&
          poses.size() % 2)
        marker_out.points.resize(poses.size() - 1);

      return marker_out;
    }
  };

  TrajTrail av1trail, av2trail, av2trail_rel;

 public:
  PlotsPublisherNode() : Node("plots_publisher_node"), num_trails(0) {
    RCLCPP_INFO_STREAM(get_logger(), "Started plot node");

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    startup_time = now();
    markers_pub = this->create_publisher<visualization_msgs::msg::MarkerArray>("visuals", 10);

    heartbeat = this->create_wall_timer(
        std::chrono::milliseconds(20),  // 50Hz (20ms)
        std::bind(&PlotsPublisherNode::onPublish, this));

    av1trail = TrajTrail(this, "world", "av1", 300);
    av1trail.setColor(.25f, .52f, 1.f);
    av1trail.setNamespace("Trail av1-world");
    av2trail = TrajTrail(this, "world", "av2", 300);
    av2trail.setColor(.8f, .4f, .26f);
    av2trail.setNamespace("Trail av2-world");
    av2trail_rel = TrajTrail(this, "av1", "av2", 160);
    av2trail_rel.setDashed();
    av2trail_rel.setColor(.8f, .4f, .26f);
    av2trail_rel.setNamespace("Trail av2-av1");
  }

  void onPublish() {
    visualization_msgs::msg::MarkerArray visuals;
    visuals.markers.resize(2);
    visualization_msgs::msg::Marker& av1(visuals.markers[0]);
    visualization_msgs::msg::Marker& av2(visuals.markers[1]);

    // AV1 mesh marker
    av1.header.frame_id = "av1";
    av1.ns = "AVs";
    av1.id = 0;
    av1.header.stamp = now();
    av1.type = visualization_msgs::msg::Marker::MESH_RESOURCE;
    av1.mesh_resource = "package://two_drones_pkg/mesh/quadrotor.dae";
    av1.action = visualization_msgs::msg::Marker::ADD;
    av1.pose.orientation.w = 1.0;
    av1.scale.x = av1.scale.y = av1.scale.z = av1.color.a = 1.0;
    av1.color.r = .25f; av1.color.g = .52f; av1.color.b = 1.f;
    av1.lifetime = rclcpp::Duration::from_seconds(1.0);

    // AV2 mesh marker
    av2 = av1;
    av2.header.frame_id = "av2";
    av2.ns = "AVs";
    av2.id = 1;
    av2.color.r = .8f; av2.color.g = .4f; av2.color.b = .26f;

    // Trails
    visuals.markers.push_back(av1trail.getMarker());
    visuals.markers.push_back(av2trail.getMarker());
    // visuals.markers.push_back(av2trail_rel.getMarker());

    // World-frame line + distance readout between av1 and av2
    try {
      auto w_T_av1 = tf_buffer_->lookupTransform("world", "av1", tf2::TimePointZero);
      auto w_T_av2 = tf_buffer_->lookupTransform("world", "av2", tf2::TimePointZero);

      geometry_msgs::msg::Point p1, p2, mid;
      p1.x = w_T_av1.transform.translation.x;
      p1.y = w_T_av1.transform.translation.y;
      p1.z = w_T_av1.transform.translation.z;
      p2.x = w_T_av2.transform.translation.x;
      p2.y = w_T_av2.transform.translation.y;
      p2.z = w_T_av2.transform.translation.z;

      mid.x = 0.5*(p1.x + p2.x);
      mid.y = 0.5*(p1.y + p2.y);
      mid.z = 0.5*(p1.z + p2.z);

      const double dx = p2.x - p1.x;
      const double dy = p2.y - p1.y;
      const double dz = p2.z - p1.z;
      const double range = std::sqrt(dx*dx + dy*dy + dz*dz);

      // line
      visualization_msgs::msg::Marker link;
      link.header.frame_id = "world";
      link.header.stamp    = now();
      link.ns   = "links";
      link.id   = 101;
      link.type = visualization_msgs::msg::Marker::LINE_LIST;
      link.action = visualization_msgs::msg::Marker::ADD;
      link.scale.x = 0.02;
      link.color.r = 1.0; link.color.g = 1.0; link.color.b = 1.0; link.color.a = 0.9;
      link.lifetime = rclcpp::Duration::from_seconds(0.3);
      link.points.push_back(p1);
      link.points.push_back(p2);
      visuals.markers.push_back(link);

      // text
      visualization_msgs::msg::Marker text;
      text.header.frame_id = "world";
      text.header.stamp    = now();
      text.ns   = "readouts";
      text.id   = 100;
      text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      text.action = visualization_msgs::msg::Marker::ADD;
      text.pose.position.x = mid.x;
      text.pose.position.y = mid.y;
      text.pose.position.z = mid.z + 0.2;
      text.scale.z = 0.18;  // meters
      text.color.r = 1.0; text.color.g = 1.0; text.color.b = 0.2; text.color.a = 1.0;
      text.lifetime = rclcpp::Duration::from_seconds(0.3);
      std::ostringstream ss; ss << std::fixed << std::setprecision(2) << range << " m";
      text.text = ss.str();
      visuals.markers.push_back(text);

    } catch (const tf2::TransformException& ex) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Range viz TF: %s", ex.what());
    }

    markers_pub->publish(visuals);
  }
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PlotsPublisherNode>());
  rclcpp::shutdown();
  return 0;
}
