#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/buffer_core.h"
#include "tf2/exceptions.h"
#include "tf2/time.hpp"
#include "tf2_msgs/msg/tf_message.hpp"

class RobotChase : public rclcpp::Node {
public:
  RobotChase(const std::string &node_name = "robot_chase")
      : Node(node_name), node_name_(node_name) {

    auto qos = rclcpp::QoS(10).reliability(rclcpp::ReliabilityPolicy::Reliable);

    // Subscribe directly to the TF topic
    tf_sub_ = this->create_subscription<tf2_msgs::msg::TFMessage>(
        "/tf", qos,
        std::bind(&RobotChase::tf_callback, this, std::placeholders::_1));

    tf_static_sub_ = this->create_subscription<tf2_msgs::msg::TFMessage>(
        "/tf_static", rclcpp::QoS(100).transient_local(),
        std::bind(&RobotChase::tf_static_callback, this,
                  std::placeholders::_1));

    // Morty receives the velocity commands
    cmd_pub_ =
        this->create_publisher<geometry_msgs::msg::Twist>("/morty/cmd_vel", 10);

    // Controller runs at 20 Hz
    timer_ =
        this->create_wall_timer(std::chrono::milliseconds(50),
                                std::bind(&RobotChase::control_loop, this));

    RCLCPP_INFO(this->get_logger(), "Robot chase started");
  }

private:
  std::string node_name_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_static_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  tf2::BufferCore tf_buffer_;

  void tf_callback(const tf2_msgs::msg::TFMessage::SharedPtr msg) {
    // Store every transform received on /tf
    for (const auto &transform : msg->transforms) {
      try {
        tf_buffer_.setTransform(transform, "robot_chase", false);
      } catch (const tf2::TransformException &ex) {
        RCLCPP_WARN(get_logger(), "TF error: %s", ex.what());
      }
    }
  }

  void tf_static_callback(const tf2_msgs::msg::TFMessage::SharedPtr msg) {
    for (const auto &transform : msg->transforms) {
      try {
        tf_buffer_.setTransform(transform, "robot_chase", true);
      } catch (const tf2::TransformException &ex) {
        RCLCPP_WARN(get_logger(), "Static TF error: %s", ex.what());
      }
    }
  }

  void control_loop() {
    geometry_msgs::msg::Twist cmd;

    try {
      // Get Rick's position relative to Morty's base_link
      auto transform = tf_buffer_.lookupTransform(
          "morty/base_link", "rick/base_link", tf2::TimePointZero);

      const double x = transform.transform.translation.x;
      const double y = transform.transform.translation.y;

      // Calculate distance and heading errors
      const double error_distance = std::hypot(x, y);
      const double error_yaw = std::atan2(y, x);

      // Controller gains and limits
      const double kp_distance = 0.5;
      const double kp_yaw = 1.5;
      const double safe_distance = 0.6;
      const double max_linear_speed = 0.4;
      const double max_angular_speed = 1.0;

      // Turn Morty towards Rick
      cmd.angular.z =
          std::clamp(kp_yaw * error_yaw, -max_angular_speed, max_angular_speed);

      // Move forward only when outside the safe distance
      const double distance_error = error_distance - safe_distance;

      if (distance_error > 0.0) {
        cmd.linear.x =
            std::clamp(kp_distance * distance_error, 0.0, max_linear_speed);

        // Reduce forward motion while turning
        cmd.linear.x *= std::max(0.0, std::cos(error_yaw));
      }

      cmd_pub_->publish(cmd);

    } catch (const tf2::TransformException &ex) {
      // Stop Morty if the transform is unavailable
      cmd_pub_->publish(geometry_msgs::msg::Twist{});

      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "Waiting for robot transforms: %s", ex.what());
    }
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RobotChase>());
  rclcpp::shutdown();
  return 0;
}