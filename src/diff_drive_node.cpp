#include <chrono>
#include <memory>
#include <string>

#include "diff_drive_lab/diff_drive_kinematics.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/transform_broadcaster.h"

class DiffDriveNode : public rclcpp::Node {
public:
  DiffDriveNode() : Node("diff_drive_node") {
    double wheel_radius = this->declare_parameter<double>("wheel_radius", 0.085);
    double wheel_separation = this->declare_parameter<double>("wheel_separation", 0.32);
    double max_linear_vel = this->declare_parameter<double>("max_linear_vel", 1.2);
    double max_angular_vel = this->declare_parameter<double>("max_angular_vel", 2.0);
    double publish_rate = this->declare_parameter<double>("publish_rate", 50.0);
    cmd_vel_timeout_ = this->declare_parameter<double>("cmd_vel_timeout", 0.5);
    odom_frame_ = this->declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = this->declare_parameter<std::string>("base_frame", "base_link");

    if (publish_rate <= 0.0) {
      publish_rate = 50.0;
    }

    kinematics_.setParameters(wheel_radius, wheel_separation,
                              max_linear_vel, max_angular_vel);

    cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", 10,
        std::bind(&DiffDriveNode::cmdVelCallback, this, std::placeholders::_1));

    odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
    joint_pub_ = this->create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    last_time_ = this->get_clock()->now();
    last_cmd_time_ = last_time_;

    auto period = std::chrono::duration<double>(1.0 / publish_rate);
    timer_ = this->create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(period),
        std::bind(&DiffDriveNode::update, this));

    RCLCPP_INFO(this->get_logger(),
                "DiffDriveNode started (r=%.3f, L=%.3f, max_v=%.2f, timeout=%.2fs)",
                wheel_radius, wheel_separation, max_linear_vel, cmd_vel_timeout_);
  }

private:
  void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg) {
    cmd_v_ = msg->linear.x;
    cmd_w_ = msg->angular.z;
    last_cmd_time_ = this->get_clock()->now();
    has_received_cmd_ = true;

    if (is_timed_out_) {
      is_timed_out_ = false;
      RCLCPP_INFO(this->get_logger(), "cmd_vel resumed.");
    }
  }

  void update() {
    auto now = this->get_clock()->now();
    double dt = (now - last_time_).seconds();
    last_time_ = now;
    if (dt <= 0.0) return;

    // Watchdog 체크: 명령이 끊기면 속도 0으로 강제 정지
    double effective_v = 0.0;
    double effective_w = 0.0;

    if (has_received_cmd_) {
      double elapsed = (now - last_cmd_time_).seconds();
      if (elapsed <= cmd_vel_timeout_) {
        effective_v = cmd_v_;
        effective_w = cmd_w_;
      } else if (!is_timed_out_) {
        is_timed_out_ = true;
        RCLCPP_WARN(this->get_logger(),
                    "cmd_vel timeout (%.2fs elapsed). Stopping robot.", elapsed);
      }
    }

    // 분리된 순수 C++ 기구학 클래스로 상태 갱신
    kinematics_.update(effective_v, effective_w, dt);

    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, kinematics_.theta());

    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header.stamp = now;
    tf_msg.header.frame_id = odom_frame_;
    tf_msg.child_frame_id = base_frame_;
    tf_msg.transform.translation.x = kinematics_.x();
    tf_msg.transform.translation.y = kinematics_.y();
    tf_msg.transform.translation.z = 0.0;
    tf_msg.transform.rotation.x = q.x();
    tf_msg.transform.rotation.y = q.y();
    tf_msg.transform.rotation.z = q.z();
    tf_msg.transform.rotation.w = q.w();
    tf_broadcaster_->sendTransform(tf_msg);

    nav_msgs::msg::Odometry odom_msg;
    odom_msg.header.stamp = now;
    odom_msg.header.frame_id = odom_frame_;
    odom_msg.child_frame_id = base_frame_;
    odom_msg.pose.pose.position.x = kinematics_.x();
    odom_msg.pose.pose.position.y = kinematics_.y();
    odom_msg.pose.pose.orientation = tf_msg.transform.rotation;
    odom_msg.twist.twist.linear.x = kinematics_.appliedLinearVel();
    odom_msg.twist.twist.angular.z = kinematics_.appliedAngularVel();
    odom_pub_->publish(odom_msg);

    sensor_msgs::msg::JointState joint_msg;
    joint_msg.header.stamp = now;
    joint_msg.name = {"left_wheel_joint", "right_wheel_joint"};
    joint_msg.position = {kinematics_.leftWheelPos(), kinematics_.rightWheelPos()};
    joint_msg.velocity = {kinematics_.leftWheelVel(), kinematics_.rightWheelVel()};
    joint_pub_->publish(joint_msg);
  }

  diff_drive_lab::DiffDriveKinematics kinematics_;
  double cmd_vel_timeout_{0.5};
  std::string odom_frame_{"odom"};
  std::string base_frame_{"base_link"};

  double cmd_v_{0.0};
  double cmd_w_{0.0};
  bool has_received_cmd_{false};
  bool is_timed_out_{false};

  rclcpp::Time last_time_;
  rclcpp::Time last_cmd_time_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DiffDriveNode>());
  rclcpp::shutdown();
  return 0;
}