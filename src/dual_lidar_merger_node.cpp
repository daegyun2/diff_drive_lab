#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "message_filters/subscriber.h"
#include "message_filters/sync_policies/approximate_time.h"
#include "message_filters/synchronizer.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Vector3.h"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace diff_drive_lab {

class DualLidarMergerNode : public rclcpp::Node {
public:
  using LaserScan = sensor_msgs::msg::LaserScan;
  using SyncPolicy =
      message_filters::sync_policies::ApproximateTime<LaserScan, LaserScan>;

  DualLidarMergerNode() : Node("dual_lidar_merger_node") {
    // Declare ROS 2 parameters
    front_scan_topic_ =
        this->declare_parameter<std::string>("front_scan_topic", "/scan_front");
    rear_scan_topic_ =
        this->declare_parameter<std::string>("rear_scan_topic", "/scan_rear");
    merged_scan_topic_ =
        this->declare_parameter<std::string>("merged_scan_topic", "/scan");
    target_frame_ =
        this->declare_parameter<std::string>("target_frame", "base_link");

    // AMMR chassis footprint (0.736m x 0.477m) + self-hit safety margin
    robot_length_ = this->declare_parameter<double>("robot_length", 0.736);
    robot_width_ = this->declare_parameter<double>("robot_width", 0.477);
    self_hit_margin_ = this->declare_parameter<double>("self_hit_margin", 0.02);

    // Merged 360-degree LaserScan output settings
    num_beams_ = this->declare_parameter<int>("num_beams", 720);
    min_range_ = this->declare_parameter<double>("min_range", 0.12);
    max_range_ = this->declare_parameter<double>("max_range", 20.0);
    sync_queue_size_ = this->declare_parameter<int>("sync_queue_size", 10);

    if (num_beams_ < 36) {
      RCLCPP_WARN(this->get_logger(),
                  "num_beams (%d) too small; clamping to 360.", num_beams_);
      num_beams_ = 360;
    }

    half_x_filter_ = 0.5 * robot_length_ + self_hit_margin_;
    half_y_filter_ = 0.5 * robot_width_ + self_hit_margin_;
    angle_min_ = -M_PI;
    angle_increment_ = (2.0 * M_PI) / static_cast<double>(num_beams_);
    // Exact slam_toolbox / Nav2 invariant: angle_max == angle_min + (N - 1) * dtheta
    angle_max_ = angle_min_ + static_cast<double>(num_beams_ - 1) * angle_increment_;

    // TF2 buffer & listener (synchronized with node clock / use_sim_time)
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // Publish /scan with RELIABLE QoS so both BEST_EFFORT (slam_toolbox) and
    // RELIABLE (Nav2 / RViz2) subscribers can connect cleanly
    auto pub_qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile();
    merged_pub_ = this->create_publisher<LaserScan>(merged_scan_topic_, pub_qos);

    // Subscribe to Gazebo Classic 2D LiDAR scans using SensorDataQoS (BEST_EFFORT)
    const rmw_qos_profile_t sub_qos = rmw_qos_profile_sensor_data;
    front_sub_.subscribe(this, front_scan_topic_, sub_qos);
    rear_sub_.subscribe(this, rear_scan_topic_, sub_qos);

    sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(
        SyncPolicy(sync_queue_size_), front_sub_, rear_sub_);
    sync_->registerCallback(std::bind(&DualLidarMergerNode::synchronizedCallback,
                                      this, std::placeholders::_1,
                                      std::placeholders::_2));

    RCLCPP_INFO(
        this->get_logger(),
        "DualLidarMergerNode started: [%s + %s] -> [%s] in '%s' "
        "(beams=%d, self-hit box=[%.3fm x %.3fm], margin=%.3fm)",
        front_scan_topic_.c_str(), rear_scan_topic_.c_str(),
        merged_scan_topic_.c_str(), target_frame_.c_str(), num_beams_,
        robot_length_, robot_width_, self_hit_margin_);
  }

private:
  void synchronizedCallback(const LaserScan::ConstSharedPtr &front_msg,
                            const LaserScan::ConstSharedPtr &rear_msg) {
    geometry_msgs::msg::TransformStamped tf_front;
    geometry_msgs::msg::TransformStamped tf_rear;

    try {
      tf_front = tf_buffer_->lookupTransform(
          target_frame_, front_msg->header.frame_id, tf2::TimePointZero);
      tf_rear = tf_buffer_->lookupTransform(
          target_frame_, rear_msg->header.frame_id, tf2::TimePointZero);
    } catch (const tf2::TransformException &ex) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                           "Waiting for static LiDAR TF to '%s': %s",
                           target_frame_.c_str(), ex.what());
      return;
    }

    LaserScan merged;
    const rclcpp::Time t_front(front_msg->header.stamp);
    const rclcpp::Time t_rear(rear_msg->header.stamp);
    merged.header.stamp = (t_front >= t_rear) ? front_msg->header.stamp
                                              : rear_msg->header.stamp;
    merged.header.frame_id = target_frame_;

    merged.angle_min = static_cast<float>(angle_min_);
    merged.angle_max = static_cast<float>(angle_max_);
    merged.angle_increment = static_cast<float>(angle_increment_);
    merged.time_increment = 0.0F;
    merged.scan_time = front_msg->scan_time > 0.0F ? front_msg->scan_time : (1.0F / 15.0F);
    merged.range_min = static_cast<float>(min_range_);
    merged.range_max = static_cast<float>(max_range_);
    merged.ranges.assign(static_cast<std::size_t>(num_beams_),
                         std::numeric_limits<float>::infinity());

    projectScanIntoMerged(*front_msg, tf_front, merged.ranges);
    projectScanIntoMerged(*rear_msg, tf_rear, merged.ranges);

    merged_pub_->publish(merged);
  }

  void projectScanIntoMerged(
      const LaserScan &scan,
      const geometry_msgs::msg::TransformStamped &tf_stamped,
      std::vector<float> &merged_ranges) const {
    const auto &t = tf_stamped.transform.translation;
    const auto &r = tf_stamped.transform.rotation;

    const tf2::Quaternion q(r.x, r.y, r.z, r.w);
    const tf2::Vector3 trans(t.x, t.y, t.z);

    const float effective_min =
        std::max(scan.range_min, static_cast<float>(min_range_));
    const float effective_max =
        std::min(scan.range_max, static_cast<float>(max_range_));

    double beam_angle = static_cast<double>(scan.angle_min);
    const double beam_inc = static_cast<double>(scan.angle_increment);

    for (std::size_t i = 0; i < scan.ranges.size(); ++i, beam_angle += beam_inc) {
      const float range = scan.ranges[i];
      if (!std::isfinite(range) || range < effective_min || range > effective_max) {
        continue;
      }

      // Convert polar ray in sensor frame to 3D Cartesian point and transform to target_frame
      const tf2::Vector3 pt_sensor(
          static_cast<double>(range) * std::cos(beam_angle),
          static_cast<double>(range) * std::sin(beam_angle),
          0.0);
      const tf2::Vector3 pt_base = tf2::quatRotate(q, pt_sensor) + trans;

      const double px = pt_base.x();
      const double py = pt_base.y();

      // Reject self-hits inside the AMMR chassis footprint bounding box
      if (std::abs(px) <= half_x_filter_ && std::abs(py) <= half_y_filter_) {
        continue;
      }

      const double r_base = std::hypot(px, py);
      if (r_base < min_range_ || r_base > max_range_) {
        continue;
      }

      const double theta_base = std::atan2(py, px);
      int idx = static_cast<int>(
          std::lround((theta_base - angle_min_) / angle_increment_));
      if (idx < 0) {
        idx += num_beams_;
      } else if (idx >= num_beams_) {
        idx -= num_beams_;
      }

      const auto u_idx = static_cast<std::size_t>(idx);
      const float r_base_f = static_cast<float>(r_base);
      if (r_base_f < merged_ranges[u_idx]) {
        merged_ranges[u_idx] = r_base_f;
      }
    }
  }

  std::string front_scan_topic_;
  std::string rear_scan_topic_;
  std::string merged_scan_topic_;
  std::string target_frame_;

  double robot_length_{0.736};
  double robot_width_{0.477};
  double self_hit_margin_{0.02};
  double half_x_filter_{0.388};
  double half_y_filter_{0.2585};

  int num_beams_{720};
  double min_range_{0.12};
  double max_range_{20.0};
  int sync_queue_size_{10};
  double angle_min_{-M_PI};
  double angle_max_{M_PI};
  double angle_increment_{0.0};

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<LaserScan>::SharedPtr merged_pub_;

  message_filters::Subscriber<LaserScan> front_sub_;
  message_filters::Subscriber<LaserScan> rear_sub_;
  std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;
};

}  // namespace diff_drive_lab

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<diff_drive_lab::DualLidarMergerNode>());
  rclcpp::shutdown();
  return 0;
}
