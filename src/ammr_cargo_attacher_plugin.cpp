#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/Link.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo/physics/World.hh>
#include <gazebo_ros/node.hpp>
#include <ignition/math/Pose3.hh>
#include <ignition/math/Vector3.hh>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

namespace diff_drive_lab {

/**
 * @brief Gazebo Classic 11 WorldPlugin for zero-jitter, full 6-DOF rigid attachment
 *        of cargo boxes to moving manipulator links or mobile robot decks.
 *
 * Subscribes to `cargo_attach` (std_msgs/msg/String):
 *   - "ATTACH:<child_model>:<parent_model>:<parent_link>"
 *       Captures live 6-DOF relative pose T_rel = T_parent^-1 * T_child, sets the
 *       child links to kinematic/zero-gravity mode, and updates the child world pose
 *       at every Gazebo physics step (1000 Hz) so the box moves and rotates rigidly
 *       with the gripper or chassis without gravity droop or ODE mass-ratio wobble.
 *   - "DETACH:<child_model>"
 *       Restores dynamic/gravity mode and zeros velocities so the box settles cleanly.
 */
class AmmrCargoAttacherPlugin : public gazebo::WorldPlugin {
public:
  struct Attachment {
    gazebo::physics::ModelPtr child_model;
    gazebo::physics::LinkPtr parent_link;
    ignition::math::Pose3d rel_pose;
  };

  AmmrCargoAttacherPlugin() = default;
  ~AmmrCargoAttacherPlugin() override = default;

  void Load(gazebo::physics::WorldPtr world, sdf::ElementPtr sdf) override {
    world_ = world;
    ros_node_ = gazebo_ros::Node::Get(sdf);

    const auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable();
    attach_sub_ = ros_node_->create_subscription<std_msgs::msg::String>(
        "cargo_attach", qos,
        std::bind(&AmmrCargoAttacherPlugin::onCommand, this, std::placeholders::_1));

    update_conn_ = gazebo::event::Events::ConnectWorldUpdateBegin(
        std::bind(&AmmrCargoAttacherPlugin::onWorldUpdate, this));

    RCLCPP_INFO(ros_node_->get_logger(),
                "AmmrCargoAttacherPlugin loaded (1000 Hz rigid 6-DOF attachment on '%s').",
                attach_sub_->get_topic_name());
  }

private:
  static std::vector<std::string> splitColon(const std::string &input) {
    std::vector<std::string> parts;
    std::stringstream ss(input);
    std::string item;
    while (std::getline(ss, item, ':')) {
      parts.push_back(item);
    }
    return parts;
  }

  static void setModelKinematic(const gazebo::physics::ModelPtr &model, bool kinematic) {
    for (const auto &link : model->GetLinks()) {
      link->SetGravityMode(!kinematic);
      link->SetKinematic(kinematic);
    }
    model->SetLinearVel(ignition::math::Vector3d::Zero);
    model->SetAngularVel(ignition::math::Vector3d::Zero);
  }

  void onCommand(const std_msgs::msg::String::SharedPtr msg) {
    const auto tokens = splitColon(msg->data);
    if (tokens.empty()) {
      return;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    if (tokens[0] == "ATTACH" && tokens.size() >= 4) {
      const std::string &child_name = tokens[1];
      const std::string &parent_model_name = tokens[2];
      const std::string &parent_link_name = tokens[3];

      auto child_model = world_->ModelByName(child_name);
      auto parent_model = world_->ModelByName(parent_model_name);
      if (!child_model || !parent_model) {
        RCLCPP_WARN(ros_node_->get_logger(),
                    "ATTACH failed: model not found (child='%s', parent='%s')",
                    child_name.c_str(), parent_model_name.c_str());
        return;
      }

      auto parent_link = parent_model->GetLink(parent_link_name);
      if (!parent_link &&
          (parent_link_name == "base_link" || parent_link_name == "base_footprint")) {
        // sdformat9 lumps base_link into base_footprint in Gazebo Classic 11
        parent_link = parent_model->GetLink("base_footprint");
        if (!parent_link) {
          parent_link = parent_model->GetLink("base_link");
        }
      }
      if (!parent_link && !parent_model->GetLinks().empty()) {
        parent_link = parent_model->GetLinks().front();
      }
      if (!parent_link) {
        RCLCPP_WARN(ros_node_->get_logger(),
                    "ATTACH failed: parent link '%s' not found on '%s'",
                    parent_link_name.c_str(), parent_model_name.c_str());
        return;
      }

      const ignition::math::Pose3d parent_pose = parent_link->WorldPose();
      const ignition::math::Pose3d child_pose = child_model->WorldPose();
      const ignition::math::Pose3d rel_pose = parent_pose.Inverse() * child_pose;

      setModelKinematic(child_model, true);
      attachments_[child_name] = Attachment{child_model, parent_link, rel_pose};

      RCLCPP_INFO(ros_node_->get_logger(),
                  "Attached '%s' rigidly to '%s::%s' (rel xyz=[%.3f, %.3f, %.3f])",
                  child_name.c_str(), parent_model_name.c_str(),
                  parent_link->GetName().c_str(),
                  rel_pose.Pos().X(), rel_pose.Pos().Y(), rel_pose.Pos().Z());
      return;
    }

    if (tokens[0] == "DETACH" && tokens.size() >= 2) {
      const std::string &child_name = tokens[1];
      auto it = attachments_.find(child_name);
      if (it != attachments_.end()) {
        if (it->second.child_model) {
          setModelKinematic(it->second.child_model, false);
        }
        attachments_.erase(it);
        RCLCPP_INFO(ros_node_->get_logger(), "Detached '%s' (dynamic gravity restored).",
                    child_name.c_str());
      } else {
        // Ensure model is dynamic even if not currently tracked
        if (auto child_model = world_->ModelByName(child_name)) {
          setModelKinematic(child_model, false);
        }
      }
      return;
    }

    RCLCPP_WARN(ros_node_->get_logger(),
                "Unknown cargo_attach command: '%s'", msg->data.c_str());
  }

  void onWorldUpdate() {
    std::lock_guard<std::mutex> lock(mutex_);
    for (auto &kv : attachments_) {
      auto &att = kv.second;
      if (!att.child_model || !att.parent_link) {
        continue;
      }
      const ignition::math::Pose3d world_pose = att.parent_link->WorldPose() * att.rel_pose;
      att.child_model->SetWorldPose(world_pose);
      att.child_model->SetLinearVel(ignition::math::Vector3d::Zero);
      att.child_model->SetAngularVel(ignition::math::Vector3d::Zero);
    }
  }

  gazebo::physics::WorldPtr world_;
  gazebo_ros::Node::SharedPtr ros_node_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr attach_sub_;
  gazebo::event::ConnectionPtr update_conn_;
  std::mutex mutex_;
  std::map<std::string, Attachment> attachments_;
};

GZ_REGISTER_WORLD_PLUGIN(AmmrCargoAttacherPlugin)

}  // namespace diff_drive_lab
