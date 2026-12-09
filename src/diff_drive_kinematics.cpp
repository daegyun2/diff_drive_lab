#include "diff_drive_lab/diff_drive_kinematics.hpp"

namespace diff_drive_lab {

DiffDriveKinematics::DiffDriveKinematics(double wheel_radius,
                                         double wheel_separation,
                                         double max_linear_vel,
                                         double max_angular_vel)
    : wheel_radius_(wheel_radius),
      wheel_separation_(wheel_separation),
      max_linear_vel_(max_linear_vel),
      max_angular_vel_(max_angular_vel) {}

void DiffDriveKinematics::setParameters(double wheel_radius,
                                        double wheel_separation,
                                        double max_linear_vel,
                                        double max_angular_vel) {
  wheel_radius_ = wheel_radius;
  wheel_separation_ = wheel_separation;
  max_linear_vel_ = max_linear_vel;
  max_angular_vel_ = max_angular_vel;
}

void DiffDriveKinematics::update(double linear_vel, double angular_vel, double dt) {
  if (dt <= 0.0 || wheel_radius_ <= 0.0) {
    return;
  }

  // 1. 최대 속도 제한 (Clamping)
  applied_v_ = std::clamp(linear_vel, -max_linear_vel_, max_linear_vel_);
  applied_w_ = std::clamp(angular_vel, -max_angular_vel_, max_angular_vel_);

  // 2. 좌/우 바퀴 각속도 및 누적 회전각 계산
  left_wheel_vel_ = (applied_v_ - applied_w_ * wheel_separation_ / 2.0) / wheel_radius_;
  right_wheel_vel_ = (applied_v_ + applied_w_ * wheel_separation_ / 2.0) / wheel_radius_;
  left_wheel_pos_ += left_wheel_vel_ * dt;
  right_wheel_pos_ += right_wheel_vel_ * dt;

  // 3. 위치(x, y, theta) 적분 (회전 오차를 줄이기 위해 중간 각도 사용)
  double mid_theta = theta_ + 0.5 * applied_w_ * dt;
  x_ += applied_v_ * std::cos(mid_theta) * dt;
  y_ += applied_v_ * std::sin(mid_theta) * dt;
  theta_ += applied_w_ * dt;
}

void DiffDriveKinematics::reset() {
  x_ = 0.0;
  y_ = 0.0;
  theta_ = 0.0;
  left_wheel_pos_ = 0.0;
  right_wheel_pos_ = 0.0;
  left_wheel_vel_ = 0.0;
  right_wheel_vel_ = 0.0;
  applied_v_ = 0.0;
  applied_w_ = 0.0;
}

}  // namespace diff_drive_lab