#pragma once

#include <algorithm>
#include <cmath>

namespace diff_drive_lab {

class DiffDriveKinematics {
public:
  DiffDriveKinematics(double wheel_radius = 0.085,
                      double wheel_separation = 0.32,
                      double max_linear_vel = 1.2,
                      double max_angular_vel = 2.0);

  void setParameters(double wheel_radius, double wheel_separation,
                     double max_linear_vel, double max_angular_vel);

  void update(double linear_vel, double angular_vel, double dt);
  void reset();

  double x() const { return x_; }
  double y() const { return y_; }
  double theta() const { return theta_; }
  double leftWheelPos() const { return left_wheel_pos_; }
  double rightWheelPos() const { return right_wheel_pos_; }
  double leftWheelVel() const { return left_wheel_vel_; }
  double rightWheelVel() const { return right_wheel_vel_; }
  double appliedLinearVel() const { return applied_v_; }
  double appliedAngularVel() const { return applied_w_; }

private:
  double wheel_radius_;
  double wheel_separation_;
  double max_linear_vel_;
  double max_angular_vel_;

  double x_{0.0};
  double y_{0.0};
  double theta_{0.0};
  double left_wheel_pos_{0.0};
  double right_wheel_pos_{0.0};
  double left_wheel_vel_{0.0};
  double right_wheel_vel_{0.0};
  double applied_v_{0.0};
  double applied_w_{0.0};
};

}  // namespace diff_drive_lab