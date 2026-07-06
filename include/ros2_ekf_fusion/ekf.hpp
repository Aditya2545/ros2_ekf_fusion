#pragma once

#include <Eigen/Dense>

namespace ekf_fusion
{

/**
 * @brief 5-state Extended Kalman Filter for planar mobile-robot localization.
 *
 * State vector: x = [x, y, yaw, v, omega]^T
 *   x, y   : position in the odom frame [m]
 *   yaw    : heading [rad], kept in (-pi, pi]
 *   v      : forward (body-frame) linear velocity [m/s]
 *   omega  : yaw rate [rad/s]
 *
 * Motion model (constant velocity / constant yaw rate):
 *   x_{k+1}   = x_k + v_k * cos(yaw_k) * dt
 *   y_{k+1}   = y_k + v_k * sin(yaw_k) * dt
 *   yaw_{k+1} = yaw_k + omega_k * dt
 *   v, omega  = constant (driven by process noise)
 *
 * Measurement models:
 *   Wheel odometry: z = [v, omega]      (encoder velocities)
 *   IMU:            z = [yaw, omega]    (fused orientation + gyro z)
 *
 * The core is deliberately ROS-free so it can be unit-tested and evaluated
 * offline; ekf_fusion_node.cpp provides the ROS 2 wrapper.
 */
class Ekf
{
public:
  static constexpr int kStateSize = 5;
  enum StateIndex { X = 0, Y = 1, YAW = 2, V = 3, OMEGA = 4 };

  using Vec5 = Eigen::Matrix<double, kStateSize, 1>;
  using Mat5 = Eigen::Matrix<double, kStateSize, kStateSize>;
  using Vec2 = Eigen::Matrix<double, 2, 1>;
  using Mat2 = Eigen::Matrix<double, 2, 2>;
  using Mat25 = Eigen::Matrix<double, 2, kStateSize>;

  Ekf();

  /// Reset the filter to a given state and covariance.
  void reset(const Vec5 & x0, const Mat5 & P0);

  /// Set continuous-time process-noise variances (per second) for each state.
  void setProcessNoise(double q_x, double q_y, double q_yaw, double q_v, double q_omega);

  /// Propagate the state forward by dt seconds. No-op for dt <= 0.
  void predict(double dt);

  /**
   * @brief Wheel-odometry measurement update: z = [v, omega].
   * @param v        measured forward velocity [m/s]
   * @param omega    measured yaw rate [rad/s]
   * @param r_v      variance of the velocity measurement [(m/s)^2]
   * @param r_omega  variance of the yaw-rate measurement [(rad/s)^2]
   */
  void updateOdom(double v, double omega, double r_v, double r_omega);

  /**
   * @brief IMU measurement update: z = [yaw, omega]. Innovation is angle-wrapped.
   * @param yaw      measured absolute heading [rad]
   * @param omega    measured yaw rate (gyro z) [rad/s]
   * @param r_yaw    variance of the heading measurement [rad^2]
   * @param r_omega  variance of the yaw-rate measurement [(rad/s)^2]
   */
  void updateImu(double yaw, double omega, double r_yaw, double r_omega);

  const Vec5 & state() const {return x_;}
  const Mat5 & covariance() const {return P_;}

  /// Wrap an angle to (-pi, pi].
  static double normalizeAngle(double a);

private:
  /// Shared 2-D linear measurement update with optional angle-wrapped innovation.
  void update2(const Vec2 & innovation, const Mat25 & H, const Mat2 & R);

  Vec5 x_;
  Mat5 P_;
  Mat5 Q_;  ///< process noise per second; scaled by dt in predict()
};

}  // namespace ekf_fusion
