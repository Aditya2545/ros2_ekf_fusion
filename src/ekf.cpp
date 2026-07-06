#include "ros2_ekf_fusion/ekf.hpp"

#include <cmath>

namespace ekf_fusion
{

Ekf::Ekf()
{
  x_.setZero();
  P_ = Mat5::Identity() * 1.0;
  // Sensible defaults; overridden via setProcessNoise().
  setProcessNoise(1e-4, 1e-4, 1e-4, 0.1, 0.1);
}

void Ekf::reset(const Vec5 & x0, const Mat5 & P0)
{
  x_ = x0;
  x_(YAW) = normalizeAngle(x_(YAW));
  P_ = P0;
}

void Ekf::setProcessNoise(double q_x, double q_y, double q_yaw, double q_v, double q_omega)
{
  Q_.setZero();
  Q_(X, X) = q_x;
  Q_(Y, Y) = q_y;
  Q_(YAW, YAW) = q_yaw;
  Q_(V, V) = q_v;
  Q_(OMEGA, OMEGA) = q_omega;
}

double Ekf::normalizeAngle(double a)
{
  while (a > M_PI) {a -= 2.0 * M_PI;}
  while (a <= -M_PI) {a += 2.0 * M_PI;}
  return a;
}

void Ekf::predict(double dt)
{
  if (dt <= 0.0) {return;}

  const double yaw = x_(YAW);
  const double v = x_(V);
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);

  // Nonlinear state propagation.
  x_(X) += v * c * dt;
  x_(Y) += v * s * dt;
  x_(YAW) = normalizeAngle(yaw + x_(OMEGA) * dt);
  // v, omega: constant-velocity assumption.

  // Jacobian of the motion model, evaluated at the pre-update state.
  Mat5 F = Mat5::Identity();
  F(X, YAW) = -v * s * dt;
  F(X, V) = c * dt;
  F(Y, YAW) = v * c * dt;
  F(Y, V) = s * dt;
  F(YAW, OMEGA) = dt;

  P_ = F * P_ * F.transpose() + Q_ * dt;
}

void Ekf::updateOdom(double v, double omega, double r_v, double r_omega)
{
  Mat25 H = Mat25::Zero();
  H(0, V) = 1.0;
  H(1, OMEGA) = 1.0;

  Vec2 innovation;
  innovation << v - x_(V), omega - x_(OMEGA);

  Mat2 R = Mat2::Zero();
  R(0, 0) = r_v;
  R(1, 1) = r_omega;

  update2(innovation, H, R);
}

void Ekf::updateImu(double yaw, double omega, double r_yaw, double r_omega)
{
  Mat25 H = Mat25::Zero();
  H(0, YAW) = 1.0;
  H(1, OMEGA) = 1.0;

  Vec2 innovation;
  innovation << normalizeAngle(yaw - x_(YAW)), omega - x_(OMEGA);

  Mat2 R = Mat2::Zero();
  R(0, 0) = r_yaw;
  R(1, 1) = r_omega;

  update2(innovation, H, R);
}

void Ekf::update2(const Vec2 & innovation, const Mat25 & H, const Mat2 & R)
{
  const Mat2 S = H * P_ * H.transpose() + R;
  const Eigen::Matrix<double, kStateSize, 2> K = P_ * H.transpose() * S.inverse();

  x_ += K * innovation;
  x_(YAW) = normalizeAngle(x_(YAW));

  const Mat5 I_KH = Mat5::Identity() - K * H;
  // Joseph form for numerical stability / guaranteed positive semi-definiteness.
  P_ = I_KH * P_ * I_KH.transpose() + K * R * K.transpose();
  P_ = 0.5 * (P_ + P_.transpose());  // enforce symmetry
}

}  // namespace ekf_fusion
