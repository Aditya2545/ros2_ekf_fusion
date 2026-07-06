// Offline evaluation: quantifies how much the EKF reduces odometry drift.
//
// Simulates a 120 s weaving trajectory at 100 Hz ground truth. Wheel odometry
// (50 Hz) carries a velocity scale error and a yaw-rate bias — the classic
// wheel-slip / wheel-diameter-mismatch failure mode that makes dead reckoning
// drift. The IMU (100 Hz) provides absolute heading (fused orientation) with
// small noise and a nearly unbiased gyro.
//
// Two estimators are compared against ground truth:
//   1. Dead reckoning: integrate raw wheel odometry only.
//   2. EKF: fuse wheel odometry + IMU with the 5-state filter.
//
// Outputs position RMSE / final drift for both, the drift-reduction
// percentage, and a CSV of all three trajectories for plotting.
//
// The random seed is fixed so the reported numbers are reproducible:
//   ros2 run ros2_ekf_fusion offline_eval

#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

#include "ros2_ekf_fusion/ekf.hpp"

int main(int argc, char ** argv)
{
  using ekf_fusion::Ekf;

  // --- Simulation parameters -------------------------------------------------
  const double kDuration = 120.0;   // [s]
  const double kDt = 0.01;          // 100 Hz ground truth & IMU
  const int kOdomEvery = 2;         // wheel odometry at 50 Hz

  // Wheel-odometry error model (dead-reckoning killers):
  const double kVelScaleError = 1.02;    // 2 % velocity scale error
  const double kOmegaBias = 0.005;       // [rad/s] yaw-rate bias
  const double kVelNoiseStd = 0.02;      // [m/s]
  const double kOmegaOdomNoiseStd = 0.02;  // [rad/s]

  // IMU error model:
  const double kYawNoiseStd = 0.05;      // [rad] (~2.9 deg) fused orientation
  const double kGyroNoiseStd = 0.005;    // [rad/s]
  const double kGyroBias = 0.002;        // [rad/s]

  std::mt19937 rng(42);
  std::normal_distribution<double> n01(0.0, 1.0);

  // --- Filter configuration --------------------------------------------------
  Ekf ekf;
  Ekf::Vec5 x0;
  x0.setZero();
  Ekf::Mat5 P0 = Ekf::Mat5::Identity() * 0.1;
  ekf.reset(x0, P0);
  ekf.setProcessNoise(1e-4, 1e-4, 1e-4, 0.5, 0.5);

  const double r_v = kVelNoiseStd * kVelNoiseStd;
  // Inflate odometry yaw-rate variance: encoders are biased, trust the IMU for heading.
  const double r_omega_odom = 0.15 * 0.15;
  const double r_yaw = kYawNoiseStd * kYawNoiseStd;
  const double r_omega_imu = kGyroNoiseStd * kGyroNoiseStd;

  // --- State ------------------------------------------------------------------
  double xt = 0.0, yt = 0.0, yawt = 0.0;      // ground truth
  double xd = 0.0, yd = 0.0, yawd = 0.0;      // dead reckoning

  double sum_sq_dr = 0.0, sum_sq_ekf = 0.0;
  long n_samples = 0;

  std::FILE * csv = std::fopen(argc > 1 ? argv[1] : "trajectory.csv", "w");
  std::fprintf(csv, "t,x_true,y_true,x_dr,y_dr,x_ekf,y_ekf,err_dr,err_ekf\n");

  const long steps = static_cast<long>(kDuration / kDt);
  for (long k = 0; k < steps; ++k) {
    const double t = k * kDt;

    // Ground-truth motion: constant speed, weaving yaw rate.
    const double v_true = 0.5;                       // [m/s]
    const double omega_true = 0.3 * std::sin(0.2 * t);  // [rad/s]

    xt += v_true * std::cos(yawt) * kDt;
    yt += v_true * std::sin(yawt) * kDt;
    yawt = Ekf::normalizeAngle(yawt + omega_true * kDt);

    // EKF prediction at 100 Hz.
    ekf.predict(kDt);

    // Wheel-odometry measurement at 50 Hz.
    if (k % kOdomEvery == 0) {
      const double v_meas = v_true * kVelScaleError + kVelNoiseStd * n01(rng);
      const double w_meas = omega_true + kOmegaBias + kOmegaOdomNoiseStd * n01(rng);

      // Dead reckoning integrates the raw measurement.
      const double odom_dt = kOdomEvery * kDt;
      xd += v_meas * std::cos(yawd) * odom_dt;
      yd += v_meas * std::sin(yawd) * odom_dt;
      yawd = Ekf::normalizeAngle(yawd + w_meas * odom_dt);

      ekf.updateOdom(v_meas, w_meas, r_v, r_omega_odom);
    }

    // IMU measurement at 100 Hz.
    const double yaw_meas = Ekf::normalizeAngle(yawt + kYawNoiseStd * n01(rng));
    const double gyro_meas = omega_true + kGyroBias + kGyroNoiseStd * n01(rng);
    ekf.updateImu(yaw_meas, gyro_meas, r_yaw, r_omega_imu);

    // Accumulate position errors.
    const auto & xs = ekf.state();
    const double err_dr = std::hypot(xd - xt, yd - yt);
    const double err_ekf = std::hypot(xs(Ekf::X) - xt, xs(Ekf::Y) - yt);
    sum_sq_dr += err_dr * err_dr;
    sum_sq_ekf += err_ekf * err_ekf;
    ++n_samples;

    if (k % 10 == 0) {  // log at 10 Hz to keep the CSV small
      std::fprintf(
        csv, "%.2f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n",
        t, xt, yt, xd, yd, xs(Ekf::X), xs(Ekf::Y), err_dr, err_ekf);
    }
  }
  std::fclose(csv);

  const double rmse_dr = std::sqrt(sum_sq_dr / n_samples);
  const double rmse_ekf = std::sqrt(sum_sq_ekf / n_samples);
  const double final_dr = std::hypot(xd - xt, yd - yt);
  const auto & xs = ekf.state();
  const double final_ekf = std::hypot(xs(Ekf::X) - xt, xs(Ekf::Y) - yt);
  const double reduction = (1.0 - rmse_ekf / rmse_dr) * 100.0;

  std::printf("=== ros2_ekf_fusion offline evaluation (%.0f s, seed 42) ===\n", kDuration);
  std::printf("Dead reckoning (wheel odometry only):\n");
  std::printf("  position RMSE : %7.3f m\n", rmse_dr);
  std::printf("  final drift   : %7.3f m\n", final_dr);
  std::printf("EKF (wheel odometry + IMU):\n");
  std::printf("  position RMSE : %7.3f m\n", rmse_ekf);
  std::printf("  final drift   : %7.3f m\n", final_ekf);
  std::printf("Drift reduction (RMSE): %.1f %%\n", reduction);
  std::printf("Trajectories written to %s\n", argc > 1 ? argv[1] : "trajectory.csv");
  return 0;
}
