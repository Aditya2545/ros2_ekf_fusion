#include <cmath>

#include <gtest/gtest.h>

#include "ros2_ekf_fusion/ekf.hpp"

using ekf_fusion::Ekf;

namespace
{
Ekf makeFilter()
{
  Ekf ekf;
  Ekf::Vec5 x0;
  x0.setZero();
  ekf.reset(x0, Ekf::Mat5::Identity() * 0.1);
  ekf.setProcessNoise(1e-4, 1e-4, 1e-4, 0.5, 0.5);
  return ekf;
}
}  // namespace

TEST(NormalizeAngle, WrapsIntoRange)
{
  EXPECT_NEAR(Ekf::normalizeAngle(0.0), 0.0, 1e-12);
  EXPECT_NEAR(Ekf::normalizeAngle(3.0 * M_PI), M_PI, 1e-12);
  EXPECT_NEAR(Ekf::normalizeAngle(-3.0 * M_PI), M_PI, 1e-12);
  EXPECT_NEAR(Ekf::normalizeAngle(2.0 * M_PI + 0.1), 0.1, 1e-12);
  EXPECT_NEAR(Ekf::normalizeAngle(-2.0 * M_PI - 0.1), -0.1, 1e-12);
}

TEST(Predict, StraightLineMotion)
{
  Ekf ekf = makeFilter();
  Ekf::Vec5 x0;
  x0 << 0.0, 0.0, 0.0, 1.0, 0.0;  // heading +x at 1 m/s
  ekf.reset(x0, Ekf::Mat5::Identity() * 0.1);

  for (int i = 0; i < 100; ++i) {ekf.predict(0.01);}  // 1 s

  EXPECT_NEAR(ekf.state()(Ekf::X), 1.0, 1e-6);
  EXPECT_NEAR(ekf.state()(Ekf::Y), 0.0, 1e-6);
  EXPECT_NEAR(ekf.state()(Ekf::YAW), 0.0, 1e-6);
}

TEST(Predict, ConstantTurnTracesCircle)
{
  Ekf ekf = makeFilter();
  Ekf::Vec5 x0;
  x0 << 0.0, 0.0, 0.0, 1.0, 1.0;  // v = 1 m/s, omega = 1 rad/s -> radius 1 m
  ekf.reset(x0, Ekf::Mat5::Identity() * 0.01);

  const double dt = 1e-4;
  const long steps = static_cast<long>(M_PI / dt);  // half revolution
  for (long i = 0; i < steps; ++i) {ekf.predict(dt);}

  // After a half circle of radius 1: position ~ (0, 2), yaw ~ pi.
  EXPECT_NEAR(ekf.state()(Ekf::X), 0.0, 1e-2);
  EXPECT_NEAR(ekf.state()(Ekf::Y), 2.0, 1e-2);
  EXPECT_NEAR(std::abs(ekf.state()(Ekf::YAW)), M_PI, 1e-2);
}

TEST(Predict, CovarianceGrowsWithoutMeasurements)
{
  Ekf ekf = makeFilter();
  const double trace_before = ekf.covariance().trace();
  for (int i = 0; i < 100; ++i) {ekf.predict(0.01);}
  EXPECT_GT(ekf.covariance().trace(), trace_before);
}

TEST(Predict, NonPositiveDtIsNoOp)
{
  Ekf ekf = makeFilter();
  Ekf::Vec5 x0;
  x0 << 1.0, 2.0, 0.5, 1.0, 0.2;
  ekf.reset(x0, Ekf::Mat5::Identity() * 0.1);

  const Ekf::Vec5 before = ekf.state();
  ekf.predict(0.0);
  ekf.predict(-0.1);
  EXPECT_TRUE(ekf.state().isApprox(before));
}

TEST(UpdateOdom, ConvergesToMeasuredVelocity)
{
  Ekf ekf = makeFilter();
  for (int i = 0; i < 50; ++i) {
    ekf.predict(0.02);
    ekf.updateOdom(0.8, 0.1, 1e-4, 1e-4);
  }
  EXPECT_NEAR(ekf.state()(Ekf::V), 0.8, 1e-2);
  EXPECT_NEAR(ekf.state()(Ekf::OMEGA), 0.1, 1e-2);
}

TEST(UpdateOdom, ReducesVelocityUncertainty)
{
  Ekf ekf = makeFilter();
  const double var_before = ekf.covariance()(Ekf::V, Ekf::V);
  ekf.updateOdom(0.0, 0.0, 1e-3, 1e-3);
  EXPECT_LT(ekf.covariance()(Ekf::V, Ekf::V), var_before);
}

TEST(UpdateImu, CorrectsHeading)
{
  Ekf ekf = makeFilter();
  Ekf::Vec5 x0;
  x0 << 0.0, 0.0, 0.3, 0.0, 0.0;  // filter believes yaw = 0.3
  ekf.reset(x0, Ekf::Mat5::Identity() * 0.5);

  for (int i = 0; i < 20; ++i) {ekf.updateImu(0.0, 0.0, 1e-4, 1e-4);}
  EXPECT_NEAR(ekf.state()(Ekf::YAW), 0.0, 1e-2);
}

TEST(UpdateImu, InnovationIsAngleWrapped)
{
  Ekf ekf = makeFilter();
  Ekf::Vec5 x0;
  x0 << 0.0, 0.0, M_PI - 0.05, 0.0, 0.0;
  ekf.reset(x0, Ekf::Mat5::Identity() * 0.5);

  // Measurement just across the +/-pi seam; a naive innovation would be ~ -2*pi.
  for (int i = 0; i < 20; ++i) {ekf.updateImu(-M_PI + 0.05, 0.0, 1e-4, 1e-4);}

  // The estimate must settle near the seam, not spin the long way around.
  const double err = Ekf::normalizeAngle(ekf.state()(Ekf::YAW) - (-M_PI + 0.05));
  EXPECT_NEAR(err, 0.0, 5e-2);
}

TEST(Covariance, StaysSymmetricPositiveSemidefinite)
{
  Ekf ekf = makeFilter();
  for (int i = 0; i < 200; ++i) {
    ekf.predict(0.01);
    if (i % 2 == 0) {ekf.updateOdom(0.5, 0.05, 1e-3, 1e-2);}
    ekf.updateImu(0.01 * i, 0.05, 1e-3, 1e-4);
  }
  const Ekf::Mat5 & P = ekf.covariance();
  EXPECT_TRUE(P.isApprox(P.transpose(), 1e-9));
  Eigen::SelfAdjointEigenSolver<Ekf::Mat5> es(P);
  EXPECT_GE(es.eigenvalues().minCoeff(), -1e-9);
}

TEST(FullCycle, FusionTracksBiasedOdometry)
{
  // Miniature version of the offline evaluation: with a biased wheel yaw rate,
  // fusing IMU heading must yield a lower position error than the same filter
  // trusting only odometry-driven prediction.
  Ekf ekf = makeFilter();
  double xt = 0.0, yt = 0.0, yawt = 0.0;   // truth
  double xd = 0.0, yd = 0.0, yawd = 0.0;   // dead reckoning
  const double dt = 0.01;

  for (int k = 0; k < 3000; ++k) {         // 30 s
    const double v = 0.5;
    const double w = 0.2 * std::sin(0.2 * k * dt);
    xt += v * std::cos(yawt) * dt;
    yt += v * std::sin(yawt) * dt;
    yawt = Ekf::normalizeAngle(yawt + w * dt);

    const double v_m = v * 1.02;
    const double w_m = w + 0.01;           // biased
    xd += v_m * std::cos(yawd) * dt;
    yd += v_m * std::sin(yawd) * dt;
    yawd = Ekf::normalizeAngle(yawd + w_m * dt);

    ekf.predict(dt);
    ekf.updateOdom(v_m, w_m, 4e-4, 2.25e-2);
    ekf.updateImu(yawt, w, 2.5e-3, 2.5e-5);  // noiseless IMU for determinism
  }

  const double err_dr = std::hypot(xd - xt, yd - yt);
  const double err_ekf =
    std::hypot(ekf.state()(Ekf::X) - xt, ekf.state()(Ekf::Y) - yt);
  EXPECT_LT(err_ekf, 0.5 * err_dr);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
