// ROS 2 wrapper around the 5-state EKF core.
//
// Subscribes:  odom (nav_msgs/Odometry)   — wheel-encoder velocities
//              imu  (sensor_msgs/Imu)     — fused orientation + gyro z
// Publishes:   odometry/filtered (nav_msgs/Odometry)
//              TF odom_frame -> base_frame (optional, publish_tf param)
//
// Works out of the box with TurtleBot3 (Gazebo or real):
//   ros2 launch ros2_ekf_fusion ekf_fusion.launch.py

#include <memory>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/transform_broadcaster.h"

#include "ros2_ekf_fusion/ekf.hpp"

using std::placeholders::_1;

class EkfFusionNode : public rclcpp::Node
{
public:
  EkfFusionNode()
  : Node("ekf_fusion_node")
  {
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    publish_tf_ = declare_parameter<bool>("publish_tf", false);
    use_imu_orientation_ = declare_parameter<bool>("use_imu_orientation", true);

    // Measurement variances.
    r_v_ = declare_parameter<double>("r_odom_v", 0.02 * 0.02);
    r_omega_odom_ = declare_parameter<double>("r_odom_omega", 0.15 * 0.15);
    r_yaw_ = declare_parameter<double>("r_imu_yaw", 0.05 * 0.05);
    r_omega_imu_ = declare_parameter<double>("r_imu_omega", 0.01 * 0.01);

    // Process noise (per second).
    const double q_x = declare_parameter<double>("q_x", 1e-4);
    const double q_y = declare_parameter<double>("q_y", 1e-4);
    const double q_yaw = declare_parameter<double>("q_yaw", 1e-4);
    const double q_v = declare_parameter<double>("q_v", 0.5);
    const double q_omega = declare_parameter<double>("q_omega", 0.5);
    ekf_.setProcessNoise(q_x, q_y, q_yaw, q_v, q_omega);

    ekf_fusion::Ekf::Vec5 x0;
    x0.setZero();
    ekf_.reset(x0, ekf_fusion::Ekf::Mat5::Identity() * 0.5);

    sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(
      "odom", rclcpp::SensorDataQoS(),
      std::bind(&EkfFusionNode::odomCallback, this, _1));
    sub_imu_ = create_subscription<sensor_msgs::msg::Imu>(
      "imu", rclcpp::SensorDataQoS(),
      std::bind(&EkfFusionNode::imuCallback, this, _1));
    pub_ = create_publisher<nav_msgs::msg::Odometry>("odometry/filtered", 10);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    RCLCPP_INFO(
      get_logger(), "ekf_fusion_node started (odom -> %s, publish_tf=%s)",
      base_frame_.c_str(), publish_tf_ ? "true" : "false");
  }

private:
  /// Propagate the filter to the given stamp. Guards against jumps and
  /// out-of-order stamps (common when replaying bags).
  void predictTo(const rclcpp::Time & stamp)
  {
    if (!time_initialized_) {
      last_time_ = stamp;
      time_initialized_ = true;
      return;
    }
    const double dt = (stamp - last_time_).seconds();
    if (dt > 0.0 && dt < 1.0) {
      ekf_.predict(dt);
      last_time_ = stamp;
    } else if (dt >= 1.0) {
      RCLCPP_WARN(get_logger(), "Large time jump (%.2f s); resetting clock.", dt);
      last_time_ = stamp;
    }
    // dt <= 0: stale message, skip prediction but still allow the update.
  }

  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    predictTo(msg->header.stamp);
    ekf_.updateOdom(
      msg->twist.twist.linear.x, msg->twist.twist.angular.z, r_v_, r_omega_odom_);
    publishEstimate(msg->header.stamp);
  }

  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    predictTo(msg->header.stamp);

    // Per REP-145, orientation_covariance[0] == -1 marks orientation as invalid.
    const bool orientation_valid =
      use_imu_orientation_ && msg->orientation_covariance[0] >= 0.0 &&
      (msg->orientation.w != 0.0 || msg->orientation.x != 0.0 ||
      msg->orientation.y != 0.0 || msg->orientation.z != 0.0);

    if (orientation_valid) {
      const double yaw = tf2::getYaw(msg->orientation);
      ekf_.updateImu(yaw, msg->angular_velocity.z, r_yaw_, r_omega_imu_);
    } else {
      // No absolute heading: fall back to fusing the gyro through the odometry
      // channel shape (v unchanged -> huge variance keeps it uninformative).
      ekf_.updateOdom(
        ekf_.state()(ekf_fusion::Ekf::V), msg->angular_velocity.z,
        1e6, r_omega_imu_);
    }
  }

  void publishEstimate(const rclcpp::Time & stamp)
  {
    const auto & x = ekf_.state();
    const auto & P = ekf_.covariance();

    nav_msgs::msg::Odometry out;
    out.header.stamp = stamp;
    out.header.frame_id = odom_frame_;
    out.child_frame_id = base_frame_;

    out.pose.pose.position.x = x(ekf_fusion::Ekf::X);
    out.pose.pose.position.y = x(ekf_fusion::Ekf::Y);
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, x(ekf_fusion::Ekf::YAW));
    out.pose.pose.orientation = tf2::toMsg(q);

    out.twist.twist.linear.x = x(ekf_fusion::Ekf::V);
    out.twist.twist.angular.z = x(ekf_fusion::Ekf::OMEGA);

    // Map the 5-state covariance into the 6x6 ROS pose covariance (x, y, yaw).
    out.pose.covariance[0] = P(0, 0);
    out.pose.covariance[1] = P(0, 1);
    out.pose.covariance[6] = P(1, 0);
    out.pose.covariance[7] = P(1, 1);
    out.pose.covariance[35] = P(2, 2);
    out.twist.covariance[0] = P(3, 3);
    out.twist.covariance[35] = P(4, 4);

    pub_->publish(out);

    if (publish_tf_) {
      geometry_msgs::msg::TransformStamped tf;
      tf.header = out.header;
      tf.child_frame_id = base_frame_;
      tf.transform.translation.x = out.pose.pose.position.x;
      tf.transform.translation.y = out.pose.pose.position.y;
      tf.transform.rotation = out.pose.pose.orientation;
      tf_broadcaster_->sendTransform(tf);
    }
  }

  ekf_fusion::Ekf ekf_;
  std::string odom_frame_, base_frame_;
  bool publish_tf_{false}, use_imu_orientation_{true};
  double r_v_, r_omega_odom_, r_yaw_, r_omega_imu_;
  bool time_initialized_{false};
  rclcpp::Time last_time_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<EkfFusionNode>());
  rclcpp::shutdown();
  return 0;
}
