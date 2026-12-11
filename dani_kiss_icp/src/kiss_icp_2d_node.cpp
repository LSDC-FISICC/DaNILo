// KISS-ICP odometry from a 2D LaserScan, for ROS 2 Foxy (DaNILo, YDLidar TG50).
//
// Same output as the official KISS-ICP ROS 2 wrapper (kiss_icp_node, Humble or newer), which the
// ENEL-SINDy mini-rover bags record as /kiss/odometry:
//   sub  scan            sensor_msgs/LaserScan   each beam -> point (r cos a, r sin a, 0)
//   pub  kiss/odometry   nav_msgs/Odometry       pose of base_frame in odom_frame; the twist is the
//                                                last KISS-ICP increment / scan period (base frame)
//   srv  kiss/reset      std_srvs/Empty          clears the local map and the pose
//   tf   odom_frame -> base_frame                only with publish_odom_tf (off by default, so it
//                                                does not fight the wheel odometry odom -> base_link)
// The pose is estimated in the LiDAR frame and moved to base_frame with the static TF
// base_frame -> scan frame, as the official wrapper does. Algorithm parameters keep the names
// of the KISS-ICP config file (data.*, mapping.*, adaptive_threshold.*, registration.*).
//
// KISS-ICP: Vizzo et al., "KISS-ICP: In Defense of Point-to-Point ICP", RA-L 2023 (MIT licence).

#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <sophus/se3.hpp>

#include "kiss_icp/pipeline/KissICP.hpp"

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_srvs/srv/empty.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

namespace dani_kiss_icp {

namespace {

Sophus::SE3d ToSophus(const geometry_msgs::msg::Transform &t) {
  const Eigen::Quaterniond q(t.rotation.w, t.rotation.x, t.rotation.y, t.rotation.z);
  const Eigen::Vector3d p(t.translation.x, t.translation.y, t.translation.z);
  return Sophus::SE3d(q.normalized(), p);
}

geometry_msgs::msg::Transform ToTransform(const Sophus::SE3d &T) {
  geometry_msgs::msg::Transform t;
  const Eigen::Quaterniond q = T.unit_quaternion();
  t.translation.x = T.translation().x();
  t.translation.y = T.translation().y();
  t.translation.z = T.translation().z();
  t.rotation.x = q.x();
  t.rotation.y = q.y();
  t.rotation.z = q.z();
  t.rotation.w = q.w();
  return t;
}

double Seconds(const builtin_interfaces::msg::Time &t) { return t.sec + 1e-9 * t.nanosec; }

}  // namespace

class KissIcp2dNode : public rclcpp::Node {
 public:
  KissIcp2dNode() : rclcpp::Node("kiss_icp_node") {
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "kiss_odom");
    publish_odom_tf_ = declare_parameter<bool>("publish_odom_tf", false);
    position_covariance_ = declare_parameter<double>("position_covariance", 0.1);
    orientation_covariance_ = declare_parameter<double>("orientation_covariance", 0.1);

    // Defaults for an indoor 2D scan, as in ENEL-SINDy tools/kiss2d_synthetic_check.py.
    kiss_icp::pipeline::KISSConfig config;
    config.max_range = declare_parameter<double>("data.max_range", 20.0);
    config.min_range = declare_parameter<double>("data.min_range", 0.10);
    config.deskew = declare_parameter<bool>("data.deskew", false);
    config.voxel_size = declare_parameter<double>("mapping.voxel_size", 0.05);
    config.max_points_per_voxel =
        static_cast<int>(declare_parameter<int>("mapping.max_points_per_voxel", 20));
    config.initial_threshold = declare_parameter<double>("adaptive_threshold.initial_threshold", 2.0);
    config.min_motion_th = declare_parameter<double>("adaptive_threshold.min_motion_th", 0.1);
    config.max_num_iterations =
        static_cast<int>(declare_parameter<int>("registration.max_num_iterations", 500));
    config.convergence_criterion =
        declare_parameter<double>("registration.convergence_criterion", 0.0001);
    config.max_num_threads = static_cast<int>(declare_parameter<int>("registration.max_num_threads", 0));
    if (config.max_range < config.min_range) {
      RCLCPP_WARN(get_logger(), "data.max_range < data.min_range, setting min_range to 0");
      config.min_range = 0.0;
    }
    config_ = config;
    kiss_icp_ = std::make_unique<kiss_icp::pipeline::KissICP>(config_);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "scan", rclcpp::SensorDataQoS(),
        std::bind(&KissIcp2dNode::OnScan, this, std::placeholders::_1));
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("kiss/odometry", rclcpp::QoS(10));
    reset_srv_ = create_service<std_srvs::srv::Empty>(
        "kiss/reset", [this](const std::shared_ptr<std_srvs::srv::Empty::Request>,
                             std::shared_ptr<std_srvs::srv::Empty::Response>) {
          kiss_icp_->Reset();
          last_stamp_ = -1.0;
          RCLCPP_INFO(get_logger(), "KISS-ICP map and pose reset");
        });

    RCLCPP_INFO(get_logger(),
                "KISS-ICP 2D: base_frame %s, odom_frame %s, range [%.2f, %.2f] m, voxel %.3f m, "
                "deskew %d, publish_odom_tf %d",
                base_frame_.c_str(), odom_frame_.c_str(), config_.min_range, config_.max_range,
                config_.voxel_size, config_.deskew, publish_odom_tf_);
  }

 private:
  void OnScan(const sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {
    std::vector<Eigen::Vector3d> points;
    std::vector<double> timestamps;
    points.reserve(msg->ranges.size());
    const bool use_time = config_.deskew && msg->time_increment > 0.0f;
    const double r_min = std::max<double>(msg->range_min, config_.min_range);
    const double r_max = std::min<double>(msg->range_max > 0 ? msg->range_max : config_.max_range,
                                          config_.max_range);
    for (size_t i = 0; i < msg->ranges.size(); ++i) {
      const double r = msg->ranges[i];
      if (!std::isfinite(r) || r <= r_min || r >= r_max) continue;
      const double a = msg->angle_min + static_cast<double>(i) * msg->angle_increment;
      points.emplace_back(r * std::cos(a), r * std::sin(a), 0.0);
      if (use_time) timestamps.push_back(static_cast<double>(i) * msg->time_increment);
    }
    if (points.size() < 30) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "Scan with only %zu valid points, skipped", points.size());
      return;
    }

    kiss_icp_->RegisterFrame(points, timestamps);
    const Sophus::SE3d pose_lidar = kiss_icp_->pose();
    const Sophus::SE3d delta_lidar = kiss_icp_->delta();

    // LiDAR-centred estimate -> base_frame, with the static mounting transform.
    const std::string &scan_frame = msg->header.frame_id;
    const bool egocentric = base_frame_.empty() || base_frame_ == scan_frame;
    const std::string &moving_frame = egocentric ? scan_frame : base_frame_;
    Sophus::SE3d pose = pose_lidar;
    Sophus::SE3d delta = delta_lidar;
    if (!egocentric) {
      if (!have_mount_) {
        try {
          mount_ = ToSophus(
              tf_buffer_->lookupTransform(base_frame_, scan_frame, tf2::TimePointZero).transform);
          have_mount_ = true;
          RCLCPP_INFO(get_logger(), "Using TF %s -> %s for the LiDAR mounting", base_frame_.c_str(),
                      scan_frame.c_str());
        } catch (const tf2::TransformException &ex) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                               "No TF %s -> %s yet (%s); publishing in the LiDAR frame",
                               base_frame_.c_str(), scan_frame.c_str(), ex.what());
        }
      }
      if (have_mount_) {
        pose = mount_ * pose_lidar * mount_.inverse();
        delta = mount_ * delta_lidar * mount_.inverse();
      }
    }
    const std::string &child = (egocentric || have_mount_) ? moving_frame : scan_frame;

    const double t = Seconds(msg->header.stamp);
    const double dt = last_stamp_ > 0.0 ? t - last_stamp_ : 0.0;
    last_stamp_ = t;

    if (publish_odom_tf_) {
      geometry_msgs::msg::TransformStamped tf;
      tf.header.stamp = msg->header.stamp;
      tf.header.frame_id = odom_frame_;
      tf.child_frame_id = child;
      tf.transform = ToTransform(pose);
      tf_broadcaster_->sendTransform(tf);
    }

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = msg->header.stamp;
    odom.header.frame_id = odom_frame_;
    odom.child_frame_id = child;
    const geometry_msgs::msg::Transform tr = ToTransform(pose);
    odom.pose.pose.position.x = tr.translation.x;
    odom.pose.pose.position.y = tr.translation.y;
    odom.pose.pose.position.z = tr.translation.z;
    odom.pose.pose.orientation = tr.rotation;
    for (int i : {0, 7, 14}) odom.pose.covariance[i] = position_covariance_;
    for (int i : {21, 28, 35}) odom.pose.covariance[i] = orientation_covariance_;
    if (dt > 0.0 && dt < 1.0) {
      const Eigen::Matrix<double, 6, 1> xi = delta.log() / dt;  // [v; w] in the body frame
      odom.twist.twist.linear.x = xi[0];
      odom.twist.twist.linear.y = xi[1];
      odom.twist.twist.linear.z = xi[2];
      odom.twist.twist.angular.x = xi[3];
      odom.twist.twist.angular.y = xi[4];
      odom.twist.twist.angular.z = xi[5];
    }
    odom_pub_->publish(odom);
  }

  std::string base_frame_, odom_frame_;
  bool publish_odom_tf_{false};
  double position_covariance_{0.1}, orientation_covariance_{0.1};
  kiss_icp::pipeline::KISSConfig config_;
  std::unique_ptr<kiss_icp::pipeline::KissICP> kiss_icp_;

  bool have_mount_{false};
  Sophus::SE3d mount_;
  double last_stamp_{-1.0};

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr reset_srv_;
};

}  // namespace dani_kiss_icp

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<dani_kiss_icp::KissIcp2dNode>());
  rclcpp::shutdown();
  return 0;
}
