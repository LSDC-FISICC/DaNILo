// DaNI wheel odometry, ROS 2 Foxy port of DaNI_odom.cpp (ROS 1).
//
//   sub  wheel_velocities  geometry_msgs/Twist   body velocity from the encoders (dani_serial.py)
//   pub  odom              nav_msgs/Odometry     pose + covariance, twist as received
//   tf   odom -> base_link                       (publish_tf, default true)
//
// Same integration and covariance propagation as the ROS 1 node; r and b are now parameters
// (wheel_radius 0.05 m, half_track 0.19 m, the values that were hard-coded). The first message
// only initialises the clock (before, dt ran from the node start).

#include <cmath>
#include <memory>
#include <string>

#include <Eigen/Dense>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.h>

class OdomRover : public rclcpp::Node {
 public:
  OdomRover() : rclcpp::Node("odometry") {
    r_ = declare_parameter<double>("wheel_radius", 0.05);
    b_ = declare_parameter<double>("half_track", 0.19);
    k_ = declare_parameter<double>("slip_k", 0.01);
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    publish_tf_ = declare_parameter<bool>("publish_tf", true);

    sigma_p_ = 0.01 * Eigen::Matrix3d::Identity();
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", 50);
    vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        "wheel_velocities", 10,
        std::bind(&OdomRover::wheelVelocitiesCallback, this, std::placeholders::_1));
    RCLCPP_INFO(get_logger(), "DaNI Odometry Initialized (r = %.3f m, b = %.3f m)", r_, b_);
  }

 private:
  void wheelVelocitiesCallback(const geometry_msgs::msg::Twist::SharedPtr velocities) {
    const double vx = velocities->linear.x;    // m/s
    const double vy = velocities->linear.y;    // m/s
    const double vth = velocities->angular.z;  // rad/s

    const rclcpp::Time current_time = now();
    if (!initialized_) {
      last_time_ = current_time;
      initialized_ = true;
    }
    const double dt = (current_time - last_time_).seconds();

    // Integración de la odometría
    const double delta_x = (vx * std::cos(th_) - vy * std::sin(th_)) * dt;
    const double delta_y = (vx * std::sin(th_) + vy * std::cos(th_)) * dt;
    const double delta_th = vth * dt;
    x_ += delta_x;
    y_ += delta_y;
    th_ += delta_th;

    // Covarianza (mismo modelo que el nodo de ROS 1)
    const double vel_r = vx / r_ + vth * b_ / r_;  // velocidades angulares de rueda
    const double vel_l = vx / r_ - vth * b_ / r_;
    const double s_r = vel_r * r_ * dt;
    const double s_l = vel_l * r_ * dt;
    const double s = (s_r + s_l) / 2;
    const double path_th = (s_r - s_l) / b_;
    const double sigma_r = k_ * std::fabs(s_r);
    const double sigma_l = k_ * std::fabs(s_l);

    Eigen::Matrix2d sigma_delta;
    Eigen::Matrix3d f_p;
    Eigen::Matrix<double, 3, 2> f_delta;
    sigma_delta << sigma_r, 0, 0, sigma_l;
    const double c = std::cos(th_ + path_th / 2);
    const double sn = std::sin(th_ + path_th / 2);
    f_p << 1, 0, -s * sn,
           0, 1, -s * c,
           0, 0, 1;
    f_delta << c / 2 - s * sn / (2 * b_), c / 2 + s * sn / (2 * b_),
               sn / 2 + s * c / (2 * b_), sn / 2 - s * c / (2 * b_),
               1 / b_, -1 / b_;
    sigma_p_ = f_p * sigma_p_ * f_p.transpose() + f_delta * sigma_delta * f_delta.transpose();

    // Cuaternión a partir del yaw
    geometry_msgs::msg::Quaternion q;
    q.x = 0.0;
    q.y = 0.0;
    q.z = std::sin(th_ / 2);
    q.w = std::cos(th_ / 2);

    if (publish_tf_) {
      geometry_msgs::msg::TransformStamped odom_trans;
      odom_trans.header.stamp = current_time;
      odom_trans.header.frame_id = odom_frame_;
      odom_trans.child_frame_id = base_frame_;
      odom_trans.transform.translation.x = x_;
      odom_trans.transform.translation.y = y_;
      odom_trans.transform.translation.z = 0.0;
      odom_trans.transform.rotation = q;
      tf_broadcaster_->sendTransform(odom_trans);
    }

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = current_time;
    odom.header.frame_id = odom_frame_;
    odom.child_frame_id = base_frame_;
    odom.pose.pose.position.x = x_;
    odom.pose.pose.position.y = y_;
    odom.pose.pose.position.z = 0.0;
    odom.pose.pose.orientation = q;
    odom.twist.twist.linear.x = vx;
    odom.twist.twist.linear.y = vy;
    odom.twist.twist.angular.z = vth;
    odom.pose.covariance = {sigma_p_(0, 0), sigma_p_(0, 1), 0, 0, 0, sigma_p_(0, 2),
                            sigma_p_(1, 0), sigma_p_(1, 1), 0, 0, 0, sigma_p_(1, 2),
                            0,              0,              1, 0, 0, 0,
                            0,              0,              0, 1, 0, 0,
                            0,              0,              0, 0, 1, 0,
                            sigma_p_(2, 0), sigma_p_(2, 1), 0, 0, 0, sigma_p_(2, 2)};
    odom_pub_->publish(odom);

    last_time_ = current_time;
  }

  double r_{0.05}, b_{0.19}, k_{0.01};
  std::string odom_frame_, base_frame_;
  bool publish_tf_{true};
  double x_{0.0}, y_{0.0}, th_{0.0};
  bool initialized_{false};
  rclcpp::Time last_time_;
  Eigen::Matrix3d sigma_p_;

  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr vel_sub_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OdomRover>());
  rclcpp::shutdown();
  return 0;
}
