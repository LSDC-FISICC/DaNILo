#include <ros/ros.h>
#include <tf/transform_broadcaster.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/Twist.h>

#include <Eigen/Dense>

class OdomRover
{
  public:
    OdomRover();

  private:
    void wheelVelocitiesCallback(const geometry_msgs::Twist::ConstPtr& velocities);

    ros::NodeHandle nh_;

    ros::Subscriber wheel_velocities_sub_;  // Suscriptor al tópico 'wheel_velocities'
    ros::Publisher odom_pub;

    double x = 0.0;
    double y = 0.0;
    double th = 0.0;

    tf::TransformBroadcaster odom_broadcaster;

    ros::Time current_time = ros::Time::now();
    ros::Time last_time = ros::Time::now();

    //
    Eigen::Matrix3d sigma_p = 0.01*Eigen::Matrix3d::Identity();

    
};

OdomRover::OdomRover()
{
    // Suscriptor al tópico 'wheel_velocities' que es de tipo geometry_msgs/Twist
    wheel_velocities_sub_ = nh_.subscribe<geometry_msgs::Twist>("wheel_velocities", 10, &OdomRover::wheelVelocitiesCallback, this);
    odom_pub = nh_.advertise<nav_msgs::Odometry>("odom", 50);
}



void OdomRover::wheelVelocitiesCallback(const geometry_msgs::Twist::ConstPtr& velocities)
{


    // Tomamos las velocidades lineales y angulares del mensaje recibido
    double vx = velocities->linear.x;   // Velocidad lineal en el eje x (m/s)
    double vy = velocities->linear.y;   // Velocidad lineal en el eje y (m/s)
    double vth = velocities->angular.z; // Velocidad angular (rad/s)

    current_time = ros::Time::now();

    // Calcular la odometría típica dada las velocidades del robot
    double dt = (current_time - last_time).toSec();
    double delta_x = (vx * cos(th) - vy * sin(th)) * dt;
    double delta_y = (vx * sin(th) + vy * cos(th)) * dt;
    double delta_th = vth * dt;

    x += delta_x;
    y += delta_y;
    th += delta_th;

    //covar
    double r = 0.05; // Radio de la rueda en metros
    double b = 0.19; // Distancia entre ruedas en metros

    double ang_z = velocities->angular.z;

    double vel_r = vx / r + ang_z * b / r; //velocidades angulares
    double vel_l = vx / r - ang_z * b / r;

    double k = 0.01;
    double s_r = vel_r*r*dt;
    double s_l = vel_l*r*dt;
    double s = (s_r+s_l)/2;
    double path_th = (s_r-s_l)/b;

    double sigma_r =  k * fabs(s_r);
    double sigma_l =  k * fabs(s_l);

    Eigen::Matrix2d sigma_delta;
    Eigen::Matrix3d f_p;
    Eigen::MatrixXd f_delta(3, 2);

    sigma_delta <<  sigma_r, 0,
                          0, sigma_l;

    
    f_p <<  1, 0, -s*sin(th+path_th/2),
            0, 1, -s*cos(th+path_th/2),
            0, 0, 1;

    f_delta <<  cos(th+path_th/2)/2 - s*sin(th+path_th/2)/(2*b), cos(th+path_th/2)/2 + s*sin(th+path_th/2)/(2*b),
                sin(th+path_th/2)/2 + s*cos(th+path_th/2)/(2*b), sin(th+path_th/2)/2 - s*cos(th+path_th/2)/(2*b),
                1/b, -1/b;

    sigma_p =  f_p * sigma_p * f_p.transpose() + f_delta * sigma_delta * f_delta.transpose();

    // Crear un cuaternión a partir de la orientación (yaw)
    geometry_msgs::Quaternion odom_quat = tf::createQuaternionMsgFromYaw(th);

    // Publicar la transformación en TF
    geometry_msgs::TransformStamped odom_trans;
    odom_trans.header.stamp = current_time;
    odom_trans.header.frame_id = "odom";
    odom_trans.child_frame_id = "base_link";

    odom_trans.transform.translation.x = x;
    odom_trans.transform.translation.y = y;
    odom_trans.transform.translation.z = 0.0;
    odom_trans.transform.rotation = odom_quat;

    // Enviar la transformación
    odom_broadcaster.sendTransform(odom_trans);

    // Publicar el mensaje de odometría
    nav_msgs::Odometry odom;
    odom.header.stamp = current_time;
    odom.header.frame_id = "odom";

    // Establecer la posición
    odom.pose.pose.position.x = x;
    odom.pose.pose.position.y = y;
    odom.pose.pose.position.z = 0.0;
    odom.pose.pose.orientation = odom_quat;

    // Establecer la velocidad
    odom.child_frame_id = "base_link";
    odom.twist.twist.linear.x = vx;
    odom.twist.twist.linear.y = vy;
    odom.twist.twist.angular.z = vth;

    odom.pose.covariance = {sigma_p (0,0), sigma_p (0,1), 0, 0, 0, sigma_p (0,2),
                            sigma_p (1,0), sigma_p (1,1), 0, 0, 0, sigma_p (1,2),
                                        0,             0, 1, 0, 0,             0,
                                        0,             0, 0, 1, 0,             0,
                                        0,             0, 0, 0, 1,             0,
                            sigma_p (2,0), sigma_p (2,1), 0, 0, 0, sigma_p (2,2)};


    // Publicar el mensaje
    odom_pub.publish(odom);

    last_time = current_time;
    
   
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "odometry_publisher");

    ROS_INFO_STREAM("DaNI Odometry Initialized...");
    OdomRover odom_rover;

    ros::spin();
}
