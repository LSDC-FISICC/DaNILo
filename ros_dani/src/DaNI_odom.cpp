#include <ros/ros.h>
#include <tf/transform_broadcaster.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/Twist.h>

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
