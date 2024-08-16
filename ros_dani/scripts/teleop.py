#!/usr/bin/env python
# license removed for brevity
import rospy
from std_msgs.msg import String
from geometry_msgs.msg import Twist
import serial

r = 0.05 #0.05
b = 1 #0.19


def listener():

    # In ROS, nodes are uniquely named. If two nodes with the same
    # name are launched, the previous one is kicked off. The
    # anonymous=True flag means that rospy will choose a unique
    # name for our 'listener' node so that multiple listeners can
    # run simultaneously.
    
    rospy.init_node('listener', anonymous=True)

    rospy.Subscriber("/cmd_vel", Twist, chatter_callback)

    # spin() simply keeps python from exiting until this node is stopped
    rospy.spin()



def chatter_callback(message):
    #rospy.loginfo(rospy.get_caller_id()+"I heard %s", message.data)
    print(message)
    vel_x = message.linear.x
    ang = message.angular.z

    vel_r = vel_x/r + ang*b/r
    vel_l = vel_x/r - ang*b/r

    
    puerto.write(("RM/"+str(vel_r)+"/"+str(vel_l)+"/\r").encode("ASCII"))
    print("RM/"+str(vel_r)+"/"+str(vel_l)+"/\r")

if __name__ == '__main__':
    puerto = serial.Serial("/dev/ttyUSB0",115200)
    listener()