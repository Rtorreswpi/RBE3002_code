#!/usr/bin/env python3

from __future__ import annotations
import math
import rospy
from nav_msgs.srv import GetPlan, GetMap
from nav_msgs.msg import GridCells, OccupancyGrid, Path, Odometry
from geometry_msgs.msg import Point, Pose, PoseStamped, Twist,Vector3, PoseWithCovarianceStamped
from tf.transformations import euler_from_quaternion
from std_srvs.srv import Empty


class Localize:
    def __init__(self):
        # gather amcl locolization estimation
        rospy.init_node("Localize")
        self.amcl_pose = -1
        self.amcl_covariance = -1
        self.confident_x = -1
        self.confident_y = -1
        self.confident_theta = -1
        self.loco = rospy.Subscriber("/amcl_pose", PoseWithCovarianceStamped, self.get_amcl)
        self.pub = rospy.Publisher('/cmd_vel',Twist,queue_size=10)

    def get_amcl(self, guess: PoseWithCovarianceStamped):
        self.amcl_pose = guess.pose.pose
        self.amcl_covariance = guess.pose.covariance
        self.confident_x = guess.pose.covariance[0]
        self.confident_y = guess.pose.covariance[7]
        self.confident_theta = guess.pose.covariance[35]

    def send_speed(self, linear_speed: float, angular_speed: float):
            """
            Sends the speeds to the motors.
            :param linear_speed  [float] [m/s]   The forward linear speed.
            :param angular_speed [float] [rad/s] The angular speed for rotating around the body center.
            """
            ### Make a new Twist message
            twist = Twist(linear=Vector3(x=linear_speed),angular=Vector3(z=angular_speed))
            ### Publish the message
            self.pub.publish(twist)

    def find_Pose(self):
        gloco = rospy.ServiceProxy("/global_localization", Empty)
        nmUpdate = rospy.ServiceProxy("/request_nomotion_update",Empty)
        gloco()
        print("global localization complete")
        #rospy.sleep(1)
        while ((self.confident_x >= 0.02 or self.confident_x < 0) or (self.confident_y >= 0.02 or self.confident_y < 0) or (self.confident_theta >= 0.075 or self.confident_theta < 0) or (not rospy.is_shutdown())):
            nmUpdate()
            #print("updating")
            #self.send_speed(0,0.2)
            #print("localizing...")

        self.send_speed(0,0)
        print(self.confident_x , " " , self.confident_y , " " ,self.confident_theta)
        print("Localized!")
        
    def run(self):
        self.find_Pose()
        rospy.spin()

if __name__ == '__main__':
    Localize().run()

