#!/usr/bin/env python3

from __future__ import annotations
import math
import rospy
from nav_msgs.srv import GetPlan, GetMap
from nav_msgs.msg import GridCells, OccupancyGrid, Path, Odometry
from geometry_msgs.msg import Point, Pose, PoseStamped, Twist,Vector3
from tf.transformations import euler_from_quaternion
from priority_queue import PriorityQueue
from tf import TransformListener

class PathHandler:


    
    def __init__(self):
        """
        Class constructor
        """
        ### REQUIRED CREDITPoseStamped
        ## Initialize the node and call it "path_handler"
        rospy.init_node("path_handler")

        self.Papub = rospy.ServiceProxy('/path_make/make_plan', GetPlan)

        
        #pose estimation subscriber
        self.Pesub = rospy.Subscriber('/odom',Odometry, self.storeSPose)
        # #Goal position subscriber
        # self.Gsub = rospy.Subscriber('/move_base_simple/goal', PoseStamped,self.pose2path)
        #Goal(centroid) subscriber
        self.PaSub = rospy.Subscriber('/move_base_simple/goal', PoseStamped,self.pose2path)
        #Path Goals Publisher
        self.Gpub = rospy.Publisher('/step_goal', PoseStamped,queue_size=10)
        self.finishedPub =rospy.Publisher('/finish',Point,queue_size=10)
        self.updatePub = rospy.Publisher('/travelPoint',PoseStamped,queue_size=10)
        self.transformListener = TransformListener()
        
        #Made Path Subscriber
        # self.fpsub= rospy.Subscriber('/path/path_go',Path,self.path2Bot)
        rospy.sleep(1.0)
        rospy.loginfo("Path handler node ready")

    def storeSPose(self,Spose:Odometry):
        """
        holds an Estimated Pose(current/starting pose)
        :param spose PoseStamped 
        """
        transformPose = PoseStamped()
        
        transformPose.pose = Spose.pose.pose
        transformPose.header = Spose.header
        transformPose.header.stamp = rospy.Time(0)
        transformPose.header.frame_id = "odom"

        try:
            self.transformListener.waitForTransform("/map", "/odom", rospy.Time(0), rospy.Duration(0.1))
            transformPose = self.transformListener.transformPose("/map", transformPose)
            self.px = transformPose.pose.position.x
            self.py = transformPose.pose.position.y
            self.curr_ori = transformPose.pose.orientation
            self.EstPose=PoseStamped(transformPose.header,Pose(Point(self.px,self.py,0),self.curr_ori))
        except Exception as e:
            rospy.loginfo("Transform failed in Path_Handler")
            rospy.loginfo(e)

    
    def pose2path(self,Epose:PoseStamped):
        """
        gives the lab 3 node 2 points to calculate a path
        :param Epose PoseStamped 
        """
        print("path making")

        start=self.EstPose
        goal=Epose
        print("pose2path goal position insert for plan path: ",goal)
        #path Service Proxy
        path=self.Papub(start,goal,0.1).plan
        print("got path")
        # path=PathPlanner.plan_path(self,poses)
        self.path2Bot(path)
        print("sent path")


    def path2Bot(self,path:Path):
        """
        gives the lab2 node a path calculated using the lab 3 node
        :param startpose PoseStamped /path_make/make_plan
        :param endpose PoseStamped 
        """
        targetpose=Pose()
        currentpoint=[]
        print(type(path))
        for a in path.poses:
            # print(type(a))
            target_pose=a
            print("not there yet")
            # target_pose.pose.orientation=self.curr_ori
            
            # while(not(abs(self.EstPose.pose.position.x - target_pose.pose.position.x) < 0.5 and abs(self.EstPose.pose.position.y -target_pose.pose.position.y) < 0.5)):
            
            target_pose.pose.orientation=self.curr_ori
            print(target_pose.pose.orientation)
            self.Gpub.publish(target_pose)
            print("adjusting orientation")
            while((abs(target_pose.pose.position.x - self.px) > 0.07) or (abs(target_pose.pose.position.y - self.py) > 0.07)):
                pass 
            
        
        self.finishedPub.publish(Point(target_pose.pose.position.x,target_pose.pose.position.y,0))

        
        
        print("finished")

            
            
            

        
 
    
    def run(self):
        """
        Runs the node until Ctrl-C is pressed.
        """
        rospy.spin()


        
if __name__ == '__main__':
    PathHandler().run()
