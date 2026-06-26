#!/usr/bin/env python3

import rospy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import Twist, Vector3
from tf.transformations import euler_from_quaternion
import math
from sensor_msgs.msg import LaserScan
from tf import TransformListener


class Lab2:

    def __init__(self):
        """
        Class constructor
        """
        self.px=0.0
        self.py=0.0
        self.pth=0.0

        self.turtle_linear_speed = 0.0
        self.turtle_angular_speed = 0.0

        self.pointVals = [0.0,0.0]

        turtlebot3_model = rospy.get_param("model","burger")
        ### REQUIRED CREDIT
        ### Initialize node, name it 'lab2'
        rospy.init_node('lab2')
        ### Tell ROS that this node publishes Twist messages on the '/cmd_vel' topic
        self.pub= rospy.Publisher('/cmd_vel',Twist,queue_size=10)
        ### Tell ROS that this node subscribes to Odometry messages on the '/odom' topic
        ### When a message is received, call self.update_odometry
        self.sub=rospy.Subscriber('/odom',Odometry,self.update_odometry)
        ### Tell ROS that this node subscribes to PoseStamped messages on the '/move_base_simple/goal' topic
        ### When a message is received, call self.go_to
        # self.movesub=rospy.Subscriber('/move_base_simple/goal',PoseStamped,self.go_to)
        self.movesub=rospy.Subscriber('/step_goal',PoseStamped,self.go_to)
        #pass # delete this when you implement your code

        self.pubPointToTravel=rospy.Publisher('/travelPoint',PoseStamped, queue_size=10)

        ### Subscribe directly to the raw LiDAR output
        ### Done through LaserScan messages on the '/scan' topic
        ### When a message is received, call self.wall_spring
        self.scanSub=rospy.Subscriber('/scan', LaserScan, self.wall_spring, queue_size=10)

        ### Subscribe to the Twist messages on the '/cmd_vel' topic
        ### To be used for the wall_spring method
        self.twistSub=rospy.Subscriber('/cmd_vel', Twist, self.updateVelData, queue_size=10)

        #self.subCurrPoint = rospy.Subscriber('/step_goal',PoseStamped,self.currPoint, queue_size=10)


        self.transformListener = TransformListener()





    def send_speed(self, linear_speed: float, angular_speed: float):
        """
        Sends the speeds to the motors.
        :param linear_speed  [float] [m/s]   The forward linear speed.
        :param angular_speed [float] [rad/s] The angular speed for rotating around the body center.
        """
        ### REQUIRED CREDIT
        ### Make a new Twist message
        twist = Twist(linear=Vector3(x=linear_speed),angular=Vector3(z=angular_speed))
        ### Publish the message
        self.pub.publish(twist)    

    def drive(self, trip: float, linear_speed: float):
        """
        Drives the robot in a straight line.
        :param trip     [float] [m]   The distance to cover.
        :param linear_speed [float] [m/s] The forward linear speed.
        """
        ### REQUIRED CREDIT
        dist2start = 0
        startPx = self.px
        startPy = self.py
        
        ### REQUIRED CREDIT
        while dist2start-trip <= 0.03:
            self.send_speed(linear_speed,0.0)
            rospy.sleep(0.05)
            dist2start=(((self.px - startPx)**2)+((self.py - startPy)**2))**(1/2)
        else:
            self.send_speed(0.0,0.0)
       # print(str(self.px) +" " +str(self.py))
       # print(dist)
       # print(distance-dist)
            
        
            
            
            
        #pass # delete this when you implement your code



    def rotate(self, angle: float, aspeed: float):
        """
        Rotates the robot around the body center by the given angle.
        :param angle         [float] [rad]   The distance to cover.
        :param angular_speed [float] [rad/s] The angular speed.
        """
        ### REQUIRED CREDIT
        # print(angle)
        if angle>=self.pth:
            #print("pos")
            while(angle-self.pth>0.05):
                
                self.send_speed(0,aspeed)
            else:
                self.send_speed(0.0,0.0)
        else :
            # print("neg")
            while(angle-self.pth<-0.05):
                
                self.send_speed(0,-aspeed)
            else:
                self.send_speed(0.0,0.0)
        #print(self.pth)   



    def go_to(self, msg: PoseStamped):
        """
        Calls rotate(), drive(), and rotate() to attain a given pose.
        This method is a callback bound to a Subscriber.
        :param msg [PoseStamped] The target pose.
        """
        ### REQUIRED CREDIT
        #getting pose from message
        posex=msg.pose.position.x
        posey=msg.pose.position.y
        print("move started")
        quat_final = msg.pose.orientation
        quat_list = [quat_final.x , quat_final.y , quat_final.z , quat_final.w]
        (roll,pitch,yaw ) = euler_from_quaternion(quat_list)
        poseof=yaw

        print("Publishing travel point: ",msg)
        self.pubPointToTravel.publish(msg)
        
        ang_change= math.atan2(posey-self.py,posex-self.px)
        dist_trav=(((posex-self.px)**2)+(posey-self.py)**2)**(1/2)
        self.rotate(ang_change,0.34)
        self.drive(dist_trav,0.07)

        pass # delete this when you implement your code



    def update_odometry(self, msg: Odometry):
        """
        Updates the current pose of the robot.
        This method is a callback bound to a Subscriber.
        :param msg [Odometry] The current odometry information.
        """
        ### REQUIRED CREDIT
        # self.px = msg.pose.pose.position.x
        # self.py = msg.pose.pose.position.y
        # quat_orig = msg.pose.pose.orientation




        transformPose = PoseStamped()

        transformPose.pose = msg.pose.pose
        transformPose.header = msg.header
        transformPose.header.stamp = rospy.Time(0)
        transformPose.header.frame_id = "odom"

        try:
            self.transformListener.waitForTransform("/map", "/odom", rospy.Time(0), rospy.Duration(0.1))

            transformPose = self.transformListener.transformPose("/map", transformPose)

            self.px = transformPose.pose.position.x
            self.py = transformPose.pose.position.y
            quat_orig = transformPose.pose.orientation
            quat_list = [quat_orig.x , quat_orig.y , quat_orig.z , quat_orig.w]
            (roll,pitch,yaw ) = euler_from_quaternion(quat_list)
            self.pth = yaw
        except:
            rospy.loginfo("Transform failed")




    def smooth_drive(self, trip: float, linear_speed: float):
        """
        Drives the robot in a straight line by changing the actual speed smoothly.
        :param trip     [float] [m]   The distance to cover.
        :param linear_speed [float] [m/s] The maximum forward linear speed.
        """
        ### EXTRA CREDIT
        dist2start = 0
        startPx = self.px
        startPy = self.py
        
        ### REQUIRED CREDIT
        while dist2start-trip <= 0.01:
            if trip-dist2start>=trip/2:
                outSpeed = linear_speed*(abs((1.45*math.e**((dist2start-(trip-dist2start))))/(math.e**(dist2start-(trip-dist2start))+1))+0.001)
            else:
                outSpeed = linear_speed*((abs((1.45*math.e**(((trip-dist2start)-dist2start)))/(math.e**((trip-dist2start)-dist2start)+1)))+0.001)

            #outSpeed = linear_speed*((abs((math.e**((dist2start-(trip-dist2start))))/(math.e**(dist2start-(trip-dist2start))+1))*abs((math.e**(((trip-dist2start)-dist2start)))/(math.e**((trip-dist2start)-dist2start)+1)))+0.01)
            
            if(outSpeed > linear_speed):
                outSpeed = linear_speed
            # print(outSpeed)
            self.send_speed(outSpeed,0.0)
            rospy.sleep(0.05)
            dist2start=(((self.px - startPx)**2)+((self.py - startPy)**2))**(1/2)
        else:
            self.send_speed(0.0,0.0)

    def updateVelData(self, msg: Twist):
        self.turtle_linear_speed = msg.linear.x
        self.turtle_angular_speed = msg.angular.z
        pass

    def currPoint(self, msg: PoseStamped):
        posex=msg.pose.position.x
        posey=msg.pose.position.y

        ang_change= math.atan2(posey-self.py,posex-self.px)
        dist_trav=(((posex-self.px)**2)+(posey-self.py)**2)**(1/2)

        self.pointVals = [ang_change, dist_trav]

    def wall_spring(self, msg: LaserScan):
        # Fs = -k*x
        # Fs: spring force | Output difference in velocity
        # k: spring constant | How much do we want this to affect velocity
        # x: spring stretch or compression | distance from wall, lets only consider compression
        # For our purposes, lets consider the function as velocity = k*frontDist


        k = 0.2 # Linear spring constant
        r = 0.0 # Rotational spring constant

        sideCheckDist = 0.1 # Distance to check for walls at the sides
        frontCheckDist = 0.05 # Distance to check for walls in front

        maxLinearSpeed = 0.08 # Maximum linear speed
        maxAngularSpeed = 0.5 # Maximum angular speed
        


        # Scan returns 0.0 if the distance is farther than what's measurable
        # Or if it's within about 0.1m of an object

        frontLeftDist = msg.ranges[40]
        leftTiltDist = msg.ranges[75]
        frontRightDist = msg.ranges[320]
        rightTiltDist = msg.ranges[285]
        backDist = msg.ranges[180]


        # print("Distance on front or 0 degrees ", msg.ranges[0])

        # print("Distance on left or 90 degrees ", msg.ranges[90])

        # print("Distance on back or 180 degrees ", msg.ranges[180])

        # print("Distance on right or 270 degrees ", msg.ranges[270])



        #Slow down or reverse if turtle is too close to a wall directly in front
        #Changes based on current turtle speed
        if(frontLeftDist < frontCheckDist or frontRightDist < frontCheckDist): 
            linear_speed = self.turtle_linear_speed - k*(((frontLeftDist + frontRightDist)/2)**-1)
            if(linear_speed > maxLinearSpeed):
                linear_speed = maxLinearSpeed
            elif(linear_speed < -maxLinearSpeed):
                linear_speed = -maxLinearSpeed
                
        elif(backDist < frontCheckDist):
            linear_speed = k*(backDist**-1)
        
        elif(self.pointVals[0] == 0):
            linear_speed = 0.0

        else:
            linear_speed = self.drive(self.pointVals[0],0.35) #TODO change this to instead return to pathing speed
            #linear_speed = self.turtle_linear_speed #This should work to switch to an externally set speed

        

        #Change turning direction based on pathing
        if(frontLeftDist < sideCheckDist or frontRightDist < sideCheckDist or leftTiltDist < sideCheckDist or rightTiltDist < sideCheckDist):
            angular_speed = self.turtle_angular_speed + r*((frontLeftDist - frontRightDist) + r*(leftTiltDist - rightTiltDist)) #This is correct, Considering turning left is positive
            if(angular_speed > maxAngularSpeed):
                angular_speed = maxAngularSpeed
            elif(angular_speed < -maxAngularSpeed):
                angular_speed = -maxAngularSpeed

        elif(self.pointVals[1] == 0):
            angular_speed = 0.0
        else:
            angular_speed = self.rotate(self.pointVals[1],0.4)# Stop turning if nothing detected, TODO this should instead be set to take pathing angular_speed

        twist = Twist(linear=Vector3(x=linear_speed),angular=Vector3(z=angular_speed))
        ### Publish the message
        self.pub.publish(twist)    

        pass


    def run(self):
        rospy.spin()

if __name__ == '__main__':
    Lab2().run()