#!/usr/bin/env python3

from __future__ import annotations
import math
import rospy
from nav_msgs.srv import GetPlan, GetMap
from nav_msgs.msg import GridCells, OccupancyGrid, Path, Odometry
from geometry_msgs.msg import Point, Pose, PoseStamped, Twist,Vector3
from tf.transformations import euler_from_quaternion
import numpy as np

class FrontierPlanner:

    def __init__(self):
        """
        Class constructor     
        """
        rospy.sleep(6.0)
        #ready to find frontier variable
        self.frontierFind=True
        self.odomupdated=False
        self.mapupdated=False
        self.initialPose=Pose()
        self.mapComplete=False

        self.travelPose=PoseStamped()
        ## Initialize the node and call it "frontier_planner"
        rospy.init_node("frontier_planner")
        
        #pose estimation subscriber
        self.PoseEstsub = rospy.Subscriber('/odom',Odometry, self.update_odometry)

        #update frontier subscriber
        self.PoseMapsub = rospy.Subscriber('/map',OccupancyGrid, self.update_map)

        #centroid Publisher
        self.pubCentroid=rospy.Publisher('/move_base_simple/goal', PoseStamped,queue_size=10)
        
        #Goal Publisher
        self.Gpub = rospy.Publisher('/step_goal', PoseStamped,queue_size=10)

        self.pubFrontier = rospy.Publisher('/path_planner/front', GridCells,queue_size=10)

        self.pubGoal = rospy.Publisher('/path_planner/Goal', GridCells,queue_size=10)

        self.subFixGoal= rospy.Subscriber('/path_planner/UpdatedGoal', GridCells, self.update_goal)
        self.subFixGoalTestPub= rospy.Subscriber('/finish', Point, self.finishGoal)
        self.subCurrTravelPoint = rospy.Subscriber('/step_goal',PoseStamped, self.updatePose)
        
        

        rospy.sleep(1.0)
        rospy.loginfo("frontier planner node ready")
    

    def updatePose(self, pose):
        self.travelPose = pose

    def finishGoal(self,point:Point):
        if not(self.mapComplete):
            self.frontierFind=True
        else:
            print("Chillin")
        

    def update_odometry(self, msg: Odometry):
        """
        Updates the current pose of the robot.
        This method is a callback bound to a Subscriber.
        :param msg [Odometry] The current odometry information.
        """
        
        self.odomread=msg
        self.px = msg.pose.pose.position.x
        self.py = msg.pose.pose.position.y
        self.orientation = msg.pose.pose.orientation
        header=msg.header
        self.EstPose=PoseStamped(header,Pose(Point(self.px,self.py,0),self.orientation))

        if(self.initialPose == Pose()):
            self.initialPose = self.EstPose

        self.odomupdated=True
        # if self.frontierFind==True:
        #     self.start_frontier_find()
        
    def update_map(self,mapdata:OccupancyGrid):
        self.mapdata=mapdata
        self.mapupdated=True
        if self.frontierFind==True:
            self.start_frontier_find()

    def start_frontier_find(self):
        if self.odomupdated and self.mapupdated:
            self.frontierFind=False
            print("finding frontier")
            self.findFrontier(self.mapdata,self.odomread)
            

    @staticmethod
    def grid_to_index(mapdata: OccupancyGrid, p: tuple[int, int]) -> int:
        """
        Returns the index corresponding to the given (x,y) coordinates in the occupancy grid.
        :param p [(int, int)] The cell coordinate.
        :return  [int] The index.
        """

        #collect map grid size
        x = mapdata.info.width

        index = x*p[1] + p[0]  # find the row then the position in the row
        return int(index)
    
    @staticmethod
    def world_to_grid(mapdata: OccupancyGrid, wp: Point) -> tuple[int, int]:
        """
        Transforms a world coordinate into a cell coordinate in the occupancy grid.
        :param mapdata [OccupancyGrid] The map information.
        :param wp      [Point]         The world coordinate.
        :return        [(int,int)]     The cell position aons a tuple.
        """

        origin = mapdata.info.origin #bottom left in world coord
        res = mapdata.info.resolution #map resolution

        originX = origin.position.x 
        originY = origin.position.y

        cellx = (wp[0]-originX)//res
        celly = (wp[1]-originY)//res
        return (cellx, celly)
    @staticmethod
    def grid_to_world(mapdata: OccupancyGrid, p: tuple[int, int]) -> Point:
        """
        Transforms a cell coordinate in the occupancy grid into a world coordinate.
        :param mapdata [OccupancyGrid] The map information.
        :param p [(int, int)] The cell coordinate.
        :return        [Point]         The position in the world.
        """

        origin = mapdata.info.origin #bottom left in world coord
        res = mapdata.info.resolution #map resolution

        #world coord offsets
        originX = origin.position.x + res//2 
        originY = origin.position.y + res//2

        worldx = (int(p[0])*res)+originX
        worldy = (int(p[1])*res)+originY

        return Point(worldx, worldy,0)

    @staticmethod
    def neighbors_of_4(mapdata: OccupancyGrid, p: tuple[int, int]) -> list[tuple[int, int]]:
        """
        Returns the walkable 4-neighbors cells of (x,y) in the occupancy grid.
        :param mapdata [OccupancyGrid] The map information.
        :param p       [(int, int)]    The coordinate in the grid.
        :return        [[(int,int)]]   A list of walkable 4-neighbors.
        """

        neighbors = [(p[0]+1, p[1]), (p[0]-1, p[1]), (p[0], p[1]+1), (p[0], p[1]-1)]
        walk_neighbors = []
        for pt in neighbors:
            index = FrontierPlanner.grid_to_index(mapdata, pt)
            if not(pt[0] < 0 or pt[1] < 0 or pt[0] >= mapdata.info.width or pt[1] >= mapdata.info.height) and not mapdata.data[index]>0:
                walk_neighbors.append(pt) 
        return walk_neighbors
    @staticmethod
    def neighbors_of_8(mapdata: OccupancyGrid, p: tuple[int, int]) -> list[tuple[int, int]]:  
        """
        Returns the walkable 8-neighbors cells of (x,y) in the occupancy grid.
        :param mapdata [OccupancyGrid] The map information.
        :param p       [(int, int)]    The coordinate in the grid.
        :return        [[(int,int)]]   A list of walkable 8-neighbors.
        """

        x = p[0]
        y = p[1]
        neighbors = [(x+1, y), (x-1, y), (x, y+1), (x, y-1), (x-1, y+1), (x-1, y-1), (x+1, y+1), (x+1, y-1)]
        
        walk_neighbors = []
        for pt in neighbors:
            index = FrontierPlanner.grid_to_index(mapdata, pt)
            if not(pt[0] < 0 or pt[1] < 0 or pt[0] >= mapdata.info.width or pt[1] >= mapdata.info.height) and not mapdata.data[index]>0:
                walk_neighbors.append(pt) 

        return walk_neighbors
    
    def findFrontier(self, mapdata: OccupancyGrid, robotPose: Odometry):
        """
        Find all valid frontier squares in the map
        :param mapdata: OccupancyGrid
        :return: GridCells
        """
        #gets current position of the robot
        posex = robotPose.pose.pose.position.x
        posey = robotPose.pose.pose.position.y
        worldcord=[posex,posey]
        cord=self.world_to_grid(mapdata,worldcord)
        frontier=GridCells()
        #calculates neighbors
        neighbors=self.neighbors_of_4(mapdata,cord)
        frontier_points=[]
        neighbors.append(cord)
        print("Hi")
        for n in neighbors: #loops through current neighbors
            if mapdata.data[self.grid_to_index(mapdata,n)]==-1:#if spot is empty add it to the frontier we will explore
                point=[n[0],n[1]]
                frontier_points.append(point)
                
            else:# if current point is not a frontier
                waveneighbors=self.neighbors_of_4(mapdata,n)#calculates neighbors of current spot
                for aneighbor in waveneighbors:#goes through current point's neighbors
                    if aneighbor not in neighbors:# makes sure that we don't add an already seen spot to the neighbor list
                        neighbors.append(aneighbor)
        print("Else")
        #creates a GridCells with the frontier
        world_frontier_points=[]
        for n in frontier_points: #converts frontier points to world coordinates
            world_frontier_points.append(self.grid_to_world(mapdata,n))

        frontier=GridCells(mapdata.header,mapdata.info.resolution,mapdata.info.resolution,world_frontier_points)
        targetpoint=self.calculateCentroid(mapdata,frontier)#centroid to go to
        #define the point as a Pose Stamped
        targetpose=Pose()
        targetpose.position=targetpoint
        print("making service")
        target=PoseStamped(mapdata.header,targetpose)
        #uses service to define goal as centroid
        self.pubCentroid.publish(target)
        self.pubGoal.publish(mapdata.header,mapdata.info.resolution,mapdata.info.resolution,[targetpoint])
        # print(frontier_points)
        # print(frontier)
        self.pubFrontier.publish(frontier)
        # print("published Frontier")


        # Consider grey squares in direct contact with a white square
        # If the white square location is pathable, then it is a frontier square
        # This may also be able to be checked through checking the neighbors from the original position, like the wave-front algorithm
        # If this algorithm reaches a grey square, then it must be a frontier square and pathable

        
    def update_goal(self,goal:GridCells):
        goalcell=goal.cells[0]
        gridGoal=self.world_to_grid(self.mapdata, [goalcell.x, goalcell.y])

        # print(abs(self.EstPose.pose.position.x - gridGoal[0]),"  ",abs(self.EstPose.pose.position.y - gridGoal[1]))
        # if(gridGoal[0]==self.travelPose.pose.position.x and gridGoal[1]==self.travelPose.pose.position.y):
        #     while not(abs(self.EstPose.pose.position.x - gridGoal[0]) < 0.2 and abs(self.EstPose.pose.position.y - gridGoal[1]) < 0.2):
        #         pass #Wait until within range of goalcell
        #     self.frontierFind=True
        #     rospy.loginfo("Goal Reached")
        #     self.start_frontier_find()
            
        
                
        


    def calculateCentroid(self, mapdata: OccupancyGrid,frontier: GridCells) -> Point:
        """
        Calculate the centroid of a frontier
        :param frontier: GridCells
        :return: Point
        """

        fx = 0 # centroid x coordinate
        fy = 0 # centroid y coordinate
        xtot=0
        ytot=0
        closestdist=10000000#absurd number that will get updated to new shortest
        closestGridPoint=Point()
        clumpList=[]
        frontierGridPoints=[]
        closestlist=[]
        for cellPoint in frontier.cells:#loops through frontier cells

            pointtup=[cellPoint.x,cellPoint.y]
            gridPoint=self.world_to_grid(mapdata,pointtup)#converts frontier points to grid coordinates
            frontierGridPoints.append(gridPoint)

        clumpList=self.FrontierClumps(mapdata,frontierGridPoints)

        if len(clumpList) == 0:
            return self.MapCompleted() #Map is completed, route to starting point
            
                    
        for clump in clumpList:
            if clump and len(clump)>4:
            #     if len(clump)==1: # If there is only one point in the clump, use that point as the centroid
            #         centroid=clump[0]
            #         fx = centroid[0]
            #         fy = centroid[1]
            #         closestlist=clump
                # else:
                xlist=[]
                
                for point in clump:
                    xlist.append(point[0]) # Make a list of all x positions in the clump
                medXPoint = np.median(xlist)//1 # Find the median x point of the clump points
                ylist=[]
                for point in clump:
                    if point[0]==medXPoint:
                        ylist.append(point[1]) # Make a list of all y positions with the median x position
                medianPoint = [medXPoint, np.median(ylist)//1] # Find the median y point of the clump points with the median x position, and set it as our true median point
        
                fx=medianPoint[0] # frontier x and y coordinate of centroid
                fy=medianPoint[1]

                robotGridPos=self.world_to_grid(mapdata,[self.px,self.py])    

                diffx=abs(fx-robotGridPos[0])
                diffy=abs(fy-robotGridPos[1])
                dist=math.sqrt((diffx**2)+(diffy**2)) # distance from robot to centroid
                a=self.grid_to_index(mapdata,[fx,fy])
                b=mapdata.data[a]
                if dist<closestdist and mapdata.data[a]==-1: # If the distance is less than the closest distance and the centroid is pathable
                    closestdist=dist # update closest distance
                    closestlist=clump
                    closestGridPoint=Point(fx,fy,0) # update closest centroid, if it is the closest to the robot
                middlex=closestGridPoint.x+robotGridPos[0]//2
                middley=closestGridPoint.y+robotGridPos[1]//2
        # print(len(closestlist))
        # print(closestGridPoint)
        print("centroid:",closestGridPoint)
        # centroidNeighbors = self.neighbors_of_8(mapdata,[closestGridPoint.x,closestGridPoint.y])
        # for neighbor in centroidNeighbors:
        #     if mapdata.data[self.grid_to_index(mapdata,neighbor)]==0:
                
        #         centroidWorld = self.grid_to_world(mapdata,[neighbor[0],neighbor[1]])
        #         print("Centroid Found")
        #         return centroidWorld
        if closestGridPoint == Point():
            closestGridPoint=Point(fx,fy,0)
        fixedpoint=self.fixTarget(mapdata,[closestGridPoint.x,closestGridPoint.y])
        worldPoint= self.grid_to_world(mapdata,fixedpoint)
        return worldPoint
                
            
        rospy.loginfo("No valid centroid found")
        return self.grid_to_world(mapdata,[closestGridPoint.x,closestGridPoint.y])
        # return self.grid_to_world(mapdata,[middlex,middley])

    def fixTarget(self,mapdata: OccupancyGrid,point: tuple)-> Point:
        """
        Fixes the target point to the nearest walkable point in the C-space.
        :param cspaceMap [OccupancyGrid] The C-space map.
        :param position  [Point]         The target position.
        :return          [Point]         The corrected target position.
        """
        target=point
        #calculates neighbors
        neighbors=FrontierPlanner.neighbors_of_4(mapdata,point)
        print(neighbors[0])
        for currentpoint in neighbors: #loops through current neighbors
            print(currentpoint)
            ind=mapdata.data[FrontierPlanner.grid_to_index(mapdata,currentpoint)]
            if ind==100 and not ind==-1:#if spot is full add it to the frontier we will explore
                waveneighbors=FrontierPlanner.neighbors_of_8(mapdata,currentpoint)#calculates neighbors of current spot
                for aneighbor in waveneighbors:#goes through current point's neighbors
                    if aneighbor not in neighbors:# makes sure that we don't add an already seen spot to the neighbor list
                        
                        neighbors.append(aneighbor)
              
            elif not mapdata.data[FrontierPlanner.grid_to_index(mapdata,currentpoint)]==-1:# if current point is not a frontier
                target=currentpoint
                break
        return target 
    def FrontierClumps(self,mapdata:OccupancyGrid,frontierGridcells:list)-> list:
        
        c=0#grouped of cells            print("x diff",self.EstPose.pose.position.x -target.pose.position.x,"y diff",self.EstPose.pose.position.y -target.pose.position.y)
        gridcells=[]#points in a group
        groups=[]#group of points
        isgroup=False
        Clumps=[]
        usedCells=[]
        allClumpCells=[]
        
        for gridcell in frontierGridcells: # For every frontier gridcell
            clump=[]
            if not Clumps: 
                pass
            else:
                for group in Clumps:
                    if gridcell in group:
                        continue
            clump = self.clumpRecurse([gridcell],frontierGridcells,allClumpCells,0,clump)
            if clump and len(clump)>3:
                Clumps.append(clump)
                allClumpCells.extend(clump)

        print(Clumps)

        return Clumps
    

    def clumpRecurse(self,currentCells:list,validTravelCells:list,pastTravelledCells:list, end:int, clump:list)->list:
        """
        Recursively finds all connected frontier cells
        :param currentCells: list currently searching cells
        :param validTravelCells: list of frontier cells that can be travelled to
        :param pastTravelledCells: list of frontier cells that have been travelled to, aka the clump
        :return: list of frontier cells that are connected
        """
        validNeighbors=[]
        for cell in currentCells:
            for neighbor in self.neighbors_of_8(self.mapdata,cell):
                if neighbor in validTravelCells and neighbor not in pastTravelledCells and neighbor not in currentCells:
                    pastTravelledCells.append(neighbor)
                    clump.append(neighbor)
                    validNeighbors.append(neighbor)
        if end == 2:
            return clump
            
        elif len(validNeighbors) == 1:
            end += 1
            self.clumpRecurse(validNeighbors,validTravelCells,pastTravelledCells,end,clump)
            return clump
        elif len(validNeighbors) > 1:
            self.clumpRecurse(validNeighbors,validTravelCells,pastTravelledCells,end,clump)
            return clump
        else:
            print("No neighbors, starting cell likely already visited")
        
            

            
                    
    


    
    def MapCompleted(self) -> Point:
        """
        Check if the map has been completely explored
        :param frontier: GridCells
        :return: bool        self.pubCentroid(PoseStamped(self.mapdata.header,self.initialPose))

        """
        print("Finished")
        rospy.loginfo(self.initialPose)
        self.mapComplete = True
        return Point(self.initialPose.pose.position.x, self.initialPose.pose.position.y, 0)
        #return map as file

        #Is there anything left to explore? One must ask this question in earnest.

        pass

    
    def run(self):
        """
        Runs the node until Ctrl-C is pressed.
        """
        rospy.spin()


        
if __name__ == '__main__':

    FrontierPlanner().run()
    
