#!/usr/bin/env python3

from __future__ import annotations
import math
import rospy
from nav_msgs.srv import GetPlan, GetMap
from nav_msgs.msg import GridCells, OccupancyGrid, Path,Odometry
from geometry_msgs.msg import Point, Pose, PoseStamped
from priority_queue import PriorityQueue
import numpy as np





class PathPlanner:


    
    def __init__(self):
        """
        Class constructor
        """
        ### REQUIRED CREDIT
        ## Initialize the node and call it "path_planner"
        rospy.init_node("path_planner")
        ## Create a new service called "plan_path" that accepts messages of
        ## type GetPlan and calls self.plan_path() when a message is received
        self.PaServ = rospy.Service('/path_make/make_plan',GetPlan,self.plan_path)
        
        #odom subscriber to get current and target orientations
        self.sub=rospy.Subscriber('/odom',Odometry,self.update_odometry)
        ## Create a publisher for the C-space (the enlarged occupancy grid)
        ## The topic is "/path_planner/cspace", the message type is GridCells
        self.cPub = rospy.Publisher("/path_planner/cspace", GridCells,queue_size=10)

        #Path publisher
        self.pathPub = rospy.Publisher("/path/path_go", Path,queue_size=10)
        ## Create publishers for A* (expanded cells, frontier, ...)
        ## Choose a the topic names, the message type is GridCells
        # self.pubFrontier = rospy.Publisher("/path_planner/frontier", GridCells,queue_size=10)
        self.pubUnexplored = rospy.Publisher("/path_planner/unexplored", GridCells,queue_size=10)
        self.pubExplored = rospy.Publisher("/path_planner/explored", GridCells,queue_size=10)
        self.pubPathAStar = rospy.Publisher("/path_planner/a_star_path", GridCells,queue_size=10)
        self.pubOpPath = rospy.Publisher("/path_planner/op_path", GridCells,queue_size=10)

        self.pubStart = rospy.Publisher("/path_planner/start", GridCells,queue_size=10)
        self.pubNeighbors = rospy.Publisher("/path_planner/neighbors", GridCells,queue_size=10)

        self.pubCspaceOccupancy = rospy.Publisher("/path_planner/cspace_occupancy", OccupancyGrid,queue_size=10)

        #updated Goal publisher
        self.pubFixGoal= rospy.Publisher('/path_planner/UpdatedGoal', GridCells, queue_size=10)
        ## Initialize the request counter
        # TODO
        ## Sleep to allow roscore to do some housekeeping
        rospy.sleep(5.0)
        rospy.loginfo("Path planner node ready")



    @staticmethod
    def grid_to_index(specificMapdata: OccupancyGrid, p: tuple[int, int]) -> int:
        """
        Returns the index corresponding to the given (x,y) coordinates in the occupancy grid.
        :param p [(int, int)] The cell coordinate.
        :return  [int] The index.
        """

        #collect map grid size
        x = specificMapdata.info.width

        index = x*p[1] + p[0]  # find the row then the position in the row
        return int(index)


    @staticmethod
    def index_to_grid(mapdata: OccupancyGrid, i: int) -> tuple[int, int]:
        """
        Returns the x,y) coordinates in the occupancy grid corrosponding to the given index.
        :param i [int] ]The index.
        :return  tuple[int, int] The cell coordinate.
        """

        #collect map grid size
        x = mapdata.info.width

        row = i//x
        col = i % x

        return (col, row)

    
    @staticmethod
    def grid_to_image(mapdata: OccupancyGrid) -> np.ndarray:
        return np.reshape(mapdata.data, (mapdata.info.width, mapdata.info.height))
        
    
    @staticmethod
    def euclidean_distance(mapdata: OccupancyGrid, p1: tuple[float, float], p2: tuple[float, float]) -> float:
        """
        Calculates the Euclidean distance between two points.
        :param p1 [(float, float)] first point.
        :param p2 [(float, float)] second point.
        :return   [float]          distance.
        """

        x = abs(p1[0] - p2[0])
        y = abs(p1[1] - p2[1])

        distance = math.sqrt(x**2 + y**2)

        return distance
    

    @staticmethod
    def heuristic(a: tuple[int, int], b: tuple[int, int]):
        # Manhattan distance on a square grid
        
        return abs(a[0] - b[0]) + abs(a[1] - b[1])
        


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

        cellx = (wp.x-originX)//res
        celly = (wp.y-originY)//res

        return (cellx, celly)


        
    @staticmethod
    def path_to_poses(mapdata: OccupancyGrid, path: list[tuple[int, int]]) -> list[PoseStamped]:
        """
        Converts the given path into a list of PoseStamped.
        :param mapdata [OccupancyGrid] The map information.
        :param  path   [[(int,int)]]   The path as a list of tuples (cell coordinates).
        :return        [[PoseStamped]] The path as a list of PoseStamped (world coordinates).
        """

        ### REQUIRED CREDIT
        pass

    

    @staticmethod
    def is_cell_walkable(mapdata:OccupancyGrid, pt: tuple[int, int]) -> bool:
        """
        A cell is walkable if all of these conditions are true:
        1. It is within the boundaries of the grid;
        2. It is free (not unknown, not occupied by an obstacle)
        :param mapdata [OccupancyGrid] The map information.
        :param p       [(int, int)]    The coordinate in the grid.
        :return        [bool]          True if the cell is walkable, False otherwise
        """

        index = PathPlanner.grid_to_index(mapdata, pt)
        if not(pt[0] < 0 or pt[1] < 0 or pt[0] >= mapdata.info.width or pt[1] >= mapdata.info.height or mapdata.data[index] == 100 or mapdata.data[index] == -1):
            return True         
        #pass

               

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
            if not(pt[0] < 0 or pt[1] < 0 or pt[0] >= mapdata.info.width or pt[1] >= mapdata.info.height):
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
            index = PathPlanner.grid_to_index(mapdata, pt)
            if not(pt[0] < 0 or pt[1] < 0 or pt[0] >= mapdata.info.width or pt[1] >= mapdata.info.height):
                walk_neighbors.append(pt) 

        return walk_neighbors


    def walkable_neighbors_of_8(self, Cmapdata: OccupancyGrid, p: tuple[int, int]) -> list[tuple[int, int]]:  
        """
        Returns the walkable 8-neighbors cells of (x,y) in the occupancy grid.
        :param mapdata [OccupancyGrid] The map information.
        :param p       [(int, int)]    The coordinate in the grid.
        :return        [[(int,int)]]   A list of walkable 8-neighbors.
        """
        #self.pubCspaceOccupancy.publish(Cmapdata)

        #self.pubStart.publish(GridCells(Cmapdata.header, Cmapdata.info.resolution ,Cmapdata.info.resolution, [self.grid_to_world(Cmapdata, p)]))
        x = p[0]
        y = p[1]
        neighbors = [(x+1, y), (x-1, y), (x, y+1), (x, y-1), (x-1, y+1), (x-1, y-1), (x+1, y+1), (x+1, y-1)]
        
        walk_neighbors = []
        walk_neighbors_points = []
        for pt in neighbors:
            index = PathPlanner.grid_to_index(Cmapdata, pt)
            if not(pt[0] < 0 or pt[1] < 0 or pt[0] >= Cmapdata.info.width or pt[1] >= Cmapdata.info.height or Cmapdata.data[index] == 100 or Cmapdata.data[index] == -1):
                walk_neighbors.append(pt) 
                walk_neighbors_points.append(self.grid_to_world(Cmapdata, pt))
        
        #self.pubNeighbors.publish(GridCells(Cmapdata.header, Cmapdata.info.resolution ,Cmapdata.info.resolution, walk_neighbors_points))
        return walk_neighbors

    
    @staticmethod
    def request_map() -> OccupancyGrid:
        """
        Requests the map from the map server.
        :return [OccupancyGrid] The grid if the service call was successful,
                                None in case of error.
        """
        try:
            map = rospy.ServiceProxy("/dynamic_map", GetMap)
            rospy.loginfo("Requesting the map")

        except:
            map = rospy.ServiceProxy("/static_map", GetMap)
            rospy.loginfo("Dynamic map not found. Requesting the static map")

        return map().map



    def calc_cspace(self, mapdata: OccupancyGrid, padding: int) -> OccupancyGrid:
        """
        Calculates the C-Space, i.e., makes the obstacles in the map thicker.
        Publishes the list of cells that were added to the original map.
        :param mapdata [OccupancyGrid] The map data.
        :param padding [int]           The number of cells around the obstacles.
        :return        [OccupancyGrid] The C-Space.
        """

        rospy.loginfo("Calculating C-Space")
        ## Go through each cell in the occupancy grid
        res = mapdata.info.resolution
        dataList = list(mapdata.data) #editable list of datapoints in mapdata
        rospy.loginfo("got dataList")

        pts = [] #list of world points to publish to the GridCells message
        pad = padding #used for recursion later
        gridRow = mapdata.info.width
        rospy.loginfo("Start for loop")
        for i in range(len(mapdata.data)):
            if mapdata.data[i] == 100:
                neighbors = PathPlanner.neighbors_of_8(mapdata, PathPlanner.index_to_grid(mapdata, i)) #find neighbors of eight of current grid coordinate
                for pt in neighbors:
                    # replace data at current index of datalist with 100
                    idx = int(PathPlanner.grid_to_index(mapdata, pt))
                    dataList.pop(idx)
                    dataList.insert(idx, 100)
                    #calculate world coordinates and add to world coordinate list
                    world = PathPlanner.grid_to_world(mapdata, pt)
                    pts.append(world)
        rospy.loginfo("End for loop")
        ## Create a GridCells message and publish it
        cSpaceGrid = GridCells(mapdata.header, res, res, pts)

        cSpace = OccupancyGrid(mapdata.header, mapdata.info, dataList)
        # self.pubCspaceOccupancy.publish(cSpace)

        #recursion for padding > 1
        pad -= 1
        rospy.loginfo("Final statement")
        if pad != 0:
            cSpace = self.calc_cspace(cSpace, pad)
            return cSpace
        else:
            ## Return the C-space
            # self.cPub.publish(cSpaceGrid)
            return cSpace
            

    @staticmethod
    def cost(mapdata: OccupancyGrid, current: tuple[int, int], next: tuple[int, int]) -> float:
    # If the move is diagonal
        # neighbors = PathPlanner.neighbors_of_8(mapdata, next)
        # if neighbors:
        #     wallneighbor = -1
        #     for pt in neighbors:
        #         if not PathPlanner.is_cell_walkable(mapdata, pt):
        #             wallneighbor = 0
        
        # if not PathPlanner.is_cell_walkable(mapdata, next):
        #     return 3
        # elif wallneighbor == 0:
        #     return 2
        if abs(current[0] - next[0]) == 1 and abs(current[1] - next[1]) == 1:
            return 1.414  # Approximation of sqrt(2)
        else:
            return 1.0  # Uniform cost for horizontal/vertical movements

    def distance(point, start, end):
    # Calculate the perpendicular distance from the point to the line segment between start and end
        if np.all(start == end):
            return np.linalg.norm(point - start)
        return np.abs(np.cross(end - start, start - point) / np.linalg.norm(end - start))

    def ramer_douglas_peucker(points:list, epsilon:int):
        # Recursive function to simplify the path
        if len(points) < 3:
            return points

        start, end = points[0], points[-1]
        max_dist, max_index = max(
            ((PathPlanner.distance(point, start, end), idx) for idx, point in enumerate(points[1:-1], 1)),
            key=lambda x: x[0],
            default=(0, -1)
        )

        if max_dist > epsilon:
            # Recursively simplify the segments
            left = PathPlanner.ramer_douglas_peucker(points[:max_index + 1], epsilon)
            right = PathPlanner.ramer_douglas_peucker(points[max_index:], epsilon)
            return left[:-1] + right

        return [start, end]


    def a_star(self, mapdata: OccupancyGrid, start: tuple[int, int], goal: tuple[int, int], c1, c2, c3, c4, c5) -> list[tuple[int, int]]:
        travelSpace = PriorityQueue()
        travelSpace.put(start, 0)
        came_from = dict()
        cost_so_far = dict()
        came_from[start] = None
        cost_so_far[start] = 0
        explored = []
        print("starting loop")
        while not travelSpace.empty():
            current = travelSpace.get()
            
            # print(len(travelSpace.get_queue()))
            if current == goal:
                break
            for next in self.walkable_neighbors_of_8(mapdata, current):
                # if not next in  explored:

                    #new_cost = cost_so_far[current] + PathPlanner.cost(mapdata, current, next)
                    wallDist = 1.5
                    if not PathPlanner.is_cell_walkable(c1, next):
                        wallDist = 0
                    elif not PathPlanner.is_cell_walkable(c2, next):
                        wallDist = 0.5
                    elif not PathPlanner.is_cell_walkable(c3, next):
                        wallDist = 1
                    # elif not PathPlanner.is_cell_walkable(c4, next):
                    #     wallDist = 3
                    # elif not PathPlanner.is_cell_walkable(c5, next):
                    #     wallDist = 4
                    antiFactor = 4*(1.5-wallDist)**2+1
                    new_cost = cost_so_far[current] + PathPlanner.cost(mapdata, current, next)*antiFactor
                    if next not in cost_so_far or new_cost < cost_so_far[next]:
                        cost_so_far[next] = new_cost
                        priority = new_cost + 4*PathPlanner.euclidean_distance(mapdata, goal, next)
                        travelSpace.put(next, priority)
                        came_from[next] = current
                    currQ = travelSpace.get_queue()
                    curFront = [PathPlanner.grid_to_world(mapdata, i[1]) for i in currQ]
                    
                    for i in curFront:
                        explored.append(i)
                    if len(explored) % 20:
                        self.pubExplored.publish(mapdata.header, mapdata.info.resolution, mapdata.info.resolution, explored)
                
                
        print("left loop")
        path = []
        worldPath = []
        current = goal
        while current != start:
            currWorld = PathPlanner.grid_to_world(mapdata,current)
            worldPath.append(currWorld)
            path.append(current)
            print(current)
            print(came_from)
            current = came_from[current]
            
            
        
        path.append(start)
        path.reverse()
        self.pubPathAStar.publish(mapdata.header, mapdata.info.resolution ,mapdata.info.resolution, worldPath) #this is temporary for testing purposes. remove from final version
        print(path)
        
        
        rospy.loginfo("Executing A* from (%d,%d) to (%d,%d)" % (start[0], start[1], goal[0], goal[1]))
        return path


    
    @staticmethod
    def optimize_path(path: list[tuple[int, int]]) -> list[tuple[int, int]]:
        """
        Optimizes the path, removing unnecessary intermediate nodes.
        :param path [[(x,y)]] The path as a list of tuples (grid coordinates)_star
        :return     [[(x,y)]] The optimized path as a list of tuples (grid coordinates)
        """
        np_path = []
        for pt in path:
            np_path.append(np.array(pt))
        #run optimization functions
        eps = 0.1
        optimized_path = PathPlanner.ramer_douglas_peucker(np_path, eps)
        print("Optimized Path:")
        tuple_optimized_path = []
        for point in optimized_path:
            pointTuple = tuple([point[0],point[1]])
            tuple_optimized_path.append(pointTuple)
            # print(tuple_optimized_path)
        return tuple_optimized_path

        ### EXTRA CREDIT
        rospy.loginfo("Optimizing path")

    def shortenPath(self, list : list[tuple[int,int]]) -> list[tuple[int,int]]:
        worldPoints = []
        quartPath=[]
        for i in range(len(list)*7//10):
            quartPath.append(list[i])
        return quartPath

    def path_to_message(self, mapdata: OccupancyGrid, path: list[tuple[int, int]]) -> Path:
        """
        Takes a path on the grid and returns a Path message.
        :param path [[(int,int)]] The path on the grid (a list of tuples)
        :return     [Path]        A Path message (the coordinates are expressed in the world)
        """
        worldPoints = []
        # quartPath=[]
        # for i in range(len(path)*3//4):
        #     quartPath.append(path[i])
        
        for i in path:
            coord = PathPlanner.grid_to_world(mapdata, i)
            worldPoints.append(coord)
        worldPoses = []
        
        for i in worldPoints:
            pose = Pose(i, self.orientation)
            # print(pose)
            worldPoses.append(pose)
        posesStamped = [PoseStamped(mapdata.header, i) for i in worldPoses]
        path = Path(mapdata.header, posesStamped)
        self.pathPub.publish(path)
        
        rospy.loginfo("Returning a Path message")
        return path


        
    def plan_path(self, msg):
        """
        Plans a path between the start and goal locations in the requested.
        Internally uses A* to plan the optimal path.
        :param req 
        """
        ## Request the map
        ## In case of error, return an empty path
        mapdata = PathPlanner.request_map()
        if mapdata is None:
            return Path()
        ## Calculate the C-space and publish it
        cspacedata = self.calc_cspace(mapdata, 3)
        ## Execute A*
        print("got cspace")
        start = PathPlanner.world_to_grid(mapdata, msg.start.pose.position)
        tempgoal  = PathPlanner.world_to_grid(mapdata, msg.goal.pose.position)
        rospy.loginfo(tempgoal)
        print("have start and goal")

        goal=self.fixTarget(cspacedata,tempgoal)
        self.fixTarget(cspacedata,start)
        poseGoal=GridCells(mapdata.header,mapdata.info.resolution,mapdata.info.resolution,[PathPlanner.grid_to_world(mapdata,goal)])
        # provePath= self.a_star(cspacedata,start,goal,cspacedata,cspacedata,cspacedata,cspacedata,cspacedata)
        # apath=provePath
        # if provePath:
        #print("is a path")
        c1=self.calc_cspace(cspacedata,1)
        c2=self.calc_cspace(c1,1)
        c3=self.calc_cspace(c2,1)
        # c4=self.calc_cspace(c3,1)
        # c5=self.calc_cspace(c4,1)
        apath = self.a_star(cspacedata, goal, start, c1, c2, c3, c3, c3)
        
        apath.reverse()
        # print(apath)
        
        shortPath=self.shortenPath(apath)
        # rospy.loginfo(apath)
        
        ## Optimize waypoints
        waypoints = PathPlanner.optimize_path(shortPath)
        goal=shortPath[-1]
        poseGoal=GridCells(mapdata.header,mapdata.info.resolution,mapdata.info.resolution,[PathPlanner.grid_to_world(mapdata,goal)])
        self.pubFixGoal.publish(poseGoal)

        
        ## Return a Path message

        return self.path_to_message(mapdata, waypoints)
        # path=self.path_to_message(mapdata, apath)
        # return path

    
    def fixTarget(self,cspace: OccupancyGrid,point: tuple)-> Point:
        """
        Fixes the target point to the nearest walkable point in the C-space.
        :param cspaceMap [OccupancyGrid] The C-space map.
        :param position  [Point]         The target position.
        :return          [Point]         The corrected target position.
        """
        target=point
        #calculates neighbors
        neighbors=PathPlanner.neighbors_of_4(self.calc_cspace(cspace,1),point)
        print(neighbors[0])
        for currentpoint in neighbors: #loops through current neighbors
            print(currentpoint)
            ind=cspace.data[PathPlanner.grid_to_index(cspace,currentpoint)]
            if ind==100 and not ind==-1:#if spot is full add it to the frontier we will explore
                waveneighbors=PathPlanner.neighbors_of_8(cspace,currentpoint)#calculates neighbors of current spot
                for aneighbor in waveneighbors:#goes through current point's neighbors
                    if aneighbor not in neighbors:# makes sure that we don't add an already seen spot to the neighbor list
                        
                        neighbors.append(aneighbor)
              
            elif not cspace.data[PathPlanner.grid_to_index(cspace,currentpoint)]==-1:# if current point is not a frontier
                target=currentpoint
                break
        return target


    @staticmethod
    def print_map(mapdata: OccupancyGrid):
        j = 0
        num = []
        for i in range(mapdata.info.height):
            p = []
            for k in range(mapdata.info.width):
                if mapdata.data[j] >= 5: p.append('X')
                else: 
                    p.append(' ')
                    
                j += 1
            p.append(j/mapdata.info.width)
            print(p)
            num.append(i+1)
        print(num)


    def update_odometry(self, msg: Odometry):
        """
        Updates the current pose of the robot.
        This method is a callback bound to a Subscriber.
        :param msg [Odometry] The current odometry information.
        """
        ### REQUIRED CREDIT
        self.px = msg.pose.pose.position.x
        self.py = msg.pose.pose.position.y
        self.orientation = msg.pose.pose.orientation
        pass # delete this when you implement your code
    
    def run(self):
        """
        Runs the node until Ctrl-C is pressed.
        """
        #map = rospy.ServiceProxy("/static_map", GetMap)
        #self.calc_cspace(map().map, 1)
        # map = PathPlanner.request_map()
        # a = self.a_star(map, (2,2), (14,20))
        # o = PathPlanner.optimize_path(a)
        # self.pubOpPath.publish(map.header, map.info.resolution ,map.info.resolution, o)
        # #self.plan_path()

        print("spinning")
        rospy.spin()


        
if __name__ == '__main__':
    PathPlanner().run()
