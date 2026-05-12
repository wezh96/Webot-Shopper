"""grocery controller."""

# Nov 2, 2022

from ikpy.chain import Chain
from ikpy.link import OriginLink, URDFLink
from controller import Robot, Motor, Camera, RangeFinder, Lidar, Keyboard
import math
import numpy as np
from matplotlib import pyplot as plt
import random

class Node:
    def __init__(self, pt, parent=None):
        self.point = pt # n-Dimensional point
        self.parent = parent # Parent node
        self.path_from_parent = [] # List of points along the way from the parent node (for edge's collision checking)

class Cube:
    def __init__(self, pt, aisle=None):
        self.point = pt #coordinates [x,y]
        self.aisle = aisle #Aisle it is located in with left most being 1 and rightmost being 4
        self.path = None
#Initialization
print("=== Initializing Grocery Shopper...")
#Consts
MAX_SPEED = 7.0  # [rad/s]
MAX_SPEED_MS = 0.633 # [m/s]
AXLE_LENGTH = 0.4044 # m
MOTOR_LEFT = 10
MOTOR_RIGHT = 11
WHEEL_RADIUS = 0.0985
N_PARTS = 12
LIDAR_ANGLE_BINS = 667
LIDAR_SENSOR_MAX_RANGE = 5.5 # Meters
LIDAR_ANGLE_RANGE = math.radians(240)

GRAY_SCALE = 0.0015
THETA_OFF = 0.012   #Needed since robot cannot always get exact theta
# create the Robot instance.
robot = Robot()

# get the time step of the current world.
timestep = int(robot.getBasicTimeStep())

# The Tiago robot has multiple motors, each identified by their names below
part_names = ("head_2_joint", "head_1_joint", "torso_lift_joint", "arm_1_joint",
              "arm_2_joint",  "arm_3_joint",  "arm_4_joint",      "arm_5_joint",
              "arm_6_joint",  "arm_7_joint",  "wheel_left_joint", "wheel_right_joint",
              "gripper_left_finger_joint","gripper_right_finger_joint")

# 

# All motors except the wheels are controlled by position control. The wheels
# are controlled by a velocity controller. We therefore set their position to infinite.
target_pos = (0.0, 0.0, 0.35, 0.07, 1.02, -3.16, 1.27, 1.32, 0.0, 1.41, 'inf', 'inf',0.045,0.045)

robot_parts={}
for i, part_name in enumerate(part_names):
    robot_parts[part_name]=robot.getDevice(part_name)
    robot_parts[part_name].setPosition(float(target_pos[i]))
    robot_parts[part_name].setVelocity(robot_parts[part_name].getMaxVelocity() / 2.0)

# Enable gripper encoders (position sensors)
left_gripper_enc=robot.getDevice("gripper_left_finger_joint_sensor")
right_gripper_enc=robot.getDevice("gripper_right_finger_joint_sensor")
left_gripper_enc.enable(timestep)
right_gripper_enc.enable(timestep)

# Enable Camera
camera = robot.getDevice('camera')
camera.enable(timestep)
camera.recognitionEnable(timestep)

# Enable GPS and compass localization
gps = robot.getDevice("gps")
gps.enable(timestep)
compass = robot.getDevice("compass")
compass.enable(timestep)

# Enable LiDAR
lidar = robot.getDevice('Hokuyo URG-04LX-UG01')
lidar.enable(timestep)
lidar.enablePointCloud()

# Enable display
display = robot.getDevice("display")

# Odometry  The origin for this axis is at the back left corner if looking in the starting direction of the robot
pose_x     = 7.56
pose_y     = 9.5
pose_theta = 1.570796 #pi/2

vL = 0
vR = 0

lidar_sensor_readings = [] # List to hold sensor readings
lidar_offsets = np.linspace(-LIDAR_ANGLE_RANGE/2., +LIDAR_ANGLE_RANGE/2., LIDAR_ANGLE_BINS)
lidar_offsets = lidar_offsets[83:len(lidar_offsets)-83] # Only keep lidar readings not blocked by robot chassis

map = None


#keyboard control
keyboard = robot.getKeyboard()
keyboard.enable(timestep)

sensors = ("torso_lift_joint_sensor","arm_1_joint_sensor","arm_2_joint_sensor","arm_3_joint_sensor",
"arm_4_joint_sensor","arm_5_joint_sensor","arm_6_joint_sensor","arm_7_joint_sensor")

sensor={}
for i, sensor_name in enumerate(sensors):
    sensor[sensor_name]=robot.getDevice(sensor_name)
    sensor[sensor_name].enable(timestep)

my_chain = Chain.from_urdf_file("robot_urdf.urdf", last_link_vector=[0.004, 0,-0.1741], base_elements=["base_link", "base_link_Torso_joint", "Torso", "torso_lift_joint", "torso_lift_link", "torso_lift_link_TIAGo front arm_11367_joint", "TIAGo front arm_11367"])

#mask all inactive links
for link_id in range(len(my_chain.links)):

    link = my_chain.links[link_id]

    if link.name not in part_names or  link.name =="torso_lift_joint":
        print("Disabling {}".format(link.name))
        my_chain.active_links_mask[link_id] = False

#apply the devices
for i, part_name in enumerate(part_names):
        robot_parts[part_name]=robot.getDevice(part_name)
        robot_parts[part_name].setPosition(float(target_pos[i]))

#initiate a ready position and orientation for IK initial positionreference
rel_pos =[0.58078921, 0.50225883, 0.58368313]
orient =[1,0,0]

#initialize grabber and height position
eel = 0.045
eer = 0.045
tl = 0.35
# set starting goal_pos to be same for future update
goal_pos = rel_pos
# initialize ready state
ready = 0



# ------------------------------------------------------------------
# Helper Functions

def make_boundaries(map):
    for i in range(360):
        for b in range(360):
            if map[i,b] == 1:
                for x in range(15):
                    for y in range(15):
                        if (i+x-7)>359 or (b+y-7)>359 or (i+x-7)<0 or (b+y-7)<0:
                            pass
                        else:
                            if map[i+x-7, b+y-7] != 1:
                                map[i+x-7, b+y-7] = 0.5
    plt.imshow(map)
    plt.show()
    print("Map loaded")
    return map
    
def get_nearest_vertex(node_list, q_point):
    """
    Function that finds a node in node_list with closest node.point to query q_point
    :param node_list: List of Node objects
    :param q_point: n-dimensional array representing a point
    :return Node in node_list with closest node.point to query q_point
    """
    closest = 10
    # TODO: Your Code Here
    close_node = node_list[0]
    for node in node_list:

        point = node.point
        if math.sqrt((q_point[0] - point[0])**2 + (q_point[1] - point[1])**2) < closest:
            closest = math.sqrt((q_point[0] - point[0])**2 + (q_point[1] - point[1])**2)
            close_node = node
    return close_node

def state_is_valid(point, state_bounds, map):
    """
    Function that takes an n-dimensional point and checks if it is within the bounds and not inside the obstacle
    :param state: n-Dimensional point
    :return: Boolean whose value depends on whether the state/point is valid or not
    """
    
    if point[0] >= state_bounds[0] or point[0] < 0: return False
    if point[1] >= state_bounds[1] or point[1] < 0: return False
    mapx = abs(int((point[0]+6.9)*12.4137931))
    mapy = 360-abs(int(point[1]*12.4137931))
    if mapx >= 360:
        return False
    if mapy >= 360:
        return False
        
    if map[mapx, mapy] >= 0.5 and map[mapx,mapy] <= 1: return False
    return True


def get_random_valid_vertex(state_is_valid, bounds, map):
    """
    Function that samples a random n-dimensional point which is valid (i.e. collision free and within the bounds)
    :param state_valid: The state validity function that returns a boolean
    :param bounds: The world bounds to sample points from
    :return: n-Dimensional point/state
    """
    vertex = None
    while vertex is None: # Get starting vertex
        x = np.random.rand(1,1)
        y = np.random.rand(1,1)
        valx = x[0,0]
        valy = y[0,0]
        pt = [(valx*15.9), (valy*28.9)]
        if state_is_valid(pt, bounds, map):
            vertex = pt
    return vertex


def steer(from_point, to_point, delta_q):
    """
    :param from_point: n-Dimensional array (point) where the path to "to_point" is originating from (e.g., [1.,2.])
    :param to_point: n-Dimensional array (point) indicating destination (e.g., [0., 0.])
    :param delta_q: Max path-length to cover, possibly resulting in changes to "to_point" (e.g., 0.2)
    :return path: Array of points leading from "from_point" to "to_point" (inclusive of endpoints)  (e.g., [ [1.,2.], [1., 1.], [0., 0.] ])
    """
    
    # TODO: Figure out if you can use "to_point" as-is, or if you need to move it so that it's only delta_q distance away
    distance = np.sqrt((to_point[0]-from_point[0])**2 + (to_point[1]-from_point[1])**2)
    if distance > delta_q: 
        ratio = delta_q/distance
        to_point = [((1-ratio)*from_point[0]+ratio*to_point[0]), ((1-ratio)*from_point[1]+ratio*to_point[1])]

    # TODO Use the np.linspace function to get 10 points along the path from "from_point" to "to_point"
    path = np.linspace(from_point,to_point,10)
    return path


def check_path_valid(path, state_is_valid, state_bounds, map):
    """
    Function that checks if a path (or edge that is made up of waypoints) is collision free or not
    :param path: A 1D array containing a few (10 in our case) n-dimensional points along an edge
    :param state_is_valid: Function that takes an n-dimensional point and checks if it is valid
    :return: Boolean based on whether the path is collision free or not
    """
    
    for i in range(len(path)):
            if (not(state_is_valid(path[i], state_bounds, map))):
                return False

    return True


def rrt(map, state_bounds, starting_point, goal_point, k, delta_q):
    """
    :param state_bounds: matrix of min/max values for each dimension (e.g., [[0,1],[0,1]] for a 2D 1m by 1m square)
    :param starting_point: Point within state_bounds to grow the RRT from
    :param goal_point: Point within state_bounds to target with the RRT
    :param k: Number of points to sample
    :param delta_q: Maximum distance allowed between vertices
    :returns List of RRT graph nodes
    """
    node_list = []
    node_list.append(Node(starting_point, parent=None)) # Add Node at starting point with no parent

    
    if goal_point is not None:
        if not state_is_valid(goal_point, state_bounds, map):
            print("Invalid Goal, out of bounds")
            return -1
        for i in range(k):
            random_point = get_random_valid_vertex(state_is_valid, state_bounds, map)
            if random.random() < 0.05: 
                random_point = goal_point
                
            close_node = get_nearest_vertex(node_list, random_point)
            path = steer(close_node.point, random_point, delta_q)
            if check_path_valid(path, state_is_valid, state_bounds, map):
                    new_node = Node(path[9], parent=close_node)
                    new_node.path_from_parent = path
                    node_list.append(new_node)
                    if(random_point == goal_point):
                        mapx = abs(int(new_node.point[0]*12.4137931))
                        mapy = 360-abs(int(new_node.point[1]*12.4137931))
                        
                    if math.sqrt((new_node.point[0]-goal_point[0])**2 + (new_node.point[1]-goal_point[1])**2) < 0.00001:
                            break
    else:
        return -1
    
    return node_list

def rrt_setup(starting_point, goal, k, delta_q):
    
    map_bounds = [16,29]
    map = np.load("map.npy")
    map = make_boundaries(map)
    node_list = rrt(map, map_bounds, [pose_x, pose_y], goal, 2000, 1)  
    print("Finished rrt")
    
    #Plotting RRT mapping
    new_map = map
    goal_node = None
    for node in node_list:
        if node.parent is not None:
            node_path = np.array(node.path_from_parent)
            for point in node_path:
                mapx = abs(int((point[0]+6.9)*12.4137931))
                mapy = 360-abs(int(point[1]*12.4137931))
                new_map[mapx, mapy] = 1.2
        # The goal may not be on the RRT so we are finding the point that is a 'proxy' for the goal
        if math.sqrt((node.point[0] - goal[0])**2 + (node.point[1] - goal[1])**2) <= 1e-2:
            mapx = abs(int((node.point[0]+6.9)*12.4137931))
            mapy = 360-abs(int(node.point[1]*12.4137931))
            goal_node = node
            new_map[mapx, mapy] = 4
        else:
            mapx = abs(int((node.point[0]+6.9)*12.4137931))
            mapy = 360-abs(int(node.point[1]*12.4137931))
            #mapy += 1
            new_map[mapx, mapy] = 3
        rrt_path = []
        if goal_node is not None:
            cur_node = goal_node
            while cur_node is not None: 
                rrt_path.append(cur_node.point)
                if cur_node.parent is not None:
                    node_path = np.array(cur_node.path_from_parent)
                    for point in node_path:
                        mapx = abs(int((point[0]+6.9)*12.4137931))
                        mapy = 360-abs(int(point[1]*12.4137931))
                        if new_map[mapx, mapy] < 1.5:
                            new_map[mapx, mapy] = 2.5
                    cur_node = cur_node.parent
                else:
                    break
                    
    plt.imshow(new_map)   
    plt.show() 
    if rrt_path is not None:
        return rrt_path_smooth(rrt_path, map_bounds, map)
    else:
        return -1

#Smooths path for RRT by finding farthest node in path that still has a valid path towards it
def rrt_path_smooth(path_list, state_bounds, map):
    done = False
    curr_point = 0
    better_path = []
    i = len(path_list)-1
    better_path.insert(0, path_list[curr_point])
    #I starts at farthest point in path and moves backwards until it can "see" the current point
    while curr_point < len(path_list)-1:
        path = np.linspace(path_list[curr_point], path_list[i],50)
        if check_path_valid(path, state_is_valid, state_bounds, map):
            #Successful Check for path update
            curr_point = i
            better_path.insert(0, path_list[curr_point])
            i = len(path_list)-1
        else:
            i = i-1
            
    new_map = map        
    for point in better_path:
        mapx = abs(int((point[0]+6.9)*12.4137931))
        mapy = 360-abs(int(point[1]*12.4137931))
        new_map[mapx, mapy] = 5
    i = 0
    while i < len(better_path):
        path = np.linspace(better_path[i], better_path[i+1],20)
        for point in path:
            mapx = abs(int((point[0]+6.9)*12.4137931))
            mapy = 360-abs(int(point[1]*12.4137931))
            new_map[mapx, mapy] = 4
            i += 1
    #print(better_path)
    return better_path



gripper_status="closed"

map_state = -1
#States are,
#-1 = backing up to make sure there is enough room to turn left
#0 = finding left wall
#1 = going left side of aisle
#2 = going back on other left side of aisle
#3 = Checking for another aisle, if so back to 1
#4 = finish state

grip_open = False  #Tells robot when we want the gripper to be open or not


map = np.zeros(shape=[360,360])
# Main Loop

#Variables needed for map state machine
start_y = pose_y   #Starting coordinates
start_x = pose_x
map_finished = False

#cubex = 3.5
#cubey = 7.169
#cubepos = [cubey + 7.56, cubex + 5 + 9.5]
#cube1 = Cube(cubepos, aisle=1)

current_cube = 0
current_point = 0

#goalx = 13.0775
#goaly = 0
#goal = [goaly + 7.56, goalx + 5 + 9.5]

objects = []
waiting = False
cube_list = []
#node_path = rrt_setup(map, [pose_x, pose_y], goal, 2000, 1) 
while robot.step(timestep) != -1:

    #State Machine for mapping
    if map_finished:
        map_state = 8
        
    elif map_state == -1:
        if pose_y < start_y - 1:
            map_state = 0
        else:
            vR = -0.3*MAX_SPEED
            vL = -0.3*MAX_SPEED
            
    elif map_state == 0:
        #Turning to face left
        if pose_theta <= 3.14159263 - THETA_OFF:   #pi with some error
            vR = 0.3*MAX_SPEED
            vL = 0.2*MAX_SPEED
            if pose_theta > 3 - THETA_OFF:
                vR = 0.2*MAX_SPEED
                vL = 0.19*MAX_SPEED
                
        elif pose_theta >= 3.141592 + THETA_OFF:
            vR = 0.2*MAX_SPEED
            vL = 0.3*MAX_SPEED
            if pose_theta < 3.2 + THETA_OFF:
                vR = 0.19*MAX_SPEED
                vL = 0.2*MAX_SPEED
        else: #Correct rotation
            vR = 0.4*MAX_SPEED
            vL = 0.4*MAX_SPEED
            
            if lidar_sensor_readings[250] < 2.5:
                #Found left wall and close to it
                vR = 0
                vL = 0
                map_state = 1
                
                
    elif map_state == 1:
        #Turning Right 90 degrees to map left most aisle
        GOAL_THETA = 1.570796
        if pose_theta <= GOAL_THETA-THETA_OFF:   #pi with some error
            vR = 0.32*MAX_SPEED
            vL = 0.2*MAX_SPEED
            if pose_theta > GOAL_THETA-THETA_OFF*3:
                vR = 0.2*MAX_SPEED
                vL = 0.19*MAX_SPEED
                
               
        elif pose_theta >= GOAL_THETA+THETA_OFF:
            vR = 0.2*MAX_SPEED
            vL = 0.32*MAX_SPEED
            if pose_theta < GOAL_THETA+THETA_OFF*3:
                vL = 0.2*MAX_SPEED
                vR = 0.19*MAX_SPEED
            
        else: #Correct rotation
            vR = 0.4*MAX_SPEED
            vL = 0.4*MAX_SPEED
            
            
            if lidar_sensor_readings[250] < 2.8:
                #Found back wall and close to it
                aisle_one_x = pose_x
                vR = 0
                vL = 0
                map_state = 2
        
        
    elif map_state == 2:
        #Turning Right 180 degrees to map second left most aisle
        GOAL_THETA = -1.570796
        if pose_theta <= GOAL_THETA-THETA_OFF:   #pi with some error/Turn Left if need be
            vR = 0.26*MAX_SPEED*2
            vL = 0.21*MAX_SPEED*2
            if pose_theta > GOAL_THETA-THETA_OFF*3:
                vR = 0.2*MAX_SPEED
                vL = 0.19*MAX_SPEED
                
               
        elif pose_theta >= GOAL_THETA+THETA_OFF: #Turn Right
            vR = 0.21*MAX_SPEED*2
            vL = 0.26*MAX_SPEED*2
            if pose_theta < GOAL_THETA+THETA_OFF*3:
                vL = 0.2*MAX_SPEED
                vR = 0.19*MAX_SPEED
            
        else: #Correct rotation
            vR = 0.4*MAX_SPEED
            vL = 0.4*MAX_SPEED
            
            
            if pose_y <= start_y+1.5:
                aisle_two_x = pose_x
                #Found end of aisle
                vR = 0
                vL = 0
                map_state = 3
        
        
    elif map_state == 3:
        #Turning left 180 degrees to map second right most aisle
        GOAL_THETA = 1.570796
        if pose_theta <= GOAL_THETA-THETA_OFF:   #pi with some error/Turn Left if need be
            vR = 0.26*MAX_SPEED*2
            vL = 0.21*MAX_SPEED*2
            if pose_theta > GOAL_THETA-THETA_OFF*3:
                vR = 0.2*MAX_SPEED
                vL = 0.19*MAX_SPEED
                
               
        elif pose_theta >= GOAL_THETA+THETA_OFF: #Turn Right
            vR = 0.21*MAX_SPEED*2
            vL = 0.26*MAX_SPEED*2
            if pose_theta < GOAL_THETA+THETA_OFF*3:
                vL = 0.2*MAX_SPEED
                vR = 0.19*MAX_SPEED
            
        else: #Correct rotation
            vR = 0.4*MAX_SPEED
            vL = 0.4*MAX_SPEED
            
            
            if lidar_sensor_readings[250] < 2.8:
                #Found end of aisle
                aisle_three_x = pose_x
                vR = 0
                vL = 0
                map_state = 4
        
        
    elif map_state == 4:
        #Turning Right 180 degrees to map right most aisle
        GOAL_THETA = -1.570796
        if pose_theta <= GOAL_THETA-THETA_OFF:   #pi with some error/Turn Left if need be
            vR = 0.26*MAX_SPEED*2
            vL = 0.21*MAX_SPEED*2
            if pose_theta > GOAL_THETA-THETA_OFF*3:
                vR = 0.2*MAX_SPEED
                vL = 0.19*MAX_SPEED
                
               
        elif pose_theta >= GOAL_THETA+THETA_OFF: #Turn Right
            vR = 0.21*MAX_SPEED*2
            vL = 0.26*MAX_SPEED*2
            if pose_theta < GOAL_THETA+THETA_OFF*3:
                vL = 0.2*MAX_SPEED
                vR = 0.19*MAX_SPEED
            
        else: #Correct rotation
            vR = 0.4*MAX_SPEED
            vL = 0.4*MAX_SPEED
            
            
            if lidar_sensor_readings[250] < 2.9:
                #Found front wall
                aisle_four_x = pose_x
                vR = 0
                vL = 0
                map_state = 5
        
        
    elif map_state == 5:
        #Turning Right 90 degrees to map front wall
        if pose_theta < 0 : #Doesn't turn correct direction when pose_theta is negative
            pose_theta += 3.14159263*2
        GOAL_THETA = 3.14159263
        if pose_theta <= GOAL_THETA-THETA_OFF:   #pi with some error/Turn Left if need be
            vR = 0.3*MAX_SPEED*2
            vL = 0.2*MAX_SPEED*2
            if pose_theta > GOAL_THETA-THETA_OFF*4:
                vR = 0.2*MAX_SPEED
                vL = 0.19*MAX_SPEED
                
               
        elif pose_theta >= GOAL_THETA+THETA_OFF: #Turn Right
            vR = 0.2*MAX_SPEED*2
            vL = 0.3*MAX_SPEED*2
            if pose_theta < GOAL_THETA+THETA_OFF*4:
                vL = 0.2*MAX_SPEED
                vR = 0.19*MAX_SPEED
            
        else: #Correct rotation
            vR = 0.4*MAX_SPEED
            vL = 0.4*MAX_SPEED
            
            
            if lidar_sensor_readings[250] < 2.3:
                #Found left wall
                vR = 0
                vL = 0
                map_state = 6
                
    elif map_state == 6:
        #Turning Right 90 degrees to map left wall
        GOAL_THETA = 3.14159263/2
        if pose_theta <= GOAL_THETA-THETA_OFF:   #pi with some error/Turn Left if need be
            vR = 0.3*MAX_SPEED*2
            vL = 0.2*MAX_SPEED*2
            if pose_theta > GOAL_THETA-THETA_OFF*6:
                vR = 0.2*MAX_SPEED
                vL = 0.19*MAX_SPEED
                
               
        elif pose_theta >= GOAL_THETA+THETA_OFF: #Turn Right
            vR = 0.2*MAX_SPEED*2
            vL = 0.3*MAX_SPEED*2
            if pose_theta < GOAL_THETA+THETA_OFF*6:
                vL = 0.2*MAX_SPEED
                vR = 0.19*MAX_SPEED
            
        else: #Correct rotation
            vR = 0.3*MAX_SPEED
            vL = 0.3*MAX_SPEED
            
            if pose_y >= start_y-1:
                #Found left wall
                vR = 0
                vL = 0
                map_state = 7
                
    elif map_state == 7:
        #END OF MAPPING
        np.save("map.npy", map)
        print("Map Saved")
        map_finished = True
        vR = 0
        vL = 0
                
             
        
    #END OF MAPPING STATE MACHINE
    
    #Drawing Map
    lidar_sensor_readings = lidar.getRangeImage()
    lidar_sensor_readings = lidar_sensor_readings[83:len(lidar_sensor_readings)-83]
    
    for i, rho in enumerate(lidar_sensor_readings):
        alpha = lidar_offsets[i]
        
        if map_finished:
            break
            
        
        if rho > LIDAR_SENSOR_MAX_RANGE:
            continue
        rx = math.cos(alpha)*rho
        ry = -math.sin(alpha)*rho

        t = pose_theta #+ np.pi/2.
        # Convert detection from robot coordinates into world coordinates
        wx =  math.cos(t)*rx - math.sin(t)*ry + pose_x
        wy =  math.sin(t)*rx + math.cos(t)*ry + pose_y
        
        if wx >= 15.2:   #Map is 16m x 29m, changing to 360 x 360 pixel map
            wx = 15.199
        if wy >= 29:
            wy = 28.999
        #Offsets to center map in 360x360 map
        #temp_wy = wy
        #wy = wx
        #wx = temp_wy
        wx += 6.9 #Centers pixel map in x domain
        
        if rho < LIDAR_SENSOR_MAX_RANGE:
 
            # You will eventually REPLACE the following lines with a more robust version of the map
            # with a grayscale drawing containing more levels than just 0 and 1.
            
            mapx = abs(int(wx*12.4137931))
            mapy = 360-abs(int(wy*12.4137931))
            #mapy += 1   #For some reason the y axis is down by one pixel, this will fix it
            if mapx < 360 and mapx >= 0 and mapy < 360 and mapy >=0:
                if map[mapx,mapy] < .995:
                    map[mapx,mapy] += GRAY_SCALE
                    g = map[mapx,mapy]
                    if g > 0.6:
                        #color = (g*256**2+g*256+g)*255
                        display.setColor(int(0x0000FF))
                        display.drawPixel(mapx,mapy)
                        map[mapx,mapy] = 1
                        
                        
    # Draw the robot's current pose on the 360x360 display
    display.setColor(int(0xFF0000))
    display.drawPixel(abs(int((pose_x+6.9)*12.4137931)), 360-abs(int(pose_y*12.4137931))-1)
     
    #####################################################
    #              MOVING RROBOT ALONG CUBE WAYPOINTS   #
    #####################################################
    #rrt_setup(starting_point, goal, k, delta_q)
    if map_finished and not waiting and cube_list_made:
        if len(cube_list) <= 1:
            continue
        cube = cube_list[current_cube]
        if cube.path == None:
            cube.path = rrt_setup([pose_x, pose_y], cube.point, 100, 1)
        if(current_point < len(cube.path)):
            GOAL_X = x_waypoints[current_state]
            GOAL_Y = y_waypoints[current_state]
            if(current_state != size-1):
                GOAL_THETA = math.atan2(y_waypoints[current_state + 1] - GOAL_Y, x_waypoints[current_state+1] - GOAL_X)
            else:
                if cube.aisle == 1 or cube.aisle == 3:
                    GOAL_THETA = 1.57079633
                else:
                    GOAL_THETA = 1.57079633*3
    
        
    
        #print(robot_parts[0].getMaxVelocity()) #To get MAX_SPEED
    
        # STEP 2.1: Calculate error with respect to current and goal position
        p = ((pose_x - GOAL_X)**2+(pose_y - GOAL_Y)**2)**(1/2) #POSITION ERROR
        #print(p)
        a = math.atan2(GOAL_Y - pose_y, GOAL_X - pose_x) - pose_theta #BEARING ERROR
        
        n = GOAL_THETA - pose_theta #HEADING ERROR
       
        dX = .45*p
        dTheta = 1.9*a - .1*n
        
        vL = (dX-dTheta/2*AXLE_LENGTH)/WHEEL_RADIUS
        vR = (dX+dTheta/2*AXLE_LENGTH)/WHEEL_RADIUS 
        
        if(dX < 0.1 and dX > -0.1 and current_state < size):
            current_point += 1  
            if current_state >= len(cube.path): #Next cube
                current_cube += 1
                current_point = 0
                waiting = True
                if current_cube >= len(cube_list):
                    vR = 0
                    vL = 0
                    waiting = True
                    #STOP PROGRAM
                
     
    if waiting:
        vR = 0
        vL = 0    
    robot_parts["wheel_left_joint"].setVelocity(vL)
    robot_parts["wheel_right_joint"].setVelocity(vR)
    
    
    
    
    
    #####################################################
    #                 TELEOMETRY OF GRIPPER             #
    #####################################################
    if map_finished and waiting:
        robot_parts={}
        for i, part_name in enumerate(part_names):
            robot_parts[part_name]=robot.getDevice(part_name)
            robot_parts[part_name].setPosition(float(target_pos[i]))
            robot_parts[part_name].setVelocity(robot_parts[part_name].getMaxVelocity() / 2.0)
        
    #update sensors
        sensorVal = np.zeros(15)
        sensorVal[4]=sensor["arm_1_joint_sensor"].getValue()
        sensorVal[5]=sensor["arm_2_joint_sensor"].getValue()
        sensorVal[6]=sensor["arm_3_joint_sensor"].getValue()
        sensorVal[7]=sensor["arm_4_joint_sensor"].getValue()
        sensorVal[8]=sensor["arm_5_joint_sensor"].getValue()
        sensorVal[9]=sensor["arm_6_joint_sensor"].getValue()
        sensorVal[10]=sensor["arm_7_joint_sensor"].getValue()
    # input forward kinematic to get current EE positon
        current_joint_positions= sensorVal
        current_EE = my_chain.forward_kinematics(current_joint_positions)
        #print("current_EE at", current_EE[:3,3])
        #print(current_joint_positions)
        #print(len(my_chain),my_chain)
    # when readystate 0: normal op, readystate 1: loading position lock, readystate 2: raised position
        if ready == 0:
            ik=my_chain.inverse_kinematics(rel_pos, initial_position=current_joint_positions, target_orientation = orient,orientation_mode ="X")
            #target_pos = (-0.98, 0.98, tl,ik[4], ik[5], ik[6], ik[7], ik[8], ik[9], ik[10], 0, 0,eel,eer) 
        elif ready == 1:
            ik=my_chain.inverse_kinematics((0.37338795, -0.09961587,  0.18001796), initial_position=current_joint_positions)
            print("lock",ready)
        elif ready ==2: 
            ik=my_chain.inverse_kinematics((0.58078921, 0.50225883, 0.58368313), initial_position=current_joint_positions, target_orientation =(1,0,0),orientation_mode ="X")
            print("lock",ready)
        #sensitivity modifier
        mod = 0.01
    # IK teleoperation control, X axis(forward back): WS, Y axis(Left right):QA, Z axis(up down) ED
    #grapper:FG, manual orientation overide(tilt, bow) TB.
        key = keyboard.getKey()
        while(keyboard.getKey() != -1): pass
        if key == ord('W'):
            #print("input")
            goal_pos[0] = goal_pos[0]+mod
        elif key == ord('S'):
            goal_pos[0] = goal_pos[0]-mod
        elif key == ord('Q'):
            #print("input")
            goal_pos[1] = goal_pos[1]+mod
        elif key == ord('A'):
            goal_pos[1] = goal_pos[1]-mod
        elif key == ord('E'):
            goal_pos[2] = goal_pos[2]+mod
        elif key == ord('D'):
            goal_pos[2] = goal_pos[2]-mod
        elif key == ord('X'):
            tl = tl+0.02
        elif key == ord('Z'):
            tl = tl-0.02
        
        elif key == ord('F'):
            if eel > 0 and eer>0:
                eel =eel-0.001
                eer =eer-0.001
        elif key == ord('G'):
            if eel<0.045 and eer< 0.045:
                eel = eel+0.001
                eer = eer+0.001
        elif key == ord('R'):
            ready =2
        elif key == ord('T'):
            orient[0] = orient[0]+0.01
            print(orient)
        elif key == ord('B'):
            orient[0] = orient[0]-0.01
            print(orient)
        elif key == ord('L'):
                ready = 1
                print("lock")
        elif key == ord('U'):
                ready = 0
                print("unlocked")
    # stage relative EE position for enxt update
        rel_pos = goal_pos
        
    # update motor pos with IK output
        target_pos = (-0.50, 0.98, tl,ik[4], ik[5], ik[6], ik[7], ik[8], ik[9], ik[10], vL, vR,eel,eer)
        #target_pos = (0.0, 0.98, 0.35, 1.3 , 0.05, -1.5, 1.8, 1.32, 0.0, 1.51, '0', '0',0.045,0.045)
    
    
        robot_parts={}
        for i, part_name in enumerate(part_names):
            robot_parts[part_name]=robot.getDevice(part_name)
            robot_parts[part_name].setPosition(float(target_pos[i]))
            
    key = keyboard.getKey()
    if key == ord('M'):
            waiting = False
            print("Cube Retreived")    
        
    #####################################################
    #     OBJECT DETECTION                              #
    #####################################################
    if not map_finished:
        cube_list_made = False
        size = len(objects)
        print(f"OBJECTS length is {size}")
        for object in camera.getRecognitionObjects():
                if object.getColors() == [1.0, 1.0, 0.0] or object.getColors() == [0.0, 1.0, 0.0]:
                    if len(objects) == 0:
                        objects.append(object)
                        
                    check = False    
                    for obj in objects:
                        if obj.getId() == object.getId():
                            check = True
                            
                    if check == False:
                        objects.append(object)
                         
            #print(len(objects))                        
            #for object in objects:
                #print(object.getPosition())   
    elif cube_list_made == False:
        map_bounds = [16,29]
        map = np.load("map.npy")
        map = make_boundaries(map)
        cube_list_made = True
        for obj in objects:
            point = obj.getPosition()
            cubex = point[0]
            cubey = point[1]
            cubepos = [cubey + 7.56, cubex + 5 + 9.5] 
            closest = 10
            
            if cubepos[0] - aisle_one_x < closest:
                cube_aisle = 1
                closest = cubepos[0] - aisle_one_x
                
            if cubepos[0] - aisle_two_x < closest:
                cube_aisle = 2
                cubepos[0] - aisle_two_x    
                
            if cubepos[0] - aisle_three_x < closest:
                cube_aisle = 3
                cubepos[0] - aisle_three_x    
                
            if cubepos[0] - aisle_four_x < closest:
                cube_aisle = 4
                cubepos[0] - aisle_four_x  
            while not state_is_valid(cubepos, map_bounds, map):
                if cube.aisle == 1: 
                    if cubepos[0] > aisle_one_x:
                        cubepos[0] -= 0.001   
                    if cubepos[0] < aisle_one_x:
                        cubepos[0] += 0.001   
                        
                if cube.aisle == 2: 
                    if cubepos[0] > aisle_two_x:
                        cubepos[0] -= 0.001   
                    if cubepos[0] < aisle_two_x:
                        cubepos[0] += 0.001   
                        
                if cube.aisle == 3: 
                    if cubepos[0] > aisle_three_x:
                        cubepos[0] -= 0.001   
                    if cubepos[0] < aisle_three_x:
                        cubepos[0] += 0.001   
                        
                if cube.aisle == 4: 
                    if cubepos[0] > aisle_four_x:
                        cubepos[0] -= 0.001   
                    if cubepos[0] < aisle_four_x:
                        cubepos[0] += 0.001   
            cube_list.append(Cube(cubepos, aisle=cube_aisle))  
            print("Cube added") 
    #####################################################
    #                    Global Position                #
    #####################################################
    
    n = compass.getValues()
    rad = ((math.atan2(n[0], n[1])))
    pose_theta = rad-1.570796-3.14159263
    
    while pose_theta < -2:
        pose_theta += 3.14159263*2
    while pose_theta > 3.14159263*2:
        pose_theta -= 3.14159263*2
        
    pose_y = gps.getValues()[0] + 5 + 9.5
    pose_x = -gps.getValues()[1] + 7.56
    
    #distL = motor.getPositionSensor().getValue()
    #distR = motor.getPositionSensor().getValue()
    #distL = vL/MAX_SPEED * MAX_SPEED_MS * timestep/1000.0
    #distR = vR/MAX_SPEED * MAX_SPEED_MS * timestep/1000.0
    #pose_x += (distL+distR) / 2.0 * math.cos(pose_theta)
    #pose_y += (distL+distR) / 2.0 * math.sin(pose_theta)
    #pose_theta += (distR-distL)/AXLE_LENGTH
    print("X: %f Y: %f Theta: %f " % (pose_x,pose_y,pose_theta))
    
    
    
    robot_parts["wheel_left_joint"].setVelocity(vL)
    robot_parts["wheel_right_joint"].setVelocity(vR)