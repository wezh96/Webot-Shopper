"""grocery controller."""

# Nov 2, 2022
#import ikpy
from ikpy.chain import Chain
from ikpy.link import OriginLink, URDFLink
from controller import Robot, Motor, Camera, RangeFinder, Lidar, Keyboard
import math
import numpy as np

#Initialization
print("=== Initializing Grocery Shopper...")
#Consts
MAX_SPEED = 7.0  # [rad/s]
MAX_SPEED_MS = 0.633 # [m/s]
AXLE_LENGTH = 0.4044 # m
MOTOR_LEFT = 10
MOTOR_RIGHT = 11
N_PARTS = 12
LIDAR_ANGLE_BINS = 667
LIDAR_SENSOR_MAX_RANGE = 5.5 # Meters
LIDAR_ANGLE_RANGE = math.radians(240)

# create the Robot instance.
robot = Robot()

# get the time step of the current world.
timestep = int(robot.getBasicTimeStep())

# The Tiago robot has multiple motors, each identified by their names below
part_names = ("head_2_joint", "head_1_joint", "torso_lift_joint", "arm_1_joint",
              "arm_2_joint",  "arm_3_joint",  "arm_4_joint",      "arm_5_joint",
              "arm_6_joint",  "arm_7_joint",  "wheel_left_joint", "wheel_right_joint",
              "gripper_left_finger_joint","gripper_right_finger_joint")



# All motors except the wheels are controlled by position control. The wheels
target_pos = (0, 0.98, 0.35, 0.07, 0.07, -2.1, 0.8, 1.32, 0.0, 1.41, 0, 0,0.045,0.045)
robot_parts={}
for i, part_name in enumerate(part_names):
    robot_parts[part_name]=robot.getDevice(part_name)
    robot_parts[part_name].setPosition(float(target_pos[i]))
    robot_parts[part_name].setVelocity(robot_parts[part_name].getMaxVelocity() / 2.0)
robot_parts["wheel_left_joint"].setVelocity(0)
robot_parts["wheel_right_joint"].setVelocity(0)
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

# Odometry
pose_x     = 0
pose_y     = 0
pose_theta = 0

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
#-----------------------------------------------------------------------
# Main Loop
while robot.step(timestep) != -1:

#-------test positions
    #target_pos = (0.0, 0.0, 0.35, 0.07, 1.00, -3.16, 1.27, 1.32, 0.0, 1.41, 'inf', 'inf',0.045,0.045)
    #target_pos = (0, 0.98, 0.35, 0.07, 0.07, -2.1, 0.8, 1.32, 0.0, 1.41, 'inf', 'inf',0.045,0.045)
    #target_pos = (0, 0.98, 0.35, 2, 0, -2.1, 0.8, 1.32, 0.0, 1.41, 0, 0,0.045,0.045)
    #j_pos = (0.35,0, 2, 0, -2.1, 0.8, 1.32, 0.0, 1.41,0,0,0)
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
    #print(len(my_chain),my_chain)
# when readystate 0: normal op, readystate 1: loading position lock, readystate 2: raised position
    if ready == 0:
        ik=my_chain.inverse_kinematics(rel_pos, initial_position=current_joint_positions,target_orientation = orient,orientation_mode ="X")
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
    target_pos = (-0.50, 0.98, tl,ik[4], ik[5], ik[6], ik[7], ik[8], ik[9], ik[10], 0, 0,eel,eer)
    #target_pos = (0.0, 0.98, 0.35, 1.3 , 0.05, -1.5, 1.8, 1.32, 0.0, 1.51, '0', '0',0.045,0.045)
     
    robot_parts={}
    for i, part_name in enumerate(part_names):
        robot_parts[part_name]=robot.getDevice(part_name)
        robot_parts[part_name].setPosition(float(target_pos[i]))