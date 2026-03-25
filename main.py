import time
import rclpy
from rclpy.node import Node 
import math
from sensor_msgs.msg import Image
from enum import Enum
import struct
import numpy as np
import random
import atexit

from library.robot_small import Robot
#from library.detector import Detector
from library.communication import Communication
import library.utils as utils


###### Setup #####
rclpy.init()

team_id, robot_id = utils.get_team_robot_id()
password = utils.get_password()

robot = Robot(team_id, password)
communication = Communication("172.18.0.2:8000", team_id, robot_id, password)
#detector = Detector(False)

stopped = False
robot_position = None
objectives = []

###### Callbacks #####
def on_receive_location(x, y, angle, visible, last_seen):
    # This is called whenever the server sends the location of the robot
    # print("location received!")
    robot_position = {"x": x, "y": y, "angle": angle, "visible": visible, "last_seen": last_seen}

def on_receive_start():
    # This is called when the competition is started (and every 10 seconds during the competition)
    # print("start received :)")
    stopped = False

def on_receive_stop():
    # This is called when the competition is paused (and every 10 seconds while it is paused). You MUST stop your robot when this is called!
    # print("stop received :(")
    stopped = True
    robot.drive(0, 0)

def on_receive_objective(from_team_id, from_robot_id, tag_id, x, y, angle, visible, last_seen):
    # This is called when another robot tells you they discovered an objective (id tag_id). It includes the position of the other robot
    print("new objective?")
    new_objective = {
        "tag_id": tag_id,
        "x": x,
        "y": y,
        "found_by_team": team_id,
        "found_by_robot": robot_id,
        "angle": angle,
        "visible": visible,
        "last_seen": last_seen
    }
    objectives.append(new_objective)

def on_receive_custom(from_team_id, from_robot_id, internal_type, bytes):
    # This is called whenever another robot sends a custom message
    print("custom received!", internal_type)
    if internal_type == 12:
        try:
            a, b = struct.unpack("<BB", bytes)
            print(a,b)
        except Exception as e:
            print("Could not parse message")

communication.register_callback_location(on_receive_location)
communication.register_callback_start(on_receive_start)
communication.register_callback_stop(on_receive_stop)
communication.register_callback_objective(on_receive_objective)
communication.register_callback_custom(on_receive_custom)

"""
##### Main loop #####
# Send a custom message to itself (internal type 99, contents is two 8-bit integers (BB): 123 and 45)
# You should see the robot receive this message as well
communication.send_custom_msg(team_id, robot_id, 99, struct.pack("<BB", 123, 45))

# Drive forward for 2 seconds
driving_time = 10
speed = 50
t_end = time.time() + driving_time
while time.time() < t_end:
    # Drive by specifying the speed of the left and right motor
    robot.drive(speed, speed + speed)
    # Print the detected april tags
    tags = detector.detect_objective_tags()
    for tag in tags:
        print(f"Tag {tag.tag_id}, within distance: {utils.is_tag_within_distance(tag)}")

"""
def dead():
    print("\nSIGINT received! Stopping robot before shutdown...")
    robot.drive(0,0)
    rclpy.shutdown()
atexit.register(dead)

def levy_time():
    # heavy-tailed distribution
    return random.paretovariate(1.5)


#Our main loop
default_speed = 50
driving_time = 200
randomWalk=0
tick=0
t_end = time.time() + driving_time
try:
    t = min(levy_time(), 5)+time.time()  # cap max time
    while time.time() < t_end:
        # print(f"left: {robot.distance_left}")
        # print(f"right: {robot.distance_right}")
        # if robot.distance_right is not None and robot.distance_right <= 0.35:
        #     robot.drive(default_speed, -default_speed)
        #     randomWalk=0
        #     continue
        # if robot.distance_left is not None and robot.distance_left <= 0.35:
        #     robot.drive(-default_speed, default_speed)
        #     randomWalk=0
        #     continue
        # else:
        #     if(time.time()-tick>0.1):
        #         randomWalk=randomWalk+20*random.random()
        #         tick=time.time()
        #     if(randomWalk>100):
        #         if(random.random()>0.5):
        #             for i in range(int(100*random.random())):
        #                 robot.drive(-default_speed, default_speed)
        #         else:
        #             for i in range(int(30*random.random())):
        #                 robot.drive(default_speed, -default_speed)
        #         randomWalk=0
        #     else:
        #         robot.drive(default_speed, default_speed)  
        robot.drive(default_speed, default_speed)
        print(robot.distance_left)
        print(robot.distance_right)
            # obstacle avoidance
        if robot.distance_left is not None and robot.distance_left <= 0.35:
            k=time.time()
            while time.time()-k<0.2:
                robot.drive(-default_speed, default_speed) 
            continue # turn right
        elif robot.distance_right is not None and robot.distance_right <= 0.35:
            k=time.time()
            while time.time()-k<0.2:
                robot.drive(default_speed, -default_speed)  # turn left
            continue

        if(time.time()-t>0):
            turn = random.choice([-1, 1])
            i=time.time()
            while time.time()-i<0.2:
                robot.drive(default_speed * turn, -default_speed * turn)
            t=min(levy_time(), 5)+time.time()
except KeyboardInterrupt:
    print("stop")   
finally:
    robot.drive(0,0)                                                                       




##### Shutdown nicely #####
robot.drive(0,0)
time.sleep(0.5)
rclpy.shutdown()