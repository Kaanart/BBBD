import time
from library.robot_small import Robot # or robot_big
from library.detector import Detector
# Added get_password to the imports
from library.utils import get_team_robot_id, get_password, is_tag_within_distance

# 1. Get credentials first
team_id, robot_id = get_team_robot_id()
password = get_password() # This is the 'authorization' argument

# 2. Initialize Robot with the required arguments
# Note: Ensure your local robot_small.py reflects these arguments
robot = Robot(team_id=team_id, authorization=password) 

detector = Detector(is_mirte_master=False)

print(f"Testing Robot {robot_id} on Team {team_id}")

# ... rest of your test code ...

import time
from library.robot_small import Robot # or robot_big
from library.detector import Detector
from library.utils import get_team_robot_id, is_tag_within_distance

robot = Robot()
detector = Detector(is_mirte_master=False)
team_id, robot_id = get_team_robot_id()

print(f"Testing Robot {robot_id} on Team {team_id}")

# 1. Test Motors
print("Driving forward...")
robot.drive(50, 50)
time.sleep(1)
robot.drive(0, 0)

# 2. Test Camera
print("Looking for tags...")
tags = detector.detect_objective_tags()
if tags:
    for tag in tags:
        dist_check = is_tag_within_distance(tag)
        print(f"Found Tag {tag.tag_id}. Close enough to score? {dist_check}")
else:
    print("No tags seen. Check camera connection/lighting.")