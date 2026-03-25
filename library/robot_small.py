import time
import rclpy
from rclpy.node import Node 
import math
import numpy as np
from queue import Queue
from std_msgs.msg import Int32
from library.utils import angle_difference
import atexit

from sensor_msgs.msg import Range
import threading


class Robot:
    def __init__(self, team_id, authorization):    
        # control parameters
        self.kp_linear = 0.6
        self.kp_angular = 2.5

        self.max_linear_speed = 0.4
        self.max_angular_speed = 0.8

        self.linear_threshold = 0.1
        self.angular_threshold = 0.1

        self.leftFactor=1
        self.rightFactor=0.75

        self.stop_driving_forward_angle = math.pi / 2
        self.slower_driving_forward_angle = 0.4

        self.poll_freq = 0.01

        
        self.node = Node(f"robot")

        self.pub_motor_left = self.node.create_publisher(Int32, '/io/motor/left/speed', 10)
        self.pub_motor_right = self.node.create_publisher(Int32, '/io/motor/right/speed', 10)
        def dead():
            self.drive(0,0)
            rclpy.shutdown()
        atexit.register(dead)
    

        # Ultrasonic distances in metres
        self.distance_left = None
        self.distance_right = None

        self.node.create_subscription(Range, '/io/distance/left', self._on_distance_left, 10)
        self.node.create_subscription(Range, '/io/distance/right', self._on_distance_right, 10)

        threading.Thread(target=self._spin, daemon=True).start()

    def _spin(self):
        while rclpy.ok():
            rclpy.spin_once(self.node, timeout_sec=0)

    def drive(self, right_motor_speed, left_motor_speed):
        """
        Detect AprilTags in the provided image.

        Example:
            tags = detector.detect_objective_tag()
            if tags:
                for tag in tags:
                    # tag.tag_id (int): ID of the detected tag
                    # tag.center (tuple[float, float]): X, Y coordinates of tag center
                    # tag.corners (numpy.ndarray): 4x2 array of tag corners
                    # tag.hamming (int): Number of corrected bits
                    # tag.decision_margin (float): Confidence of detection
                    print(f"Tag ID: {tag.tag_id}, Center: {tag.center}")
                    communication.send_objective(utils.get_team_from_tag_id(tag.tag_id), tag.tag_id)

        Returns:
            list:
                - List of detected AprilTag objects
                - Empty list if no image is available
        """

        msg_right = Int32()
        msg_left = Int32()

        msg_right.data = int( right_motor_speed*self.rightFactor)
        msg_left.data = int( left_motor_speed*self.leftFactor)

        self.pub_motor_left.publish(msg_left)
        self.pub_motor_right.publish(msg_right)

    def _on_distance_left(self, msg: Range):
        if msg.min_range <= msg.range <= msg.max_range:
            self.distance_left = msg.range

    def _on_distance_right(self, msg: Range):
        if msg.min_range <= msg.range <= msg.max_range:
            self.distance_right = msg.range