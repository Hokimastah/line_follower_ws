#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge, CvBridgeError
import cv2
import numpy as np
import time

class LineFollower(Node):
    def __init__(self):
        super().__init__('line_follower_node')

        # Parameters
        self.left_topic = '/left_color_sensor/image_raw'
        self.center_topic = '/center_color_sensor/image_raw'
        self.right_topic = '/right_color_sensor/image_raw'
        self.front_topic = '/front_color_sensor/image_raw'
        self.cmd_vel_topic = '/cmd_vel'

        # Threshold / speed
        self.threshold_hitam = 140   # dinaikkan (fix stuck)
        self.kecepatan_jalan = 0.20
        self.kecepatan_putar = 1.7

        # forward distances (as time)
        self.forward_speed = 0.25
        self.forward_distance1 = 0.8
        self.forward_distance2 = 1.00
        self.forward_duration1 = self.forward_distance1 / self.forward_speed
        self.forward_duration2 = self.forward_distance2 / self.forward_speed

        # turn duration
        self.turn_duration = 1.0

        # state machine
        self.state = "LINE_FOLLOWER"
        self.turn_direction = 0.0
        self.turn_start_time = 0.0
        self.forward_start_time = 0.0

        # searching params
        self.search_direction = 1
        self.search_start_time = 0.0
        self.search_current_duration = 0.6
        self.search_angle_step = 0.6

        # sensor data
        self.cam_left_avg = 255.0
        self.cam_center_avg = 255.0
        self.cam_right_avg = 255.0

        self.last_front_frame = None

        self.bridge = CvBridge()
        self.cmd_vel_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)

        self.create_subscription(Image, self.left_topic, self.cb_left, 10)
        self.create_subscription(Image, self.center_topic, self.cb_center, 10)
        self.create_subscription(Image, self.right_topic, self.cb_right, 10)
        self.create_subscription(Image, self.front_topic, self.cb_front, 10)

        self.timer = self.create_timer(0.1, self.control_loop)

        self.get_logger().info("LineFollower started.")

    # -------------------------
    # Callbacks
    # -------------------------
    def compute_brightness_from_msg(self, msg):
        try:
            img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            return float(np.mean(gray)), img
        except:
            return 255.0, None

    def cb_left(self, msg):
        val, _ = self.compute_brightness_from_msg(msg)
        self.cam_left_avg = val

    def cb_center(self, msg):
        val, _ = self.compute_brightness_from_msg(msg)
        self.cam_center_avg = val

    def cb_right(self, msg):
        val, _ = self.compute_brightness_from_msg(msg)
        self.cam_right_avg = val

    def cb_front(self, msg):
        try:
            self.last_front_frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except:
            self.last_front_frame = None

    # -------------------------
    # Detect color
    # -------------------------
    def detect_color_action(self):
        if self.last_front_frame is None:
            return 0.0

        try:
            hsv = cv2.cvtColor(self.last_front_frame, cv2.COLOR_BGR2HSV)
            mask_red = cv2.inRange(hsv, np.array([0,70,50]), np.array([10,255,255])) + \
                       cv2.inRange(hsv, np.array([170,70,50]), np.array([180,255,255]))
            red_pixels = cv2.countNonZero(mask_red)

            mask_green = cv2.inRange(hsv, np.array([35,70,50]), np.array([85,255,255]))
            green_pixels = cv2.countNonZero(mask_green)

            if red_pixels > green_pixels and red_pixels > 300:
                return 1.0
            if green_pixels > red_pixels and green_pixels > 300:
                return -1.0
            return 0.0
        except:
            return 0.0

    # -------------------------
    # SEARCHING LOGIC (fixed)
    # -------------------------
    def do_searching(self, twist):

        # jika garis ketemu → exit searching
        if (self.cam_left_avg < self.threshold_hitam or
            self.cam_center_avg < self.threshold_hitam or
            self.cam_right_avg < self.threshold_hitam):
            self.get_logger().info("SEARCHING: Line found → return to LINE_FOLLOWER")
            self.state = "LINE_FOLLOWER"
            return

        now = time.time()
        elapsed = now - self.search_start_time

        # sweeping ongoing
        if elapsed < self.search_current_duration:
            twist.angular.z = float(self.search_direction) * 0.4   # diperlambat (fix)
            twist.linear.x = 0.0
            self.cmd_vel_pub.publish(twist)
            return

        # sweeping selesai → ganti arah dan tambah sweep time
        self.search_direction *= -1
        self.search_start_time = now
        self.search_current_duration += self.search_angle_step

        # reset sweep range kalau sudah terlalu besar
        if self.search_current_duration > 5.0:
            self.search_current_duration = 0.6
            self.search_start_time = now   # FIX penting

    # -------------------------
    # MAIN CONTROL LOOP
    # -------------------------
    def control_loop(self):
        twist = Twist()

        # -------------------------
        # STATE FORWARD BEFORE TURN
        # -------------------------
        if self.state == 'FORWARD_BEFORE_TURN':
            elapsed = time.time() - self.forward_start_time
            if elapsed < self.forward_duration1:
                twist.linear.x = self.forward_speed
                self.cmd_vel_pub.publish(twist)
                return
            self.state = 'TURNING'
            self.turn_start_time = time.time()
            return

        # -------------------------
        # TURNING
        # -------------------------
        if self.state == 'TURNING':
            elapsed = time.time() - self.turn_start_time
            if elapsed < self.turn_duration:
                twist.angular.z = self.turn_direction * self.kecepatan_putar
                self.cmd_vel_pub.publish(twist)
                return
            self.state = 'FORWARD_AFTER_TURN'
            self.forward_start_time = time.time()
            return

        # -------------------------
        # FORWARD AFTER TURN
        # -------------------------
        if self.state == 'FORWARD_AFTER_TURN':
            elapsed = time.time() - self.forward_start_time
            if elapsed < self.forward_duration2:
                twist.linear.x = self.forward_speed
                self.cmd_vel_pub.publish(twist)
                return
            self.state = 'LINE_FOLLOWER'
            return

        # -------------------------
        # SEARCHING
        # -------------------------
        if self.state == 'SEARCHING_LINE':
            self.do_searching(twist)
            return

        # -------------------------
        # LINE FOLLOWER DEFAULT
        # -------------------------
        color_dir = self.detect_color_action()
        if color_dir != 0.0:
            self.cmd_vel_pub.publish(Twist())
            self.turn_direction = color_dir
            self.state = 'FORWARD_BEFORE_TURN'
            self.forward_start_time = time.time()
            return

        # line detection
        left = self.cam_left_avg < self.threshold_hitam
        center = self.cam_center_avg < self.threshold_hitam
        right = self.cam_right_avg < self.threshold_hitam

        # lost line → searching mode
        if not left and not center and not right:
            self.get_logger().info("LINE LOST → SEARCHING")
            self.state = "SEARCHING_LINE"
            self.search_start_time = time.time()
            self.search_current_duration = 0.6
            self.search_direction = 1
            return

        # normal PID-like control
        if center:
            twist.linear.x = self.kecepatan_jalan
        elif left:
            twist.linear.x = self.kecepatan_jalan * 0.6
            twist.angular.z = self.kecepatan_putar
        elif right:
            twist.linear.x = self.kecepatan_jalan * 0.6
            twist.angular.z = -self.kecepatan_putar

        self.cmd_vel_pub.publish(twist)


def main(args=None):
    rclpy.init(args=args)
    node = LineFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_vel_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
