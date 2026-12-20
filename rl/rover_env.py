import math
import subprocess
import time

import gymnasium as gym
from gymnasium import spaces
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class RoverGazeboEnv(gym.Env):
    """Gymnasium environment for Adaptive Rover in Gazebo Harmonic (ROS 2 Jazzy)."""

    metadata = {"render_modes": []}

    def __init__(self, goal_xy=(3.0, 2.0), max_steps: int = 150, use_lidar: bool = False, **kwargs):
        super().__init__()

        if not rclpy.ok():
            rclpy.init()

        self.node = rclpy.create_node("rover_rl_env")

        # Goal coordinates and episode limit
        self.goal_x = float(goal_xy[0])
        self.goal_y = float(goal_xy[1])
        self.max_steps = max_steps
        self.goal_tolerance = 0.35
        self.use_lidar = use_lidar

        # Latest odometry state
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.odom_received = False

        # ROS 2 publishers & subscribers
        self.cmd_pub = self.node.create_publisher(Twist, "/cmd_vel", 10)
        self.odom_sub = self.node.create_subscription(
            Odometry, "/odom", self._odom_callback, 10
        )

        # Action space: [linear_x (m/s), angular_z (rad/s)]
        self.action_space = spaces.Box(
            low=np.array([0.0, -1.0], dtype=np.float32),
            high=np.array([0.6, 1.0], dtype=np.float32),
            dtype=np.float32,
        )

        # Observation space: [x, y, yaw, dist_to_goal, angle_to_goal]
        self.observation_space = spaces.Box(
            low=np.array([-20.0, -20.0, -math.pi, 0.0, -math.pi], dtype=np.float32),
            high=np.array([20.0, 20.0, math.pi, 30.0, math.pi], dtype=np.float32),
            dtype=np.float32,
        )

        self.steps = 0
        self.prev_dist = 0.0

    def _odom_callback(self, msg: Odometry):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.yaw = math.atan2(siny_cosp, cosy_cosp)
        self.odom_received = True

    def _spin_for_odom(self, count: int = 3, timeout_sec: float = 0.05):
        for _ in range(count):
            rclpy.spin_once(self.node, timeout_sec=timeout_sec)

    def _get_dist_to_goal(self) -> float:
        return math.hypot(self.goal_x - self.x, self.goal_y - self.y)

    def _get_angle_to_goal(self) -> float:
        target_angle = math.atan2(self.goal_y - self.y, self.goal_x - self.x)
        diff = target_angle - self.yaw
        return math.atan2(math.sin(diff), math.cos(diff))

    def _get_obs(self) -> np.ndarray:
        dist = self._get_dist_to_goal()
        angle = self._get_angle_to_goal()
        return np.array(
            [self.x, self.y, self.yaw, dist, angle], dtype=np.float32
        )

    def _reset_rover_pose(self):
        stop_msg = Twist()
        self.cmd_pub.publish(stop_msg)

        req = (
            'name: "adaptive_rover", '
            'position: {x: 0.0, y: 0.0, z: 0.2}, '
            'orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}'
        )
        subprocess.run(
            [
                "gz", "service",
                "-s", "/world/rover_world/set_pose",
                "--reqtype", "gz.msgs.Pose",
                "--reptype", "gz.msgs.Boolean",
                "--timeout", "2000",
                "--req", req,
            ],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            check=False,
        )

        self._spin_for_odom(count=5, timeout_sec=0.05)
        time.sleep(0.1)

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)

        self._reset_rover_pose()

        self.steps = 0
        obs = self._get_obs()
        self.prev_dist = self._get_dist_to_goal()

        return obs, {}

    def step(self, action):
        self.steps += 1

        twist = Twist()
        twist.linear.x = float(np.clip(action[0], 0.0, 0.6))
        twist.angular.z = float(np.clip(action[1], -1.0, 1.0))
        self.cmd_pub.publish(twist)

        time.sleep(0.1)
        self._spin_for_odom(count=3, timeout_sec=0.02)

        obs = self._get_obs()
        dist = self._get_dist_to_goal()

        progress = self.prev_dist - dist
        reward = (progress * 10.0) - 0.05
        self.prev_dist = dist

        terminated = False
        truncated = False

        if dist < self.goal_tolerance:
            reward += 50.0
            terminated = True
            self.cmd_pub.publish(Twist())
        elif self.steps >= self.max_steps:
            truncated = True
            self.cmd_pub.publish(Twist())

        return obs, float(reward), terminated, truncated, {}

    def close(self):
        self.cmd_pub.publish(Twist())
        self.node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
