#!/usr/bin/env python3
"""ROS2 bridge that runs a trained GLEAM checkpoint inside AEDE.

It subscribes to:
- /state_estimation (nav_msgs/Odometry)
- /registered_scan (sensor_msgs/PointCloud2)

And publishes:
- /way_point (geometry_msgs/PointStamped)
- /speed (std_msgs/Float32)
- /runtime (std_msgs/Float32)

The goal is to reuse the existing local_planner/pathFollower stack without changing C++ nodes.
"""

import math
import os
import sys
import time
import importlib
from collections import deque
from typing import Deque, Optional

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Float32


def quaternion_to_euler(ox: float, oy: float, oz: float, ow: float):
    """Convert quaternion to roll/pitch/yaw."""
    sinr_cosp = 2.0 * (ow * ox + oy * oz)
    cosr_cosp = 1.0 - 2.0 * (ox * ox + oy * oy)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (ow * oy - oz * ox)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(math.pi / 2.0, sinp)
    else:
        pitch = math.asin(sinp)

    siny_cosp = 2.0 * (ow * oz + ox * oy)
    cosy_cosp = 1.0 - 2.0 * (oy * oy + oz * oz)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


class GleamPolicyBridge(Node):
    def __init__(self):
        super().__init__("gleam_policy_bridge")

        # Paths/model
        self.declare_parameter("gleam_repo", "/home/lzz/GLEAM")
        self.declare_parameter("ckpt_path", "")
        self.declare_parameter("device", "cpu")
        self.declare_parameter("deterministic", True)

        # Observation/config (should match training defaults unless intentionally changed)
        self.declare_parameter("buffer_size", 30)
        self.declare_parameter("grid_size", 128)
        self.declare_parameter("grid_resolution", 0.5)
        self.declare_parameter("map_center_x", 0.0)
        self.declare_parameter("map_center_y", 0.0)
        self.declare_parameter("center_map_on_first_odom", True)
        self.declare_parameter("max_abs_z_rel", 2.5)
        self.declare_parameter("scan_subsample", 4)

        # Control mapping
        self.declare_parameter("publish_hz", 5.0)
        self.declare_parameter("waypoint_step_m", 2.0)
        self.declare_parameter("action_in_body_frame", True)
        self.declare_parameter("speed", 1.0)
        self.declare_parameter("frame_id", "map")

        self.gleam_repo = str(self.get_parameter("gleam_repo").value)
        self.ckpt_path = os.path.abspath(os.path.expanduser(str(self.get_parameter("ckpt_path").value)))
        self.device = str(self.get_parameter("device").value)
        self.deterministic = bool(self.get_parameter("deterministic").value)

        self.buffer_size = int(self.get_parameter("buffer_size").value)
        self.grid_size = int(self.get_parameter("grid_size").value)
        self.grid_resolution = float(self.get_parameter("grid_resolution").value)
        self.map_center_x = float(self.get_parameter("map_center_x").value)
        self.map_center_y = float(self.get_parameter("map_center_y").value)
        self.center_map_on_first_odom = bool(self.get_parameter("center_map_on_first_odom").value)
        self.max_abs_z_rel = float(self.get_parameter("max_abs_z_rel").value)
        self.scan_subsample = max(1, int(self.get_parameter("scan_subsample").value))

        self.publish_hz = float(self.get_parameter("publish_hz").value)
        self.waypoint_step_m = float(self.get_parameter("waypoint_step_m").value)
        self.action_in_body_frame = bool(self.get_parameter("action_in_body_frame").value)
        self.speed_value = float(self.get_parameter("speed").value)
        self.frame_id = str(self.get_parameter("frame_id").value)

        if not os.path.isdir(self.gleam_repo):
            raise RuntimeError(f"gleam_repo does not exist: {self.gleam_repo}")
        if not self.ckpt_path:
            raise RuntimeError("ckpt_path is empty; set --ros-args -p ckpt_path:=/abs/path/to/rl_model_xxx_steps.zip")
        if not os.path.isfile(self.ckpt_path):
            raise RuntimeError(f"Checkpoint file does not exist: {self.ckpt_path}")

        # Ensure local GLEAM fork is imported (custom PPO_Grid_Obs and policies).
        if self.gleam_repo not in sys.path:
            sys.path.insert(0, self.gleam_repo)

        # Backward compatibility: older checkpoints may reference `gleam.*`.
        self._install_legacy_gleam_aliases()

        from gleam_lab.network.encoder import Encoder_GLEAM  # noqa: F401
        from stable_baselines3.ppo.ppo_grid_obs import PPO_Grid_Obs

        self.get_logger().info(f"Loading checkpoint: {self.ckpt_path}")
        self.model = PPO_Grid_Obs.load(self.ckpt_path, device=self.device)
        self.get_logger().info(f"Model loaded on {self.device}")

        self.obs_dim_expected = int(np.prod(self.model.observation_space.shape))

        self.pose_history: Deque[np.ndarray] = deque(maxlen=self.buffer_size)
        self.ego_map = np.full((self.grid_size, self.grid_size), -1.0, dtype=np.float32)

        self.have_odom = False
        self.current_pose = np.zeros((6,), dtype=np.float32)  # x,y,z,roll,pitch,yaw

        self.map_origin_x = self.map_center_x - 0.5 * self.grid_size * self.grid_resolution
        self.map_origin_y = self.map_center_y - 0.5 * self.grid_size * self.grid_resolution
        self._map_center_initialized = not self.center_map_on_first_odom

        self.waypoint_pub = self.create_publisher(PointStamped, "/way_point", 10)
        self.speed_pub = self.create_publisher(Float32, "/speed", 10)
        self.runtime_pub = self.create_publisher(Float32, "/runtime", 10)

        self.create_subscription(Odometry, "/state_estimation", self.odom_callback, 20)
        self.create_subscription(PointCloud2, "/registered_scan", self.scan_callback, 10)

        period = max(1e-3, 1.0 / max(1e-3, self.publish_hz))
        self.timer = self.create_timer(period, self.control_step)

        self._obs_mismatch_warned = False

    @staticmethod
    def _install_legacy_gleam_aliases():
        """Expose `gleam.*` aliases for checkpoints serialized before lab rename."""
        gleam_lab_pkg = importlib.import_module("gleam_lab")
        network_pkg = importlib.import_module("gleam_lab.network")
        encoder_mod = importlib.import_module("gleam_lab.network.encoder")
        sys.modules.setdefault("gleam", gleam_lab_pkg)
        sys.modules.setdefault("gleam.network", network_pkg)
        sys.modules.setdefault("gleam.network.encoder", encoder_mod)

    def odom_callback(self, msg: Odometry):
        pos = msg.pose.pose.position
        ori = msg.pose.pose.orientation
        roll, pitch, yaw = quaternion_to_euler(ori.x, ori.y, ori.z, ori.w)

        self.current_pose[:] = np.array([pos.x, pos.y, pos.z, roll, pitch, yaw], dtype=np.float32)
        self.pose_history.appendleft(self.current_pose.copy())
        self.have_odom = True

        if not self._map_center_initialized:
            self.map_center_x = float(pos.x)
            self.map_center_y = float(pos.y)
            self.map_origin_x = self.map_center_x - 0.5 * self.grid_size * self.grid_resolution
            self.map_origin_y = self.map_center_y - 0.5 * self.grid_size * self.grid_resolution
            self._map_center_initialized = True
            self.get_logger().info(
                f"Map center initialized at ({self.map_center_x:.2f}, {self.map_center_y:.2f}), "
                f"resolution={self.grid_resolution:.2f}m"
            )

    def scan_callback(self, msg: PointCloud2):
        if not self.have_odom:
            return

        z_ref = float(self.current_pose[2])
        for i, pt in enumerate(point_cloud2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True)):
            if i % self.scan_subsample != 0:
                continue

            px, py, pz = float(pt[0]), float(pt[1]), float(pt[2])
            if abs(pz - z_ref) > self.max_abs_z_rel:
                continue

            gx = int((px - self.map_origin_x) / self.grid_resolution)
            gy = int((py - self.map_origin_y) / self.grid_resolution)
            if 0 <= gx < self.grid_size and 0 <= gy < self.grid_size:
                self.ego_map[gx, gy] = 1.0

    def build_observation(self) -> np.ndarray:
        if self.pose_history:
            newest = self.pose_history[0]
        else:
            newest = np.zeros((6,), dtype=np.float32)

        pose_buf = np.zeros((self.buffer_size, 6), dtype=np.float32)
        for i in range(self.buffer_size):
            if i < len(self.pose_history):
                pose_buf[i] = self.pose_history[i]
            else:
                pose_buf[i] = newest

        state_vec = pose_buf.reshape(-1)
        map_vec = self.ego_map.reshape(-1)
        obs = np.concatenate([state_vec, map_vec]).astype(np.float32, copy=False)

        if obs.shape[0] != self.obs_dim_expected and not self._obs_mismatch_warned:
            self._obs_mismatch_warned = True
            self.get_logger().warn(
                f"Observation dim mismatch: built={obs.shape[0]}, model expects={self.obs_dim_expected}. "
                "Check buffer_size/grid_size parameters."
            )

        return obs

    def control_step(self):
        if not self.have_odom:
            return

        obs = self.build_observation()[None, ...]
        # GLEAM's forked SB3 policy expects dict-like observations and concatenates values internally.
        # Keep a single-key dict to satisfy that interface while preserving flat observation semantics.
        policy_obs = {"obs": obs}

        t0 = time.perf_counter()
        actions, _ = self.model.predict(policy_obs, state=None, deterministic=self.deterministic)
        runtime = float(time.perf_counter() - t0)

        act = np.asarray(actions).reshape(-1)
        if act.size < 2:
            self.get_logger().warn("Invalid action shape from model; skip this cycle.")
            return

        centered = (act[:2].astype(np.float32) - 64.0) / 64.0
        delta_body = centered * self.waypoint_step_m

        if self.action_in_body_frame:
            yaw = float(self.current_pose[5])
            c, s = math.cos(yaw), math.sin(yaw)
            dx = c * float(delta_body[0]) - s * float(delta_body[1])
            dy = s * float(delta_body[0]) + c * float(delta_body[1])
        else:
            dx = float(delta_body[0])
            dy = float(delta_body[1])

        goal = PointStamped()
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.header.frame_id = self.frame_id
        goal.point.x = float(self.current_pose[0]) + dx
        goal.point.y = float(self.current_pose[1]) + dy
        goal.point.z = float(self.current_pose[2])
        self.waypoint_pub.publish(goal)

        speed = Float32()
        speed.data = self.speed_value
        self.speed_pub.publish(speed)

        rt = Float32()
        rt.data = runtime
        self.runtime_pub.publish(rt)


def main(args=None):
    rclpy.init(args=args)
    node: Optional[GleamPolicyBridge] = None
    try:
        node = GleamPolicyBridge()
        rclpy.spin(node)
    except ExternalShutdownException:
        pass
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
