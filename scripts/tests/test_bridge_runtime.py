#!/usr/bin/env python3
"""Exercise the bridge on a private ROS master with synthetic odometry."""

import math
import os
import signal
import socket
import subprocess
import tempfile
import time
import unittest
from pathlib import Path


def wait_until(predicate, timeout=8):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.05)
    return False


class BridgeRuntimeTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with socket.socket() as sock:
            sock.bind(("127.0.0.1", 0))
            port = sock.getsockname()[1]
        os.environ["ROS_MASTER_URI"] = "http://127.0.0.1:{}".format(port)
        os.environ["ROS_HOSTNAME"] = "127.0.0.1"
        cls.master = subprocess.Popen(
            ["roscore", "-p", str(port)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
        )
        import rosgraph
        if not wait_until(rosgraph.is_master_online):
            cls.master.terminate()
            cls.master.wait(timeout=10)
            raise RuntimeError("private ROS master did not start")

        import rospy
        from nav_msgs.msg import Odometry
        from std_msgs.msg import Bool

        cls.rospy = rospy
        cls.Odometry = Odometry
        rospy.init_node("openvins_bridge_runtime_test", anonymous=True, disable_signals=True)
        cls.valid = None
        cls.samples = []
        cls.valid_sub = rospy.Subscriber("/vins_mavros_bridge/valid", Bool, cls.on_valid)
        cls.odom_sub = rospy.Subscriber("/test/normalized", Odometry, cls.on_odom)
        cls.publisher = rospy.Publisher("/test/raw", Odometry, queue_size=10)
        rospy.set_param("/vins_mavros_bridge/base_to_input_xyz", [1.0, 0.0, 0.0])
        rospy.set_param("/vins_mavros_bridge/base_to_input_rpy_deg", [0.0, 0.0, 0.0])
        cls.bridge = subprocess.Popen([
            "rosrun", "vins_mavros_bridge", "vins_mavros_bridge_node",
            "_input_topic:=/test/raw", "_odometry_topic:=/test/normalized",
            "_input_child_frame:=imu", "_input_twist_frame:=body",
            "_input_twist_angular:=false", "_consistency_check:=false",
            "_publish_vision_pose:=false", "_publish_mavros_odometry:=false",
            "_input_timeout:=0.5", "_recovery_frames:=5", "_max_jump_m:=1.0",
        ], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        if not wait_until(lambda: cls.publisher.get_num_connections() > 0):
            cls.bridge.terminate()
            cls.bridge.wait(timeout=10)
            cls.master.terminate()
            cls.master.wait(timeout=10)
            raise RuntimeError("bridge did not subscribe")

    @classmethod
    def tearDownClass(cls):
        for process in (cls.bridge, cls.master):
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    process.terminate()
                    process.wait(timeout=10)

    @classmethod
    def on_valid(cls, msg):
        cls.valid = msg.data

    @classmethod
    def on_odom(cls, msg):
        cls.samples.append(msg)

    def publish(self, x, count=10):
        for _ in range(count):
            msg = self.Odometry()
            msg.header.stamp = self.rospy.Time.now()
            msg.header.frame_id = "world"
            msg.child_frame_id = "imu"
            msg.pose.pose.position.x = x
            msg.pose.pose.position.y = 3.0
            msg.pose.pose.orientation.z = math.sin(math.pi / 4)
            msg.pose.pose.orientation.w = math.cos(math.pi / 4)
            msg.twist.twist.linear.x = 1.0
            self.publisher.publish(msg)
            time.sleep(0.03)

    def test_transform_jump_and_timeout_recovery(self):
        self.publish(2.0)
        self.assertTrue(wait_until(lambda: self.valid is True and bool(self.samples)))
        msg = self.samples[-1]
        self.assertAlmostEqual(msg.pose.pose.position.x, 2.0, places=5)
        self.assertAlmostEqual(msg.pose.pose.position.y, 2.0, places=5)
        self.assertAlmostEqual(msg.twist.twist.linear.x, 0.0, places=5)
        self.assertAlmostEqual(msg.twist.twist.linear.y, 1.0, places=5)

        count = len(self.samples)
        invalid = self.Odometry()
        invalid.header.stamp = self.rospy.Time.now()
        invalid.child_frame_id = "imu"
        invalid.pose.pose.position.x = float("nan")
        invalid.pose.pose.orientation.w = 1.0
        self.publisher.publish(invalid)
        time.sleep(0.15)
        self.assertEqual(len(self.samples), count)

        self.publish(12.0)
        self.assertTrue(wait_until(lambda: self.valid is False))
        count = len(self.samples)
        self.publish(12.0)
        self.assertEqual(len(self.samples), count)
        self.publish(2.0)
        self.assertTrue(wait_until(lambda: self.valid is True))
        self.assertTrue(wait_until(lambda: self.valid is False, timeout=3))
        self.publish(2.0)
        self.assertTrue(wait_until(lambda: self.valid is True))

    def test_openvins_stereo_subscriptions(self):
        import rosgraph

        root = Path(__file__).resolve().parents[2]
        config = root / "catkin_ws/src/vendor/open_vins/config/rs_stereo/estimator_config.yaml"
        master = rosgraph.Master("/openvins_subscription_test")
        expected = {"/test/left", "/test/right", "/test/imu"}

        def subscriptions_ready():
            if process.poll() is not None:
                return True
            subscriptions = master.getSystemState()[1]
            actual = {topic for topic, nodes in subscriptions if "/ov_msckf" in nodes}
            return expected.issubset(actual)

        with tempfile.TemporaryFile(mode="w+") as output:
            process = subprocess.Popen([
                "roslaunch", str(root / "launch/openvins_stereo.launch"),
                "config_path:=" + str(config),
                "cam0_topic:=/test/left", "cam1_topic:=/test/right", "imu_topic:=/test/imu",
            ], stdout=output, stderr=subprocess.STDOUT)
            try:
                ready = wait_until(subscriptions_ready, timeout=15)
                output.seek(0)
                log = output.read()
                self.assertTrue(ready and process.poll() is None, log)
                subscriptions = master.getSystemState()[1]
                actual = {topic for topic, nodes in subscriptions if "/ov_msckf" in nodes}
                self.assertTrue(expected.issubset(actual), "subscriptions: " + repr(actual))
            finally:
                if process.poll() is None:
                    process.send_signal(signal.SIGINT)
                    process.wait(timeout=15)


if __name__ == "__main__":
    unittest.main()
