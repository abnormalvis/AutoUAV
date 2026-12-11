#!/usr/bin/env python3
"""Check launch wiring with ROS Noetic sourced, without starting flight nodes."""

import os
from pathlib import Path
import subprocess
import tempfile
import unittest

import yaml


ROOT = Path(__file__).resolve().parents[2]
BRIDGE = ROOT / "catkin_ws/src/localization/vins_mavros_bridge"


class LaunchConfigTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory()
        packages = Path(cls.temp.name)
        for package, launch, args in (
            ("ego_planner", "single_run_in_exp.launch", ("drone_id", "odom_topic")),
            ("px4ctrl", "run_ctrl.launch", ("odom_topic",)),
        ):
            directory = packages / package
            (directory / "launch").mkdir(parents=True)
            (directory / "package.xml").write_text(
                '<package format="2"><name>{}</name><version>0.0.0</version>'
                '<description>launch test stub</description><maintainer email="test@example.com">'
                'test</maintainer><license>BSD</license></package>'.format(package)
            )
            arguments = "".join('<arg name="{}"/>'.format(arg) for arg in args)
            (directory / "launch" / launch).write_text(
                '<launch>{}<node pkg="roscpp" type="stub" name="{}">'
                '<param name="odom" value="$(arg odom_topic)"/></node></launch>'.format(
                    arguments, package
                )
            )
        cls.env = os.environ.copy()
        cls.env["ROS_PACKAGE_PATH"] = str(packages) + ":" + cls.env.get("ROS_PACKAGE_PATH", "")

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def dump(self, launch, *args):
        result = subprocess.run(
            ["roslaunch", str(launch), "--dump-params", *args],
            env=self.env, check=True, text=True, capture_output=True,
        )
        return yaml.safe_load(result.stdout)

    def test_stereo_topics_and_mode(self):
        params = self.dump(
            ROOT / "launch/openvins_stereo.launch", "config_path:=/tmp/config.yaml",
            "cam0_topic:=/test/left", "cam1_topic:=/test/right", "imu_topic:=/test/imu",
        )
        self.assertEqual(params["/ov_msckf/cam0_rostopic"], "/test/left")
        self.assertEqual(params["/ov_msckf/cam1_rostopic"], "/test/right")
        self.assertEqual(params["/ov_msckf/imu0_rostopic"], "/test/imu")
        self.assertEqual(params["/ov_msckf/max_cameras"], 2)
        self.assertIs(params["/ov_msckf/use_stereo"], True)
        self.assertFalse(any("vins_mavros_bridge" in key for key in params))

    def test_existing_mono_launch_mode(self):
        mono_launch = ROOT / "catkin_ws/src/vendor/open_vins/ov_msckf/launch/subscribe.launch"
        params = self.dump(
            mono_launch, "config_path:=/tmp/config.yaml", "use_stereo:=false", "max_cameras:=1",
        )
        self.assertIs(params["/ov_msckf/use_stereo"], False)
        self.assertEqual(params["/ov_msckf/max_cameras"], 1)

    def test_realflight_adapters_and_custom_odom(self):
        for localization, topic in (
            ("schurvins", "/svo/pose_imu"),
            ("openvins", "/ov_msckf/odomimu"),
            ("vins_fusion", "/vins_estimator/odometry"),
        ):
            with self.subTest(localization=localization):
                params = self.dump(
                    ROOT / "launch/realflight_ego_vio_px4ctrl.launch",
                    "localization:=" + localization, "odom_topic:=/test/local_odom",
                )
                self.assertEqual(params["/vins_mavros_bridge/input_topic"], topic)
                self.assertEqual(params["/vins_mavros_bridge/odometry_topic"], "/test/local_odom")
                self.assertEqual(params["/ego_planner/odom"], "/test/local_odom")
                self.assertEqual(params["/px4ctrl/odom"], "/test/local_odom")
                self.assertTrue(params["/vins_mavros_bridge/publish_vision_pose"])
                self.assertFalse(params["/vins_mavros_bridge/publish_mavros_odometry"])

    def test_bridge_config_topic_is_preserved_when_not_overridden(self):
        config = yaml.safe_load((BRIDGE / "config/openvins.yaml").read_text())
        config["odometry_topic"] = "/test/from_config"
        path = Path(self.temp.name) / "bridge.yaml"
        path.write_text(yaml.safe_dump(config))
        params = self.dump(BRIDGE / "launch/openvins.launch", "config:=" + str(path))
        self.assertEqual(params["/vins_mavros_bridge/odometry_topic"], "/test/from_config")

    def test_start_vio_modes(self):
        config = Path(self.temp.name) / "estimator.yaml"
        config.write_text("test: true\n")
        env_file = Path(self.temp.name) / "mock.env"
        mock_bin = Path(self.temp.name) / "bin"
        mock_bin.mkdir(exist_ok=True)
        mock_launch = mock_bin / "roslaunch"
        mock_launch.write_text("#!/bin/sh\nprintf '<%s>\\n' \"$@\"\n")
        mock_launch.chmod(0o755)
        env_file.write_text(
            "rosnode() { return 0; }\n"
            "timeout() { export PATH=\"$MOCK_BIN:$PATH\"; return 0; }\n"
        )
        env = self.env.copy()
        env.update({
            "RM_ENV_FILE": str(env_file), "LOCALIZATION": "openvins",
            "OV_CONFIG": str(config), "CAM0_TOPIC": "/test/left",
            "CAM1_TOPIC": "/test/right", "IMU_TOPIC": "/test/imu", "MOCK_BIN": str(mock_bin),
        })
        for mode in ("mono", "stereo", "invalid"):
            with self.subTest(mode=mode):
                result = subprocess.run(
                    ["bash", str(ROOT / "scripts/start_vio.sh")],
                    env=dict(env, OV_MODE=mode), capture_output=True, text=True, timeout=15,
                )
                if mode == "invalid":
                    self.assertEqual(result.returncode, 2, result.stdout + result.stderr)
                    continue
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
                self.assertIn("waiting for /test/left", result.stdout)
                self.assertIn("waiting for /test/imu", result.stdout)
                if mode == "stereo":
                    self.assertIn("waiting for /test/right", result.stdout)
                    self.assertIn("<cam1_topic:=/test/right>", result.stdout)
                    self.assertIn("openvins_stereo.launch", result.stdout)
                else:
                    self.assertNotIn("waiting for /test/right", result.stdout)
                    self.assertIn("<use_stereo:=false>", result.stdout)
                    self.assertIn("<max_cameras:=1>", result.stdout)


if __name__ == "__main__":
    unittest.main()
