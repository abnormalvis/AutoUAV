#!/usr/bin/env python3
import threading
import time
import unittest

import rospy
import rostest
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import EstimatorStatus, ExtendedState, RCIn, State
from mavros_msgs.srv import CommandBool, CommandBoolResponse, SetMode, SetModeResponse
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger


class SimulationTest(unittest.TestCase):
    def setUp(self):
        self.lock = threading.Lock()
        self.running = True
        self.mode = "POSCTL"
        self.armed = False
        self.landed = True
        self.position = [0.0, 0.0, 0.0]
        self.states = []
        self.arm_calls = 0
        self.land_calls = 0
        self.last_setpoint = None
        self.clock_pub = rospy.Publisher("/clock", Clock, queue_size=1)
        self.state_pub = rospy.Publisher("/mavros/state", State, queue_size=1)
        self.pose_pub = rospy.Publisher("/mavros/local_position/pose", PoseStamped, queue_size=1)
        self.estimator_pub = rospy.Publisher("/mavros/estimator_status", EstimatorStatus, queue_size=1)
        self.extended_pub = rospy.Publisher("/mavros/extended_state", ExtendedState, queue_size=1)
        self.rc_pub = rospy.Publisher("/mavros/rc/in", RCIn, queue_size=1)
        self.battery_pub = rospy.Publisher("/mavros/battery", BatteryState, queue_size=1)
        self.bridge_pub = rospy.Publisher("/vins_mavros_bridge/valid", Bool, queue_size=1)
        self.state_sub = rospy.Subscriber("/waypoint_sim/state", String, self.on_state)
        self.setpoint_sub = rospy.Subscriber("/mavros/setpoint_position/local", PoseStamped, self.on_setpoint)
        self.arm_service = rospy.Service("/mavros/cmd/arming", CommandBool, self.arm)
        self.mode_service = rospy.Service("/mavros/set_mode", SetMode, self.set_mode)
        self.worker = threading.Thread(target=self.publish_inputs)
        self.worker.start()

    def tearDown(self):
        self.running = False
        self.worker.join()

    def on_state(self, message):
        with self.lock:
            self.states.append(message.data)

    def on_setpoint(self, message):
        with self.lock:
            self.last_setpoint = message
            if self.armed:
                self.position = [message.pose.position.x, message.pose.position.y, message.pose.position.z]

    def arm(self, request):
        with self.lock:
            self.arm_calls += 1
            if request.value and self.mode == "OFFBOARD":
                self.armed = True
                self.landed = False
                return CommandBoolResponse(success=True, result=0)
        return CommandBoolResponse(success=False, result=1)

    def set_mode(self, request):
        with self.lock:
            self.land_calls += 1
            if request.custom_mode == "AUTO.LAND" and self.armed:
                self.mode = "AUTO.LAND"
                self.landed = True
                self.armed = False
                return SetModeResponse(mode_sent=True)
        return SetModeResponse(mode_sent=False)

    def publish_inputs(self):
        start = time.monotonic()
        while self.running and not rospy.is_shutdown():
            now = rospy.Time.from_sec(time.monotonic() - start + 1.0)
            self.clock_pub.publish(Clock(clock=now))
            with self.lock:
                state = State(connected=True, armed=self.armed, mode=self.mode)
                position = list(self.position)
                landed = self.landed
            pose = PoseStamped()
            pose.header.stamp = now
            pose.header.frame_id = "map"
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = position
            pose.pose.orientation.w = 1.0
            estimator = EstimatorStatus(attitude_status_flag=True, velocity_horiz_status_flag=True,
                                        velocity_vert_status_flag=True, pos_horiz_rel_status_flag=True,
                                        pos_vert_abs_status_flag=True)
            extended = ExtendedState(landed_state=ExtendedState.LANDED_STATE_ON_GROUND if landed
                                     else ExtendedState.LANDED_STATE_IN_AIR)
            self.state_pub.publish(state)
            self.pose_pub.publish(pose)
            self.estimator_pub.publish(estimator)
            self.extended_pub.publish(extended)
            self.rc_pub.publish(RCIn(channels=[1500] * 8))
            self.battery_pub.publish(BatteryState(present=True, percentage=0.8))
            self.bridge_pub.publish(Bool(data=True))
            time.sleep(0.02)

    def wait_for(self, predicate, timeout=8):
        end = time.monotonic() + timeout
        while time.monotonic() < end and not rospy.is_shutdown():
            with self.lock:
                if predicate():
                    return
            time.sleep(0.02)
        self.fail("Timed out; observed states: " + repr(self.states))

    def test_explicit_start_route_and_landing(self):
        self.wait_for(lambda: "PRESTREAM" in self.states and self.last_setpoint is not None)
        time.sleep(0.8)
        with self.lock:
            self.assertEqual(self.arm_calls, 0)
            self.mode = "OFFBOARD"
        self.wait_for(lambda: "WAIT_START" in self.states)
        rospy.wait_for_service("/waypoint_sim/start", timeout=5)
        start = rospy.ServiceProxy("/waypoint_sim/start", Trigger)
        if rospy.get_param("~takeover", False):
            with self.lock:
                self.mode = "POSCTL"
            self.wait_for(lambda: "ABORTED" in self.states)
            self.assertFalse(start().success)
            with self.lock:
                self.assertEqual(self.arm_calls, 0)
                self.assertEqual(self.land_calls, 0)
                setpoint = self.last_setpoint
            time.sleep(0.3)
            with self.lock:
                self.assertEqual(self.last_setpoint, setpoint)
            return
        self.assertTrue(start().success)
        self.assertFalse(start().success)
        self.wait_for(lambda: "COMPLETE" in self.states, timeout=15)
        with self.lock:
            self.assertEqual(self.arm_calls, 1)
            self.assertEqual(self.land_calls, 1)
            self.assertIn("TAKEOFF", self.states)
            self.assertIn("WAYPOINT", self.states)
            self.assertIn("LAND_REQUEST", self.states)
            self.assertAlmostEqual(self.position[0], 0.5, delta=0.06)
            self.assertAlmostEqual(self.position[1], 0.5, delta=0.06)


if __name__ == "__main__":
    rospy.init_node("waypoint_sim_test")
    rostest.rosrun("mission_planner", "waypoint_sim_integration", SimulationTest)
