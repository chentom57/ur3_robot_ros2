#!/usr/bin/env python3
"""UR3 robot-to-human handover: grasp -> carry -> present -> release on trigger -> retreat -> home.

Works on mock hardware (MoveIt only, gripper simulated) and on the physical
UR3 + Robotiq 2F-85. The handover point comes from a fixed zone in base_link
(no camera needed) or from a hand position topic (e.g. a MediaPipe node,
requires a valid camera calibration). Release is triggered by typing RELEASE,
by the receiver pulling on the object (UR wrench), or either.

Location: ~/ur3_robot_ros2/ur3_handover/scripts/physical_handover/
Gripper:  ~/ur3_robot_ros2/gripper/robotiq_gripper.py (real mode only)

Run (mock):
    python3 ur3_handover_cycle.py --ros-args \
        --params-file ~/ur3_robot_ros2/ur3_handover/config/handover_params_mock.yaml
"""
import os
import select
import sys
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
from controller_manager_msgs.srv import ListHardwareComponents
from geometry_msgs.msg import Point, PointStamped, Pose, PoseStamped, WrenchStamped
from moveit.core.robot_state import RobotState
from moveit.planning import MoveItPy
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_msgs.msg import (AttachedCollisionObject, CollisionObject, PlanningScene,
                             PlanningSceneComponents, PlanningSceneWorld)
from moveit_msgs.srv import GetPlanningScene
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from shape_msgs.msg import SolidPrimitive
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

PROJECT = Path.home() / "ur3_robot_ros2"
sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(PROJECT / "gripper"))
from handover_math import (  # noqa: E402
    HandoverZone, PullDetector, matrix_from_quat, matrix_from_rpy_deg,
    offset_along_tool_z, outward_orientation, quat_from_matrix, target_from_hand,
    tool0_from_tcp,
)

OBJECT_ID = "handover_object"
# Leftovers from the earlier mock scripts are cleaned up at start.
OLD_OBJECT_IDS = ("handover_demo_object",)
GRIPPER_OPEN, GRIPPER_CLOSED = 0, 255
# UR3 position limits (ur_description joint_limits.yaml), rad: elbow +-pi, others +-2pi
def unwrap_toward(q, seed, limits=None):
    """Shift each joint by multiples of 2*pi to be as close as possible to `seed`
    while staying inside the joint limits (same physical pose)."""
    limits = UR3_LIMITS if limits is None else limits
    out = np.array(q, dtype=float)
    for i in range(len(out)):
        best = out[i]
        for k in range(-3, 4):
            v = q[i] + 2 * np.pi * k
            if abs(v) <= limits[i] + 1e-9 and abs(v - seed[i]) < abs(best - seed[i]):
                best = v
        if abs(best) <= limits[i] + 1e-9:
            out[i] = best
    return out


UR3_JOINTS = ("shoulder_pan", "shoulder_lift", "elbow", "wrist_1", "wrist_2", "wrist_3")
UR3_LIMITS = (2 * np.pi, 2 * np.pi, np.pi, 2 * np.pi, 2 * np.pi, 2 * np.pi)
UP = np.array([0.0, 0.0, 1.0])

DEFAULTS = {
    # mode: "mock" requires mock_components hardware, "real" refuses it
    "mode": "mock",
    "base_frame": "base_link",
    "tool_link": "tool0",
    "planning_group": "ur_manipulator",
    "tcp_offset": 0.174,
    "max_velocity_scaling_factor": 0.1,
    "max_acceleration_scaling_factor": 0.1,
    "confirm_each_motion": True,
    # gripper (real mode only)
    "robot_ip": "192.168.86.7",
    "gripper_port": 63352,
    "gripper_speed": 60,
    "gripper_force": 80,
    "require_object_detected": True,
    # handover object (collision box centred on the TCP), metres
    "object_size": [0.05, 0.05, 0.12],
    # zone (TCP/object position, base_link)
    "zone_center": [-0.25, 0.35, 0.20],
    "zone_half_extents": [0.15, 0.10, 0.08],
    "zone_yaw_deg": 0.0,
    "zone_margin": 0.02,
    # orientation: "outward" (tool +Z points away from base) or "rpy"
    "orientation_mode": "outward",
    "outward_tilt_down_deg": 0.0,
    "handover_rpy_deg": [180.0, 0.0, 0.0],
    # Approach from ABOVE the handover point. After release the arm retreats
    # to the same joint configuration as the approach pose (straight back up),
    # a joint-space goal that is always plannable.
    "approach_height": 0.08,
    # target source: "fixed" (zone centre) or "hand" (PointStamped topic)
    "target_source": "fixed",
    "hand_topic": "/ur3_handover/hand_point",
    "hand_timeout": 15.0,
    "hand_max_age": 0.5,
    "hand_standoff": 0.08,
    "hand_keepout": 0.06,
    # release trigger: "keyboard", "force" or "either"
    "release_trigger": "keyboard",
    "release_timeout": 120.0,
    "settle_time": 3.0,
    "wrench_topic": "/force_torque_sensor_broadcaster/wrench",
    "pull_threshold_n": 8.0,
    "pull_hold_s": 0.3,
    "gripper_open_delay": 0.0,
    # after release: "keep" leaves the object in the world where it was released,
    # "remove" deletes it (the person took it); "auto" = keep in mock, remove on real
    "release_object_behavior": "auto",
    # keep publishing the RViz markers after the cycle until Enter is pressed
    "hold_markers_at_end": False,
    # plan everything from the arm's current state and draw it in RViz, but never
    # move the arm or touch the gripper (safe rehearsal on the real robot)
    "plan_only": False,
    # reject any planned motion in which a joint travels more than this from its
    # start (rad). Stops full wrist spins that wind the gripper cable.
    "max_joint_travel": 3.2,
    "planning_retries": 5,
    # Real obstacles the planner must avoid (printer, wall, boxes...). Boxes in
    # base_link, "cx cy cz sx sy sz" (centre and full size, m), separated by ";".
    # Example: "0.30 -0.30 0.30 0.40 0.40 0.60; -0.60 0.0 0.5 0.05 1.5 1.0"
    "obstacle_boxes": "",
}


class Handover:
    def __init__(self):
        self.node = Node("ur3_handover")
        for name, value in DEFAULTS.items():
            self.node.declare_parameter(name, value)
        p = {name: self.node.get_parameter(name).value for name in DEFAULTS}
        self.p = p
        if p["mode"] not in ("mock", "real"):
            raise ValueError("mode must be 'mock' or 'real'")
        if p["release_trigger"] not in ("keyboard", "force", "either"):
            raise ValueError("release_trigger must be keyboard, force or either")
        if p["release_object_behavior"] not in ("auto", "keep", "remove"):
            raise ValueError("release_object_behavior must be auto, keep or remove")
        if p["target_source"] not in ("fixed", "hand"):
            raise ValueError("target_source must be fixed or hand")
        if not 0.0 < p["max_velocity_scaling_factor"] <= 0.3:
            raise ValueError("max_velocity_scaling_factor must be in (0, 0.3] near a person")
        self.real = p["mode"] == "real"
        self.base = p["base_frame"]
        self.tool = p["tool_link"]
        self.zone = HandoverZone(p["zone_center"], p["zone_half_extents"], p["zone_yaw_deg"])
        if not self.zone.contains(p["zone_center"]):
            raise ValueError("zone_center must be inside the zone")

        self.gripper = None
        self.open_pos, self.closed_pos = GRIPPER_OPEN, GRIPPER_CLOSED
        self.start_state = None
        self.handover_state = None
        self.preflight_plans = []
        self.attached = False
        self._lock = threading.Lock()
        self._forces = []          # (t, np.array(3))
        self._hand = None          # (receive_time, PointStamped)
        self._target = None        # handover target for RViz
        self._object_pose = None   # None: hidden, "tool": follows tool0, (xyz, quat): in world
        self._paths = []           # [(label, [Point, ...])] planned TCP paths for RViz
        self._rejected = []        # [[Point, ...]] rejected candidate paths (drawn red)
        self.obstacles = self.parse_boxes(p["obstacle_boxes"])

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.marker_pub = self.node.create_publisher(MarkerArray, "~/markers", latched)
        # Same topics as show_handover_zone.py / show_handover_object.py, re-sent
        # every 0.5 s so any RViz Marker display (default QoS) shows them.
        self.zone_pub = self.node.create_publisher(Marker, "/ur3_handover/zone_marker", 10)
        self.object_pub = self.node.create_publisher(Marker, "/ur3_handover/object_marker", 10)
        self.path_pub = self.node.create_publisher(Marker, "/ur3_handover/trajectory_marker", 10)
        self.node.create_timer(0.5, self.publish_markers)
        self.scene_pub = self.node.create_publisher(PlanningScene, "/planning_scene", 10)
        if p["release_trigger"] in ("force", "either"):
            self.node.create_subscription(WrenchStamped, p["wrench_topic"], self._on_wrench, 50)
        if p["target_source"] == "hand":
            self.node.create_subscription(PointStamped, p["hand_topic"], self._on_hand, 10)
        self.hw_client = self.node.create_client(
            ListHardwareComponents, "/controller_manager/list_hardware_components")

        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        threading.Thread(target=self.executor.spin, daemon=True).start()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self.node, spin_thread=True)

        config = (
            MoveItConfigsBuilder(robot_name="ur", package_name="ur_moveit_config")
            .robot_description_semantic(file_path=Path("srdf") / "ur.srdf.xacro",
                                        mappings={"name": "ur3"})
            .to_moveit_configs()
        )
        params = config.to_dict()
        params["planning_pipelines"] = {"pipeline_names": ["ompl"]}
        params.setdefault("ompl", {})[p["planning_group"]] = {"planner_configs": ["RRTConnect"]}
        params["plan_request_params"] = {
            "planning_pipeline": "ompl", "planner_id": "RRTConnect",
            "planning_time": 5.0, "planning_attempts": 10,
            "max_velocity_scaling_factor": p["max_velocity_scaling_factor"],
            "max_acceleration_scaling_factor": p["max_acceleration_scaling_factor"],
        }
        self.robot = MoveItPy(node_name="ur3_handover_moveit", config_dict=params)
        self.scene_monitor = self.robot.get_planning_scene_monitor()
        self.planning = self.robot.get_planning_component(p["planning_group"])

    # ------------------------------------------------------------------ callbacks
    def _on_wrench(self, msg):
        f = msg.wrench.force
        with self._lock:
            self._forces.append((time.monotonic(), np.array([f.x, f.y, f.z])))
            if len(self._forces) > 2000:
                del self._forces[:1000]

    def _on_hand(self, msg):
        with self._lock:
            self._hand = (time.monotonic(), msg)

    # ------------------------------------------------------------------ checks
    def check_hardware(self):
        """Refuse to run real-robot code on mock hardware and vice versa."""
        if not self.hw_client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError("controller_manager is not running; start bringup first")
        future = self.hw_client.call_async(ListHardwareComponents.Request())
        deadline = time.monotonic() + 5.0
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.05)
        if not future.done() or future.result() is None:
            raise RuntimeError("list_hardware_components did not answer")
        plugins = [getattr(c, "plugin_name", "") or getattr(c, "class_type", "")
                   for c in future.result().component]
        is_mock = any("mock_components" in pl for pl in plugins)
        print(f"Hardware plugins: {plugins}")
        if self.real and is_mock:
            raise RuntimeError("mode=real but the arm is mock hardware. Refusing to continue.")
        if not self.real and not is_mock:
            raise RuntimeError("mode=mock but a REAL arm is connected. Refusing to continue.")

    @staticmethod
    def parse_boxes(text):
        boxes = []
        for chunk in str(text).replace("\n", ";").split(";"):
            values = chunk.replace(",", " ").split()
            if not values:
                continue
            if len(values) != 6:
                raise ValueError(f"obstacle box needs 6 numbers 'cx cy cz sx sy sz', got: {chunk!r}")
            box = [float(v) for v in values]
            if min(box[3:]) <= 0:
                raise ValueError(f"obstacle box sizes must be > 0: {chunk!r}")
            boxes.append(box)
        return boxes

    def add_obstacles(self):
        if not self.obstacles:
            print("No keep-out boxes configured (obstacle_boxes).")
            return
        objects = []
        for i, (cx, cy, cz, sx, sy, sz) in enumerate(self.obstacles):
            obj = CollisionObject(id=f"keepout_{i}", operation=CollisionObject.ADD)
            obj.header.frame_id = self.base
            obj.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[sx, sy, sz])]
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = cx, cy, cz
            pose.orientation.w = 1.0
            obj.primitive_poses = [pose]
            objects.append(obj)
        self.scene_pub.publish(PlanningScene(
            is_diff=True, world=PlanningSceneWorld(collision_objects=objects)))
        ids = {o.id for o in objects}
        self._poll(lambda: ids <= self.world_ids(), "keep-out boxes added")
        for i, box in enumerate(self.obstacles):
            print(f"Keep-out box {i}: centre {box[:3]}, size {box[3:]}")
        # the start pose must not already be inside a keep-out box
        self.planning.set_start_state_to_current_state()
        try:
            with self.scene_monitor.read_only() as scene:
                colliding = scene.is_state_colliding(self.planning.get_start_state(),
                                                     self.p["planning_group"], False)
        except Exception as exc:  # API differences must not stop the run
            print(f"(start-pose collision check skipped: {exc})")
            return
        if colliding:
            raise RuntimeError("The arm's current pose collides with a keep-out box or "
                               "the table; shrink/move the box or move the arm first")

    TABLE_ID = "ur3_virtual_table_collision"

    def wait_for_table(self, timeout=3.0):
        """Make sure the virtual table is in MoveItPy's scene (copy it from move_group if needed)."""
        if self._wait_for(lambda: self.TABLE_ID in self.world_ids(), timeout):
            return
        print("Table not in this script's scene yet; asking move_group for it...")
        client = self.node.create_client(GetPlanningScene, "/get_planning_scene")
        if not client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError("move_group /get_planning_scene is not available")
        request = GetPlanningScene.Request()
        request.components.components = PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
        future = client.call_async(request)
        if not self._wait_for(future.done, 5.0) or future.result() is None:
            raise RuntimeError("/get_planning_scene did not answer")
        tables = [o for o in future.result().scene.world.collision_objects
                  if o.id == self.TABLE_ID]
        if not tables:
            raise RuntimeError(
                "move_group has no virtual table either. Start it in another terminal:\n"
                "  ros2 run ur3_moveit_scene virtual_table --ros-args -p table_z:=-0.01\n"
                "(use the measured table height on the real robot)")
        for table in tables:
            table.operation = CollisionObject.ADD
        for _ in range(3):
            self.scene_pub.publish(PlanningScene(
                is_diff=True, world=PlanningSceneWorld(collision_objects=tables)))
            if self._wait_for(lambda: self.TABLE_ID in self.world_ids(), 2.0):
                print("Virtual table copied from move_group into the planning scene.")
                return
        raise RuntimeError("Could not get the virtual table into this script's planning scene")

    @staticmethod
    def _wait_for(predicate, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return True
            time.sleep(0.1)
        return predicate()

    def world_ids(self):
        with self.scene_monitor.read_only() as scene:
            return {o.id for o in scene.planning_scene_message.world.collision_objects}

    def attached_ids(self):
        with self.scene_monitor.read_only() as scene:
            msg = scene.planning_scene_message
            return {a.object.id for a in msg.robot_state.attached_collision_objects}

    def confirm(self, question):
        if not self.p["confirm_each_motion"]:
            return
        answer = input(f"{question} [y/N]: ").strip().lower()
        if answer != "y":
            raise KeyboardInterrupt("Operator declined")

    # ------------------------------------------------------------------ scene
    def _poll(self, predicate, what, timeout=5.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return
            time.sleep(0.1)
        raise RuntimeError(f"Planning scene did not confirm: {what}")

    def attach_object(self):
        size = [float(v) for v in self.p["object_size"]]
        obj = CollisionObject()
        obj.id = OBJECT_ID
        obj.header.frame_id = self.tool
        box = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=size)
        pose = Pose()
        pose.position.z = float(self.p["tcp_offset"])
        pose.orientation.w = 1.0
        obj.primitives, obj.primitive_poses = [box], [pose]
        obj.operation = CollisionObject.ADD
        aco = AttachedCollisionObject(link_name=self.tool, object=obj)
        aco.touch_links = [self.tool, "wrist_3_link", "flange"]
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [aco]
        self.scene_pub.publish(scene)
        self._poll(lambda: OBJECT_ID in self.attached_ids(), "object attached to tool0")
        self.attached = True
        self._object_pose = "tool"
        print(f"Object attached to {self.tool} in the planning scene.")

    def remove_object(self, object_id=OBJECT_ID):
        """Detach and delete: the receiver now holds the object."""
        detach = AttachedCollisionObject(link_name=self.tool)
        detach.object.id = object_id
        detach.object.operation = CollisionObject.REMOVE
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [detach]
        self.scene_pub.publish(scene)
        self._poll(lambda: object_id not in self.attached_ids(), f"{object_id} detached")
        gone = CollisionObject(id=object_id, operation=CollisionObject.REMOVE)
        gone.header.frame_id = self.base
        self.scene_pub.publish(PlanningScene(
            is_diff=True, world=PlanningSceneWorld(collision_objects=[gone])))
        self._poll(lambda: object_id not in self.world_ids(), f"{object_id} removed from world")
        if object_id == OBJECT_ID:
            self.attached = False
            self._object_pose = None
        print(f"'{object_id}' detached and removed from the planning scene.")

    def release_object_in_world(self):
        """Detach but keep the box in the world at its release pose (mock visualisation)."""
        tool_xyz, R = self.tool_pose()
        detach = AttachedCollisionObject(link_name=self.tool)
        detach.object.id = OBJECT_ID
        detach.object.operation = CollisionObject.REMOVE
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [detach]
        self.scene_pub.publish(scene)
        self._poll(lambda: OBJECT_ID not in self.attached_ids(), "object detached")
        self._poll(lambda: OBJECT_ID in self.world_ids(), "object left in world")
        self.attached = False
        center = offset_along_tool_z(tool_xyz, R, self.p["tcp_offset"])
        self._object_pose = (center, quat_from_matrix(R))
        print(f"Object released and left in the world at {np.round(center, 3)}.")

    # ------------------------------------------------------------------ motion
    def pose_goal(self, tool0_xyz, R):
        goal = PoseStamped()
        goal.header.frame_id = self.base
        goal.pose.position.x, goal.pose.position.y, goal.pose.position.z = map(float, tool0_xyz)
        q = quat_from_matrix(R)
        (goal.pose.orientation.x, goal.pose.orientation.y,
         goal.pose.orientation.z, goal.pose.orientation.w) = map(float, q)
        return goal

    def joint_goal(self, pose_goal, seed_state=None, attempts=20):
        """Turn a pose goal into joint angles close to `seed_state` (default: the
        arm's current state). Tries several IK seeds, shifts every joint by +-2*pi
        where that is nearer to the seed (same physical angle, no extra spin), and
        keeps the solution with the smallest largest-joint-change."""
        group = self.p["planning_group"]
        if seed_state is None:
            self.planning.set_start_state_to_current_state()
            seed_state = self.planning.get_start_state()
        q_seed = np.array(seed_state.get_joint_group_positions(group), dtype=float)
        rng = np.random.default_rng(0)
        best_q, best_jump = None, None
        for i in range(attempts):
            start = q_seed if i == 0 else q_seed + rng.normal(0.0, 0.5, q_seed.shape)
            candidate = RobotState(self.robot.get_robot_model())
            candidate.set_joint_group_positions(group, start)
            candidate.update()
            try:
                if not candidate.set_from_ik(group, pose_goal.pose, self.tool, 0.2):
                    continue
            except Exception as exc:
                print(f"  IK error: {exc}")
                return None
            q = unwrap_toward(np.array(candidate.get_joint_group_positions(group), dtype=float),
                              q_seed)
            jump = float(np.abs(q - q_seed).max())
            if best_jump is None or jump < best_jump:
                best_q, best_jump = q, jump
        if best_q is None:
            return None
        goal = RobotState(self.robot.get_robot_model())
        goal.set_joint_group_positions(group, best_q)
        goal.update()
        worst = int(np.abs(best_q - q_seed).argmax())
        print(f"  IK goal: largest joint change {best_jump:.2f} rad ({UR3_JOINTS[worst]})")
        return goal

    def plan(self, goal=None, state=None, start=None):
        if start is None:
            self.planning.set_start_state_to_current_state()
        else:
            self.planning.set_start_state(robot_state=start)
        if goal is not None:
            self.planning.set_goal_state(pose_stamped_msg=goal, pose_link=self.tool)
        else:
            self.planning.set_goal_state(robot_state=state)
        limit = float(self.p["max_joint_travel"])
        for attempt in range(1, int(self.p["planning_retries"]) + 1):
            try:
                result = self.planning.plan()
            except RuntimeError:
                return None
            if not result or len(result.trajectory) == 0:
                return None
            travel, joint = self.max_travel(result)
            if travel <= limit:
                return result
            print(f"  rejected plan {attempt}: {UR3_JOINTS[joint]} would travel "
                  f"{travel:.2f} rad (> {limit:.2f}); replanning")
            try:
                self._rejected = (self._rejected + [self.tcp_path(result)])[-8:]
                self.publish_markers()
            except Exception:
                pass
        return None

    def max_travel(self, plan):
        """Largest excursion of any joint from its start value along the trajectory."""
        group = self.p["planning_group"]
        trajectory = plan.trajectory
        q0 = np.array(trajectory[0].get_joint_group_positions(group), dtype=float)
        worst, joint = 0.0, 0
        for i in range(1, len(trajectory)):
            q = np.array(trajectory[i].get_joint_group_positions(group), dtype=float)
            delta = np.abs(q - q0)
            if delta.max() > worst:
                worst, joint = float(delta.max()), int(delta.argmax())
        return worst, joint

    def end_state(self, plan):
        """Last waypoint with every joint wrapped inside the UR3 position limits.

        A planned waypoint can have a joint just past its limit, which makes
        MoveIt reject it as a start state ('Start state out of bounds').
        Corrected in place so the attached object is kept."""
        group = self.p["planning_group"]
        last = plan.trajectory[len(plan.trajectory) - 1]
        q = np.array(last.get_joint_group_positions(group), dtype=float)
        fixed = q.copy()
        for i, limit in enumerate(UR3_LIMITS[:len(fixed)]):
            while fixed[i] > limit:
                fixed[i] -= 2 * np.pi
            while fixed[i] < -limit:
                fixed[i] += 2 * np.pi
        if not np.allclose(fixed, q):
            print(f"Wrapped planned joints into limits: {np.round(q, 3)} -> {np.round(fixed, 3)}")
            last.set_joint_group_positions(group, fixed)
            last.update()
        return last

    def tcp_path(self, plan):
        """TCP (object) positions along a planned trajectory, in base_link."""
        points = []
        trajectory = plan.trajectory
        for i in range(len(trajectory)):
            state = trajectory[i]
            base = np.asarray(state.get_global_link_transform(self.base), dtype=float)
            tool = np.asarray(state.get_global_link_transform(self.tool), dtype=float)
            T = np.linalg.inv(base) @ tool
            xyz = T[:3, 3] + T[:3, :3] @ np.array([0.0, 0.0, float(self.p["tcp_offset"])])
            points.append(Point(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2])))
        return points

    def move(self, label, goal=None, state=None):
        plan = self.plan(goal=goal, state=state)
        if plan is None:
            raise RuntimeError(f"Planning failed: {label}")
        try:
            self._paths.append((label, self.tcp_path(plan)))
            self.publish_markers()
        except Exception as exc:  # visualisation must never stop the task
            print(f"(trajectory display skipped: {exc})")
        self.confirm(f"Execute '{label}'?")
        print(f"Moving: {label} ...", flush=True)
        status = self.robot.execute(plan.trajectory, controllers=[])
        code = getattr(status, "val", None)
        if not status or (code is not None and code != 1):
            raise RuntimeError(f"Execution failed: {label} (code {code})")
        time.sleep(0.3)

    def preflight(self, approach_goal, handover_goal):
        """Plan start -> approach -> handover -> approach -> start before moving.

        Returns the approach joint state, used as the joint-space retreat goal."""
        approach_q = self.joint_goal(approach_goal)
        approach = self.plan(state=approach_q) if approach_q is not None else self.plan(goal=approach_goal)
        if approach is None:
            raise RuntimeError("Preflight failed at 'approach'; nothing was moved")
        approach_state = self.end_state(approach)
        print("Preflight ok: approach")
        handover_q = self.joint_goal(handover_goal, seed_state=approach_state)
        self.handover_state = handover_q
        handover = (self.plan(state=handover_q, start=approach_state) if handover_q is not None
                    else self.plan(goal=handover_goal, start=approach_state))
        if handover is None:
            raise RuntimeError("Preflight failed at 'handover'; nothing was moved")
        print("Preflight ok: handover")
        retreat = self.plan(state=approach_state, start=self.end_state(handover))
        if retreat is None:
            raise RuntimeError("Preflight failed at 'retreat'; nothing was moved")
        print("Preflight ok: retreat")
        home = self.plan(state=self.start_state, start=approach_state)
        if home is None:
            raise RuntimeError("Preflight failed: return to start")
        print("Preflight ok: return to start")
        self.preflight_plans = [("carry to approach point", approach),
                                ("present object", handover),
                                ("retreat from receiver", retreat),
                                ("return to start", home)]
        return approach_state

    def tool_pose(self):
        tf = self.tf_buffer.lookup_transform(self.base, self.tool, Time(),
                                             timeout=Duration(seconds=3.0)).transform
        R = matrix_from_quat((tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w))
        return np.array([tf.translation.x, tf.translation.y, tf.translation.z]), R

    # ------------------------------------------------------------------ gripper
    def gripper_connect(self):
        if not self.real:
            print("[mock] gripper simulated")
            return
        from robotiq_gripper import RobotiqGripper  # ~/ur3_robot_ros2/gripper
        self.gripper = RobotiqGripper()
        self.gripper.connect(self.p["robot_ip"], int(self.p["gripper_port"]))
        # activate() resets the gripper (fingers open!). Only do it when needed,
        # and without the open/close auto-calibration sweep.
        if not self.gripper.is_active():
            print("Activating Robotiq gripper (fingers will move)...")
            self.gripper.activate(auto_calibrate=False)
        self.open_pos = self.gripper.get_open_position()
        self.closed_pos = self.gripper.get_closed_position()
        print(f"Robotiq gripper active (open={self.open_pos}, closed={self.closed_pos}).")

    def gripper_move(self, position, label):
        if not self.real:
            print(f"[mock] gripper {label}")
            return 3
        target = self.open_pos if position == GRIPPER_OPEN else self.closed_pos
        final_pos, status = self.gripper.move_and_wait_for_pos(
            target, int(self.p["gripper_speed"]), int(self.p["gripper_force"]))
        status = int(getattr(status, "value", status))
        # 0 moving, 1 stopped on object while opening, 2 stopped on object while
        # closing (= object grasped), 3 reached the requested position (no object)
        print(f"Gripper {label}: position {final_pos}, object status {status}")
        return status

    # ------------------------------------------------------------------ steps
    def orientation_for(self, tcp):
        if self.p["orientation_mode"] == "rpy":
            return matrix_from_rpy_deg(*self.p["handover_rpy_deg"])
        return outward_orientation(tcp, self.p["outward_tilt_down_deg"])

    def grasp_by_operator(self):
        """Operator puts the object between the fingers; the gripper closes on it."""
        self.gripper_move(GRIPPER_OPEN, "open")
        input("Place the object between the gripper fingers, keep your hand clear, "
              "then press Enter to close the gripper...")
        status = self.gripper_move(GRIPPER_CLOSED, "close")
        if self.real and self.p["require_object_detected"] and status != 2:
            self.gripper_move(GRIPPER_OPEN, "open")
            raise RuntimeError("Gripper closed without detecting an object (OBJ != 2)")
        self.attach_object()

    def read_hand_target(self, approach_tcp):
        print(f"Waiting up to {self.p['hand_timeout']:.0f} s for a hand on {self.p['hand_topic']} ...")
        deadline = time.monotonic() + self.p["hand_timeout"]
        while time.monotonic() < deadline:
            with self._lock:
                hand = self._hand
            if hand and time.monotonic() - hand[0] <= self.p["hand_max_age"]:
                msg = hand[1]
                tf = self.tf_buffer.lookup_transform(self.base, msg.header.frame_id or self.base,
                                                     Time(), timeout=Duration(seconds=1.0))
                t, q = tf.transform.translation, tf.transform.rotation
                R = matrix_from_quat((q.x, q.y, q.z, q.w))
                xyz = R @ np.array([msg.point.x, msg.point.y, msg.point.z]) + [t.x, t.y, t.z]
                target, clamped = target_from_hand(xyz, self.zone, self.p["hand_standoff"],
                                                   self.p["zone_margin"])
                if np.linalg.norm(target - xyz) < self.p["hand_keepout"]:
                    print("Hand is too close to the reachable target; waiting...")
                    time.sleep(0.2)
                    continue
                print(f"Hand at {np.round(xyz, 3)} -> object target {np.round(target, 3)}"
                      + (" (clamped to zone)" if clamped else ""))
                return target
            time.sleep(0.1)
        print("No fresh hand detection; using the approach point.")
        return approach_tcp

    def wait_for_release(self):
        trig = self.p["release_trigger"]
        use_keys, use_force = trig in ("keyboard", "either"), trig in ("force", "either")
        detector = None
        time.sleep(float(self.p["settle_time"]))
        if use_force:
            t0 = time.monotonic()
            with self._lock:
                samples = [f for (t, f) in self._forces if t >= t0 - 1.0]
            if len(samples) < 5:
                print("No wrench data; force trigger disabled (check wrench_topic).")
                use_force = False
                use_keys = True
            else:
                detector = PullDetector(self.p["pull_threshold_n"], self.p["pull_hold_s"])
                noise = detector.set_baseline(samples)
                print(f"Wrench baseline set (noise {noise:.1f} N, threshold "
                      f"{self.p['pull_threshold_n']:.1f} N).")
        prompt = []
        if use_keys:
            prompt.append("type RELEASE + Enter")
        if use_force:
            prompt.append("receiver pulls the object")
        print("READY FOR HANDOVER: " + " or ".join(prompt), flush=True)
        deadline = time.monotonic() + float(self.p["release_timeout"])
        seen = 0
        while time.monotonic() < deadline:
            if use_keys and select.select([sys.stdin], [], [], 0.05)[0]:
                if sys.stdin.readline().strip().upper() == "RELEASE":
                    return "keyboard"
                print("Type RELEASE to open the gripper.")
            if use_force:
                with self._lock:
                    new = self._forces[seen:]
                    seen = len(self._forces)
                for t, f in new:
                    if detector.update(f, t):
                        return "force"
                if not use_keys:
                    time.sleep(0.02)
        return None

    # ------------------------------------------------------------------ main
    def run(self):
        p = self.p
        self.check_hardware()
        self.wait_for_table()
        self.add_obstacles()
        for object_id in (OBJECT_ID,) + OLD_OBJECT_IDS:
            if object_id in self.attached_ids() or object_id in self.world_ids():
                print(f"Removing leftover '{object_id}' from the planning scene.")
                self.remove_object(object_id)
        self.planning.set_start_state_to_current_state()
        self.start_state = self.planning.get_start_state()
        print(f"Mode: {p['mode'].upper()}  target: {p['target_source']}  "
              f"release: {p['release_trigger']}  speed scaling: {p['max_velocity_scaling_factor']}")
        self.publish_zone()
        clear = Marker()
        clear.header.frame_id, clear.action = self.base, Marker.DELETEALL
        self.path_pub.publish(clear)

        center = np.asarray(p["zone_center"], dtype=float)
        R = self.orientation_for(center)
        approach_tcp = center + UP * p["approach_height"]
        handover_goal = self.pose_goal(tool0_from_tcp(center, R, p["tcp_offset"]), R)
        approach_goal = self.pose_goal(tool0_from_tcp(approach_tcp, R, p["tcp_offset"]), R)

        if p["plan_only"]:
            return self.rehearse(center, approach_tcp, approach_goal, handover_goal)

        self.gripper_connect()
        self.grasp_by_operator()
        approach_state = self.preflight(approach_goal, handover_goal)

        self.move("carry to approach point", state=approach_state)
        target = center
        if p["target_source"] == "hand":
            target = self.read_hand_target(approach_tcp)
            R = self.orientation_for(target)
            handover_goal = self.pose_goal(tool0_from_tcp(target, R, p["tcp_offset"]), R)
        self.publish_zone(target)
        self._target = target
        if p["target_source"] == "fixed" and self.handover_state is not None:
            self.move("present object", state=self.handover_state)
        else:
            self.move("present object", goal=handover_goal)

        trigger = self.wait_for_release()
        if trigger is None:
            print("Release timed out: keeping the object and returning to start.")
            self.move("return to start (still holding)", state=self.start_state)
            return False
        print(f"Release triggered by {trigger}.")
        if p["gripper_open_delay"] > 0:
            time.sleep(float(p["gripper_open_delay"]))
        self.gripper_move(GRIPPER_OPEN, "open (release)")
        behavior = p["release_object_behavior"]
        if behavior == "auto":
            behavior = "remove" if self.real else "keep"
        if behavior == "keep":
            self.release_object_in_world()
        else:
            self.remove_object()

        self.move("retreat from receiver (back up to approach pose)", state=approach_state)
        self.move("return to start", state=self.start_state)
        print("SUCCESS: handover completed and arm returned to start.")
        if p["hold_markers_at_end"]:
            input("Markers stay visible in RViz. Press Enter to exit...")
        return True

    def rehearse(self, center, approach_tcp, approach_goal, handover_goal):
        """Plan-only rehearsal: no arm motion, no gripper commands."""
        print("\n=== PLAN-ONLY REHEARSAL: the arm will NOT move, the gripper is NOT used ===")
        tool_xyz, _ = self.tool_pose()
        hand_tool0 = np.array([handover_goal.pose.position.x, handover_goal.pose.position.y,
                               handover_goal.pose.position.z])
        print(f"Current tool0 position (base_link):   {np.round(tool_xyz, 3)}")
        print(f"Handover object/TCP position:         {np.round(center, 3)}")
        print(f"Handover tool0 position:              {np.round(hand_tool0, 3)}")
        print(f"Approach object/TCP position (above): {np.round(approach_tcp, 3)}")
        print(f"Horizontal distance base -> object:   {np.hypot(center[0], center[1]):.3f} m")
        self.attach_object()          # virtual object only, for collision checking
        try:
            self.preflight(approach_goal, handover_goal)
            for label, plan in self.preflight_plans:
                points = self.tcp_path(plan)
                self._paths.append((label, points))
                zs = [pt.z for pt in points]
                print(f"  {label:26s} {len(points):4d} waypoints, "
                      f"TCP height {min(zs):.3f} .. {max(zs):.3f} m")
            self._target = center
            self.publish_zone(center)
            self.publish_markers()
        finally:
            self.remove_object()
        print("\nRehearsal OK. In RViz check: blue zone in free space the receiver can reach,")
        print("and the 4 numbered path lines clear of the table, walls and objects.")
        input("Markers stay visible in RViz. Press Enter to exit...")
        return True

    # ------------------------------------------------------------------ rviz
    def publish_zone(self, target=None):
        markers = MarkerArray()
        box = Marker()
        box.header.frame_id = self.base
        box.ns, box.id, box.type, box.action = "handover_zone", 0, Marker.CUBE, Marker.ADD
        box.pose.position.x, box.pose.position.y, box.pose.position.z = map(float, self.zone.center)
        q = quat_from_matrix(self.zone.R)
        (box.pose.orientation.x, box.pose.orientation.y,
         box.pose.orientation.z, box.pose.orientation.w) = map(float, q)
        box.scale.x, box.scale.y, box.scale.z = map(float, 2 * self.zone.half)
        box.color.r, box.color.g, box.color.b, box.color.a = 0.1, 0.5, 1.0, 0.35
        markers.markers.append(box)
        if target is not None:
            dot = Marker()
            dot.header.frame_id = self.base
            dot.ns, dot.id, dot.type, dot.action = "handover_target", 1, Marker.SPHERE, Marker.ADD
            dot.pose.position = Point(x=float(target[0]), y=float(target[1]), z=float(target[2]))
            dot.pose.orientation.w = 1.0
            dot.scale.x = dot.scale.y = dot.scale.z = 0.04
            dot.color.r, dot.color.g, dot.color.b, dot.color.a = 1.0, 0.3, 0.1, 1.0
            markers.markers.append(dot)
        self.marker_pub.publish(markers)

    def publish_markers(self):
        stamp = self.node.get_clock().now().to_msg()
        zone = Marker()
        zone.header.frame_id, zone.header.stamp = self.base, stamp
        zone.ns, zone.id, zone.type, zone.action = "handover_zone", 0, Marker.CUBE, Marker.ADD
        zone.pose.position.x, zone.pose.position.y, zone.pose.position.z = map(
            float, self.zone.center)
        (zone.pose.orientation.x, zone.pose.orientation.y, zone.pose.orientation.z,
         zone.pose.orientation.w) = map(float, quat_from_matrix(self.zone.R))
        zone.scale.x, zone.scale.y, zone.scale.z = map(float, 2 * self.zone.half)
        zone.color.r, zone.color.g, zone.color.b, zone.color.a = 0.1, 0.4, 1.0, 0.35
        self.zone_pub.publish(zone)
        for i, (cx, cy, cz, sx, sy, sz) in enumerate(self.obstacles):
            box = Marker()
            box.header.frame_id, box.header.stamp = self.base, stamp
            box.ns, box.id, box.type, box.action = "keepout", i, Marker.CUBE, Marker.ADD
            box.pose.position.x, box.pose.position.y, box.pose.position.z = cx, cy, cz
            box.pose.orientation.w = 1.0
            box.scale.x, box.scale.y, box.scale.z = sx, sy, sz
            box.color.r, box.color.g, box.color.b, box.color.a = 1.0, 0.1, 0.1, 0.35
            self.zone_pub.publish(box)

        obj = Marker()
        obj.ns, obj.id, obj.type = "handover_object", 0, Marker.CUBE
        obj.header.stamp = stamp
        obj.scale.x, obj.scale.y, obj.scale.z = map(float, self.p["object_size"])
        obj.color.r, obj.color.g, obj.color.b, obj.color.a = 0.6, 0.1, 0.9, 0.9
        pose = self._object_pose
        if pose is None:
            obj.header.frame_id, obj.action = self.base, Marker.DELETE
        elif pose == "tool":
            # Drawn in tool0's frame, so RViz moves it with the gripper.
            obj.header.frame_id, obj.action = self.tool, Marker.ADD
            obj.frame_locked = True
            obj.pose.position.z = float(self.p["tcp_offset"])
            obj.pose.orientation.w = 1.0
        else:
            xyz, q = pose
            obj.header.frame_id, obj.action = self.base, Marker.ADD
            obj.pose.position.x, obj.pose.position.y, obj.pose.position.z = map(float, xyz)
            (obj.pose.orientation.x, obj.pose.orientation.y, obj.pose.orientation.z,
             obj.pose.orientation.w) = map(float, q)
        self.object_pub.publish(obj)

        self.publish_rejected(stamp)
        colors = ((0.0, 0.8, 1.0), (1.0, 0.6, 0.0), (0.2, 1.0, 0.2),
                  (1.0, 0.2, 0.6), (1.0, 1.0, 0.2), (0.7, 0.7, 0.7))
        for i, (label, points) in enumerate(list(self._paths)):
            r, g, b = colors[i % len(colors)]
            line = Marker()
            line.header.frame_id, line.header.stamp = self.base, stamp
            line.ns, line.id, line.type, line.action = "trajectory", i, Marker.LINE_STRIP, Marker.ADD
            line.pose.orientation.w = 1.0
            line.scale.x = 0.006
            line.color.r, line.color.g, line.color.b, line.color.a = r, g, b, 1.0
            line.points = points
            self.path_pub.publish(line)
            if points:
                text = Marker()
                text.header.frame_id, text.header.stamp = self.base, stamp
                text.ns, text.id = "trajectory_label", i
                text.type, text.action = Marker.TEXT_VIEW_FACING, Marker.ADD
                mid = points[len(points) // 2]
                text.pose.position = Point(x=mid.x, y=mid.y, z=mid.z + 0.03)
                text.pose.orientation.w = 1.0
                text.scale.z = 0.025
                text.color.r, text.color.g, text.color.b, text.color.a = r, g, b, 1.0
                text.text = f"{i + 1}. {label}"
                self.path_pub.publish(text)

    def publish_rejected(self, stamp):
        for i, points in enumerate(list(self._rejected)):
            line = Marker()
            line.header.frame_id, line.header.stamp = self.base, stamp
            line.ns, line.id, line.type, line.action = "rejected", i, Marker.LINE_STRIP, Marker.ADD
            line.pose.orientation.w = 1.0
            line.scale.x = 0.003
            line.color.r, line.color.g, line.color.b, line.color.a = 1.0, 0.0, 0.0, 0.6
            line.points = points
            self.path_pub.publish(line)

    def safe_stop(self):
        """On error: never open the gripper automatically while a person may be near."""
        if self.attached:
            print("Object is still held. Open it manually from the pendant/gripper UI "
                  "only when someone is holding it.")

    def shutdown(self):
        if self.gripper:
            self.gripper.disconnect()
        self.executor.shutdown()
        self.tf_listener.unregister()


def main(args=None):
    rclpy.init(args=args)
    app = None
    code = 1
    try:
        app = Handover()
        code = 0 if app.run() else 1
    except (KeyboardInterrupt, EOFError) as exc:
        print(f"Stopped by operator: {exc}")
        code = 130
    except (RuntimeError, ValueError, OSError, TimeoutError, TransformException) as exc:
        print(f"HANDOVER ABORTED: {exc}")
        code = 2
    except Exception:  # anything unexpected: show it, never exit silently
        import traceback
        traceback.print_exc()
        print("HANDOVER ABORTED: unexpected error (see traceback above)")
        code = 3
    finally:
        if app:
            app.safe_stop()
            app.shutdown()
        sys.stdout.flush()
        sys.stderr.flush()
    # MoveItPy can segfault in its destructor on Jazzy after the work is done;
    # exit directly so the return code reflects the handover result.
    os._exit(code)


if __name__ == "__main__":
    main()
