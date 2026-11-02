"""Schlanker MoveIt-2-Client ueber die Standard-Schnittstellen von move_group (nur rclpy + moveit_msgs).

Genutzt: /apply_planning_scene, /compute_ik, /compute_cartesian_path, /check_state_validity,
/move_action (Planen + Ausfuehren), /execute_trajectory, /gripper_controller/follow_joint_trajectory.
"""
import math
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from builtin_interfaces.msg import Duration as DurationMsg
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (AttachedCollisionObject, CollisionObject, Constraints, JointConstraint,
                             MotionPlanRequest, MoveItErrorCodes, PlanningOptions, PlanningScene,
                             RobotState, RobotTrajectory)
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath, GetPositionIK, GetStateValidity
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from trajectory_msgs.msg import JointTrajectoryPoint

ARM_JOINTS = [f'joint{i}' for i in range(1, 7)]
FRAME = 'base_link'
TOUCH_LINKS = ['link6', 'gripper_base', 'link7', 'link8']


class MoveItError(RuntimeError):
    pass


def _pose(xyz, quat):
    p = Pose()
    p.position.x, p.position.y, p.position.z = xyz
    p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = quat
    return p


def box_object(box, operation=CollisionObject.ADD):
    co = CollisionObject()
    co.header.frame_id = FRAME
    co.id = box.name
    co.operation = operation
    if operation == CollisionObject.ADD:
        prim = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(box.size))
        co.primitives = [prim]
        yaw = getattr(box, 'yaw', 0.0)
        co.primitive_poses = [_pose(box.center, (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)))]
    return co


class MoveItClient:
    def __init__(self, node, cfg):
        self.node = node
        self.cfg = cfg
        self.joint_state = None
        node.create_subscription(JointState, '/joint_states', self._on_js, 10)
        self.scene_srv = node.create_client(ApplyPlanningScene, '/apply_planning_scene')
        self.ik_srv = node.create_client(GetPositionIK, '/compute_ik')
        self.cart_srv = node.create_client(GetCartesianPath, '/compute_cartesian_path')
        self.valid_srv = node.create_client(GetStateValidity, '/check_state_validity')
        self.move_ac = ActionClient(node, MoveGroup, '/move_action')
        self.exec_ac = ActionClient(node, ExecuteTrajectory, '/execute_trajectory')
        self.grip_ac = ActionClient(node, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory')
        self.executed = []   # Liste ausgefuehrter Trajektorien (fuer Protokoll / Nachpruefung)

    # ---------------------------------------------------------------- Infrastruktur
    def _on_js(self, msg):
        self.joint_state = msg

    def wait_ready(self, timeout=60.0):
        end = time.monotonic() + timeout
        for c in (self.scene_srv, self.ik_srv, self.cart_srv, self.valid_srv):
            if not c.wait_for_service(timeout_sec=max(0.1, end - time.monotonic())):
                raise MoveItError(f'Dienst {c.srv_name} nicht erreichbar')
        for a in (self.move_ac, self.exec_ac, self.grip_ac):
            if not a.wait_for_server(timeout_sec=max(0.1, end - time.monotonic())):
                raise MoveItError(f'Aktion {a._action_name} nicht erreichbar')
        while self.joint_state is None and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        if self.joint_state is None:
            raise MoveItError('Keine /joint_states')

    def _call(self, client, req, timeout=30.0):
        fut = client.call_async(req)
        rclpy.spin_until_future_complete(self.node, fut, timeout_sec=timeout)
        if not fut.done():
            raise MoveItError(f'Zeitueberschreitung bei {client.srv_name}')
        return fut.result()

    def _action(self, client, goal, timeout=120.0):
        fut = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self.node, fut, timeout_sec=30.0)
        handle = fut.result()
        if handle is None or not handle.accepted:
            raise MoveItError(f'Ziel von {client._action_name} abgelehnt')
        res_fut = handle.get_result_async()
        rclpy.spin_until_future_complete(self.node, res_fut, timeout_sec=timeout)
        if not res_fut.done():
            raise MoveItError(f'Zeitueberschreitung bei {client._action_name}')
        return res_fut.result().result

    def current_arm(self):
        rclpy.spin_once(self.node, timeout_sec=0.05)
        js = dict(zip(self.joint_state.name, self.joint_state.position))
        return [js[j] for j in ARM_JOINTS]

    def current_gripper(self):
        js = dict(zip(self.joint_state.name, self.joint_state.position))
        return js.get('joint7', 0.0)

    # ---------------------------------------------------------------- Szene
    def apply(self, scene_msg):
        req = ApplyPlanningScene.Request(scene=scene_msg)
        if not self._call(self.scene_srv, req).success:
            raise MoveItError('Planning Scene konnte nicht gesetzt werden')

    def add_boxes(self, boxes):
        ps = PlanningScene(is_diff=True)
        ps.world.collision_objects = [box_object(b) for b in boxes]
        self.apply(ps)

    def remove_objects(self, ids):
        ps = PlanningScene(is_diff=True)
        ps.world.collision_objects = [box_object(type('B', (), {'name': i})(), CollisionObject.REMOVE) for i in ids]
        self.apply(ps)

    def attach(self, box, in_world=False):
        """Wuerfel an den Greifer haengen: wird ab jetzt mit dem Arm auf Kollision geprueft."""
        aco = AttachedCollisionObject(link_name='link6', object=box_object(box), touch_links=TOUCH_LINKS)
        ps = PlanningScene(is_diff=True)
        ps.robot_state.is_diff = True
        ps.robot_state.attached_collision_objects = [aco]
        if in_world:
            ps.world.collision_objects = [box_object(box, CollisionObject.REMOVE)]
        self.apply(ps)

    def detach_and_delete(self, name):
        co = CollisionObject(id=name, operation=CollisionObject.REMOVE)
        co.header.frame_id = FRAME
        aco = AttachedCollisionObject(link_name='link6', object=co)
        ps = PlanningScene(is_diff=True)
        ps.robot_state.is_diff = True
        ps.robot_state.attached_collision_objects = [aco]
        self.apply(ps)
        self.remove_objects([name])

    def clear_attached(self):
        co = CollisionObject(operation=CollisionObject.REMOVE)
        aco = AttachedCollisionObject(object=co)
        ps = PlanningScene(is_diff=True)
        ps.robot_state.is_diff = True
        ps.robot_state.attached_collision_objects = [aco]
        self.apply(ps)

    # ---------------------------------------------------------------- Kinematik
    def ik(self, xyz, quat, seeds, avoid_collisions=True):
        """IK fuer link6; aus mehreren Startwerten die Loesung naechst an seeds[0] waehlen."""
        best = None
        for seed in seeds:
            req = GetPositionIK.Request()
            r = req.ik_request
            r.group_name = 'arm'
            r.ik_link_name = 'link6'
            r.avoid_collisions = avoid_collisions
            r.timeout = DurationMsg(sec=0, nanosec=200_000_000)
            r.robot_state.joint_state.name = ARM_JOINTS
            r.robot_state.joint_state.position = list(seed)
            ps = PoseStamped()
            ps.header.frame_id = FRAME
            ps.pose = _pose(xyz, quat)
            r.pose_stamped = ps
            res = self._call(self.ik_srv, req)
            if res.error_code.val != MoveItErrorCodes.SUCCESS:
                continue
            js = dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))
            sol = [js[j] for j in ARM_JOINTS]
            cost = sum((a - b) ** 2 for a, b in zip(sol, seeds[0]))
            if best is None or cost < best[0]:
                best = (cost, sol)
        if best is None:
            raise MoveItError(f'Keine IK-Loesung fuer {tuple(round(v, 3) for v in xyz)}')
        return best[1]

    def state_valid(self, joints):
        req = GetStateValidity.Request(group_name='arm')
        req.robot_state.joint_state.name = ARM_JOINTS
        req.robot_state.joint_state.position = list(joints)
        req.robot_state.is_diff = True
        res = self._call(self.valid_srv, req)
        return res.valid, [f'{c.contact_body_1}<->{c.contact_body_2}' for c in res.contacts]

    # ---------------------------------------------------------------- Bewegung
    def move_joints(self, target, label):
        """Kollisionsfreie Bahn (OMPL) planen und ausfuehren."""
        mo = self.cfg['motion']
        req = MotionPlanRequest()
        req.group_name = 'arm'
        req.num_planning_attempts = int(mo['planning_attempts'])
        req.allowed_planning_time = float(mo['planning_time'])
        req.max_velocity_scaling_factor = float(mo['velocity_scaling'])
        req.max_acceleration_scaling_factor = float(mo['acceleration_scaling'])
        req.start_state.is_diff = True
        c = Constraints()
        c.joint_constraints = [JointConstraint(joint_name=j, position=float(v), tolerance_above=0.001,
                                               tolerance_below=0.001, weight=1.0)
                               for j, v in zip(ARM_JOINTS, target)]
        req.goal_constraints = [c]
        lim = math.radians(float(mo.get('j6_limit_deg', 120)))
        req.path_constraints.joint_constraints = [JointConstraint(
            joint_name='joint6', position=0.0, tolerance_above=lim, tolerance_below=lim, weight=1.0)]
        goal = MoveGroup.Goal(request=req, planning_options=PlanningOptions(plan_only=False, replan=True,
                                                                           replan_attempts=2))
        t0 = time.monotonic()
        res = self._action(self.move_ac, goal)
        if res.error_code.val != MoveItErrorCodes.SUCCESS:
            raise MoveItError(f'{label}: Planung/Ausfuehrung fehlgeschlagen (MoveIt-Code {res.error_code.val})')
        self._record(label, res.planned_trajectory, time.monotonic() - t0, res.planning_time)

    def move_cartesian(self, xyz, quat, label, avoid_collisions=True, step=0.005):
        """Gerade Linie des Greifers (z. B. Absenken/Anheben) mit Kollisionspruefung."""
        req = GetCartesianPath.Request()
        req.header.frame_id = FRAME
        req.group_name = 'arm'
        req.link_name = 'link6'
        req.start_state.is_diff = True
        req.waypoints = [_pose(xyz, quat)]
        req.max_step = step
        req.jump_threshold = 0.0
        req.avoid_collisions = avoid_collisions
        res = self._call(self.cart_srv, req)
        if res.error_code.val != MoveItErrorCodes.SUCCESS or res.fraction < 0.999:
            why = ''
            try:   # Diagnose: Zielpose ohne Kollisionsvermeidung loesen und Kontakte abfragen
                q = self.ik(xyz, quat, seeds=[self.current_arm()], avoid_collisions=False)
                ok, contacts = self.state_valid(q)
                why = f' | Zielpose: {"frei" if ok else "Kontakt " + ", ".join(sorted(set(contacts)))}'
            except MoveItError as exc:
                why = f' | Zielpose: {exc}'
            raise MoveItError(f'{label}: kartesische Bahn nur zu {res.fraction * 100:.0f} % moeglich{why}')
        traj = self._retime(res.solution, self.cfg['motion']['velocity_scaling'])
        t0 = time.monotonic()
        out = self._action(self.exec_ac, ExecuteTrajectory.Goal(trajectory=traj))
        if out.error_code.val != MoveItErrorCodes.SUCCESS:
            raise MoveItError(f'{label}: Ausfuehrung fehlgeschlagen (MoveIt-Code {out.error_code.val})')
        self._record(label, traj, time.monotonic() - t0, 0.0)

    @staticmethod
    def _retime(traj, vel_scaling, vmax=1.0):
        """Zeitstempel setzen, falls die kartesische Bahn keine liefert (gleichmaessig, begrenzte Gelenkgeschw.)."""
        pts = traj.joint_trajectory.points
        times = [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in pts]
        if len(pts) > 1 and all(b > a for a, b in zip(times, times[1:])):
            return traj
        v = vmax * vel_scaling
        t = 0.0
        prev = None
        for p in pts:
            if prev is not None:
                t += max(0.02, max(abs(a - b) for a, b in zip(p.positions, prev)) / v)
            prev = p.positions
            p.velocities, p.accelerations = [], []
            p.time_from_start = Duration(seconds=t).to_msg()
        return traj

    def gripper(self, width, label, duration=1.0):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ['joint7']
        goal.trajectory.points = [JointTrajectoryPoint(positions=[float(width)],
                                                       time_from_start=Duration(seconds=duration).to_msg())]
        res = self._action(self.grip_ac, goal)
        if res.error_code != 0:
            raise MoveItError(f'{label}: Greifer meldet Fehler {res.error_code} {res.error_string}')
        end = time.monotonic() + 2.0
        while abs(self.current_gripper() - width) > 0.002 and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def _record(self, label, traj, exec_s, plan_s):
        jt = traj.joint_trajectory
        idx = [jt.joint_names.index(j) for j in ARM_JOINTS]
        pts = [[p.positions[i] for i in idx] for p in jt.points]
        self.executed.append({'segment': label, 'points_rad': pts, 'n_points': len(pts),
                              'execution_s': round(exec_s, 2), 'planning_s': round(plan_s, 3)})

    def check_executed(self, entry, every=1):
        """Jeden Punkt einer ausgefuehrten Bahn nachtraeglich von MoveIt auf Kollision pruefen lassen."""
        bad = []
        for i, p in enumerate(entry['points_rad'][::every]):
            ok, contacts = self.state_valid(p)
            if not ok:
                bad.append({'index': i * every, 'contacts': contacts})
        return bad


def deg(v):
    return [math.radians(x) for x in v]
