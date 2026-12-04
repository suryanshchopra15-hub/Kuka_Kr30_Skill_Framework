"""V3 simulation-only skill: replay and revalidate a saved AM plan."""
import math
import os
import time
from pathlib import Path

from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject
from moveit_msgs.srv import (
    ApplyPlanningScene, GetPlanningScene, GetStateValidity, GetPositionFK,
)
from shape_msgs.msg import SolidPrimitive

from robot_skill_manager.skills.base_skill import BaseSkill
from robot_skill_welding_cell.welding_state import WeldingState
from robot_skill_welding_cell.synchronized_trajectory import (
    SynchronizedTrajectory, SynchronizedTrajectoryPoint,
)
from robot_skill_welding_cell.synchronized_trajectory_executor import (
    SynchronizedTrajectoryExecutor,
)
from .validated_am_plan import (
    NAMES, ENVELOPE_ID, load_am_plan, max_step, phase_sequences,
)


class AdditiveManufacturingSkill(BaseSkill):
    def __init__(self, planner, welding_process):
        self._planner = planner
        self._welding_process = welding_process

    def execute(self, validated_plan_path, plan_only=True,
                welding_enabled=False, layers=10):
        if type(plan_only) is not bool or type(welding_enabled) is not bool:
            raise ValueError("Execution flags must be booleans.")
        if plan_only and welding_enabled:
            raise ValueError("Planning-only cannot enable welding.")
        if type(layers) is not int or not 1<=layers<=10:
            raise ValueError("layers must be an integer 1..10.")
        if layers!=10 and welding_enabled:
            raise ValueError("Partial runs must be dry runs.")
        if os.environ.get("ROS_DOMAIN_ID")!="33":
            raise RuntimeError("V3 requires ROS_DOMAIN_ID=33.")
        root=Path.home()/"ros2_ws_v3"/"results/v3"
        path=Path(validated_plan_path).expanduser().resolve()
        if path.parent!=root.resolve():
            raise ValueError("Plan must be in the V3 results directory.")
        plan=load_am_plan(path)
        phases=phase_sequences(plan,layers)
        process=self._welding_process
        if process.state!=WeldingState.OFF:
            raise RuntimeError("Welding process must be OFF.")
        node=Node("validated_am_skill_executor",
                  parameter_overrides=[Parameter("use_sim_time",value=True)])
        callbacks=SingleThreadedExecutor(context=node.context)
        callbacks.add_node(node)
        log=node.get_logger()
        states={}
        owned_envelope=False
        checked=0
        motion_started=False

        def receive(msg, key):
            states[key]=(msg.header.stamp.sec*10**9+msg.header.stamp.nanosec,
                         dict(zip(msg.name,msg.position)))

        def call(client,request):
            future=client.call_async(request)
            callbacks.spin_until_future_complete(future,timeout_sec=10.)
            if not future.done() or future.result() is None:
                raise RuntimeError("MoveIt service response unavailable.")
            return future.result()

        def settle(q,table,tolerance=.003):
            deadline=time.monotonic()+30.
            start=node.get_clock().now().nanoseconds
            previous=(0,0)
            stable=None
            count=0
            last=None
            while time.monotonic()<deadline:
                callbacks.spin_once(timeout_sec=.1)
                if len(states)<2:
                    continue
                rs,r=states["robot"]
                ts,t=states["table"]
                now=node.get_clock().now().nanoseconds
                if (min(now,rs,ts)<=0 or min(rs,ts)<start or
                    rs<=previous[0] or ts<=previous[1] or
                    max(abs(now-rs),abs(now-ts))>250_000_000 or
                    abs(rs-ts)>100_000_000):
                    continue
                previous=(rs,ts)
                stamp=min(rs,ts)
                actual=[r.get(n,float("nan")) for n in NAMES]
                angle=t.get("rotary_table_joint",float("nan"))
                if (not all(math.isfinite(v) for v in actual+[angle]) or
                    max_step(actual,q)>tolerance or abs(angle-table)>tolerance):
                    stable=None
                    count=0
                    last=None
                    continue
                if last is not None and stamp-last>100_000_000:
                    stable=None
                    count=0
                last=stamp
                if stable is None:
                    stable=stamp
                count+=1
                if count>=3 and stamp-stable>=200_000_000:
                    log.info(f"Endpoint settled: robot={max_step(actual,q):.8f} rad, "
                             f"table={abs(angle-table):.8f} rad")
                    return actual
            raise RuntimeError("Endpoint settling timeout.")

        try:
            node.create_subscription(JointState,"/joint_states",
                lambda msg: receive(msg,"robot"),qos_profile_sensor_data)
            node.create_subscription(JointState,"/welding_cell/joint_states",
                lambda msg: receive(msg,"table"),qos_profile_sensor_data)
            scene=node.create_client(GetPlanningScene,"/get_planning_scene")
            apply=node.create_client(ApplyPlanningScene,"/apply_planning_scene")
            validity=node.create_client(GetStateValidity,"/check_state_validity")
            fk=node.create_client(GetPositionFK,"/compute_fk")
            for client in (scene,apply,validity,fk):
                if not client.wait_for_service(timeout_sec=5.):
                    raise RuntimeError("Required planning service unavailable.")

            def get_scene():
                req=GetPlanningScene.Request()
                req.components.components=152
                return call(scene,req).scene

            def objects():
                return {o.id:o for o in get_scene().world.collision_objects}

            snapshot=get_scene()
            ids={o.id for o in snapshot.world.collision_objects}
            if not {"cell_base","rotary_table","workpiece_fixture","workpiece"}<=ids:
                raise RuntimeError("Base collision objects missing.")
            if ENVELOPE_ID in ids:
                raise RuntimeError("Stale V3 envelope present; inspect scene.")
            acm=snapshot.allowed_collision_matrix
            i=acm.entry_names.index("link_6")
            j=acm.entry_names.index("welding_torch")
            if not (acm.entry_values[i].enabled[j] and acm.entry_values[j].enabled[i]):
                raise RuntimeError("Torch mounting ACM missing.")

            def envelope(layer):
                nonlocal owned_envelope
                if not layer and not owned_envelope:
                    return
                obj=CollisionObject()
                obj.header.frame_id="world"
                obj.id=ENVELOPE_ID
                if layer:
                    owned_envelope=True  # cleanup even if add response is lost
                    shape=SolidPrimitive()
                    shape.type=SolidPrimitive.CYLINDER
                    shape.dimensions=[.003*layer,.205]
                    pose=Pose()
                    pose.position.x=1.6
                    pose.position.z=1.025+.003*layer/2
                    pose.orientation.w=1.
                    obj.primitives.append(shape)
                    obj.primitive_poses.append(pose)
                    obj.operation=CollisionObject.ADD
                else:
                    obj.operation=CollisionObject.REMOVE
                req=ApplyPlanningScene.Request()
                req.scene.is_diff=True
                req.scene.robot_state.is_diff=True
                req.scene.world.collision_objects.append(obj)
                if not call(apply,req).success:
                    raise RuntimeError("Material scene update failed.")
                present=objects().get(ENVELOPE_ID)
                if layer:
                    if (present is None or len(present.primitives)!=1 or
                        present.primitives[0].type!=SolidPrimitive.CYLINDER or
                        len(present.primitives[0].dimensions)!=2 or
                        max_step(present.primitives[0].dimensions,
                                 [.003*layer,.205])>1e-8):
                        raise RuntimeError("Material envelope not verified.")
                elif present is not None:
                    raise RuntimeError("Material envelope removal failed.")
                else:
                    owned_envelope=False

            def check(q):
                nonlocal checked
                req=GetStateValidity.Request()
                req.group_name=""
                req.robot_state.is_diff=True
                req.robot_state.joint_state.name=NAMES
                req.robot_state.joint_state.position=list(q)
                response=call(validity,req)
                if not response.valid:
                    raise RuntimeError(f"Invalid sampled state: {response.contacts}")
                checked+=1

            def segment(a,b):
                n=max(4,math.ceil(max_step(a,b)/.02))
                for i in range(n+1):
                    check([x+(y-x)*i/n for x,y in zip(a,b)])

            def check_target(p,label):
                if label=="approach":
                    return
                spec=plan["points"][-1] if label=="retract" else p
                phi=spec["material_angle"]+spec["table"]
                z=spec["height"]
                if label=="retract":
                    z+=.01*p["time"]
                expected=(1.6+.2*math.cos(phi),.2*math.sin(phi),z)
                req=GetPositionFK.Request()
                req.header.frame_id="world"
                req.fk_link_names=["tcp"]
                req.robot_state.joint_state.name=NAMES
                req.robot_state.joint_state.position=list(p["robot"])
                response=call(fk,req)
                if (response.error_code.val!=1 or len(response.pose_stamped)!=1
                    or response.pose_stamped[0].header.frame_id!="world"):
                    raise RuntimeError("Runtime TCP FK unavailable.")
                pose=response.pose_stamped[0].pose
                o=pose.orientation
                q=(o.x,o.y,o.z,o.w)
                xyz=(pose.position.x,pose.position.y,pose.position.z)
                if not all(math.isfinite(v) for v in q+xyz):
                    raise RuntimeError("Nonfinite TCP FK.")
                if abs(sum(v*v for v in q)-1)>1e-5:
                    raise RuntimeError("Invalid FK quaternion.")
                axis_z=1-2*(o.x**2+o.y**2)
                axis_error=math.degrees(math.acos(max(-1.,min(1.,-axis_z))))
                if math.dist(xyz,expected)>.002 or axis_error>1.:
                    raise RuntimeError(f"Runtime TCP target mismatch: {label}")

            def preflight():
                actual=settle(plan["initial_robot"],0.)
                segment(actual,phases[0][1][0]["robot"])
                previous_envelope=0
                for label,seq,layer,weld in phases:
                    if layer!=previous_envelope:
                        envelope(layer)
                        previous_envelope=layer
                    for a,b in zip(seq,seq[1:]):
                        segment(a["robot"],b["robot"])
                    for p in seq:
                        check_target(p,label)
                    log.info(f"AM PREFLIGHT {label}: passed")
                envelope(0)
                actual=settle(plan["initial_robot"],0.)
                segment(actual,phases[0][1][0]["robot"])
                log.info(f"AM preflight configuration checks: {checked}")

            try:
                preflight()
                if plan_only:
                    log.info("AM PLAN ONLY PASSED. No motion or welding commanded.")
                    return True

                # Same synchronized executor for every phase: holds table at
                # zero during approach/retract and fixed during transitions.
                sync=SynchronizedTrajectoryExecutor(node)
                sync.set_callback_executor(callbacks)
                previous_envelope=0
                for label,seq,layer,weld in phases:
                    if process.state!=WeldingState.OFF:
                        raise RuntimeError("Welding must be OFF at phase entry.")
                    if layer!=previous_envelope:
                        envelope(layer)
                        previous_envelope=layer
                    actual=settle(seq[0]["robot"],seq[0]["table"])
                    segment(actual,seq[0]["robot"])
                    trajectory=SynchronizedTrajectory(
                        robot_joint_names=tuple(NAMES),
                        table_joint_name="rotary_table_joint",
                        points=[SynchronizedTrajectoryPoint(
                            time_from_start=p["time"],
                            robot_positions=tuple(p["robot"]),
                            table_position=p["table"]) for p in seq])
                    log.info(f"AM PHASE START {label} at "
                             f"{node.get_clock().now().nanoseconds/1e9:.9f} s")
                    motion_started=True
                    active=weld and welding_enabled
                    try:
                        if active:
                            if not process.welding_on():
                                raise RuntimeError("Welding activation failed.")
                            log.info(f"AM WELDING ON {label} at "
                                     f"{node.get_clock().now().nanoseconds/1e9:.9f} s")
                        success=sync.execute(trajectory)
                    finally:
                        if process.state==WeldingState.ON:
                            if not process.welding_off():
                                process.fault()
                                raise RuntimeError("Welding deactivation failed.")
                            log.info(f"AM WELDING OFF {label} at "
                                     f"{node.get_clock().now().nanoseconds/1e9:.9f} s")
                    if not success:
                        raise RuntimeError(f"Controller execution failed: {label}")
                    settle(seq[-1]["robot"],seq[-1]["table"])
                    log.info(f"AM PHASE COMPLETE {label} at "
                             f"{node.get_clock().now().nanoseconds/1e9:.9f} s")
                if layers<10:
                    log.info("AM PARTIAL DRY RUN COMPLETE. No final retract; "
                             "reset simulation before another run.")
                else:
                    log.info("AM COMPLETE MOTION SUCCESS. Final retract settled.")
                return True
            finally:
                if owned_envelope:
                    envelope(0)
                    log.info("AM temporary material envelope removed.")
        except BaseException:
            if motion_started:
                process.fault()
                log.error("AM execution failed; simulated process FAULT.")
            raise
        finally:
            callbacks.remove_node(node)
            callbacks.shutdown()
            node.destroy_node()
