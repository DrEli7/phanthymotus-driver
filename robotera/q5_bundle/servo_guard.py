"""Read-only commissioning and motion evidence for the Q5 differential base."""
from __future__ import annotations

import math
import re
import time

from control_contract import q5_is_control_ready
from joint_limits import JOINT_LIMITS

# The measured envelope must cover the trunk, both arms and any carried load
# over every allowed pose. Do not infer wheel or body dimensions from mesh URIs.
POSE = ("ankle_joint", "knee_joint", "hip_joint", "waist_yaw_joint") + tuple(
    f"{side}_{part}_joint" for side in ("left", "right")
    for part in ("shoulder_pitch", "shoulder_roll", "arm_yaw", "elbow_pitch",
                 "elbow_yaw", "wrist_pitch", "wrist_roll"))
ODOM = "/wr1_base_drive_controller/odom"
AXES = ("vx", "vy", "wz")
UNITS = ("m/s", "m/s", "rad/s")
MAX_AGE_MS = 500


def finite(value):
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


def calibration_problem(c, vx, wz):
    if not isinstance(c, dict):
        return "calibration 必须是对象"
    # These are lower bounds from the suspension and lidar origins in the
    # bundled URDF, not estimates of the footprint.
    for key, minimum in (("half_width_m", .166), ("half_length_m", .1875)):
        if not finite(c.get(key)) or c[key] <= minimum:
            return f"未核实车身包络 {key}"
    if not math.isfinite(math.hypot(c["half_width_m"], c["half_length_m"])):
        return "车身转动包络无效"
    if not isinstance(c.get("teleop_idle"), str) or not c["teleop_idle"].strip():
        return "未核实 /teleop_state 空闲值"
    if (not isinstance(c.get("controller_node"), str) or
            not re.fullmatch(r"(/[A-Za-z_][A-Za-z0-9_]*)+", c["controller_node"])):
        return "未核实底盘控制器节点全名 controller_node"
    for key, upper in (("step_vx_mps", vx), ("step_wz_radps", wz)):
        if not finite(c.get(key)) or not 0 < c[key] < upper:
            return f"缺失或无效的限步 {key}"
    for key, upper in (("still_vx_mps", c["step_vx_mps"]), ("still_vy_mps", c["step_vx_mps"]),
                       ("still_wz_radps", c["step_wz_radps"])):
        if not finite(c.get(key)) or not 0 <= c[key] < upper:
            return f"缺失或无效的静止阈值 {key}"
    poses = c.get("pose_rad")
    if not isinstance(poses, dict) or set(poses) != set(POSE):
        return "未完整核实躯干、双臂的导航姿态范围 pose_rad"
    for joint, limits in poses.items():
        bounds = JOINT_LIMITS.get(joint)
        if (not bounds or not isinstance(limits, list) or len(limits) != 2
                or not all(map(finite, limits))
                or not bounds[0] <= limits[0] <= limits[1] <= bounds[1]):
            return f"姿态范围无效或超出 URDF {joint}"
    return ""


def age_ok(age_ms, limit):
    return finite(age_ms) and 0 <= age_ms < limit


def _fresh(snap, now_ms, limit):
    return (snap.get("available") is True and snap.get("fresh") is True and
            all(finite(snap.get(key)) and age_ok(now_ms - snap[key], limit)
                for key in ("received_at_ms", "message_timestamp_ms")))


def velocity_report(sample, publishers, limits, now_ms):
    msg, arrival = sample or (None, None)
    recv_age = (time.monotonic() - arrival) * 1000 if arrival is not None else None
    status = "ok"
    values = [None] * 3
    age = None
    if msg is None or not publishers:
        status = "missing"
    else:
        stamp = msg.header.stamp
        twist = msg.twist.twist
        values = [twist.linear.x, twist.linear.y, twist.angular.z]
        if stamp.sec > 0 and 0 <= stamp.nanosec < 1_000_000_000:
            age = now_ms - (stamp.sec * 1000 + stamp.nanosec // 1_000_000)
        if publishers != 1:
            status = "conflict"
        elif (msg.child_frame_id != "base_link" or age is None or age < 0 or
              recv_age is None or recv_age < 0):
            status = "invalid"
        elif not age_ok(age, MAX_AGE_MS) or not age_ok(recv_age, MAX_AGE_MS):
            status = "stale"
    axes = {}
    for key, unit, value, limit in zip(AXES, UNITS, values, limits):
        verdict = status
        if verdict == "ok":
            if not finite(value):
                verdict = "missing" if value is None else "invalid"
            elif abs(value) > limit:
                verdict = "over_limit"
        axes[key] = {"value": value if finite(value) else None, "limit": limit,
                     "unit": unit, "status": verdict}
    return {"topic": ODOM, "age_ms": age, "received_age_ms": recv_age, "axes": axes}


def check(client, odom, teleop, c, vx, wz, moving, now_ms):
    limits = (vx if moving else c["still_vx_mps"], c["still_vy_mps"],
              wz if moving else c["still_wz_radps"])
    sample = odom.servo_sample
    report = velocity_report(sample, client.servo_publishers(ODOM), limits, now_ms)
    for axis, data in report["axes"].items():
        if data["status"] != "ok":
            return f"底盘反馈 {axis} {data['status']}", report
    msg = sample[0]
    position, q = msg.pose.pose.position, msg.pose.pose.orientation
    if (not msg.header.frame_id or not all(map(finite, (position.x, position.y, position.z)))
            or not math.isclose(math.hypot(q.x, q.y, q.z, q.w), 1., abs_tol=1e-3)):
        return "里程计位姿无效", report
    for topic in ("/teleop_state", "/battery_state", "/xbot_state", "/joint_states"):
        count = client.servo_publishers(topic)
        if count != 1:
            return f"{topic} 来源缺失或冲突，发布者 {count}", report
    if not client.servo_lifecycle_active():
        return "motion_manager 未确认 active 或查询结果过期", report
    if not q5_is_control_ready(client)[0]:
        return "Q5 FSM 不可用或未处于 READY/ACTIVE", report
    fsm = client.sensor_snapshot("robot_status")
    if fsm.get("state") not in (3, 4) or not _fresh(fsm, now_ms, 5000):
        return "Q5 FSM 急停、状态异常或源时间无效", report
    battery = client.sensor_snapshot("battery")
    # Q5 publishes percentage on a 0..100 scale. Fractions are ambiguous at
    # low charge and must not be multiplied into a plausible high percentage.
    level = battery.get("percentage")
    if not (_fresh(battery, now_ms, 5000) and battery.get("present") is True
            and finite(level) and 30 < level <= 100 and battery.get("power_supply_status") == 2):
        return "电池状态未核实，须已放电供电且电量高于低电提醒线 30%", report
    raw, received = teleop.servo_sample or (None, None)
    if (raw is None or not age_ok((time.monotonic() - received) * 1000, MAX_AGE_MS)
            or raw.data != c["teleop_idle"]):
        return "遥操作未确认空闲", report
    joints = client.snapshot()
    if not _fresh(joints, now_ms, MAX_AGE_MS) or joints.get("position_unit") != "rad":
        return "姿态反馈缺失、过期或单位错误", report
    for joint, (lo, hi) in c["pose_rad"].items():
        value = joints.get("joints", {}).get(joint)
        if not finite(value) or not lo <= value <= hi:
            return f"姿态未核实或超出导航范围 {joint}", report
    return "", report
