"""Read raw Go2 DDS samples before the existing ROS relays round and throttle."""

import math
import threading
import time


# Project interlocks, not manufacturer's calibration. Keep these independent
# of the model and canvas settings. See LOCO_SERVO.md for sources and limits.
MAX_AGE = .5
AT_REST = (.01, .01, .01)
IN_MOTION = (.60, 1., 1.)
WALKABLE = {100, 1013, 1015}  # MCF agile, balance stand, regular walk


def _finite(value):
    try:
        return type(value) in (float, int) and math.isfinite(value)
    except OverflowError:
        return False


class Feedback:
    def __init__(self):
        self._lock = threading.Lock()
        self._samples = {}
        self._locked = False

    def _record(self, source, stamp, now, sample):
        # SportModeState.stamp and LowState.tick are device clocks. Require
        # progression, never subtract a boot timestamp from host wall time.
        with self._lock:
            previous = self._samples.get(source)
            valid = type(stamp) is int and stamp > 0
            if source == "sport":
                if sample["fsm"] in (1001, 1002) or sample["mode"] in (6, 7):
                    self._locked = True
                elif (valid and previous and stamp > previous[0] and type(sample["fsm"]) is int
                      and sample["fsm"] in WALKABLE and type(sample["mode"]) is int
                      and sample["mode"] in (0, 1, 3)):
                    self._locked = False
            if not valid or previous and stamp <= previous[0]:
                self._samples[source] = (previous[0] if previous else 0, now, None)
                return
            self._samples[source] = (stamp, now, sample if previous and previous[0] else None)

    def sport(self, msg, now):
        stamp = getattr(msg, "stamp", None)
        sec, ns = getattr(stamp, "sec", None), getattr(stamp, "nanosec", None)
        valid = type(sec) is int and type(ns) is int and 0 <= ns < 1_000_000_000
        v = getattr(msg, "velocity", None)
        velocity = (v[0], v[1]) if isinstance(v, (list, tuple)) and len(v) == 3 else (None, None)
        gyro = getattr(getattr(msg, "imu_state", None), "gyroscope", None)
        sample = {"fsm": getattr(msg, "error_code", None), "mode": getattr(msg, "mode", None),
                  "gait": getattr(msg, "gait_type", None), "progress": getattr(msg, "progress", None),
                  "gyro_z": gyro[2] if isinstance(gyro, (list, tuple)) and len(gyro) == 3 else None,
                  "speed": (*velocity, getattr(msg, "yaw_speed", None))}
        self._record("sport", sec * 1_000_000_000 + ns if valid else None, now, sample)

    def low(self, msg, now, decode_remote):
        try:
            remote = decode_remote(msg.wireless_remote)
        except Exception:
            remote = {}
        self._record("low", getattr(msg, "tick", None), now,
                     {"soc": getattr(getattr(msg, "bms_state", None), "soc", None),
                      "remote": remote})

    @property
    def locked(self):
        with self._lock:
            return self._locked

    def inspect(self, moving):
        with self._lock:
            samples = self._samples.copy()
            locked = self._locked
        now = time.monotonic()
        issues = []
        ages = {}
        for key in ("sport", "low"):
            stamp, arrival, data = samples.get(key, (None, None, None))
            ages[key] = None if arrival is None else round((now - arrival) * 1000, 3)
            if stamp is None:
                issues.append(f"{key} 缺失")
            elif data is None:
                issues.append(f"{key} 时间戳无效或尚未递增")
            elif not 0 <= now - arrival < MAX_AGE:
                issues.append(f"{key} 过期 {ages[key]} ms")
        sport = samples.get("sport", (None, None, None))[2] or {}
        low = samples.get("low", (None, None, None))[2] or {}
        if locked:
            issues.append("阻尼或站立锁定，禁止 Move 和 StopMove")
        for name, allowed in (("fsm", WALKABLE), ("mode", (0, 1, 3)), ("gait", (0, 1))):
            if type(sport.get(name)) is not int or sport[name] not in allowed:
                issues.append(f"{name} 不支持或未知")
        if not _finite(sport.get("progress")) or sport["progress"] != 0:
            issues.append("动作状态非空闲或未知")
        soc = low.get("soc")
        if type(soc) is not int or not 0 <= soc <= 100:
            issues.append("电量未知或无效")
        elif soc <= 20:
            issues.append(f"电量 {soc}% 不高于 20%")
        remote = low.get("remote", {})
        if (remote.get("available") is not True or remote.get("active") is not False
                or len(remote.get("axes", {})) != 4
                or not all(_finite(x) for x in remote["axes"].values())):
            issues.append("手柄正在接管或状态无效")
        axes = {}
        limits = IN_MOTION if moving else AT_REST
        for name, value, limit in zip(("vx", "vy", "wz"), sport.get("speed", (None,) * 3), limits):
            unit = "rad/s" if name == "wz" else "m/s"
            axes[name] = {"value": value if _finite(value) else None, "limit": limit, "unit": unit,
                          "age_ms": ages["sport"]}
            if value is None:
                issues.append(f"{name} 缺失")
            elif not _finite(value):
                issues.append(f"{name} 无效")
            elif abs(value) > limit:
                issues.append(f"{name}={value:g} {unit} 超过 ±{limit:g} {unit}，采样距今 {ages['sport']} ms")
        yaw, gyro = axes["wz"]["value"], sport.get("gyro_z")
        axes["wz"]["gyro_z"] = gyro if _finite(gyro) else None
        if not _finite(gyro):
            issues.append("陀螺仪 z 轴角速度缺失或无效")
        elif abs(gyro) > limits[2]:
            issues.append(f"陀螺仪 z={gyro:g} rad/s 超过 ±{limits[2]:g} rad/s，采样距今 {ages['sport']} ms")
        elif yaw is not None and min(abs(yaw), abs(gyro)) > AT_REST[2] and yaw * gyro < 0:
            issues.append(f"偏航速度冲突，wz={yaw:g}，陀螺仪 z={gyro:g} rad/s")
        return {"issues": issues, "age_ms": ages, "axes": axes,
                "soc": soc if type(soc) is int else None,
                **{k: sport[k] if type(sport.get(k)) is int else None for k in ("fsm", "mode", "gait")}}
