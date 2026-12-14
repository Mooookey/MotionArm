"""MAR1 compiler: saved software targets, never historical IMU or measured pose."""
from bisect import bisect_right
from hashlib import sha256
import json
import math
import struct

POSE = ("base_yaw_deg", "shoulder_down_deg", "elbow_down_deg")
CONVENTION = "base_yaw_shoulder_down_elbow_relative_down_gripper_open_ratio_v1"
HEADER = struct.Struct("<4sHHHHIII32s32sH6x")
KNOT = struct.Struct("<I6f")
EVENT = struct.Struct("<IIB3x")
MAX_BYTES, MAX_KNOTS, MAX_EVENTS = 16384, 512, 128
REPLAY_GRIP_LIMIT_MS = 30000
RANGE_EPS, SPEED_EPS, ACCEL_EPS = 1e-5, 1e-4, 1e-3


def canonical(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=False, allow_nan=False).encode("utf-8")


def f32(value):
    return struct.unpack("<f", struct.pack("<f", value))[0]


def number(value):
    return type(value) in (int, float) and math.isfinite(value)


def crc16(data):
    crc = 0xffff
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ (0x1021 if crc & 0x8000 else 0)) & 0xffff
    return crc


def source_events(record, profile, identity):
    m, frames = record.get("metadata") or {}, record.get("frames") or []
    source_limit = 30000 if m.get("gripper_policy") in ("b_hold_close_cycle_30000ms_including_motion_v2", "close_cycle_30000ms_including_motion_v1") else 5000
    if (record.get("status") != "completed" or m.get("schema_version") not in (5, 6)
            or m.get("executor") != "robot_powered" or m.get("input") != "esp_now"
            or m.get("angle_convention") != CONVENTION or m.get("profile_hash") != identity
            or m.get("config_id") != identity or m.get("controller_version") != profile["mapping_version"]
            or m.get("mounting", {}).get("joint_signs") != profile["joint_signs"]
            or m.get("joint_signs") != profile["joint_signs"] or "measured" not in m or m["measured"] is not None
            or m.get("gripper_policy") not in ("close_cycle_5000ms_including_motion_v1", "b_hold_close_cycle_30000ms_including_motion_v2", "close_cycle_30000ms_including_motion_v1")):
        raise ValueError("仅允许当前profile、已完成、明确角度语义的schema5/6实体ESP-NOW记录")
    if not 2 <= len(frames) < MAX_KNOTS or record.get("frame_count") != len(frames):
        raise ValueError("源记录节点不足、数量不符或超容量")
    if not m.get("robot_boot") or not m.get("wearable_boot") or m.get("robot_mac") != "C0:CD:D6:D0:9B:54":
        raise ValueError("源记录缺少双机身份")
    times = [frame.get("t_ms") for frame in frames]
    if (any(type(t) is not int for t in times) or times[0] != 0
            or any(not 0 < b-a <= 250 for a, b in zip(times, times[1:]))
            or record.get("duration_ms") != times[-1]):
        raise ValueError("源记录包含时间缺口或非单调时间")
    baseline = m.get("event_baseline") or {}
    drops = baseline.get("ev_drop")
    if type(drops) is not int or type(baseline.get("event_seq")) is not int or not 0 <= baseline["event_seq"] < 2**32:
        raise ValueError("源记录缺少事件完整性基线")
    for frame in frames:
        output, executor, health = (frame.get(k) or {} for k in ("output", "executor", "health"))
        imu = frame.get("imu") or {}
        if (imu.get("valid") is not True or imu.get("who") != 104 or imu.get("calibration_samples") != 250
                or imu.get("reject_reason") != 0 or type(imu.get("age_ms")) is not int or not 0 <= imu["age_ms"] < 250
                or any(not isinstance(imu.get(k), list) or len(imu[k]) != n or not all(number(x) for x in imu[k])
                       for k, n in (("quaternion", 4), ("gyro_dps", 3), ("accel_g", 3)))
                or abs(sum(x*x for x in imu["quaternion"])-1) > .021):
            raise ValueError("源记录缺少有效完整IMU诊断")
        for candidate in (frame.get("wearable_boot"), imu.get("boot"), imu.get("wearable_boot")):
            if candidate is not None and candidate != m["wearable_boot"]:
                raise ValueError("源记录腕端boot变化")
        wireless = health.get("wireless") or {}
        if (wireless.get("status") not in (None, "valid") or "valid" in imu and imu["valid"] not in (True, 1)
                or number(imu.get("age_ms")) and imu["age_ms"] >= 250):
            raise ValueError("源记录含无效或过期无线输入")
        if ("measured" not in frame or frame["measured"] is not None or executor.get("kind") != "robot_powered"
                or executor.get("mode") != "robot_powered" or executor.get("connected") is not True
                or executor.get("identity") != m["robot_mac"] or executor.get("output_locked") is not False
                or executor.get("boot_id") != m["robot_boot"] or executor.get("profile_hash") != identity
                or output.get("profile_hash") != identity or output.get("stage") != "holding"
                or output.get("pwm_enabled") is not True or health.get("output_locked") is not False
                or health.get("mode") != "robot_powered" or health.get("mac") != m["robot_mac"]
                or wireless.get("status") != "valid"
                or output.get("committed") is not True or output.get("write_errors") != 0
                or health.get("pca_readable") is not True or health.get("ev_drop") != drops):
            raise ValueError("源记录不是完整已提交软件目标或含输出/事件故障")
        for kind in ("requested", "output_target"):
            q = frame.get(kind)
            if (not isinstance(q, dict) or any(not number(q.get(k)) for k in (*POSE, "gripper_open_ratio"))
                    or not 0 <= q["gripper_open_ratio"] <= 1
                    or any(not lo <= q[k] <= hi for k, (lo, hi) in zip(POSE, profile["operating_limits_deg"]))):
                raise ValueError("源记录存在非有限值或越界目标")
    first = frames[0]
    if first["output_target"]["gripper_open_ratio"] != 1 or first["requested"]["gripper_open_ratio"] != 1:
        raise ValueError("源首帧必须软件开爪，不能重建记录前闭合周期")
    numeric, result, cycle, opened = [], [], 0, True
    for event in record.get("events") or []:
        code, stamp = event.get("code"), event.get("t_ms")
        if code in ("EVENT_STREAM_INCOMPLETE", "RECORD_INTERRUPTED"):
            raise ValueError("源记录保护事件不完整")
        if type(event.get("event_seq")) is not int:
            continue
        if type(stamp) is not int or not 0 <= stamp <= times[-1]:
            raise ValueError("源事件时间无效")
        numeric.append(event["event_seq"])
        if code == "GRIPPER_CLOSE":
            if not opened:
                raise ValueError("源闭合周期重叠")
            cycle += 1
            result.append((stamp, cycle, 1)); opened = False
        elif code in ("GRIPPER_OPEN", "GRIPPER_AUTO_OPEN"):
            if not opened:
                result.append((stamp, cycle, 2)); opened = True
    previous = baseline.get("event_seq")
    for seq in numeric:
        if previous is not None and (seq-previous) % 2**32 != 1:
            raise ValueError("源事件序号缺失、重复或倒序")
        previous = seq
    if any(b[0] < a[0] for a, b in zip(result, result[1:])):
        raise ValueError("源夹爪事件倒序")
    # Cross-check click-independent gripper requests against saved protection
    # events. A missing automatic-open event cannot be inferred from a frame.
    current, at, closes = 1, 0, 0
    base_cycle = first.get("gripper", {}).get("cycle_id")
    if type(base_cycle) is not int:
        raise ValueError("源记录缺少夹爪周期")
    for frame in frames:
        while at < len(result) and result[at][0] <= frame["t_ms"]:
            stamp, _, kind = result[at]
            current = 0 if kind == 1 else 1
            if kind == 1:
                closes += 1; close_at = stamp
            at += 1
        if (frame["requested"]["gripper_open_ratio"] != current
                or frame.get("gripper", {}).get("cycle_id") != base_cycle + closes
                or current == 0 and frame["t_ms"] - close_at >= source_limit):
            raise ValueError("源夹爪目标与保护事件不一致")
    return result


def tangents(times, positions):
    count = len(times)
    velocities = [[0., 0., 0.] for _ in times]
    h = [(b-a)/1000 for a, b in zip(times, times[1:])]
    for axis in range(3):
        d = [(b[axis]-a[axis])/dt for a, b, dt in zip(positions, positions[1:], h)]
        for i in range(1, count-1):
            if d[i-1] * d[i] > 0:
                w1, w2 = 2*h[i]+h[i-1], h[i]+2*h[i-1]
                velocities[i][axis] = (w1+w2)/(w1/d[i-1]+w2/d[i])
    return [[f32(v) for v in row] for row in velocities]


def coefficients(left, right, axis):
    dt = (right[0]-left[0])/1000
    p, end, v, end_v = left[1][axis], right[1][axis], left[2][axis], right[2][axis]
    return p, v, (3*(end-p)/dt-2*v-end_v)/dt, (2*(p-end)/dt+v+end_v)/(dt*dt), dt


def extrema(knots, profile, enforce=True):
    max_v = max_a = 0.
    for left, right in zip(knots, knots[1:]):
        for axis, (lo, hi) in enumerate(profile["operating_limits_deg"]):
            p, v, c, d, dt = coefficients(left, right, axis)
            candidates = [0., dt]
            if abs(d) < 1e-18:
                if abs(c) > 1e-18: candidates.append(-v/(2*c))
            else:
                discriminant = 4*c*c-12*d*v
                if discriminant >= 0:
                    candidates.extend(((-2*c-math.sqrt(discriminant))/(6*d), (-2*c+math.sqrt(discriminant))/(6*d)))
            for t in candidates:
                if 0 <= t <= dt and not lo-RANGE_EPS <= p+v*t+c*t*t+d*t*t*t <= hi+RANGE_EPS:
                    raise ValueError("Hermite曲线越界")
            speeds = [abs(v), abs(v+2*c*dt+3*d*dt*dt)]
            if abs(d) > 1e-18 and 0 < -c/(3*d) < dt:
                t = -c/(3*d); speeds.append(abs(v+2*c*t+3*d*t*t))
            max_v = max(max_v, *speeds)
            max_a = max(max_a, abs(2*c), abs(2*c+6*d*dt))
    if enforce and (max_v > profile["speed_deg_s"]+SPEED_EPS or max_a > profile["acceleration_deg_s2"]+ACCEL_EPS):
        raise ValueError("Hermite曲线速度或加速度超限")
    return max_v, max_a


def decode_package(payload, profile, identity):
    if not 96 <= len(payload) <= MAX_BYTES:
        raise ValueError("MAR1包长度")
    magic, version, header, n, e, duration, source_count, entry, profile_sha, source_sha, compiler = HEADER.unpack_from(payload)
    if (magic != b"MAR1" or version != 1 or header != 96 or compiler != 1 or payload[90:96] != b"\0"*6
            or not 2 <= n <= MAX_KNOTS or not 1 <= e <= MAX_EVENTS or source_count != n-1
            or len(payload) != 96+n*28+e*12 or profile_sha.hex() != identity.removeprefix("sha256:")
            or not 0 < duration < 2**31):
        raise ValueError("MAR1头或配置不匹配")
    knots = []
    for index in range(n):
        values = KNOT.unpack_from(payload, 96+index*28)
        if not all(math.isfinite(v) for v in values[1:]): raise ValueError("MAR1非有限节点")
        knots.append((values[0], list(values[1:4]), list(values[4:])))
    if (knots[0][0] != 0 or knots[-1][0] != duration or knots[1][0] != entry
            or any(a[0] >= b[0] for a, b in zip(knots, knots[1:]))
            or any(v != 0 for v in knots[0][2]+knots[-1][2])):
        raise ValueError("MAR1节点时间/端点速度")
    extrema(knots, profile)
    events = []
    last_cycle, closed = 0, False
    for index in range(e):
        offset = 96+n*28+index*12
        stamp, cycle, kind = EVENT.unpack_from(payload, offset)
        if stamp > duration or kind not in (1, 2) or payload[offset+9:offset+12] != b"\0"*3 or events and stamp < events[-1][0]:
            raise ValueError("MAR1事件格式")
        if kind == 1:
            if cycle != last_cycle+1 or closed: raise ValueError("MAR1闭合周期")
            last_cycle, closed = cycle, True
        else:
            if cycle not in (0, last_cycle) or cycle == 0 and index != e-1: raise ValueError("MAR1打开周期")
            closed = False
        events.append((stamp, cycle, kind))
    if events[-1] != (duration, 0, 2): raise ValueError("MAR1缺少末尾释放")
    return {"knots": knots, "events": events, "source_sha256": source_sha.hex(), "duration_ms": duration}


def original_time_curve(original, positions, profile):
    """Fit bounded C1 Hermite curves on the original timestamps, never dilate time.

    Bezier derivative control points bound velocity everywhere; endpoint
    accelerations bound the linear acceleration everywhere. L1 fitting keeps
    saved targets close, with a hard 3 degree maximum tracking error.
    """
    from scipy.optimize import linprog
    from scipy.sparse import lil_matrix
    n = len(original)
    rows, rhs = [], []
    def constraint(terms, bound):
        rows.append(terms); rhs.append(bound)
    for i in range(n-1):
        h = (original[i+1]-original[i])/1000
        middle = {i: -3/h, i+1: 3/h, n+i: -1, n+i+1: -1}
        a0 = {i: -6/h**2, i+1: 6/h**2, n+i: -4/h, n+i+1: -2/h}
        a1 = {i: 6/h**2, i+1: -6/h**2, n+i: 2/h, n+i+1: 4/h}
        for terms, bound in ((middle, profile['speed_deg_s']*.98),
                             (a0, profile['acceleration_deg_s2']*.95),
                             (a1, profile['acceleration_deg_s2']*.95)):
            constraint(terms, bound)
            constraint({k: -v for k, v in terms.items()}, bound)
    for i in range(n):
        constraint({i: 1, 2*n+i: -1}, 0)
        constraint({i: -1, 2*n+i: -1}, 0)
    matrix = lil_matrix((len(rows), 3*n))
    for i, terms in enumerate(rows):
        for j, value in terms.items(): matrix[i,j] = value
    matrix = matrix.tocsr()
    fitted, velocities = [[0.]*3 for _ in original], [[0.]*3 for _ in original]
    for axis, (lo, hi) in enumerate(profile['operating_limits_deg']):
        bounds = [(lo, hi)]*n + [(-profile['speed_deg_s']*.98, profile['speed_deg_s']*.98)]*n + [(0,3)]*n
        bounds[0] = (positions[0][axis], positions[0][axis])
        bounds[n-1] = (positions[-1][axis], positions[-1][axis])
        bounds[n] = bounds[2*n-1] = (0,0)
        axis_rhs = rhs[:]
        from scipy.sparse import vstack
        range_matrix = lil_matrix((4*(n-1),3*n))
        range_rhs = []
        for j in range(n-1):
            h = (original[j+1]-original[j])/1000
            for k, terms in enumerate(({j:1,n+j:h/3}, {j+1:1,n+j+1:-h/3})):
                for col,value in terms.items():
                    range_matrix[4*j+2*k,col] = value
                    range_matrix[4*j+2*k+1,col] = -value
                range_rhs.extend((hi,-lo))
        axis_matrix = vstack((matrix,range_matrix.tocsr()))
        for i in range(n):
            axis_rhs[-2*n+2*i] = positions[i][axis]
            axis_rhs[-2*n+2*i+1] = -positions[i][axis]
        result = linprog([0.]*(2*n)+[1.]*n, A_ub=axis_matrix, b_ub=axis_rhs+range_rhs, bounds=bounds, method='highs')
        if not result.success:
            raise ValueError('原速回放无法在3°平滑偏差及现有限速内完成；请重新录制更平顺的动作')
        for i in range(n):
            fitted[i][axis], velocities[i][axis] = f32(result.x[i]), f32(result.x[n+i])
    error = max(abs(fitted[i][a]-positions[i][a]) for i in range(n) for a in range(3))
    return fitted, velocities, error


def compile_record(record, profile, identity, start):
    events = source_events(record, profile, identity)
    if len(start) != 3 or any(not number(v) or not lo <= v <= hi for v, (lo, hi) in zip(start, profile["operating_limits_deg"])):
        raise ValueError("首帧衔接起点未知或越界")
    frames = record["frames"]
    positions = [[f32(v) for v in start]] + [[f32(f["output_target"][k]) for k in POSE] for f in frames]
    original = [f["t_ms"] for f in frames]
    def tick(ms): return max(20, math.ceil(ms/20)*20)
    fitted, velocities, tracking_error = original_time_curve(original, positions[1:], profile)
    # Only the approach to the first recorded pose has its own duration.
    distance = max(abs(a-b) for a,b in zip(positions[0], fitted[0]))
    entry = tick(max(1000, 1.5*distance/(profile['speed_deg_s']*.98)*1000,
                     math.sqrt(6*distance/(profile['acceleration_deg_s2']*.95))*1000))
    times = [0] + [entry+t for t in original]
    knots = [(0, positions[0], [0.,0.,0.])] + list(zip(times[1:], fitted, velocities))
    extrema(knots, profile)
    def remap(stamp): return entry+stamp
    compiled_events, close_at = [], None
    for stamp, cycle, kind in events:
        stamp = remap(stamp)
        if kind == 1:
            if compiled_events and stamp-compiled_events[-1][0] < 1000:
                raise ValueError("重定时后下一夹爪周期没有足够软件打开时间")
            close_at = stamp
        elif close_at is not None:
            stamp = min(stamp, close_at+REPLAY_GRIP_LIMIT_MS)
        compiled_events.append((stamp, cycle, kind))
    if events and events[-1][2] == 1 and close_at+REPLAY_GRIP_LIMIT_MS < times[-1]:
        compiled_events.append((close_at+REPLAY_GRIP_LIMIT_MS, events[-1][1], 2))
    compiled_events.append((times[-1], 0, 2))
    if len(compiled_events) > MAX_EVENTS: raise ValueError("夹爪事件超容量")
    source_hash = sha256(canonical(record)).hexdigest()
    payload = HEADER.pack(b"MAR1", 1, 96, len(knots), len(compiled_events), times[-1], len(frames), times[1],
                          bytes.fromhex(identity.removeprefix("sha256:")), bytes.fromhex(source_hash), 1)
    payload += b"".join(KNOT.pack(t, *q, *v) for t, q, v in knots)
    payload += b"".join(EVENT.pack(*e) for e in compiled_events)
    decoded = decode_package(payload, profile, identity)  # float32 bytes are authoritative.
    return {"payload": payload, "payload_sha256": sha256(payload).hexdigest(), "source_sha256": source_hash,
            "knots": decoded["knots"], "knot_count": len(knots), "source_knots": len(frames), "event_count": len(compiled_events),
            "source_duration_ms": original[-1], "motion_duration_ms": times[-1], "entry_duration_ms": times[1],
            "estimated_duration_ms": times[-1]+1000,
            "tracking_error_deg": tracking_error,
            "changes": ["原录制时间轴1×执行，夹爪事件与原记录同步", f"约束平滑最大目标偏差 {tracking_error:.3f}°（上限3°），原始记录不修改", "保留2%速度及5%加速度裕度，profile硬限不变", "仅首点衔接及末尾开爪另计时间；每次夹持最多30秒"]}
