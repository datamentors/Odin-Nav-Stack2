"""Pure JSON building of cloud_status (ROS 2 port of go2_agx/cloud/cloud_publisher.py + cloud_logic.py).

Same envelope and payloads as ROS 1 (schemas in go2_agx/cloud/schemas/): odin.pose.v1,
odin.detections.yolo.v1, odin.status.v1, odin.detections.florence.v1.
"""
import datetime
import json
import math


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def yolo_signature(objects):
    """What counts as 'the list changed': classes and distances rounded to 0.5 m."""
    return tuple(sorted((o["class"], round(o.get("distance_m", 0.0) * 2) / 2) for o in objects))


def parse_class_names(text):
    """/yolo_class_names is JSON: {"0": "person", ...} or {"person": 0, ...}. Returns {id: name}."""
    names = {}
    for k, v in json.loads(text).items():
        if isinstance(v, str):
            names[int(k)] = v
        else:
            names[int(v)] = str(k)
    return names


def apply_tf(t, x, y, z):
    """Point -> map x, y (rounded to cm). t has .rotation and .translation."""
    q = t.rotation
    r00 = 1 - 2 * (q.y * q.y + q.z * q.z)
    r01 = 2 * (q.x * q.y - q.z * q.w)
    r02 = 2 * (q.x * q.z + q.y * q.w)
    r10 = 2 * (q.x * q.y + q.z * q.w)
    r11 = 1 - 2 * (q.x * q.x + q.z * q.z)
    r12 = 2 * (q.y * q.z - q.x * q.w)
    return (round(r00 * x + r01 * y + r02 * z + t.translation.x, 2),
            round(r10 * x + r11 * y + r12 * z + t.translation.y, 2))


def iso8601(t):
    d = datetime.datetime.fromtimestamp(t, tz=datetime.timezone.utc)
    return d.strftime("%Y-%m-%dT%H:%M:%S.") + "%03dZ" % (d.microsecond // 1000)


def envelope(identity, payload, now, message_id):
    return {
        "schema_version": identity.get("schema_version", "1.0.0"),
        "message_id": message_id,
        "timestamp": iso8601(now),
        "source": identity.get("source", "odin_cloud_publisher"),
        "robot_id": identity["robot_id"],
        "env": identity["env"],
        "fleet": identity["fleet"],
        "payload": payload,
    }


def dumps(msg):
    return json.dumps(msg, separators=(",", ":"))


def pose_body(map_name, speed, tf=None, tf_age_s=None, tf_max_age_s=1.0):
    """odin.pose.v1 body (without kind/seq/t_robot). tf = (x, y, yaw) of map -> base frame, or None."""
    body = {"map": map_name, "relocalized": False, "speed": round(speed, 3)}
    if tf is not None:
        x, y, yaw = tf
        body.update({"x": round(x, 3), "y": round(y, 3), "yaw": round(yaw, 3),
                     "tf_age_ms": round(tf_age_s * 1000, 1), "relocalized": tf_age_s < tf_max_age_s})
    return body


def nav_part(m):
    """odin.status.v1 'nav' from a nav_interfaces/MissionStatus (or any object with the same fields)."""
    t = m.current_target.position
    return {
        "state": m.state,
        "mission_id": m.mission_id,
        "waypoint_idx": int(m.current_waypoint_idx),
        "total_waypoints": int(m.total_waypoints),
        "goal": {"x": round(t.x, 2), "y": round(t.y, 2)} if m.state not in ("", "IDLE") else None,
        "distance_to_target_m": round(max(0.0, m.distance_to_target_m), 2),
        "progress_percent": round(min(100.0, max(0.0, m.progress_percent)), 1),
        "linear_vel": round(m.linear_vel, 3),
        "angular_vel": round(m.angular_vel, 3),
    }


def map_part(name, resolution, ox, oy, oyaw, width, height, sha, reloc_map=None):
    return {
        "name": name,
        "resolution_m": round(resolution, 4),
        "origin": {"x": round(ox, 3), "y": round(oy, 3), "yaw": round(oyaw, 3)},
        "width": int(width),
        "height": int(height),
        "sha256": sha,
        "reloc_map": reloc_map or None,
        "s3_key": None,
    }


def yolo_object(name, score, x, y, z, map_xy):
    mx, my = map_xy if map_xy else (None, None)
    return {
        "class": name,
        "confidence": round(score, 3),
        "distance_m": round(math.hypot(x, z), 2),
        "bearing_deg": round(math.degrees(math.atan2(x, z)), 1),
        "map_x": mx,
        "map_y": my,
    }


def stack_part(now, last_seen, yolo_stamps, images=None, commit=None):
    inputs = {k: (round(now - last_seen[k], 2) if k in last_seen else None)
              for k in ("odometry", "tf_map", "yolo", "nav_status", "florence")}
    part = {"inputs": inputs, "yolo_hz": round(len(yolo_stamps) / 5.0, 1)}
    if images:
        part["images"] = images
    if commit:
        part["commit"] = commit
    return part


def florence_event(d, max_objects=50):
    """odin.detections.florence.v1 body from a /florence/objects_3d JSON dict, or None."""
    if not isinstance(d, dict):
        return None
    stamp = float(d.get("stamp") or 0.0)
    objs = [{
        "n": int(o["n"]), "name": str(o.get("name", "")), "label": str(o.get("label", "")),
        "distance_m": round(float(o.get("dist", 0.0)), 2), "direction": str(o.get("direction", "")),
    } for o in d.get("objects", [])[:max_objects]]
    return {"phrase": str(d.get("phrase") or ""), "search_id": d.get("seq"),
            "image_stamp": round(stamp, 3), "objects": objs}


def status_due(since, navigating, dirty, rates):
    period = rates["nav_active_refresh_s"] if navigating else rates["status_refresh_s"]
    return since >= period or (dirty and since >= rates["min_status_interval_s"])
