#!/usr/bin/env python3
# AGX ORIN, ROS 1, process "localiser" in the container odin-agx. OUR helper (not upstream).
# The MERLoc localiser node of the Go2 localiser contract (dm-voice_robot_demo docs/GO2_CONTRACT.md section 3c):
#   owns TF map -> odom (nothing else: odom -> ... -> base_link stays the Odin1 driver's, in odometry mode)
#   publishes /localiser/status (std_msgs/String, JSON, 1 Hz): {provider, localised, age_s, quality, detail}
#
# Loop (~3 Hz): latest /odin1/image/undistorted + TF odom -> camera at its stamp; prior = last map -> odom composed
# with it; merloc_service.py :8760 answers with camera -> map and an inlier count. A fix is ACCEPTED when
#   tracking:  >= min_inliers (40) and within gate_m (0.5 m) / gate_deg (10 deg) of the prior
#   first fix or after losing it: >= init_inliers (80) on two frames in a row that agree within the gate
# map -> odom then moves toward the fix (alpha 0.3 per fix: translation lerp, rotation slerp) and is re-published at
# 20 Hz between fixes. localised = an accepted fix within max_age_s (5 s); otherwise goto and follow stop, exactly as
# when Odin1 relocalisation is lost.
#   params (~name): service, rate, min_inliers, init_inliers, gate_m, gate_deg, max_age_s, alpha, map_frame,
#                   odom_frame, camera_frame ('' = the image's frame_id), image_topic, init_pose ('x,y,yaw' of the
#                   camera in the map [,z], optional: lets the first fix use pose retrieval when the assets have no NetVLAD)
import json
import math
import re
import threading
import time
import urllib.request

import cv2
import numpy as np
import rospy
import tf2_ros
import tf.transformations as tft
from cv_bridge import CvBridge
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import Image
from std_msgs.msg import String

rospy.init_node("merloc_relay")
P = lambda k, d: rospy.get_param("~" + k, d)
SERVICE = P("service", "http://127.0.0.1:8760")
RATE, MIN_INL, INIT_INL = float(P("rate", 3.0)), int(P("min_inliers", 40)), int(P("init_inliers", 80))
GATE_M, GATE_DEG, MAX_AGE, ALPHA = float(P("gate_m", 0.5)), float(P("gate_deg", 10.0)), float(P("max_age_s", 5.0)), float(P("alpha", 0.3))
MAP, ODOM, CAM = P("map_frame", "map"), P("odom_frame", "odom"), P("camera_frame", "")
TOPIC = P("image_topic", "/odin1/image/undistorted")

txt = open("/calib.yaml").read()
g = lambda k: float(re.search(r"^\s*%s:\s*([-+0-9.eE]+)" % k, txt, re.M).group(1))
K_HDR = "%f,%f,%f,%f" % (g("A11"), g("A22"), g("u0"), g("v0"))

bridge = CvBridge()
tfbuf = tf2_ros.Buffer(rospy.Duration(10))
tf2_ros.TransformListener(tfbuf)
tfpub = tf2_ros.TransformBroadcaster()
status_pub = rospy.Publisher("/localiser/status", String, queue_size=1)
latest = {"msg": None}
rospy.Subscriber(TOPIC, Image, lambda m: latest.__setitem__("msg", m), queue_size=1, buff_size=2 ** 24)

st = {"T_map_odom": None, "fix_at": 0.0, "inliers": 0, "candidate": None, "detail": "starting", "ms": 0.0}
lock = threading.Lock()


def mat(t):
    q, p = t.transform.rotation, t.transform.translation
    T = tft.quaternion_matrix([q.x, q.y, q.z, q.w])
    T[:3, 3] = [p.x, p.y, p.z]
    return T


def delta(A, B):
    dR = A[:3, :3].T @ B[:3, :3]
    return float(np.linalg.norm(A[:3, 3] - B[:3, 3])), math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(dR) - 1) / 2))))


def blend(A, B, a):
    qa, qb = tft.quaternion_from_matrix(A), tft.quaternion_from_matrix(B)
    T = tft.quaternion_matrix(tft.quaternion_slerp(qa, qb, a))
    T[:3, 3] = (1 - a) * A[:3, 3] + a * B[:3, 3]
    return T


def localised(now):
    return st["T_map_odom"] is not None and now - st["fix_at"] <= MAX_AGE


init = P("init_pose", "")
if init:
    v = [float(s) for s in str(init).split(",")]
    x, y, yaw, z = v[0], v[1], v[2], (v[3] if len(v) > 3 else 0.5)
    c, s = math.cos(yaw), math.sin(yaw)
    st["init_cam"] = np.eye(4)
    # OpenCV camera axes in the map: x right, y down, z forward along yaw
    st["init_cam"][:3, :3] = np.array([[s, 0, c], [-c, 0, s], [0, -1, 0]])
    st["init_cam"][:3, 3] = [x, y, z]


def step():
    m = latest["msg"]
    if m is None:
        st["detail"] = "no image on " + TOPIC
        return
    cam = CAM or m.header.frame_id
    try:
        T_odom_cam = mat(tfbuf.lookup_transform(ODOM, cam, m.header.stamp, rospy.Duration(0.2)))
    except tf2_ros.TransformException:
        try:
            T_odom_cam = mat(tfbuf.lookup_transform(ODOM, cam, rospy.Time(0)))
        except tf2_ros.TransformException as e:
            st["detail"] = "no TF %s -> %s (%s)" % (ODOM, cam, str(e)[:60])
            return
    now = time.time()
    prior = None
    if st["T_map_odom"] is not None:
        prior = st["T_map_odom"] @ T_odom_cam
    elif st.get("init_cam") is not None:
        prior = st["init_cam"]
    ok, jpg = cv2.imencode(".jpg", bridge.imgmsg_to_cv2(m, "bgr8"), [cv2.IMWRITE_JPEG_QUALITY, 90])
    hdr = {"X-K": K_HDR, "Content-Type": "image/jpeg"}
    if prior is not None:
        hdr["X-Prior"] = ",".join("%.6f" % v for v in prior.ravel())
    try:
        r = json.loads(urllib.request.urlopen(urllib.request.Request(SERVICE + "/locate", jpg.tobytes(), hdr), timeout=3).read())
    except Exception as e:  # noqa: BLE001
        st["detail"] = "service %s not answering (%s)" % (SERVICE, str(e)[:60])
        return
    st["ms"], inl = r.get("ms", 0.0), int(r.get("inliers", 0))
    if r.get("T_map_cam") is None or inl < MIN_INL:
        st["detail"] = "%d inliers (%s, %d refs)%s" % (inl, r.get("mode"), r.get("refs", 0), "" if localised(now) else ", not localised")
        return
    T_map_cam = np.array(r["T_map_cam"])
    T_new = T_map_cam @ np.linalg.inv(T_odom_cam)
    with lock:
        if localised(now):
            dm, dd = delta(prior, T_map_cam)
            if dm > GATE_M or dd > GATE_DEG:
                st["detail"] = "fix rejected: %.2f m / %.0f deg from the odometry prior (%d inliers)" % (dm, dd, inl)
                return
            st["T_map_odom"] = blend(st["T_map_odom"], T_new, ALPHA)
        else:
            c = st["candidate"]
            st["candidate"] = (T_new, inl) if inl >= INIT_INL else None
            if c is None or inl < INIT_INL:
                st["detail"] = "first fix: %d inliers, waiting for %d on two frames in a row" % (inl, INIT_INL)
                return
            dm, dd = delta(c[0], T_new)
            if dm > GATE_M or dd > GATE_DEG:
                st["detail"] = "first fix: two frames disagree by %.2f m / %.0f deg" % (dm, dd)
                return
            st["T_map_odom"], st["candidate"] = T_new, None
        st["fix_at"], st["inliers"] = now, inl
        st["detail"] = "fix %d inliers, %s, %.0f ms" % (inl, r.get("mode"), st["ms"])


def tf_loop():
    rate = rospy.Rate(20)
    while not rospy.is_shutdown():
        with lock:
            T = st["T_map_odom"]
        if T is not None:
            t = TransformStamped()
            t.header.stamp, t.header.frame_id, t.child_frame_id = rospy.Time.now(), MAP, ODOM
            q = tft.quaternion_from_matrix(T)
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = T[:3, 3]
            t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = q
            tfpub.sendTransform(t)
        rate.sleep()


def status_loop():
    rate = rospy.Rate(1)
    while not rospy.is_shutdown():
        now = time.time()
        ok = localised(now)
        status_pub.publish(String(data=json.dumps({
            "provider": "merloc", "localised": ok, "age_s": round(now - st["fix_at"], 1) if st["fix_at"] else None,
            "quality": round(min(1.0, st["inliers"] / 200.0), 2) if ok else 0.0, "detail": st["detail"][:120]})))
        rate.sleep()


threading.Thread(target=tf_loop, daemon=True).start()
threading.Thread(target=status_loop, daemon=True).start()
rospy.loginfo("merloc_relay: %s -> %s, map -> odom on TF (%s -> %s)", TOPIC, SERVICE, MAP, ODOM)
r = rospy.Rate(RATE)
while not rospy.is_shutdown():
    try:
        step()
    except Exception as e:  # noqa: BLE001  (never die: the status says what is wrong)
        st["detail"] = "error: %s" % str(e)[:100]
    r.sleep()
