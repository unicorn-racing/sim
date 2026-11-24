"""Give the stack's localizer its initial pose: publish /initialpose until its pose output is near that pose.

    python3 scripts/fullstack/init_pose.py --pose 0,0,0 --check-topic /car_state/odom --tol 0.3 --timeout 60 [--log out.json]

Runs next to the stack (rclpy, the unicorn-rust:jazzy image). Publishes geometry_msgs/PoseWithCovarianceStamped in frame
``map`` every --period s, and stops when the --check-topic odometry (the SLAM node's output) has been within --tol m and
10 deg of the pose for --hold s. Exit code 0 when it converged, 1 on timeout.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--pose", default="0,0,0")
    ap.add_argument("--topic", default="/initialpose")
    ap.add_argument("--check-topic", default="/car_state/odom")
    ap.add_argument("--tol", type=float, default=0.3)
    ap.add_argument("--hold", type=float, default=2.0)
    ap.add_argument("--period", type=float, default=1.0)
    ap.add_argument("--timeout", type=float, default=90.0)
    ap.add_argument("--log", default="")
    a = ap.parse_args()
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry

    x0, y0, yaw0 = (float(v) for v in a.pose.split(","))
    rclpy.init()
    n = rclpy.create_node("fullstack_init_pose")
    pub = n.create_publisher(PoseWithCovarianceStamped, a.topic, 10)
    last = {"pose": None, "t": None}
    hist = []

    def on_odom(m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        last["pose"] = (m.pose.pose.position.x, m.pose.pose.position.y, yaw)
        last["t"] = time.time()

    n.create_subscription(Odometry, a.check_topic, on_odom, 10)
    t0 = time.time()
    nxt = 0.0
    sent = 0
    good_since = None
    ok = False
    while time.time() - t0 < a.timeout:
        rclpy.spin_once(n, timeout_sec=0.05)
        now = time.time()
        p = last["pose"]
        good = p is not None and now - last["t"] < 0.5 and math.hypot(p[0] - x0, p[1] - y0) < a.tol and \
            abs(math.atan2(math.sin(p[2] - yaw0), math.cos(p[2] - yaw0))) < math.radians(10)
        if good:
            good_since = good_since or now
            if now - good_since >= a.hold:
                ok = True
                break
        else:
            good_since = None
        if now >= nxt and not good:
            m = PoseWithCovarianceStamped()
            m.header.frame_id = "map"
            m.header.stamp = n.get_clock().now().to_msg()
            m.pose.pose.position.x, m.pose.pose.position.y = x0, y0
            m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw0 / 2), math.cos(yaw0 / 2)
            m.pose.covariance[0] = m.pose.covariance[7] = 0.01
            m.pose.covariance[35] = 0.003
            pub.publish(m)
            sent += 1
            nxt = now + a.period
            hist.append([round(now - t0, 2), None if p is None else [round(v, 3) for v in p]])
            print(f"[init_pose] t={now - t0:5.1f}s sent #{sent}; {a.check_topic} = {p}", flush=True)
    res = {"converged": ok, "seconds": round(time.time() - t0, 2), "sent": sent, "last_pose": last["pose"], "history": hist}
    print(f"[init_pose] {json.dumps({k: res[k] for k in ('converged', 'seconds', 'sent', 'last_pose')})}", flush=True)
    if a.log:
        json.dump(res, open(a.log, "w"), indent=1)
    n.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
