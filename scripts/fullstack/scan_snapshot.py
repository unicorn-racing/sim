"""Save one LaserScan, one PointCloud2 summary and the true pose at that moment (json), to check that the lidars see the ducts.

    python3 scripts/fullstack/scan_snapshot.py --out snap.json [--scan /scan] [--odom /car_state/odom] [--points /livox/lidar]
"""
import argparse
import json
import math
import time


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--scan", default="/scan")
    ap.add_argument("--odom", default="/car_state/odom")
    ap.add_argument("--points", default="/livox/lidar")
    ap.add_argument("--timeout", type=float, default=30.0)
    a = ap.parse_args()
    import numpy as np
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan, PointCloud2

    rclpy.init()
    n = rclpy.create_node("scan_snapshot")
    st = {}

    def on_odom(m):
        q = m.pose.pose.orientation
        st["pose"] = [m.pose.pose.position.x, m.pose.pose.position.y,
                      math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))]

    def on_scan(m):
        if "pose" in st and "scan" not in st:
            st["scan"] = {"angle_min": m.angle_min, "angle_increment": m.angle_increment, "ranges": list(map(float, m.ranges)),
                          "frame": m.header.frame_id, "pose_at_scan": list(st["pose"])}

    def on_pts(m):
        if "pose" in st and "points" not in st:
            off = {f.name: f.offset for f in m.fields}
            raw = np.frombuffer(bytes(m.data), dtype=np.uint8).reshape(-1, m.point_step)
            xyz = np.stack([raw[:, off[k]:off[k] + 4].copy().view(np.float32)[:, 0] for k in ("x", "y", "z")], -1)
            st["points"] = {"n": int(len(xyz)), "frame": m.header.frame_id, "xyz_sub": xyz[::10].round(3).tolist(),
                            "pose_at_points": list(st["pose"])}

    n.create_subscription(Odometry, a.odom, on_odom, 10)
    n.create_subscription(LaserScan, a.scan, on_scan, qos_profile_sensor_data)
    if a.points:
        n.create_subscription(PointCloud2, a.points, on_pts, qos_profile_sensor_data)
    t0 = time.time()
    while time.time() - t0 < a.timeout and not ("scan" in st and ("points" in st or not a.points)):
        rclpy.spin_once(n, timeout_sec=0.1)
    json.dump(st, open(a.out, "w"))
    print("[scan_snapshot]", {k: (len(v["ranges"]) if k == "scan" else v.get("n") if k == "points" else v) for k, v in st.items()})


if __name__ == "__main__":
    main()
