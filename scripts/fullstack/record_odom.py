"""Record two Odometry topics (the stack's SLAM pose and the sim truth) to csv for the localization error.

    python3 scripts/fullstack/record_odom.py --out odom.csv --seconds 200 [--est /car_state/odom] [--truth /sim/truth/odom]
Rows: wall_time, topic (est|truth), stamp, x, y, yaw, vx.
"""
import argparse
import math
import time


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--seconds", type=float, default=200.0)
    ap.add_argument("--est", default="/car_state/odom")
    ap.add_argument("--truth", default="/sim/truth/odom")
    a = ap.parse_args()
    import rclpy
    from nav_msgs.msg import Odometry

    rclpy.init()
    n = rclpy.create_node("fullstack_record_odom")
    f = open(a.out, "w")
    f.write("wall,topic,stamp,x,y,yaw,vx\n")

    def cb(name):
        def on(m):
            q = m.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            st = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
            f.write(f"{time.time():.4f},{name},{st:.4f},{m.pose.pose.position.x:.4f},{m.pose.pose.position.y:.4f},{yaw:.5f},"
                    f"{m.twist.twist.linear.x:.4f}\n")
        return on

    n.create_subscription(Odometry, a.est, cb("est"), 50)
    n.create_subscription(Odometry, a.truth, cb("truth"), 50)
    t0 = time.time()
    while time.time() - t0 < a.seconds:
        rclpy.spin_once(n, timeout_sec=0.1)
    f.close()


if __name__ == "__main__":
    main()
