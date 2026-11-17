# Publishes odom->base_link moving forward at 0.3 m/s for `drive` seconds, then stops publishing TF
# (simulating a dead odometry source) and keeps republishing a fixed odom path at 1 Hz.
import sys, time, rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped, PoseStamped
from nav_msgs.msg import Path
from tf2_ros import TransformBroadcaster
drive, total = float(sys.argv[1]), float(sys.argv[2])
rclpy.init(); n = Node("fake_robot"); br = TransformBroadcaster(n)
pub = n.create_publisher(Path, "/plan", 1); t0 = time.time(); last_plan = 0.0
while time.time() - t0 < total:
    t = time.time() - t0; stamp = n.get_clock().now().to_msg()
    if t < drive:
        tf = TransformStamped(); tf.header.stamp = stamp; tf.header.frame_id = "odom"; tf.child_frame_id = "base_link"
        tf.transform.translation.x = 0.3 * t; tf.transform.rotation.w = 1.0; br.sendTransform(tf)
    if t - last_plan >= 1.0:
        p = Path(); p.header.frame_id = "odom"; p.header.stamp = stamp
        for i in range(31):
            ps = PoseStamped(); ps.header = p.header; ps.pose.position.x = 1.0 + 0.05 * i; ps.pose.orientation.w = 1.0; p.poses.append(ps)
        pub.publish(p); last_plan = t
    rclpy.spin_once(n, timeout_sec=0.02)
