"""Check temporal support against tf2 with both forward and inverse paths."""
import rclpy
from rclpy.time import Time
from geometry_msgs.msg import TransformStamped
from tf2_ros import Buffer
from tfcoverage import Tree

rclpy.init()
try:
    buffer = Buffer()
    tree = Tree()
    for parent, child, seconds in [("map", "odom", 2), ("map", "odom", 4),
                                   ("odom", "base", 1), ("odom", "base", 3),
                                   ("base", "laser", 0), ("base", "camera", 0)]:
        tf = TransformStamped()
        tf.header.frame_id = parent
        tf.child_frame_id = child
        tf.header.stamp.sec = seconds
        tf.transform.rotation.w = 1.0
        if seconds:
            buffer.set_transform(tf, "test")
        else:
            buffer.set_transform_static(tf, "test")
        tree.add(parent, child, seconds*10**9, static=not seconds)
    tree.prepare()
    count = 0
    for a, b in [("map", "laser"), ("laser", "map"), ("laser", "camera"),
                 ("odom", "camera"), ("base", "map"), ("map", "missing")]:
        for i in range(1, 11):
            t = i*500_000_000
            oracle = buffer.can_transform(b, a, Time(nanoseconds=t))
            result = not tree.gaps(a, b, t)
            assert oracle == result, (a, b, t, oracle, result)
            count += 1
    print(count, "time queries matched tf2")
finally:
    rclpy.shutdown()
