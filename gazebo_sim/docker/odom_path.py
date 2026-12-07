import math, rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri='/out/tb3_bag', storage_id='mcap'), rosbag2_py.ConverterOptions('cdr','cdr'))
r.set_filter(rosbag2_py.StorageFilter(topics=['/odom']))
pts=[]
while r.has_next():
    _, data, _ = r.read_next(); m = deserialize_message(data, Odometry)
    pts.append((m.header.stamp.sec+m.header.stamp.nanosec*1e-9, m.pose.pose.position.x, m.pose.pose.position.y))
d=sum(math.hypot(b[1]-a[1],b[2]-a[2]) for a,b in zip(pts,pts[1:]))
xs=[p[1] for p in pts]; ys=[p[2] for p in pts]
print(f"odom msgs {len(pts)}, sim time {pts[-1][0]-pts[0][0]:.1f} s, path {d:.2f} m, x {min(xs):.2f}..{max(xs):.2f}, y {min(ys):.2f}..{max(ys):.2f}")
import csv
with open('/out/odom_path.csv','w',newline='') as f:
    csv.writer(f).writerows([(round(p[1],3),round(p[2],3)) for p in pts])
