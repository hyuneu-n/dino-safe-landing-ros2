"""Diagnostic raw downward depth snapshots; does not command flight."""
import argparse,json,math,time
from collections import deque
from pathlib import Path
import numpy as np

def main():
    import rclpy
    from sensor_msgs.msg import Image
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import PointStamped
    from std_msgs.msg import String
    from rclpy.qos import qos_profile_sensor_data
    ap=argparse.ArgumentParser();ap.add_argument('output',type=Path);ap.add_argument('--seconds',type=float,default=240);args=ap.parse_args()
    args.output.mkdir(parents=True,exist_ok=True)
    rclpy.init();node=rclpy.create_node('down_surface_diagnostics')
    history=deque(maxlen=1000);state={'target':None,'status':None};last=[0.];n=[0]
    def odom(m):
        p=m.pose.pose.position;q=m.pose.pose.orientation
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        history.append((m.header.stamp.sec+m.header.stamp.nanosec*1e-9,(p.x,p.y,p.z,yaw)))
    def target(m):state['target']=(m.point.x,m.point.y,m.point.z)
    def depth(m):
        stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
        if not history:return
        t,pose=min(history,key=lambda p:abs(p[0]-stamp))
        if pose[2]>3.5 or time.monotonic()-last[0]<.5:return
        last[0]=time.monotonic();n[0]+=1
        a=np.frombuffer(bytes(m.data),'>f4' if m.is_bigendian else '<f4').reshape(m.height,m.step//4)[:,:m.width]
        np.savez_compressed(args.output/f'depth_{n[0]:04d}.npz',depth=a,pose=pose,
                            target=state['target'] if state['target'] else (np.nan,)*3,stamp=stamp,pose_dt=t-stamp)
        with (args.output/'snapshots.jsonl').open('a') as f:
            f.write(json.dumps(dict(stamp=stamp,pose=pose,target=state['target'],status=state['status']))+'\n')
    node.create_subscription(Odometry,'/drone/odom',odom,20)
    node.create_subscription(PointStamped,'/landing/target',target,10)
    node.create_subscription(String,'/landing/status',lambda m:state.update(status=m.data),10)
    node.create_subscription(Image,'/drone/down_depth/depth/image_raw',depth,qos_profile_sensor_data)
    end=time.monotonic()+args.seconds
    try:
        while rclpy.ok() and time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.2)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
