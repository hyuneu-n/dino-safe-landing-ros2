#!/usr/bin/env python3
"""Persist actual depth validity fractions and landing decisions, compact per frame."""
import argparse
import json
from pathlib import Path
import time
import numpy as np


def main():
    import rclpy
    from sensor_msgs.msg import Image
    from std_msgs.msg import String
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.executors import ExternalShutdownException
    ap=argparse.ArgumentParser();ap.add_argument('output',type=Path);args=ap.parse_args()
    rclpy.init();node=rclpy.create_node('depth_policy_evidence')
    with args.output.open('w',buffering=1) as log:
        def save(value):log.write(json.dumps({'wall':time.time(),**value})+'\n')
        def depth(msg):
            if msg.encoding!='32FC1':save({'kind':'depth','encoding':msg.encoding});return
            dtype='>f4' if msg.is_bigendian else '<f4'
            a=np.frombuffer(bytes(msg.data),dtype).reshape(msg.height,msg.step//4)[:,:msg.width]
            a=a[round(msg.height*.25):round(msg.height*.75)]
            save({'kind':'depth','stamp':msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9,
                  'finite_fraction':float(np.isfinite(a).mean()),'nan_fraction':float(np.isnan(a).mean()),
                  'unsupported_columns':int(np.sum(~np.any(np.isfinite(a)&(a>=.3),axis=0))),
                  'pos_inf_fraction':float(np.isposinf(a).mean()),'near_invalid_fraction':float((a<.3).mean())})
        node.create_subscription(Image,'/drone/front_depth/depth/image_raw',depth,qos_profile_sensor_data)
        for topic in ('/landing/status','/mission/status'):
            node.create_subscription(String,topic,lambda m,t=topic:save({'kind':t,'value':m.data}),10)
        try:rclpy.spin(node)
        except (KeyboardInterrupt,ExternalShutdownException):pass
        finally:
            node.destroy_node()
            if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
