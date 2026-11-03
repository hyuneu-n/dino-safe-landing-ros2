#!/usr/bin/env python3
"""Render an overhead view of the original map; no flight trial or map regeneration."""
import argparse,hashlib,json,math,time
from pathlib import Path
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[1]
SOURCE=ROOT/'worlds/generated/metropolis_seed0.world'
POSE=[80.,110.,850.,0.,math.pi/2,math.pi/2]
def prepare(out):
    out.mkdir(parents=True,exist_ok=True)
    root=ET.parse(SOURCE);world=root.getroot().find('world')
    # Rendering copy: the map remains unchanged, only delivery sensors are omitted.
    for model in list(world.findall('model')):
        if model.get('name')=='delivery_drone':world.remove(model)
    for uri in world.iter('uri'):
        if uri.text and not uri.text.startswith(('file://','model://','http')):
            uri.text=str((SOURCE.parent/uri.text).resolve())
    world.append(ET.fromstring(f'''<model name="presentation_overhead_camera"><static>true</static>
      <pose>{' '.join(map(str,POSE))}</pose><link name="camera">
      <sensor name="overhead" type="camera"><always_on>true</always_on><update_rate>5</update_rate>
      <camera><horizontal_fov>1.2</horizontal_fov><image><width>1920</width><height>1080</height><format>R8G8B8</format></image>
      <clip><near>0.1</near><far>2500</far></clip></camera>
      <plugin name="overhead_ros" filename="libgazebo_ros_camera.so"><ros><namespace>/presentation</namespace></ros>
      <camera_name>overhead</camera_name><frame_name>overhead_camera</frame_name></plugin>
      </sensor></link></model>'''))
    root.write(out/'overhead.world',encoding='unicode')
    (out/'map_projection.json').write_text(json.dumps(dict(source_world=str(SOURCE),
        source_sha256=hashlib.sha256(SOURCE.read_bytes()).hexdigest(),camera_pose=POSE,
        rendering_only=True,flight_trial=False,projection='pinhole, downward; image right=world +X, image up=world +Y'),indent=2))
def capture(out):
    import numpy as np
    from PIL import Image
    import rclpy
    from sensor_msgs.msg import Image as ROSImage,CameraInfo
    from rclpy.qos import qos_profile_sensor_data
    rclpy.init();node=rclpy.create_node('presentation_map_capture');frames=[];infos=[]
    node.create_subscription(ROSImage,'/presentation/overhead/image_raw',lambda m:frames.append(m),qos_profile_sensor_data)
    node.create_subscription(CameraInfo,'/presentation/overhead/camera_info',lambda m:infos.append(m),qos_profile_sensor_data)
    end=time.monotonic()+120
    while len(frames)<5 or not infos:
        if time.monotonic()>end:raise TimeoutError('Overhead image/camera calibration unavailable')
        rclpy.spin_once(node,timeout_sec=.2)
    msg=frames[-1];assert msg.encoding=='rgb8'
    arr=np.frombuffer(bytes(msg.data),np.uint8).reshape(msg.height,msg.step)[:,:msg.width*3].reshape(msg.height,msg.width,3)
    Image.fromarray(arr).save(out/'overhead_original_map.png')
    path=out/'map_projection.json';metadata=json.loads(path.read_text());info=infos[-1]
    metadata.update(width=msg.width,height=msg.height,K=list(info.k),distortion=list(info.d),
        image_stamp_sec=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9,
        image_sha256=hashlib.sha256((out/'overhead_original_map.png').read_bytes()).hexdigest())
    assert hashlib.sha256(SOURCE.read_bytes()).hexdigest()==metadata['source_sha256']
    path.write_text(json.dumps(metadata,indent=2));node.destroy_node();rclpy.shutdown()
    print(json.dumps(dict(captured=True,source_sha256=metadata['source_sha256'],size=[msg.width,msg.height])))
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--out',type=Path,required=True);p.add_argument('--prepare',action='store_true')
    a=p.parse_args();prepare(a.out) if a.prepare else capture(a.out)
