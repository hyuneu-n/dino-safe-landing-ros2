#!/usr/bin/env python3
"""Smoothed observation camera; never changes drone commands or planner inputs."""
import math
import time


def smooth_angle(current, target, dt, rate=math.radians(60)):
    error = (target-current+math.pi)%(2*math.pi)-math.pi
    return current+max(-rate*dt,min(rate*dt,error))


def main():
    import rclpy
    from gazebo_msgs.srv import SpawnEntity, SetEntityState, DeleteEntity
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.executors import ExternalShutdownException
    rclpy.init()
    node=rclpy.create_node('smoothed_flight_view')
    spawn=node.create_client(SpawnEntity,'/spawn_entity')
    move=node.create_client(SetEntityState,'/gazebo/set_entity_state')
    delete=node.create_client(DeleteEntity,'/delete_entity')
    name='graduation_flight_view_camera'
    req=SpawnEntity.Request();req.name=name
    req.xml=f'''<sdf version="1.6"><model name="{name}"><static>true</static>
<pose>-218 -88 28 0 0.6 0</pose><link name="camera"><sensor name="flight_view" type="camera">
<update_rate>30</update_rate><camera><horizontal_fov>1.5</horizontal_fov>
<image><width>960</width><height>600</height><format>R8G8B8</format></image>
<clip><near>0.1</near><far>2500</far></clip></camera>
<plugin name="flight_view_ros" filename="libgazebo_ros_camera.so"><ros><namespace>/demo</namespace></ros>
<camera_name>flight_view</camera_name><frame_name>flight_view_camera</frame_name></plugin>
</sensor></link></model></sdf>'''
    deadline=time.monotonic()+100
    while not spawn.wait_for_service(timeout_sec=.2):
        if time.monotonic()>deadline:raise TimeoutError('camera spawn service')
    future=spawn.call_async(req)
    while not future.done():rclpy.spin_once(node,timeout_sec=.1)
    if not future.result().success:raise RuntimeError(future.result().status_message)
    data={'pos':None,'heading':0.,'camera':None,'last':time.monotonic(),'future':None}
    def odom(msg):
        p,q=msg.pose.pose.position,msg.pose.pose.orientation
        data['pos']=(p.x,p.y,p.z)
        data['target_heading']=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
    node.create_subscription(Odometry,'/drone/odom',odom,qos_profile_sensor_data)
    def update():
        if data['pos'] is None:return
        if data['future'] is not None and not data['future'].done():return
        now=time.monotonic();dt=min(.1,now-data['last']);data['last']=now
        heading=smooth_angle(data['heading'],data['target_heading'],dt)
        data['heading']=heading
        x,y,z=data['pos']
        target=(x-9*math.cos(heading),y-9*math.sin(heading),z+6)
        if data['camera'] is None:data['camera']=target
        alpha=1-math.exp(-dt/.18)
        data['camera']=tuple(a+alpha*(b-a) for a,b in zip(data['camera'],target))
        cx,cy,cz=data['camera']
        # Aim just ahead/above the drone, keeping the whole airframe visible.
        ax,ay,az=x+2*math.cos(heading),y+2*math.sin(heading),z+1
        yaw=math.atan2(ay-cy,ax-cx);pitch=math.atan2(cz-az,math.hypot(ax-cx,ay-cy))
        r=SetEntityState.Request();r.state.name=name;r.state.reference_frame='world'
        p,q=r.state.pose.position,r.state.pose.orientation
        p.x,p.y,p.z=cx,cy,cz
        q.x=-math.sin(pitch/2)*math.sin(yaw/2);q.y=math.sin(pitch/2)*math.cos(yaw/2)
        q.z=math.cos(pitch/2)*math.sin(yaw/2);q.w=math.cos(pitch/2)*math.cos(yaw/2)
        data['future']=move.call_async(r)
    node.create_timer(1/30,update)
    print('FLIGHT_VIEW_READY',flush=True)
    try:rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):pass
    finally:
        if rclpy.ok():
            if delete.wait_for_service(timeout_sec=.5):
                req=DeleteEntity.Request();req.name=name;f=delete.call_async(req)
                rclpy.spin_until_future_complete(node,f,timeout_sec=2)
            node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
