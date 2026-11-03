#!/usr/bin/env python3
"""Calibrate Gazebo headless depth rendering, then keep camera streams active."""
import argparse
import time
import numpy as np


CALIBRATION_MODEL = """<sdf version='1.6'>
<model name='depth_calibration_target'><static>true</static><pose>-140 0 7 0 0 0</pose>
<link name='link'><collision name='collision'><geometry><box><size>2 4 4</size></box></geometry></collision>
<visual name='visual'><geometry><box><size>2 4 4</size></box></geometry>
<material><ambient>1 0.2 0.1 1</ambient><diffuse>1 0.2 0.1 1</diffuse></material></visual>
</link></model></sdf>"""


def spin_until(node, predicate, deadline, message):
    import rclpy
    while rclpy.ok() and not predicate():
        if time.monotonic() >= deadline:
            raise TimeoutError(message)
        rclpy.spin_once(node, timeout_sec=0.2)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--timeout", type=float, default=60.0)
    parser.add_argument("--start-x", type=float, default=-150.0)
    parser.add_argument("--start-y", type=float, default=0.0)
    args = parser.parse_args()

    import rclpy
    from gazebo_msgs.srv import DeleteEntity, SpawnEntity
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image

    rclpy.init()
    node = Node("evaluation_camera_stream_guard")
    seen = {"rgb": False, "calibration_depth": False}

    def rgb(_msg):
        seen["rgb"] = True

    def depth(msg):
        if msg.encoding != "32FC1":
            return
        values = np.frombuffer(bytes(msg.data), dtype=np.float32)
        seen["calibration_depth"] = bool(
            np.any(np.isfinite(values) & (values > 7.0) & (values < 12.0)))

    node.create_subscription(Image, "/drone/chase_cam/image_raw", rgb,
                             qos_profile_sensor_data)
    node.create_subscription(Image, "/drone/front_depth/depth/image_raw", depth,
                             qos_profile_sensor_data)
    spawn = node.create_client(SpawnEntity, "/spawn_entity")
    delete = node.create_client(DeleteEntity, "/delete_entity")
    deadline = time.monotonic() + args.timeout
    spin_until(node, lambda: spawn.wait_for_service(timeout_sec=0.2), deadline,
               "spawn service not ready")
    request = SpawnEntity.Request()
    request.name = "depth_calibration_target"
    request.xml = CALIBRATION_MODEL.replace('-140 0 7', f'{args.start_x + 10} {args.start_y} 7')
    future = spawn.call_async(request)
    spin_until(node, future.done, deadline, "calibration target spawn timed out")
    if not future.result().success:
        raise RuntimeError(f"calibration target spawn failed: {future.result().status_message}")

    spin_until(node, lambda: all(seen.values()), deadline,
               f"camera calibration failed: {seen}")
    spin_until(node, lambda: delete.wait_for_service(timeout_sec=0.2), deadline,
               "delete service not ready")
    request_delete = DeleteEntity.Request()
    request_delete.name = "depth_calibration_target"
    future_delete = delete.call_async(request_delete)
    spin_until(node, future_delete.done, deadline, "calibration target delete timed out")
    if not future_delete.result().success:
        raise RuntimeError(f"calibration target delete failed: {future_delete.result().status_message}")
    print("CAMERA_STREAMS_READY", flush=True)

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
