#!/usr/bin/env python3
"""ROS 2 web dashboard bridge for the Safe Landing public demo."""
import argparse
import io
import logging
from concurrent.futures import ThreadPoolExecutor
import json
import mimetypes
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse
from obstacles import ObstacleManager, points_ahead
from flight_results import FlightResults
from telemetry import SharedState, prior_validation
from city_map import build_city_map

import numpy as np
from PIL import Image as PILImage


ROOT = Path(__file__).resolve().parent


def image_to_jpeg(msg):
    channels = max(1, msg.step // msg.width)
    arr = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.step)
    arr = arr[:, :msg.width * channels].reshape(msg.height, msg.width, channels)
    rgb = arr[:, :, :3]
    if msg.encoding.lower().startswith("bgr"):
        rgb = rgb[:, :, ::-1]
    out = io.BytesIO()
    PILImage.fromarray(np.ascontiguousarray(rgb)).save(out, "JPEG", quality=82)
    return out.getvalue()


def build_ros_node(shared):
    import rclpy
    from geometry_msgs.msg import PointStamped, PoseStamped
    from nav_msgs.msg import Odometry, OccupancyGrid, Path as RosPath
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
    from sensor_msgs.msg import Image
    from std_msgs.msg import String
    from visualization_msgs.msg import MarkerArray
    from gazebo_msgs.srv import SpawnEntity, DeleteEntity

    rclpy.init()

    class DashboardNode(Node):
        def __init__(self):
            super().__init__("safe_landing_dashboard")
            self.click_pub = self.create_publisher(PointStamped, "/clicked_point", 10)
            self.spawn_client = self.create_client(SpawnEntity, "/spawn_entity")
            self.delete_client = self.create_client(DeleteEntity, "/delete_entity")
            self.obstacle_manager = ObstacleManager(shared, self.spawn_obstacle,
                                                     self.delete_obstacle)
            route_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.obstacles_pub=self.create_publisher(String,'/scenario/obstacles',route_qos)
            self.last_obstacles_payload=None
            self.create_timer(.2,self.publish_navigation_obstacles)
            self.create_subscription(String, '/planning/global_route', self.on_route, route_qos)
            self.create_subscription(String, '/planning/goal_response', self.on_goal_response, 10)
            self.create_subscription(String, '/landing/status', self.on_landing_status, 10)
            self.create_subscription(MarkerArray, '/planning/candidates', self.on_candidates, 2)
            self.create_subscription(RosPath, '/planning/selected_path', self.on_path, 2)
            self.create_subscription(OccupancyGrid, '/planning/local_costmap', self.on_costmap, 2)
            self.create_subscription(PoseStamped, '/mission/setpoint', self.on_setpoint, 10)
            for name in ('front_depth', 'down_depth'):
                self.create_subscription(Image, f'/drone/{name}/depth/image_raw',
                    lambda m, n=name: self.on_depth(n, m), qos_profile_sensor_data)
            self.create_subscription(String, "/mission/status", self.on_mission, 10)
            self.create_subscription(String, "/planning/status", self.on_planning, 10)
            self.create_subscription(Odometry, "/drone/odom", self.on_odom,
                                     qos_profile_sensor_data)
            self.create_subscription(PointStamped, "/landing/target", self.on_target, 10)
            self.create_subscription(Image, "/drone/chase_cam/image_raw",
                                     lambda m: self.on_image("chase", m), qos_profile_sensor_data)
            self.create_subscription(Image, "/landing/overlay",
                                     lambda m: self.on_image("landing", m), qos_profile_sensor_data)

            self.create_subscription(Image, "/landing/dino_pca",
                                     lambda m: self.on_image("pca", m), qos_profile_sensor_data)
            self.create_subscription(Image, "/drone/down_cam/image_raw",
                                     lambda m: self.on_image("raw", m), qos_profile_sensor_data)

        def on_mission(self, msg):
            with shared.lock:
                shared.observe_mission(msg.data)
                phase=msg.data.split()[0]
                if phase in ('LANDED','ABORTED') and shared.flight_events is not None:
                    snapshot=shared.snapshot()
                    snapshot['events']=shared.flight_events
                    shared.flight_events=None
                    frame=shared.images['landing'] if snapshot['health']['landing']['state']=='ok' else None
                    shared.result_worker.submit(shared.results.save,snapshot,shared.city,frame).add_done_callback(
                        lambda task: logging.error('Result archive failed: %s',task.exception()) if task.exception() else None)

        def on_planning(self, msg):
            try:
                value = json.loads(msg.data)
            except (ValueError, TypeError):
                value = {"status": msg.data}
            with shared.lock:
                shared.planning = value
                if isinstance(value,dict):
                    code=value.get('status','UNKNOWN')
                    if shared.last_event_values.get('planning')!=code and shared.mission.split(' ')[0]=='CRUISE':
                        labels={'OK':'주변 경로 선택 완료','NO_SENSOR':'전방 센서 확인 대기 · 이동 보류','NO_VALID_PATH':'관측 범위 내 이동 경로 없음 · 재계획'}
                        shared.record_event('planning',labels.get(code,'주변 경로 상태: '+str(code)))
                        shared.last_event_values['planning']=code
                shared.touch("planning", valid=isinstance(value, dict))

        @staticmethod
        def stamp(msg):
            return msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9

        def on_odom(self, msg):
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            point = [p.x, p.y, p.z]
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            with shared.lock:
                shared.record_odom(point, self.stamp(msg), yaw)

        def on_route(self, msg):
            try:
                value = json.loads(msg.data)
                if value.get('frame') != 'world' or not isinstance(value.get('waypoints_xy'), list):
                    return
                with shared.lock:
                    shared.set_route(value)
            except (ValueError, TypeError):
                self.get_logger().warn('Invalid route telemetry')

        def on_goal_response(self, msg):
            try:
                value = json.loads(msg.data)
                with shared.lock:
                    if shared.goal_request and value.get('target_xy') == shared.goal_request['target_xy']:
                        shared.record_event('goal',('목적지 수락: ' if value.get('accepted') else '목적지 거절: ')+value.get('reason',''))
                        shared.goal_request.update(state='accepted' if value.get('accepted') else 'rejected',
                                                   reason=value.get('reason', ''))
            except (ValueError, TypeError):
                return

        def on_landing_status(self, msg):
            try:
                value = json.loads(msg.data)
                with shared.lock:
                    shared.landing_status = value
                    if shared.mission.split()[0] in ('SCAN','DESCEND') and value.get('evidence'):
                        shared.landing_evidence=value['evidence']
                    code=value.get('status','UNKNOWN')
                    if shared.mission.split(' ')[0] in ('ARRIVE','SCAN','DESCEND') and shared.last_event_values.get('landing')!=code:
                        labels={'VALID':'관측된 안전 착륙 후보 확보','NO_SAFE_TARGET':'목적지 주변 안전 착륙 후보 없음 · 하강 보류'}
                        shared.record_event('landing',labels.get(code,'착륙 관측: '+str(code)))
                        shared.last_event_values['landing']=code
                    shared.touch('landing_status')
            except (ValueError, TypeError):
                return

        def on_depth(self, name, msg):
            valid = False
            try:
                if msg.encoding != '32FC1':
                    raise ValueError('unsupported depth encoding')
                dtype = '>f4' if msg.is_bigendian else '<f4'
                a = np.frombuffer(bytes(msg.data), dtype).reshape(msg.height, msg.step//4)[:, :msg.width]
                a = a[round(msg.height*.25):round(msg.height*.75)]
                valid = bool(a.size and np.mean((np.isfinite(a) & (a >= .3)) | np.isposinf(a)) >= .5)
            except (ValueError, TypeError):
                pass
            with shared.lock:
                shared.touch(name, self.stamp(msg), valid=valid, reason=None if valid else '거리 영상 무효')

        def on_candidates(self, msg):
            output = []
            for marker in msg.markers:
                if marker.action != 0 or marker.ns not in ('valid_candidates', 'blocked_candidates'):
                    continue
                pts = [[p.x, p.y] for p in marker.points]
                output.append(dict(blocked=marker.ns == 'blocked_candidates', segments=[pts[i:i+2] for i in range(0, len(pts)-1, 2)]))
            with shared.lock:
                shared.candidates = output
                shared.touch('candidates')

        def on_path(self, msg):
            if msg.header.frame_id != 'world':
                return
            with shared.lock:
                shared.selected_path = [[p.pose.position.x, p.pose.position.y] for p in msg.poses]
                shared.touch('selected_path', self.stamp(msg))

        def on_costmap(self, msg):
            if msg.header.frame_id != 'world':
                return
            p, q = msg.info.origin.position, msg.info.origin.orientation
            with shared.lock:
                shared.costmap = dict(width=msg.info.width, height=msg.info.height, resolution=msg.info.resolution,
                    origin=[p.x, p.y], yaw=2*math.atan2(q.z, q.w), data=list(msg.data))
                shared.touch('costmap', self.stamp(msg))

        def on_setpoint(self, msg):
            if msg.header.frame_id != 'world':
                return
            p = msg.pose.position
            with shared.lock:
                shared.setpoint = [p.x, p.y, p.z]
                shared.touch('setpoint', self.stamp(msg))

        def on_target(self, msg):
            with shared.lock:
                shared.target = [msg.point.x, msg.point.y, msg.point.z]

        def on_image(self, name, msg):
            try:
                jpg = image_to_jpeg(msg)
            except Exception as exc:
                self.get_logger().warn(f"{name} image conversion failed: {exc}")
                return
            with shared.lock:
                if shared.touch(name, self.stamp(msg)):
                    shared.images[name] = jpg

        def publish_navigation_obstacles(self):
            with shared.lock:payload=json.dumps(shared.obstacles,sort_keys=True)
            if payload!=self.last_obstacles_payload:
                self.obstacles_pub.publish(String(data=payload))
                self.last_obstacles_payload=payload

        def select_destination(self, spot):
            self.publish_navigation_obstacles()
            msg = PointStamped()
            msg.header.frame_id = "world"
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.point.x, msg.point.y, msg.point.z = (
                float(spot["x"]), float(spot["y"]), float(spot.get("z", 0)))
            with shared.lock:
                shared.goal_request = dict(state='pending', target_xy=[float(spot['x']), float(spot['y'])],
                                           created=time.monotonic(), reason='전체 경로 응답 대기')
            self.click_pub.publish(msg)

        def service_request(self, client, request):
            if not client.wait_for_service(timeout_sec=2.0):
                raise RuntimeError("Gazebo 서비스에 연결할 수 없습니다.")
            future = client.call_async(request)
            done = threading.Event()
            future.add_done_callback(lambda _: done.set())
            if not done.wait(5.0):
                raise TimeoutError("Gazebo 응답 시간 초과: 상태가 불확실합니다.")
            response = future.result()
            if response is None or not response.success:
                raise RuntimeError(response.status_message if response else "Gazebo 응답 없음")
            return response

        def spawn_obstacle(self, name, xml):
            req = SpawnEntity.Request()
            req.name, req.xml, req.reference_frame = name, xml, "world"
            return self.service_request(self.spawn_client, req)

        def delete_obstacle(self, name):
            req = DeleteEntity.Request()
            req.name = name
            return self.service_request(self.delete_client, req)

    return rclpy, DashboardNode()


def make_handler(shared, node):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            return

        def send_bytes(self, code, data, content_type):
            self.send_response(code)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            path = urlparse(self.path).path
            if path == '/api/results':
                self.send_bytes(200,json.dumps(shared.results.list(),ensure_ascii=False).encode(),'application/json')
                return
            if path.startswith('/api/results/'):
                parts=path.split('/')
                file=shared.results.file(*parts[3:]) if len(parts)==5 else None
                if file:
                    self.send_bytes(200,file.read_bytes(),mimetypes.guess_type(file.name)[0])
                else:
                    self.send_error(404)
                return
            if path == '/api/map':
                self.send_bytes(200, json.dumps(shared.city, ensure_ascii=False).encode(), 'application/json; charset=utf-8')
                return
            if path == "/api/state":
                self.send_bytes(200, json.dumps(shared.snapshot(), ensure_ascii=False).encode(),
                                "application/json; charset=utf-8")
                return
            if path == "/api/destinations":
                self.send_bytes(200, json.dumps(shared.destination_list(), ensure_ascii=False).encode(),
                                "application/json; charset=utf-8")
                return
            if path in ("/api/chase.jpg", "/api/landing.jpg", "/api/pca.jpg", "/api/raw.jpg"):
                key = path.rsplit("/", 1)[-1].split(".")[0]
                with shared.lock:
                    image = shared.images[key]
                if image is None or shared.health()[key]["state"] != "ok":
                    self.send_bytes(503, b"camera not ready", "text/plain")
                else:
                    self.send_bytes(200, image, "image/jpeg")
                return
            rel = "index.html" if path == "/" else path.lstrip("/")
            file = (ROOT / rel).resolve()
            if ROOT not in file.parents or not file.is_file():
                self.send_error(404)
                return
            self.send_bytes(200, file.read_bytes(), mimetypes.guess_type(file.name)[0]
                            or "application/octet-stream")

        def do_POST(self):
            path = urlparse(self.path).path
            if path not in ("/api/destination", "/api/preview", "/api/obstacles", "/api/obstacles/preview", "/api/obstacles/delete", "/api/obstacles/clear"):
                self.send_error(404)
                return
            try:
                length = int(self.headers.get("Content-Length", "0"))
                if not 0 < length <= 4096:
                    raise ValueError("요청 크기는 1~4096바이트여야 합니다.")
                body = json.loads(self.rfile.read(length) or b"{}")
                if not isinstance(body, dict):
                    raise ValueError("JSON 객체가 필요합니다.")
                if path == '/api/preview':
                    service=getattr(shared,'ground_service',None)
                    if service is None:raise ValueError('지상 목적지 서비스를 사용할 수 없습니다')
                    self.send_bytes(200,json.dumps(service.preview(body),ensure_ascii=False).encode(),'application/json; charset=utf-8')
                    return
                if path == '/api/obstacles/preview':
                    self.send_bytes(200,json.dumps(dict(ok=True,obstacle=node.obstacle_manager.preview(body))).encode(),'application/json')
                    return
                if path == '/api/obstacles/delete':
                    self.send_bytes(200,json.dumps(node.obstacle_manager.delete_one(body.get('name'))).encode(),'application/json')
                    return
                if path == "/api/obstacles":
                    if body.get('along_route') is True:
                        with shared.lock:
                            if shared.mission.split()[0]!='CRUISE' or not shared.odom:
                                raise ValueError('순항 중에 경로 앞 장애물을 배치할 수 있습니다.')
                            points=points_ahead(shared.route['waypoints_xy'],shared.odom[:2])
                        for x,y in points:
                            spec=dict(x=x,y=y,width=2.,depth=2.,height=30.)
                            try:node.obstacle_manager.preview(spec)
                            except ValueError:continue
                            body=spec
                            break
                        else:raise ValueError('진행 경로 앞에 배치 가능한 지면이 없습니다.')
                    result = {"ok": True, "obstacle": node.obstacle_manager.place(body)}
                    with shared.lock:
                        o=result['obstacle']
                        shared.record_event('obstacle',f"장애물 출현 · ({o['x']:.1f}, {o['y']:.1f}) · 높이 {o['height']:.1f}m")
                    self.send_bytes(200, json.dumps(result).encode(), "application/json")
                    return
                if path == "/api/obstacles/clear":
                    result = node.obstacle_manager.clear()
                    self.send_bytes(200 if result["ok"] else 503,
                                    json.dumps(result).encode(), "application/json")
                    return
                if 'x' in body or 'y' in body:
                    service=getattr(shared,'ground_service',None)
                    if service is None:raise ValueError('지상 목적지 서비스를 사용할 수 없습니다')
                    spot=service.confirm(body)
                    node.select_destination(spot)
                    self.send_bytes(202,json.dumps(dict(ok=True,state='pending',destination=spot),ensure_ascii=False).encode(),'application/json; charset=utf-8')
                    return
                spot = next(s for s in shared.destinations if s["id"] == body.get("id"))
                with shared.lock:
                    enabled, reason = shared.destination_status(spot)
                if not enabled:
                    raise ValueError(reason)
                if shared.route.get('ground_only'):
                    ground=shared.ground_service.policy.validate(spot['x'],spot['y'],extra=shared.obstacles)
                    spot=dict(spot,z=ground['z'])
                node.select_destination(spot)
                self.send_bytes(202, json.dumps({"ok": True, "state": "pending", "destination": spot},
                                                ensure_ascii=False).encode(),
                                "application/json; charset=utf-8")
            except StopIteration:
                self.send_bytes(404, b'{"error":"unknown destination"}', "application/json")
            except (ValueError, json.JSONDecodeError) as exc:
                self.send_bytes(400, json.dumps({"error": str(exc)}, ensure_ascii=False).encode(),
                                "application/json; charset=utf-8")
            except (RuntimeError, TimeoutError) as exc:
                self.send_bytes(503, json.dumps({"error": str(exc)}, ensure_ascii=False).encode(),
                                "application/json; charset=utf-8")

    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path,
                        default=ROOT.parent / "worlds/generated/metropolis_seed0.waypoints.json")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument('--world', type=Path, default=ROOT.parent/'worlds/generated/metropolis_seed0.world')
    parser.add_argument('--validation', type=Path, default=ROOT.parent/'artifacts/finalization_20261029/final_v2/results.json')
    parser.add_argument("--port", type=int, default=8080)
    args = parser.parse_args()
    manifest = json.loads(args.manifest.read_text(encoding="utf-8"))
    world = args.world.resolve()
    city = build_city_map(world, manifest)
    evidence = prior_validation(args.validation, city['world_sha256'])
    shared = SharedState(manifest, city=city, validated=evidence)
    shared.results=FlightResults(ROOT.parent/'artifacts/flight_results')
    shared.result_worker=ThreadPoolExecutor(max_workers=1)
    from ground_service import GroundService
    shared.ground_service=GroundService(str(world),city,shared)
    rclpy, node = build_ros_node(shared)
    server = ThreadingHTTPServer((args.host, args.port), make_handler(shared, node))
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    print(f"Dashboard: http://{args.host}:{args.port}", flush=True)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        node.destroy_node()
        shared.result_worker.shutdown()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()



