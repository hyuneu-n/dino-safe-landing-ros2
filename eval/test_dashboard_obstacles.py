"""Safety and ownership tests independent of a running ROS instance."""
import sys
import time
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace
import threading
import json
import urllib.request
import urllib.error
from http.server import ThreadingHTTPServer

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "dashboard"))
from obstacles import ObstacleManager, validate_position, obstacle_sdf
from dashboard_server import SharedState, make_handler


class ObstacleTests(unittest.TestCase):
    def test_invalid_and_stale_positions(self):
        for body in ({}, [], {"x": True, "y": 2}, {"x": float('nan'), "y": 2},
                     {"x": 250, "y": 0}, {"x": 0, "y": 10}):
            with self.assertRaises(ValueError):
                validate_position(body, [0, 0, 22], 100, now=100)
        with self.assertRaises(ValueError):
            validate_position({"x": 30, "y": 0}, [0, 0, 22], 97, now=100)
        with self.assertRaises(ValueError):
            validate_position({"x": 30, "y": 0}, None, 100, now=100)
        self.assertEqual(validate_position({"x": 30, "y": 0}, [0, 0, 22], 100, now=100), (30., 0.))

    def manager(self, spawn=lambda *a: None, delete=lambda *a: None):
        shared = SimpleNamespace(lock=threading.Lock(), odom=[0, 0, 22],
                                 odom_time=time.monotonic(), obstacles=[])
        return ObstacleManager(shared, spawn, delete)

    def test_geometry_and_owned_deletion(self):
        deleted = []
        m = self.manager(delete=lambda n: deleted.append(n))
        o = m.place({"x": 30, "y": 2})
        sdf = ET.fromstring(obstacle_sdf(o['name'], 30, 2))
        self.assertEqual(sdf.find('.//collision/geometry/box/size').text, '3.0 3.0 32.0')
        self.assertEqual(sdf.find('.//pose').text, '30 2 16.0 0 0 0')
        self.assertTrue(m.clear()['ok'])
        self.assertEqual(deleted, [o['name']])
        self.assertEqual(m.shared.obstacles, [])

    def test_failed_spawn_not_reported_active(self):
        def fail(*a): raise RuntimeError('service rejected')
        m = self.manager(spawn=fail)
        with self.assertRaises(RuntimeError): m.place({'x': 30, 'y': 0})
        self.assertEqual(m.shared.obstacles, [])

    def test_timeout_retained_and_failed_delete_retained(self):
        def timeout(*a): raise TimeoutError('uncertain')
        m = self.manager(spawn=timeout, delete=timeout)
        with self.assertRaises(TimeoutError): m.place({'x': 30, 'y': 0})
        self.assertEqual(m.shared.obstacles[0]['status'], 'unknown')
        self.assertFalse(m.clear()['ok'])
        self.assertEqual(len(m.shared.obstacles), 1)

    def test_capacity(self):
        m = self.manager()
        for _ in range(20): m.place({'x': 30, 'y': 0})
        with self.assertRaises(ValueError): m.place({'x': 40, 'y': 0})

    def test_http_validation_and_state(self):
        shared = SharedState({})
        shared.odom, shared.odom_time = [0, 0, 22], time.monotonic()
        node = SimpleNamespace(obstacle_manager=ObstacleManager(shared, lambda *a:None, lambda *a:None))
        server = ThreadingHTTPServer(('127.0.0.1', 0), make_handler(shared, node))
        worker = threading.Thread(target=server.serve_forever, daemon=True)
        worker.start()
        def post(path, body):
            req = urllib.request.Request(f'http://127.0.0.1:{server.server_port}'+path,
                 data=json.dumps(body).encode(), headers={'Content-Type':'application/json'})
            try:
                with urllib.request.urlopen(req) as response:
                    return response.status, json.load(response)
            except urllib.error.HTTPError as error:
                return error.code, json.load(error)
        try:
            self.assertEqual(post('/api/obstacles', [30,0])[0],400)
            self.assertEqual(post('/api/obstacles', {'x':0,'y':0})[0],400)
            self.assertEqual(post('/api/obstacles', {'x':30,'y':0})[0],200)
            self.assertEqual(shared.snapshot()['obstacles'][0]['status'],'active')
            self.assertEqual(post('/api/obstacles/clear', {})[0],200)
            self.assertEqual(shared.snapshot()['obstacles'],[])
        finally:
            server.shutdown()
            server.server_close()
            worker.join()


if __name__ == '__main__':
    unittest.main()
