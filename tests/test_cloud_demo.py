from http.client import HTTPConnection
import json
import threading
import time
import unittest
from unittest.mock import patch

from cloud_demo import DemoRuntime, DemoServer


class CloudDemoTests(unittest.TestCase):
    def test_original_console_and_simulated_action(self):
        origin = "http://demo.example"
        with patch.dict("app.os.environ", {"DEEPSEEK_API_KEY": "unused-key"}):
            runtime = DemoRuntime()
        self.addCleanup(runtime.close)
        server = DemoServer(runtime, 0, origin)
        self.addCleanup(server.server_close)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        self.addCleanup(thread.join)
        self.addCleanup(server.shutdown)
        client = HTTPConnection("127.0.0.1", server.server_port, timeout=3)
        self.addCleanup(client.close)

        def call(path, data=None, *, host="demo.example", request_origin=origin, expected=200):
            headers = {"Host": host, "Origin": request_origin}
            if data is not None:
                headers.update({"Content-Type": "application/json", "X-SO101-Token": runtime.csrf_token})
                data = json.dumps({"client_id": "demo-test", **data})
            client.request("GET" if data is None else "POST", path, data, headers)
            response = client.getresponse()
            body = response.read()
            self.assertEqual(response.status, expected, body)
            return json.loads(body) if response.headers["Content-Type"].startswith("application/json") else body

        self.assertIn(b"./static/so101_viewer.js", call("/"))
        self.assertGreater(len(call("/static/meshes/base_so101_v2.stl")), 0)
        current = call("/api/status")["state"]
        self.assertTrue(current["hosted"])
        self.assertNotIn("unused-key", json.dumps(current))
        call("/api/status", host="different.example", expected=403)
        call("/api/ports", request_origin="http://other.example", expected=403)
        self.assertEqual(call("/api/ports")["ports"], [])
        call("/api/connect", {"port": "COM1"}, expected=403)
        call("/api/ai/key", {"key": "another-key"}, expected=403)
        call("/api/cameras", expected=403)
        call("/api/record/start", {"name": "virtual"}, expected=403)
        plan = call("/api/ai/plan", {"command": "让夹爪张开一点"})["result"]
        self.assertEqual(plan["target"][-1], plan["start"][-1] + 23)
        self.assertEqual(plan["automatic_joints"], ["gripper"])
        call("/api/ai/execute", {"plan_id": plan["id"]}, expected=409)
        call("/api/arm", {"confirm": True})
        call("/api/ai/execute", {"plan_id": plan["id"]})
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            current = call("/api/heartbeat", {})["state"]
            if current["motors"][-1]["raw"] == plan["target"][-1]:
                break
            time.sleep(0.12)
        self.assertEqual(current["motors"][-1]["raw"], plan["target"][-1])
        self.assertFalse(call("/api/disarm", {})["state"]["armed"])
