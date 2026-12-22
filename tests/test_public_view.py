from http.client import HTTPConnection
from http.server import ThreadingHTTPServer
from threading import Thread
import unittest

from app import PublicViewHandler


class PublicViewTests(unittest.TestCase):
    def test_public_listener_serves_the_workbench_without_device_apis(self):
        server = ThreadingHTTPServer(("127.0.0.1", 0), PublicViewHandler)
        thread = Thread(target=server.serve_forever, daemon=True)
        thread.start()
        self.addCleanup(server.server_close)
        self.addCleanup(thread.join)
        self.addCleanup(server.shutdown)
        client = HTTPConnection("127.0.0.1", server.server_port, timeout=3)
        self.addCleanup(client.close)

        client.request("GET", "/", headers={"Host": "demo.example", "Sec-Fetch-Site": "cross-site"})
        page = client.getresponse()
        self.assertEqual(page.status, 200)
        self.assertIn("camera=()", page.headers["Permissions-Policy"])
        content = page.read()
        self.assertIn(b"<body data-public-view>", content)
        self.assertIn(b"./static/so101_viewer.js", content)

        for route in ("/style.css", "/static/vendor/OrbitControls.js", "/static/meshes/base_so101_v2.stl"):
            with self.subTest(route=route):
                client.request("HEAD", route)
                asset = client.getresponse()
                self.assertEqual(asset.status, 200)
                self.assertGreater(int(asset.headers["Content-Length"]), 0)
                self.assertEqual(asset.read(), b"")

        for route in ("/api/status", "/api/camera/frame", "/api/recordings", "/static/../config.yaml"):
            with self.subTest(route=route):
                client.request("GET", route)
                response = client.getresponse()
                self.assertEqual(response.status, 404)
                self.assertNotIn(b"csrf_token", response.read())
        client.request("POST", "/api/arm", body=b"{}", headers={"Content-Type": "application/json"})
        blocked = client.getresponse()
        self.assertEqual(blocked.status, 405)
        blocked.read()
