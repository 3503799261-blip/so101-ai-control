"""Offline HTTP and DeepSeek transport tests. No credentials or devices are needed."""

from io import BytesIO
import json
from pathlib import Path
import tempfile
import threading
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen
from unittest.mock import patch

import app
import ai_control
from so101_serial import JOINT_NAMES, load_config

def snapshot(values, armed):
    return {"motors": [
        {"name": name, "id": i, "model": 777, "homing_offset": 0, "homing_offset_raw": 0,
         "min_angle_limit": 0, "max_angle_limit": 4095, "operating_mode": 0, "raw": value,
         "warnings": [], "torque_enabled": int(armed)}
        for i, (name, value) in enumerate(zip(JOINT_NAMES, values), 1)
    ]}

class FakeBus:
    port = "COM9"
    def __init__(self):
        self.commands = []
    def write_positions(self, values):
        self.commands.append(values)
    def close(self):
        pass

class FakeConnection:
    response_status = 200
    content_text = '{"type":"joints","changes":[{"joint":"gripper","mode":"open"}]}'
    recorded = None
    def __init__(self, host, timeout):
        assert host == "api.deepseek.com" and timeout == 10
    def request(self, verb, path, body, headers):
        assert verb == "POST" and path == "/chat/completions"
        assert headers["Authorization"] == "Bearer fake-transport-key"
        self.__class__.recorded = json.loads(body)
    def getresponse(self):
        data = BytesIO(json.dumps({"choices": [{"finish_reason":"stop", "message":{"content": self.content_text}}]}).encode())
        data.status = self.response_status
        return data
    def close(self):
        pass

class AIControlTests(unittest.TestCase):
    def test_deepseek_transport(self):
        with patch.object(ai_control, "HTTPSConnection", FakeConnection):
            assert ai_control.deepseek_intent("fake-transport-key", "打开夹爪", {"joints": []})["type"] == "joints"
            assert FakeConnection.recorded["model"] == "deepseek-flash"
            assert FakeConnection.recorded["response_format"] == {"type": "json_object"}
            assert "fake-transport-key" not in json.dumps(FakeConnection.recorded)
            for status, content in [(401, ""), (402, ""), (302, ""), (200, " "), (200, "[]")]:
                FakeConnection.response_status, FakeConnection.content_text = status, content
                try:
                    ai_control.deepseek_intent("fake-transport-key", "命令", {})
                    raise AssertionError((status, content))
                except ValueError as error:
                    assert "fake-transport-key" not in str(error)

    def test_local_planning_and_execution(self):
        with tempfile.TemporaryDirectory(prefix="so101-ai-test-") as temp:
            config = load_config(Path(__file__).resolve().parents[1] / "config.example.yaml")
            config["motion"]["soft_limits"] = {name: [900, 3100] for name in JOINT_NAMES}
            config["_root"] = temp
            runtime = app.Runtime(config=config, start_worker=False)
            runtime.bus = bus = FakeBus()
            runtime.connected = True
            runtime.port = bus.port
            positions = [2048] * 6
            api_key = "test-key-local-only"
            started = threading.Event()
            release = threading.Event()
            shared = {"intent": {"type": "joints", "changes": [{"joint":"elbow_flex","mode":"relative","degrees":5}]}, "wait": False}
            inputs = []
            def ai(key, command, context):
                assert key == api_key
                inputs.append((command, context))
                if shared["wait"]:
                    started.set()
                    if not release.wait(3):
                        raise AssertionError("control lock blocked the status request")
                return shared["intent"]

            with patch.object(app, "read_arm_snapshot", side_effect=lambda *_: snapshot(positions, runtime.armed)), patch.object(app, "deepseek_intent", side_effect=ai):
                runtime._observe()
                server = app.make_server(runtime, 0)
                thread = threading.Thread(target=server.serve_forever, daemon=True)
                thread.start()
                root = f"http://127.0.0.1:{server.server_port}"
                def call(path, body=None, code=200, client="owner", token=True, origin=None):
                    headers = {} if body is None else {"Content-Type":"application/json"}
                    if body is not None and token:
                        headers["X-SO101-Token"] = runtime.csrf_token
                    if origin:
                        headers["Origin"] = origin
                    binary = None if body is None else json.dumps({**body, "client_id":client}).encode()
                    request = Request(root + path, data=binary, headers=headers)
                    try:
                        with urlopen(request, timeout=5) as response:
                            assert response.status == code
                            if path in ("/", "/static/app.js"):
                                return response.read().decode()
                            return json.load(response)
                    except HTTPError as error:
                        assert error.code == code, error.read()
                        return json.load(error)

                try:
                    assert 'id="aiCommandForm"' in call("/")
                    assert 'id="aiExecuteBtn"' in call("/")
                    assert 'aiExecuteBtn' in call("/static/app.js")
                    call("/api/ai/key", {"key":api_key}, code=403, token=False)
                    call("/api/ai/key", {"key":api_key}, code=403, origin="http://outside.invalid")
                    call("/api/ai/key", {"key":"invalid\nheader"}, code=400)
                    response = call("/api/ai/key", {"key":api_key})
                    assert api_key not in json.dumps(response)
                    assert call("/api/status")["state"]["ai"]["configured"]
                    assert call("/api/status")["state"]["ai"]["automatic_steps"]
                    plan = call("/api/ai/plan", {"command":"肘部编码器加 5°"})["result"]
                    assert plan["start"] == [2048] * 6 and plan["target"] == [2048, 2048, 2105, 2048, 2048, 2048]
                    assert "encoder_deg" in inputs[-1][1]["joints"][0]
                    assert not bus.commands and runtime._active_segment is None
                    call("/api/ai/execute", {"plan_id":plan["id"]}, code=409)
                    runtime.armed = True
                    runtime.owner = "owner"
                    runtime._arm_fingerprint = app.hardware_fingerprint(runtime.snapshot)
                    runtime._last_heartbeat = runtime.clock()
                    call("/api/ai/execute", {"plan_id":plan["id"]}, code=409, client="foreign")
                    call("/api/ai/execute", {"plan_id":plan["id"]})
                    assert list(runtime._active_segment.target) == plan["target"]
                    assert runtime._active_segment.duration >= 3
                    runtime._clear_motion()
                    call("/api/ai/execute", {"plan_id":plan["id"]}, code=409)

                    plan = call("/api/ai/plan", {"command":"肘部编码器加 5°"})["result"]
                    positions[2] += 50
                    call("/api/ai/execute", {"plan_id":plan["id"]}, code=409)
                    assert runtime._active_segment is None

                    shared["intent"] = {"type":"joints","changes":[{"joint":"elbow_flex","mode":"relative","degrees":150}]}
                    call("/api/ai/plan", {"command":"肘部编码器加 150°"}, code=409)
                    assert runtime._ai_plan is None

                    shared["intent"] = {"type": "joints", "changes": [
                        {"joint": "elbow_flex", "mode": "relative_auto", "direction": "decrease", "amount": "slight"},
                        {"joint": "wrist_roll", "mode": "relative", "degrees": 4},
                    ]}
                    plan = call("/api/ai/plan", {"command": "肘部编码器减少一点，腕旋转编码器增加 4 度"})["result"]
                    expected = positions.copy()
                    expected[2] -= round(2 * app.TICKS_PER_DEG)
                    expected[4] += round(4 * app.TICKS_PER_DEG)
                    assert plan["target"] == expected
                    assert plan["automatic_joints"] == ["elbow_flex"]
                    assert runtime._active_segment is None and not bus.commands

                    partial_gripper = {
                        "joint": "gripper", "mode": "relative_auto", "direction": "increase", "amount": "more",
                    }
                    shared["intent"] = {"type": "joints", "changes": [partial_gripper]}
                    upper = config["motion"]["soft_limits"]["gripper"][1]
                    original_gripper = positions[5]
                    positions[5] = upper - 4
                    plan = call("/api/ai/plan", {"command": "夹爪多张开一点"})["result"]
                    assert plan["target"] == [*positions[:5], upper]
                    assert plan["automatic_joints"] == ["gripper"]
                    positions[5] = upper
                    call("/api/ai/plan", {"command": "夹爪再张开一点"}, code=409)
                    assert runtime._ai_plan is None
                    positions[5] = original_gripper
                    partial_gripper["degrees"] = 175
                    call("/api/ai/plan", {"command": "夹爪张开一点"}, code=400)

                    shared["intent"] = {"type":"joints","changes":[{"joint":"gripper","mode":"open"}]}
                    plan = call("/api/ai/plan", {"command":"张开夹爪"})["result"]
                    assert plan["label"] == "张开夹爪"
                    assert plan["target"][:-1] == positions[:-1] and plan["target"][-1] == config["motion"]["soft_limits"]["gripper"][1]

                    preset = runtime.save_preset("伸直", [2048, 2200, 2110, 2150, 2048, 2048])["preset"]
                    shared["intent"] = {"type":"preset", "id":preset["id"]}
                    plan = call("/api/ai/plan", {"command":"请伸直"})["result"]
                    assert plan["label"] == "移动到「伸直」"
                    assert plan["target"] == preset["raw"]
                    shared["intent"] = {"type":"unsupported"}
                    call("/api/ai/plan", {"command":"请完成未知路径"}, code=400)
                    assert runtime._ai_plan is None and runtime._active_segment is None

                    shared["intent"] = {"type":"joints","changes":[{"joint":"gripper","mode":"open"}]}
                    shared["wait"] = True
                    done = []
                    pending = threading.Thread(target=lambda: done.append(call("/api/ai/plan", {"command":"夹爪张开"})))
                    pending.start()
                    assert started.wait(3)
                    assert call("/api/status")["state"]["connected"]
                    assert call("/api/heartbeat", {})["result"]["accepted"]
                    call("/api/ai/plan", {"command":"夹爪张开"}, code=409)
                    release.set()
                    pending.join(5)
                    assert done and done[0]["ok"]
                    runtime.emergency_event.set()
                    call("/api/ai/execute", {"plan_id":done[0]["result"]["id"]}, code=409)
                    runtime.disarm()
                    assert runtime._ai_plan is None
                    assert not bus.commands
                finally:
                    release.set()
                    server.shutdown()
                    server.server_close()
                    thread.join(5)
