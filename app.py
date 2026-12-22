"""SO-101 single-arm local console, derived from mint_follower_demo.

This release retains local HTTP/static UI, six-channel observation and action
record/playback and optional text-based pose planning. Connecting is read-only.
Motion needs a separate explicit arm operation.
The emergency release is software over the same USB link, not a hardware E-stop.
"""

from __future__ import annotations

import argparse
from collections import deque
import copy
from dataclasses import dataclass
from datetime import datetime, timezone
import hashlib
import hmac
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
from pathlib import Path
import re
import secrets
import threading
import time
from typing import Any
from urllib.parse import unquote, urlsplit
import urllib.request
import uuid
import webbrowser

from ai_control import MAX_COMMAND_LENGTH, deepseek_intent, joint_changes
from so101_serial import (
    JOINT_NAMES, RESOLUTION, SafetyError, SerialError, SerialHandleLost, calibration_path,
    discover_ports, expected_ids, expected_leader_ids,
    export_snapshot as save_snapshot, file_sha256,
    load_calibration, load_config, open_bus, read_arm_snapshot, resolve_leader_port,
)

ROOT = Path(__file__).resolve().parent
TICKS_PER_DEG = RESOLUTION / 360.0
RECORDING_SCHEMA = "so101.recording.v1"
MAX_RECORDING_FRAMES = 5000
MAX_RECORDING_SECONDS = 600.0
MAX_BODY = 64 * 1024
PRESET_SCHEMA = "so101.presets.v1"
MAX_CUSTOM_PRESETS = 50
MAX_PRESET_NAME = 40
MAX_STATIC_BYTES = 32 * 1024 * 1024
MAX_TRAJECTORY_POINTS = 60
MAX_PRODUCT_ACTIONS = 12
MAX_PRODUCT_LOOPS = 20
MAX_PRODUCT_SEGMENTS = 4000
CAMERA_INDEX_MAX = 15
CAMERA_SCHEMA = "so101.camera.v1"
STATIC_ROOT = (ROOT / "static").resolve()
STATIC_TYPES = {
    ".html": "text/html; charset=utf-8",
    ".js": "text/javascript; charset=utf-8",
    ".css": "text/css; charset=utf-8",
    ".json": "application/json; charset=utf-8",
    ".svg": "image/svg+xml",
    ".stl": "model/stl",
}
CONTENT_SECURITY_POLICY = (
    "default-src 'self'; script-src 'self'; style-src 'self'; connect-src 'self'; "
    "img-src 'self' data:; frame-ancestors 'none'; base-uri 'none'; form-action 'self'"
)
# Built-in presets are read-only data; they are never written to presets.json.
BUILTIN_PRESETS = (
    ("builtin_center", "标准中位", (2048, 2048, 2048, 2048, 2048, 2048)),
    ("builtin_rest", "收拢待机", (2048, 1600, 2600, 2200, 2048, 1950)),
    ("builtin_inspect", "前探观察", (2048, 2320, 1780, 1920, 2048, 2300)),
    ("builtin_grip_open", "中位张爪", (2048, 2048, 2048, 2048, 2048, 2500)),
    ("builtin_grip_close", "中位合爪", (2048, 2048, 2048, 2048, 2048, 1850)),
)


def finite_number(value: Any, label: str, low=None, high=None) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{label} 必须是有限数值")
    number = float(value)
    if not math.isfinite(number) or (low is not None and number < low) or (high is not None and number > high):
        raise ValueError(f"{label} 超出允许范围")
    return number


def six_positions(values, *, integer=False) -> tuple:
    if not isinstance(values, (list, tuple)) or len(values) != 6:
        raise ValueError("需要五个关节和夹爪共 6 个 raw 位置")
    result = tuple(finite_number(v, "raw 位置", 0, 4095) for v in values)
    if integer and any(isinstance(v, bool) or not isinstance(v, int) for v in values):
        raise ValueError("raw 位置必须为整数")
    return tuple(int(v) for v in result) if integer else result


@dataclass(frozen=True)
class QuinticSegment:
    start: tuple[float, ...]
    target: tuple[float, ...]
    duration: float

    def _u(self, elapsed):
        return min(1.0, max(0.0, finite_number(elapsed, "轨迹时间") / self.duration))

    def position_at(self, elapsed):
        u = self._u(elapsed)
        s = u ** 3 * (10.0 + u * (-15.0 + 6.0 * u))
        return tuple(a + (b - a) * s for a, b in zip(self.start, self.target))

    def velocity_at(self, elapsed):
        u = self._u(elapsed)
        ds = 30.0 * u * u * (1.0 - u) ** 2 / self.duration
        return tuple((b - a) * ds for a, b in zip(self.start, self.target))

    def acceleration_at(self, elapsed):
        u = self._u(elapsed)
        dds = 60.0 * u * (1.0 - u) * (1.0 - 2.0 * u) / self.duration ** 2
        return tuple((b - a) * dds for a, b in zip(self.start, self.target))


def plan_segment(start, target, max_velocity_deg_s=15.0,
                 max_acceleration_deg_s2=30.0, min_duration=3.0):
    """Bound continuous target velocity/acceleration; encoder rounding is <=1 tick.

    Quintic smoothstep has max |s'|=15/8 and max |s''|=10/sqrt(3).
    Endpoints have zero velocity and acceleration, including replay boundaries.
    These are commanded trajectory limits, not measured physical acceleration.
    """
    start, target = six_positions(start), six_positions(target)
    velocity = finite_number(max_velocity_deg_s, "速度", 0.01, 30.0) * TICKS_PER_DEG
    acceleration = finite_number(max_acceleration_deg_s2, "加速度", 0.01, 60.0) * TICKS_PER_DEG
    minimum = finite_number(min_duration, "最短段时长", 0.001, 600.0)
    distance = max(abs(b - a) for a, b in zip(start, target))
    duration = max(minimum, 1.875 * distance / velocity,
                   math.sqrt((10.0 / math.sqrt(3.0)) * distance / acceleration))
    return QuinticSegment(start, target, duration)


def port_key(value) -> str:
    """Compare COM names ignoring case and the \\\\.\\ device prefix."""
    if not isinstance(value, str):
        return ""
    name = value.strip()
    if name.startswith("\\\\.\\"):
        name = name[4:]
    return name.upper()


def static_resource(path: str) -> tuple[bytes, str]:
    """Read one whitelisted file under STATIC_ROOT; anything else is refused.

    Path traversal, percent-encoded traversal, hidden files, symlinked
    components, non-whitelisted extensions and oversized files are rejected.
    """
    if not isinstance(path, str) or not path.startswith("/"):
        raise PermissionError("无效的静态资源路径")
    if "\x00" in path or "\\" in path:
        raise PermissionError("拒绝包含反斜杠或空字节的静态路径")
    decoded = unquote(path)
    if "\x00" in decoded or "\\" in decoded:
        raise PermissionError("拒绝包含反斜杠或空字节的静态路径")
    relative = decoded[1:]
    if relative.startswith("static/"):
        relative = relative[len("static/"):]
    if not relative:
        relative = "index.html"
    parts = [part for part in relative.split("/") if part != ""]
    if not parts or any(part in (".", "..") or part.startswith(".") for part in parts):
        raise PermissionError("拒绝路径穿越或隐藏文件")
    root = STATIC_ROOT
    probe = root
    for part in parts:
        probe = probe / part
        if probe.is_symlink():
            raise PermissionError("拒绝软链接的静态资源")
    resolved = root.joinpath(*parts).resolve()
    if not resolved.is_relative_to(root):
        raise PermissionError("静态资源越界")
    suffix = resolved.suffix.lower()
    if suffix not in STATIC_TYPES:
        raise PermissionError("不支持的静态资源类型")
    if not resolved.is_file():
        raise FileNotFoundError("静态资源不存在")
    if resolved.stat().st_size > MAX_STATIC_BYTES:
        raise PermissionError("静态资源超过大小限制")
    return resolved.read_bytes(), STATIC_TYPES[suffix]


def hardware_fingerprint(snapshot):
    keys = ("name", "id", "model", "homing_offset", "homing_offset_raw", "min_angle_limit",
            "max_angle_limit", "operating_mode")
    data = {"port": snapshot.get("port", ""), "motors": [
        {key: motor.get(key) for key in keys} for motor in snapshot.get("motors", [])
    ]}
    raw = json.dumps(data, sort_keys=True, ensure_ascii=False, separators=(",", ":")).encode("utf-8")
    return hashlib.sha256(raw).hexdigest()


def _optional_cv2():
    """Import OpenCV only when a camera route is actually used.

    cv2 is deliberately absent from requirements_win11.txt: the console must
    start and pass all safety checks on a host without OpenCV.  A browser
    camera remains the primary path.
    """
    try:
        import cv2  # type: ignore
    except Exception:
        return None
    return cv2


class CameraService:
    """Optional local USB camera bridge.  It never touches the servo bus."""

    def __init__(self):
        self.lock = threading.RLock()
        self._cv2_loaded = False
        self._cv2 = None
        self.devices = []
        self.index = None
        self.mirror = True
        self.width = 640
        self.height = 480
        self.error = ""

    def _load(self):
        with self.lock:
            if not self._cv2_loaded:
                self._cv2 = _optional_cv2()
                self._cv2_loaded = True
            return self._cv2

    def mode(self):
        return "opencv" if self._load() is not None else "browser_webrtc_ready"

    def status(self):
        with self.lock:
            return {
                "mode": "opencv" if self._cv2 is not None else ("browser_webrtc_ready" if self._cv2_loaded else "browser_webrtc_ready"),
                "opencv": self._cv2 is not None,
                "devices": copy.deepcopy(self.devices),
                "active_index": self.index,
                "mirror": self.mirror,
                "width": self.width,
                "height": self.height,
                "error": self.error,
                "browser_fallback": self._cv2 is None,
                "note": "浏览器原生 getUserMedia 优先；未安装 OpenCV 时明确回退到本机浏览器采集。",
            }

    @staticmethod
    def _release(capture):
        try:
            capture.release()
        except Exception:
            pass

    @staticmethod
    def _backends(cv2):
        result = []
        if os.name == "nt":
            for name in ("CAP_DSHOW", "CAP_MSMF"):
                value = getattr(cv2, name, None)
                if value is not None:
                    result.append((value, name))
        result.append((getattr(cv2, "CAP_ANY", 0), "CAP_ANY"))
        return result

    def _open(self, cv2, index):
        for backend, name in self._backends(cv2):
            capture = None
            try:
                capture = cv2.VideoCapture(index, backend)
                if capture is not None and capture.isOpened():
                    return capture, name
            except Exception:
                capture = None
            if capture is not None:
                self._release(capture)
        return None, ""

    def enumerate(self):
        with self.lock:
            cv2 = self._load()
            if cv2 is None:
                self.devices = []
                self.error = ""
                return self.status()
            devices = []
            for index in range(6):
                capture = None
                try:
                    capture, backend_name = self._open(cv2, index)
                    if capture is None:
                        continue
                    width = int(capture.get(getattr(cv2, "CAP_PROP_FRAME_WIDTH", 3)) or 0)
                    height = int(capture.get(getattr(cv2, "CAP_PROP_FRAME_HEIGHT", 4)) or 0)
                    devices.append({
                        "index": index,
                        "name": f"USB 摄像头 {index}",
                        "backend": backend_name,
                        "width": width,
                        "height": height,
                    })
                except Exception:
                    continue
                finally:
                    if capture is not None:
                        self._release(capture)
            self.devices = devices
            self.error = "" if devices else "未发现可用的本地摄像头；可继续使用浏览器原生采集。"
            return self.status()

    def configure(self, index=None, mirror=None, width=None, height=None):
        with self.lock:
            if index is not None:
                if isinstance(index, bool) or not isinstance(index, int) or not 0 <= index <= CAMERA_INDEX_MAX:
                    raise ValueError(f"摄像头序号应为 0..{CAMERA_INDEX_MAX}")
                self.index = index
            if mirror is not None:
                if type(mirror) is not bool:
                    raise ValueError("镜像开关必须为 true 或 false")
                self.mirror = mirror
            if width is not None:
                self.width = int(finite_number(width, "画面宽度", 160, 1920))
            if height is not None:
                self.height = int(finite_number(height, "画面高度", 120, 1080))
            self.error = ""
            return self.status()

    def read_frame(self):
        """Return (jpeg_bytes, None) or (None, json_status).  Stateless and safe."""
        with self.lock:
            cv2 = self._load()
            if cv2 is None:
                return None, {
                    "mode": "browser_webrtc_ready", "frame_ready": False,
                    "error": "", "note": "未安装 OpenCV；请使用浏览器原生摄像头画面。",
                }
            if self.index is None:
                return None, {
                    "mode": "opencv", "frame_ready": False,
                    "error": "尚未选择摄像头；请先调用 /api/camera/config。",
                }
            capture = None
            try:
                capture, _name = self._open(cv2, self.index)
                if capture is None:
                    return None, {"mode": "opencv", "frame_ready": False, "error": "摄像头无法打开"}
                capture.set(getattr(cv2, "CAP_PROP_FRAME_WIDTH", 3), self.width)
                capture.set(getattr(cv2, "CAP_PROP_FRAME_HEIGHT", 4), self.height)
                ok, frame = capture.read()
            except Exception as exc:
                return None, {"mode": "opencv", "frame_ready": False, "error": f"读取摄像头失败：{exc}"}
            finally:
                if capture is not None:
                    self._release(capture)
            if not ok or frame is None:
                return None, {"mode": "opencv", "frame_ready": False, "error": "摄像头没有返回画面"}
            try:
                if self.mirror:
                    frame = cv2.flip(frame, 1)
                encoded, buffer = cv2.imencode(".jpg", frame, [int(getattr(cv2, "IMWRITE_JPEG_QUALITY", 1)), 82])
            except Exception as exc:
                return None, {"mode": "opencv", "frame_ready": False, "error": f"画面编码失败：{exc}"}
            if not encoded:
                return None, {"mode": "opencv", "frame_ready": False, "error": "画面编码失败"}
            return bytes(buffer.tobytes()), None


class Runtime:
    def __init__(self, config_path=None, *, config=None, bus_factory=None,
                 clock=time.monotonic, start_worker=True):
        self.config = copy.deepcopy(config) if config is not None else load_config(config_path or ROOT / "config.yaml")
        runtime = self.config.get("runtime", {})
        if runtime.get("host", "127.0.0.1") != "127.0.0.1":
            raise ValueError("免密控制台只能监听 127.0.0.1")
        if runtime.get("auto_connect", False) or runtime.get("auto_reconnect", False):
            raise ValueError("禁止自动连接或自动恢复动作")
        self.ids = expected_ids(self.config)
        self.root = Path(self.config.get("_root", ROOT)).resolve()
        # Runtime data is never written beside a customer's calibration file.
        self.data_dir = self.root / "data"
        self.recordings_dir = self.data_dir / "recordings"
        self.snapshots_dir = self.data_dir / "snapshots"
        self.bus_factory = bus_factory or open_bus
        self.clock = clock
        self.lock = threading.RLock()
        self.emergency_event = threading.Event()
        self.shutdown_event = threading.Event()
        self.csrf_token = secrets.token_urlsafe(32)
        self.bus = None
        self.snapshot = None
        self.connected = False
        self.armed = False
        self.owns_torque = False
        self.estop_latched = False
        self.mode = "disconnected"
        self.error = ""
        self.port = ""
        self.owner = ""
        # Optional 7.4V leader arm: always a read-only bus, never written.
        self.leader_bus = None
        self.leader_snapshot = None
        self.leader_connected = False
        self.leader_port = ""
        self.leader_error = ""
        self._leader_last_feedback = -math.inf
        self._leader_last_attempt = -math.inf
        self.teleop_follow = False
        self._teleop_offset = None
        self._teleop_leader = None
        self._teleop_cmd = None
        self._teleop_vel = (0.0,) * 6
        self._teleop_started = 0.0
        self._teleop_last = 0.0
        self._teleop_clamped = []
        self._teleop_clamped_names = []
        self._teleop_recording = False
        self._product = None
        self.last_product_summary = None
        self.camera = CameraService()
        self._presets = self._load_presets()
        self._ai_key = os.environ.get("DEEPSEEK_API_KEY", "").strip()
        self._ai_request_lock = threading.Lock()
        self._ai_plan = None
        self.last_unload_verified = None
        self.last_unload_error = ""
        self._last_heartbeat = 0.0
        self._last_feedback = -math.inf
        self._last_observe_attempt = -math.inf
        self._last_step = None
        self._last_send = None
        self._last_sent = None
        self._arm_fingerprint = None
        self._active_segment = None
        self._segment_started = 0.0
        self._queue = deque()
        self._playback = {"active": False, "paused": False, "index": 0, "total": 0, "recording_id": ""}
        self._paused_targets = []
        self._recording = None
        self._calibration = None
        self._calibration_hash = None
        self._calibration_error = ""
        self.limits = {"ready": False, "reason": "尚未连接", "joints": []}
        motion = self.config.get("motion", {})
        self.settings = {
            "max_velocity_deg_s": finite_number(motion.get("max_velocity_deg_s", 15), "速度", 0.1, 30),
            "max_acceleration_deg_s2": finite_number(motion.get("max_acceleration_deg_s2", 30), "加速度", 0.1, 60),
            "soft_start_s": finite_number(motion.get("soft_start_s", 3), "缓入时长", 3, 30),
            "min_segment_s": finite_number(motion.get("min_segment_s", 0.35), "最短轨迹段", 0.1, 10),
            "update_hz": finite_number(motion.get("update_hz", 20), "控制频率", 5, 30),
            "heartbeat_timeout_s": finite_number(motion.get("heartbeat_timeout_s", 1), "心跳超时", 0.5, 2),
            "feedback_timeout_s": finite_number(motion.get("feedback_timeout_s", 0.6), "读数超时", 0.2, 1),
            "max_tracking_error_deg": finite_number(motion.get("max_tracking_error_deg", 8), "跟踪误差", 1, 10),
            "max_control_gap_s": finite_number(motion.get("max_control_gap_s", 0.25), "控制循环间隔", 0.15, 0.5),
            "follow_deadband_raw": int(finite_number(motion.get("follow_deadband_raw", 0), "跟随死区", 0, 100)),
            "follow_smoothing": finite_number(motion.get("follow_smoothing", 0.0), "跟随平滑", 0.0, 0.95),
            "record_interval_s": 0.2,
        }
        self._read_calibration()
        self._thread = None
        if start_worker:
            self._thread = threading.Thread(target=self._worker, name="so101-runtime", daemon=True)
            self._thread.start()

    def _read_calibration(self):
        try:
            self._calibration = load_calibration(self.config)
            path = calibration_path(self.config)
            self._calibration_hash = file_sha256(path) if path else None
            self._calibration_error = ""
        except (OSError, ValueError) as exc:
            # Invalid optional files block motion, not pure readback or recording.
            self._calibration = None
            self._calibration_hash = None
            self._calibration_error = str(exc)

    def _update_limits(self):
        reason, result = "", []
        if not self.snapshot or len(self.snapshot.get("motors", [])) != 6:
            reason = "尚未获得完整的六轴有效读数"
        elif self._calibration_error:
            reason = self._calibration_error
        else:
            explicit = self.config.get("motion", {}).get("soft_limits")
            if explicit is not None and not isinstance(explicit, dict):
                reason = "motion.soft_limits 必须是六关节 raw 范围映射"
            elif explicit is None and self._calibration is None:
                reason = "没有已确认的软件限位；读取、快照和录制可用。请提供客户校准或 motion.soft_limits。"
            if not reason:
                try:
                    for name, motor_id, motor in zip(JOINT_NAMES, self.ids, self.snapshot["motors"]):
                        if motor.get("id") != motor_id or motor.get("model") != 777:
                            raise SafetyError("舵机身份与配置不一致")
                        if motor.get("warnings"):
                            raise SafetyError(f"{name} 读回存在异常：{'；'.join(motor['warnings'])}")
                        if motor.get("operating_mode") != 0:
                            raise SafetyError(f"{name} 不在位置控制模式；本包不会修改模式")
                        if self._calibration is not None:
                            cal = self._calibration[name]
                            if cal["homing_offset"] != motor["homing_offset"]:
                                raise SafetyError(f"{name} 的文件零偏与电机读回不一致")
                        if explicit is not None:
                            pair = explicit.get(name)
                        else:
                            pair = [self._calibration[name]["range_min"], self._calibration[name]["range_max"]]
                        if not isinstance(pair, (list, tuple)) or len(pair) != 2:
                            raise SafetyError(f"{name} 缺少软件 raw 下限／上限")
                        if any(isinstance(v, bool) or not isinstance(v, int) for v in pair):
                            raise SafetyError(f"{name} 软件限位必须为整数")
                        low, high = pair
                        if not 0 <= low < high <= 4095:
                            raise SafetyError(f"{name} 软件限位无效")
                        if low == 0 and high == 4095:
                            raise SafetyError(f"{name} 的 0..4095 全量程不能直接当作机械安全范围")
                        hw_low, hw_high = motor["min_angle_limit"], motor["max_angle_limit"]
                        if not 0 <= hw_low < hw_high <= 4095:
                            raise SafetyError(f"{name} 电机限位无效；只读保留，不自动修改")
                        if low < hw_low or high > hw_high:
                            raise SafetyError(f"{name} 软件限位超出电机读回限位")
                        if self._calibration is not None:
                            if low < cal["range_min"] or high > cal["range_max"]:
                                raise SafetyError(f"{name} 软件限位超出客户文件范围")
                        if not low <= motor["raw"] <= high:
                            raise SafetyError(f"{name} 当前 raw 超出软件范围，禁止自动拉回")
                        result.append({"name": name, "id": motor_id, "min": low, "max": high})
                except (KeyError, TypeError, SafetyError) as exc:
                    reason = str(exc)
        self.limits = {"ready": not bool(reason), "reason": reason, "joints": result}

    def _observe(self, now=None):
        if self.bus is None or not self.connected:
            raise SafetyError("尚未连接机械臂")
        was_armed = self.armed
        started = self.clock()
        try:
            snapshot = read_arm_snapshot(self.bus, self.config)
            if len(snapshot.get("motors", [])) != 6:
                raise SerialError("没有完整六轴读数")
            snapshot["port"] = self.port
            self.snapshot = snapshot
            self._last_feedback = started if now is None else now
            self._last_observe_attempt = self._last_feedback
            self._update_limits()
            if not was_armed and not self.estop_latched and self.mode == "read_error":
                self.error = ""
                self.mode = "observing"
            if was_armed:
                # Every fresh read, including an HTTP action/recording request,
                # must pass the same guard before it can authorize new goals.
                self._check_feedback()
                if self.emergency_event.is_set():
                    raise SafetyError("紧急卸力请求已到达")
                finished = self.clock()
                if finished - self._last_heartbeat > self.settings["heartbeat_timeout_s"]:
                    raise SafetyError("串口查询后控制页心跳已超时")
                if finished - started > self.settings["max_control_gap_s"]:
                    raise SafetyError("串口读回耗时超限")
            return snapshot
        except Exception as exc:
            if was_armed:
                self._fault(f"动作反馈异常：{exc}")
            raise

    def status(self):
        with self.lock:
            record = self._recording
            return {
                "connected": self.connected, "armed": self.armed,
                "estop_latched": self.estop_latched, "mode": self.mode,
                "busy": self._active_segment is not None,
                "error": self.error, "port": self.port,
                "motors": copy.deepcopy((self.snapshot or {}).get("motors", [])),
                "limits": copy.deepcopy(self.limits),
                "motion_ready": bool(self.connected and self.limits["ready"] and not self.estop_latched),
                "motion_block_reason": self.limits["reason"] if not self.estop_latched else "紧急卸力已锁存；检查后先解除锁存，再明确启用动作",
                "settings": dict(self.settings),
                "recording": {"active": record is not None, "name": record["name"] if record else "",
                              "samples": len(record["frames"]) if record else 0,
                              "follow": bool(self._teleop_recording)},
                "playback": dict(self._playback),
                "last_unload_verified": self.last_unload_verified,
                "last_unload_error": self.last_unload_error,
                "calibration_present": self._calibration is not None,
                "calibration_warning": self._calibration_error,
                "feedback_age_s": None if (not self.connected or not self.snapshot or not math.isfinite(self._last_feedback)) else max(0.0, self.clock() - self._last_feedback),
                "leader": self._leader_status(),
                "teleop": self._teleop_status(),
                "camera": self.camera.status(),
                "product": self._product_status(),
                "ai": {"configured": bool(self._ai_key), "automatic_steps": True},
                "presets": self.list_presets(),
            }

    def _leader_status(self):
        return {
            "connected": self.leader_connected,
            "read_only": bool(getattr(self.leader_bus, "read_only", True)),
            "port": self.leader_port,
            "error": self.leader_error,
            "motors": copy.deepcopy((self.leader_snapshot or {}).get("motors", [])),
            "feedback_age_s": None if (not self.leader_connected or not self.leader_snapshot or not math.isfinite(self._leader_last_feedback)) else max(0.0, self.clock() - self._leader_last_feedback),
        }

    def _teleop_state(self):
        if not self.leader_connected or self.leader_bus is None:
            return "请先挂载 7.4V 只读主臂并使能 12V 从臂"
        if self.estop_latched or self.emergency_event.is_set():
            return "紧急卸力已锁存；检查后先解除锁存，再明确启用动作"
        if not self.armed:
            return "请先明确启用 12V 从臂动作"
        if self._active_segment or self._queue or self._playback["active"] or self._playback["paused"] or self._recording:
            return "已有动作、回放或录制；请先结束再开启跟随"
        if not self.limits["ready"]:
            return self.limits["reason"]
        if self.leader_error:
            return self.leader_error
        if not self.leader_snapshot:
            return "尚无主臂读数"
        return ""

    def _teleop_status(self):
        reason = self._teleop_state()
        return {
            "follow_enabled": self.teleop_follow,
            "ready": not reason,
            "block_reason": reason,
            "offset_raw": list(self._teleop_offset) if self._teleop_offset is not None else None,
            "clamped_joints": list(self._teleop_clamped),
            "clamped_joint_names": list(self._teleop_clamped_names),
        }

    def _product_status(self):
        product = self._product
        return {
            "active": bool(product and product.get("active")),
            "summary": copy.deepcopy(self.last_product_summary),
            "actions": copy.deepcopy(product.get("actions", [])) if product else [],
            "loops": product.get("loops", 1) if product else 1,
            "segments": product.get("segments", 0) if product else 0,
            "remaining": product.get("remaining", 0) if product else 0,
            "max_tracking_error_deg": round(product.get("max_error_deg", 0.0), 2) if product else 0.0,
        }

    def list_cameras(self):
        return self.camera.enumerate()

    def configure_camera(self, index=None, mirror=None, width=None, height=None):
        return self.camera.configure(index=index, mirror=mirror, width=width, height=height)

    def camera_frame(self):
        return self.camera.read_frame()

    def connect(self, port=None):
        with self.lock:
            if self.connected:
                raise SafetyError("已经连接；请先断开后再选择其他设备")
            if self.leader_connected and port and port_key(str(port)) == port_key(self.leader_port):
                raise SafetyError("从臂与主臂不能使用同一个 COM 口")
            # The console has explicit control methods; opening never writes.
            bus = self.bus_factory(self.config, port=port, read_only=False)
            opened = str(getattr(bus, "port", "") or (port or ""))
            if self.leader_connected and port_key(opened) == port_key(self.leader_port):
                bus.close()
                raise SafetyError("从臂与主臂不能使用同一个 COM 口")
            self.bus = bus
            self.port = str(getattr(bus, "port", port or ""))
            self.connected = True
            try:
                self._read_calibration()
                self._observe()
            except Exception:
                self.bus = None
                self.connected = False
                self.snapshot = None
                self._update_limits()
                self.mode = "fault" if self.estop_latched else "disconnected"
                try:
                    bus.close()
                except Exception:
                    pass  # Preserve the original connection failure.
                raise
            self.mode = "fault" if self.estop_latched else "observing"
            self.error = "" if not self.estop_latched else self.error
            if (
                not self.estop_latched
                and not self.owns_torque
                and self.last_unload_verified is False
                and self.snapshot
                and len(self.snapshot.get("motors", [])) == len(self.ids)
                and all(motor.get("torque_enabled") == 0 for motor in self.snapshot.get("motors", []))
            ):
                # Reconnecting and reading back all 6 axes at torque=0 supersedes a stale
                # disconnected-state unload warning without writing any registers.
                self.last_unload_verified = None
                self.last_unload_error = ""
            return self.status()

    def _save_pending_follow(self, note):
        """Persist a completed follow recording.  Never called before release
        on an E-stop path, so disk IO cannot delay torque-off."""
        if not (self._recording and self._teleop_recording):
            return
        try:
            self._save_recording(note)
        except Exception as exc:
            self.error = f"跟随录制保存失败：{exc}"

    def _clear_teleop(self):
        was_following = self.teleop_follow
        self.teleop_follow = False
        self._teleop_offset = None
        self._teleop_leader = None
        self._teleop_cmd = None
        self._teleop_vel = (0.0,) * 6
        self._teleop_started = 0.0
        self._teleop_last = 0.0
        self._teleop_clamped = []
        self._teleop_clamped_names = []
        if was_following and self.armed and self.mode == "following":
            self.mode = "armed"

    def _clear_motion(self, keep_paused=False):
        # Stopping motion, releasing torque or latching an E-stop always ends
        # leader following; the leader bus itself is never written.
        if self._product and self._product.get("active"):
            self._finish_product(aborted=True)
        self._clear_teleop()
        self._active_segment = None
        self._queue.clear()
        if not keep_paused:
            self._paused_targets = []
            self._playback = {"active": False, "paused": False, "index": 0, "total": 0, "recording_id": ""}

    def _release(self):
        """Only called by an explicit release or after this process owned torque."""
        self._ai_plan = None
        self.armed = False
        self.owner = ""
        self.last_unload_verified = False
        self.last_unload_error = ""
        if not self.bus or not self.connected:
            self.last_unload_error = "未连接，无法确认卸力；请在现场检查供电"
            return
        try:
            self.bus.release_torque(self.ids)
            states = [self.bus.read_u8(motor_id, 40) for motor_id in self.ids]
            self.last_unload_verified = all(value == 0 for value in states)
            if not self.last_unload_verified:
                self.last_unload_error = "卸力命令已发送，但并非六轴均回读为 0；请现场断电确认"
            if self.snapshot:
                for row, state in zip(self.snapshot["motors"], states):
                    row["torque_enabled"] = state
        except Exception as exc:
            self.last_unload_error = f"无法确认卸力：{exc}；请现场断电确认"
        self.owns_torque = not bool(self.last_unload_verified)

    def disconnect(self):
        with self.lock:
            self._clear_motion()
            if self.armed or self.owns_torque:
                self._release()
            if self._recording:
                self._save_recording("连接已断开")
            if self.bus:
                try:
                    self.bus.close()  # A read-only connection closes without torque writes.
                except Exception:
                    pass
            self.bus = None
            self.connected = False
            self.armed = False
            self.owner = ""
            self._last_feedback = -math.inf
            self._last_observe_attempt = -math.inf
            self.mode = "disconnected"
            if not self.estop_latched:
                self.error = ""
            return self.status()

    def _leader_config(self):
        """Leader reads use leader IDs and never claim the follower calibration."""
        leader_cfg = copy.deepcopy(self.config)
        serial = leader_cfg.setdefault("serial", {})
        serial["expected_ids"] = list(expected_leader_ids(self.config))
        calibration = leader_cfg.setdefault("calibration", {})
        calibration["follower_file"] = None
        return leader_cfg

    def connect_leader(self, port=None):
        with self.lock:
            if self.leader_connected:
                raise SafetyError("已经挂载主臂；请先断开后再选择其他设备")
            resolved = resolve_leader_port(self.config, port)
            if self.connected and port_key(resolved) == port_key(self.port):
                raise SafetyError("主臂与从臂不能使用同一个 COM 口")
            leader_cfg = self._leader_config()
            bus = self.bus_factory(leader_cfg, port=resolved, read_only=True)
            if getattr(bus, "read_only", False) is not True:
                try:
                    bus.close()
                except Exception:
                    pass
                raise SafetyError("主臂必须以只读总线打开；已拒绝可写连接")
            self.leader_bus = bus
            self.leader_port = str(getattr(bus, "port", "") or resolved)
            self.leader_connected = True
            try:
                self._read_leader()
            except Exception:
                self.leader_bus = None
                self.leader_connected = False
                self.leader_port = ""
                self.leader_snapshot = None
                try:
                    bus.close()
                except Exception:
                    pass  # Preserve the original connection failure.
                raise
            self.leader_error = ""
            return self.status()

    def disconnect_leader(self):
        with self.lock:
            self._clear_teleop()
            bus = self.leader_bus
            self.leader_bus = None
            self.leader_connected = False
            self.leader_snapshot = None
            self.leader_port = ""
            self.leader_error = ""
            self._leader_last_feedback = -math.inf
            self._leader_last_attempt = -math.inf
            if bus is not None:
                try:
                    bus.close()  # Close only: a read-only leader never gets a write.
                except Exception as exc:
                    self.leader_error = f"关闭主臂串口失败：{exc}"
            return self.status()

    def _read_leader(self, now=None, *, positions_only=False):
        if not self.leader_connected or self.leader_bus is None:
            raise SafetyError("尚未挂载主臂")
        started = self.clock()
        if positions_only and self.leader_snapshot and len(self.leader_snapshot.get("motors", [])) == 6:
            leader_ids = expected_leader_ids(self.config)
            positions = self.leader_bus.read_present_positions(leader_ids)
            if len(positions) != len(leader_ids):
                raise SerialError("主臂没有完整六轴读数")
            snapshot = copy.deepcopy(self.leader_snapshot)
            snapshot["captured_at"] = datetime.now(timezone.utc).isoformat()
            snapshot["port"] = self.leader_port
            for motor, motor_id in zip(snapshot["motors"], leader_ids):
                raw = int(positions[motor_id])
                motor["raw"] = raw
                motor["encoder_deg"] = round(raw * 360.0 / RESOLUTION, 6)
        else:
            snapshot = read_arm_snapshot(self.leader_bus, self._leader_config())
            if len(snapshot.get("motors", [])) != 6:
                raise SerialError("主臂没有完整六轴读数")
            snapshot["port"] = self.leader_port
        self.leader_snapshot = snapshot
        self._leader_last_feedback = started if now is None else now
        self._leader_last_attempt = self._leader_last_feedback
        self.leader_error = ""
        if self.teleop_follow and self.clock() - started > self.settings["max_control_gap_s"]:
            raise SafetyError("主臂读回耗时超限")
        return snapshot

    def _poll_leader(self, now):
        if not self.leader_connected:
            return
        following = self.teleop_follow
        if not following and now - self._leader_last_attempt < self.settings["record_interval_s"]:
            return
        try:
            self._read_leader(now, positions_only=following)
        except Exception as exc:
            if following:
                # Following stops and the follower is released; the leader is never written.
                raise SafetyError(f"主臂读数失败，已停止跟随：{exc}") from exc
            # Pure observation: a leader read problem never touches the follower.
            if isinstance(exc, SerialHandleLost):
                self.disconnect_leader()
                self.leader_error = "主臂：" + str(exc)
                return
            # Retry intermittent protocol failures only at the observation cadence.
            self._leader_last_attempt = now
            self.leader_error = f"主臂只读轮询失败：{exc}"

    def set_teleop_follow(self, enabled, client_id=""):
        with self.lock:
            if type(enabled) is not bool:
                raise ValueError("跟随开关必须为 true 或 false")
            if not enabled:
                # Stop following only: no follower torque change, no leader write.
                self._clear_teleop()
                self._save_pending_follow("主从跟随结束")
                return self.status()
            self._require_owner(client_id)
            if not self.leader_connected or self.leader_bus is None:
                raise SafetyError("请先挂载 7.4V 只读主臂")
            if self._active_segment or self._queue or self._playback["active"] or self._playback["paused"] or self._recording:
                raise SafetyError("已有动作、回放或录制；请先结束再开启跟随")
            self._observe()
            leader = self._read_leader()
            if any(motor.get("warnings") for motor in leader["motors"]):
                raise SafetyError("主臂读回存在异常；请先排查后再开启跟随")
            follower_raw = [int(motor["raw"]) for motor in self.snapshot["motors"]]
            leader_raw = [int(motor["raw"]) for motor in leader["motors"]]
            self._validate_target(follower_raw)
            # Re-anchor the step budget on the freshly observed pose: the first
            # command equals the current position, never a stale arming goal.
            self._last_sent = tuple(follower_raw)
            self._last_send = self.clock()
            # Anchor the relative offset so the first command equals the current pose.
            self._teleop_offset = tuple(f - l for f, l in zip(follower_raw, leader_raw))
            self._teleop_leader = tuple(leader_raw)
            self._teleop_cmd = tuple(float(value) for value in follower_raw)
            self._teleop_vel = (0.0,) * 6
            self._teleop_started = self.clock()
            self._teleop_last = self._teleop_started
            self._teleop_clamped = []
            self._teleop_clamped_names = []
            self.teleop_follow = True
            self.mode = "following"
            return self.status()

    def _step_teleop(self, live_now):
        if self._teleop_offset is None or self._teleop_cmd is None or self._teleop_leader is None:
            raise SafetyError("跟随状态不完整，已停止跟随")
        leader = self.leader_snapshot
        if not self.leader_connected or not leader or len(leader.get("motors", [])) != 6:
            raise SafetyError("主臂读数不可用，已停止跟随")
        if self._teleop_last <= 0.0:
            self._teleop_last = live_now
        dt = live_now - self._teleop_last
        if dt <= 0.0:
            return
        if dt > self.settings["max_control_gap_s"]:
            raise SafetyError("跟随控制间隔超限，禁止追赶旧目标")
        self._teleop_last = live_now
        leader_raw = [int(motor["raw"]) for motor in leader["motors"]]
        for name, old, new in zip(JOINT_NAMES, self._teleop_leader, leader_raw):
            if not 0 <= new < RESOLUTION:
                raise SafetyError(f"主臂 {name} 读数不在单圈范围，已停止跟随")
            if abs(new - old) > RESOLUTION // 2:
                raise SafetyError(f"主臂 {name} 读数发生跳变或跨圈，已停止跟随")
        limits = self.limits["joints"]
        if len(limits) != 6:
            raise SafetyError(self.limits["reason"] or "缺少已确认的软件限位")
        desired = []
        clamped = []
        clamped_names = []
        deadband = self.settings["follow_deadband_raw"]
        smoothing = self.settings["follow_smoothing"]
        for index, (name, value, offset, limit) in enumerate(zip(JOINT_NAMES, leader_raw, self._teleop_offset, limits)):
            target = value + offset
            held = self._teleop_cmd[index]
            # Deadband and smoothing act on the follower command only.  The
            # 7.4V leader remains a read-only sensor; its raw value is untouched.
            if deadband and abs(target - held) <= deadband:
                target = held
            elif smoothing > 0.0:
                target = held + (1.0 - smoothing) * (target - held)
            limited = min(limit["max"], max(limit["min"], target))
            desired.append(limited)
            clamped.append(int(limited))
            if target != limited:
                clamped_names.append(name)
        self._teleop_clamped = clamped
        self._teleop_clamped_names = clamped_names
        elapsed = max(0.0, live_now - self._teleop_started)
        ramp = min(1.0, elapsed / self.settings["soft_start_s"])
        envelope = ramp * ramp * (3.0 - 2.0 * ramp)
        velocity_cap = self.settings["max_velocity_deg_s"] * TICKS_PER_DEG * envelope
        acceleration_cap = self.settings["max_acceleration_deg_s2"] * TICKS_PER_DEG
        command = list(self._teleop_cmd)
        velocity = list(self._teleop_vel)
        for index in range(6):
            error = desired[index] - command[index]
            if abs(error) < 1e-9:
                velocity[index] = 0.0
                continue
            half_dv = 0.5 * acceleration_cap * dt
            quad = max(0.0, -half_dv + math.sqrt(half_dv * half_dv + 2.0 * acceleration_cap * abs(error)))
            dv = acceleration_cap * dt
            if dv > 0.0:
                # Exact piecewise-linear discrete-time braking velocity bound:
                # minimum stopping distance from u = v / dv is (k + 1) * u - k * (k + 1) / 2
                # where k = floor(u); inverting keeps |v_k - v_{k-1}| / dt <= acceleration_cap
                # all the way to zero velocity without an abrupt final-tick snap.
                braking_steps = max(0, math.floor(quad / dv))
                reachable = (abs(error) / ((braking_steps + 1) * dt)) + braking_steps * half_dv
            else:
                reachable = quad
            wanted = math.copysign(min(velocity_cap, reachable), error)
            delta = max(-acceleration_cap * dt, min(acceleration_cap * dt, wanted - velocity[index]))
            velocity[index] += delta
            step = velocity[index] * dt
            if abs(step) > abs(error):
                step = error
                velocity[index] = step / dt
            command[index] += step
        values = []
        for value, limit in zip(command, limits):
            rounded = int(round(value))
            values.append(min(limit["max"], max(limit["min"], rounded)))
        values = tuple(values)
        self._validate_target(list(values))
        since_send = max(0.0, live_now - (self._last_send if self._last_send is not None else live_now))
        if self._last_sent is not None:
            budget = self.settings["max_velocity_deg_s"] * TICKS_PER_DEG * since_send + 1.000001
            if any(abs(v - old) > budget for v, old in zip(values, self._last_sent)):
                raise SafetyError("跟随离散目标步长超限")
        if self.emergency_event.is_set():
            raise SafetyError("紧急卸力请求")
        self.bus.write_positions(dict(zip(self.ids, values)))
        self._last_sent = values
        self._last_send = live_now
        self._teleop_cmd = tuple(command)
        self._teleop_vel = tuple(velocity)
        self._teleop_leader = tuple(leader_raw)

    def set_teleop_config(self, deadband_raw=None, smoothing=None):
        with self.lock:
            if deadband_raw is not None:
                value = finite_number(deadband_raw, "跟随死区", 0, 100)
                self.settings["follow_deadband_raw"] = int(round(value))
            if smoothing is not None:
                self.settings["follow_smoothing"] = finite_number(smoothing, "跟随平滑", 0.0, 0.95)
            return {"deadband_raw": self.settings["follow_deadband_raw"],
                    "smoothing": self.settings["follow_smoothing"]}

    def start_follow_recording(self, name):
        with self.lock:
            if not self.teleop_follow:
                raise SafetyError("请先开启主从跟随，再开始边跟边录")
            return self.start_recording(name, follow=True)

    @property
    def presets_path(self) -> Path:
        return self.data_dir / "presets.json"

    @staticmethod
    def _preset_name(value):
        if not isinstance(value, str):
            raise ValueError("预设名称必须是字符串")
        name = value.strip()
        if not 1 <= len(name) <= MAX_PRESET_NAME:
            raise ValueError(f"预设名称需为 1..{MAX_PRESET_NAME} 个字符")
        if any(ord(char) < 32 or ord(char) == 127 for char in name):
            raise ValueError("预设名称不能包含控制字符")
        return name

    def _preset_row(self, row):
        if not isinstance(row, dict):
            raise ValueError("预设必须是对象")
        preset_id = row.get("id")
        if not isinstance(preset_id, str) or not re.fullmatch(r"[0-9a-f]{32}", preset_id):
            raise ValueError("预设 ID 无效")
        name = self._preset_name(row.get("name"))
        raw = six_positions(row.get("raw"), integer=True)
        result = {"id": preset_id, "name": name, "raw": list(raw), "builtin": False}
        created = row.get("created_at")
        if isinstance(created, str):
            result["created_at"] = created
        return result

    def _load_presets(self):
        path = self.presets_path
        try:
            if path.is_symlink() or not path.is_file():
                return []
            if path.stat().st_size > 1024 * 1024:
                return []
            payload = json.loads(path.read_text(encoding="utf-8-sig"))
        except (OSError, ValueError):
            return []
        rows = payload.get("presets") if isinstance(payload, dict) else None
        if not isinstance(rows, list):
            return []
        result = []
        for row in rows:
            try:
                result.append(self._preset_row(row))
            except (ValueError, TypeError):
                continue
            if len(result) >= MAX_CUSTOM_PRESETS:
                break
        return result

    def _write_presets(self):
        self.data_dir.mkdir(parents=True, exist_ok=True)
        path = self.presets_path
        if path.is_symlink():
            raise SafetyError("预设文件位置无效")
        payload = {"schema": PRESET_SCHEMA, "presets": self._presets}
        encoded = json.dumps(payload, ensure_ascii=False, allow_nan=False, indent=2) + "\n"
        temporary = path.with_name(path.name + ".tmp")
        with temporary.open("w", encoding="utf-8", newline="\n") as handle:
            handle.write(encoded)
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(temporary, path)

    def _builtin_preset_raw(self, preset_id, raw):
        # Only built-in templates may be adapted. Never mutate the template or
        # the operator's device limits. The template convention is low=closed.
        if not self.connected or not self.limits["ready"]:
            return list(raw)
        joints = self.limits["joints"]
        result = [min(joint["max"], max(joint["min"], value))
                  for value, joint in zip(raw, joints)]
        if preset_id == "builtin_grip_close":
            result[-1] = joints[-1]["min"]
        elif preset_id == "builtin_grip_open":
            result[-1] = joints[-1]["max"]
        return self._validate_target(result)

    def list_presets(self):
        with self.lock:
            rows = []
            for preset_id, name, raw in BUILTIN_PRESETS:
                current = self._builtin_preset_raw(preset_id, raw)
                row = {"id": preset_id, "name": name, "raw": current, "builtin": True}
                if tuple(current) != raw:
                    row["adapted_joints"] = [joint for joint, value, template in zip(JOINT_NAMES, current, raw)
                                             if value != template]
                rows.append(row)
            rows.extend(copy.deepcopy(self._presets))
            return rows

    def save_preset(self, name, positions):
        with self.lock:
            preset_name = self._preset_name(name)
            raw = six_positions(positions, integer=True)
            if self.connected and self.limits["ready"]:
                self._validate_target(raw)
            if len(self._presets) >= MAX_CUSTOM_PRESETS:
                raise SafetyError(f"自定义预设已达上限 {MAX_CUSTOM_PRESETS} 条；请先删除旧预设")
            row = {"id": uuid.uuid4().hex, "name": preset_name, "raw": list(raw),
                   "builtin": False, "created_at": datetime.now(timezone.utc).isoformat()}
            self._presets.append(row)
            try:
                self._write_presets()
            except Exception:
                self._presets.pop()
                raise
            return {"preset": copy.deepcopy(row), "presets": self.list_presets()}

    def delete_preset(self, preset_id):
        with self.lock:
            if not isinstance(preset_id, str) or not preset_id:
                raise ValueError("预设 ID 无效")
            if any(builtin_id == preset_id for builtin_id, _name, _raw in BUILTIN_PRESETS):
                raise SafetyError("内置预设不能删除")
            for index, row in enumerate(self._presets):
                if row["id"] == preset_id:
                    removed = self._presets.pop(index)
                    self._write_presets()
                    return {"deleted": removed["id"], "presets": self.list_presets()}
            raise ValueError("没有这个自定义预设")

    def _client(self, client_id):
        if not isinstance(client_id, str) or not 1 <= len(client_id) <= 128 or not re.fullmatch(r"[a-zA-Z0-9_-]+", client_id):
            raise SafetyError("需要有效的本地控制页标识")
        return client_id

    def _require_owner(self, client_id):
        if not self.armed:
            raise SafetyError("请先明确启用动作")
        if self._client(client_id) != self.owner:
            raise SafetyError("当前机械臂由另一控制页持有；任何页面仍可紧急卸力")
        if self.estop_latched or self.emergency_event.is_set():
            raise SafetyError("紧急卸力已锁存")

    def arm(self, confirm=False, client_id=""):
        with self.lock:
            if confirm is not True:
                raise SafetyError("启用动作需要明确确认")
            owner = self._client(client_id)
            if self.estop_latched or self.emergency_event.is_set():
                raise SafetyError("请先检查并解除紧急卸力锁存")
            if self._thread is not None and not self._thread.is_alive():
                raise SafetyError("后台控制循环未运行，禁止使能；请重启本机服务")
            if self.armed:
                self._require_owner(owner)
                return self.status()
            self._read_calibration()
            snapshot = self._observe()
            if not self.limits["ready"]:
                raise SafetyError(self.limits["reason"])
            if any(motor["torque_enabled"] != 0 for motor in snapshot["motors"]):
                raise SafetyError("检测到已有力矩；请先明确点击卸力，支撑机械臂后再启用")
            current = [motor["raw"] for motor in snapshot["motors"]]
            self._validate_target(current)
            # Preserve paused replay, but no stale active trajectory can survive arming.
            self._active_segment = None
            self._queue.clear()
            try:
                if self.emergency_event.is_set():
                    raise SafetyError("紧急卸力请求已到达")
                self.bus.write_positions(dict(zip(self.ids, current)))
                # SYNC_WRITE has no ACK: verify all goal RAM registers before
                # torque-on so a lost write cannot activate an old destination.
                for motor_id, position in zip(self.ids, current):
                    if self.emergency_event.is_set():
                        raise SafetyError("紧急卸力请求已到达")
                    if self.bus.read_u16(motor_id, 42) != position:
                        raise SerialError(f"ID {motor_id} 未确认当前位置目标，禁止使能力矩")
                if self.emergency_event.is_set():
                    raise SafetyError("紧急卸力请求已到达")
                self.owns_torque = True
                self.bus.set_torque(True, self.ids)
                if any(self.bus.read_u8(motor_id, 40) != 1 for motor_id in self.ids):
                    raise SerialError("并非六个舵机都确认使能")
                if self.emergency_event.is_set():
                    raise SafetyError("紧急卸力请求已到达")
            except Exception as exc:
                self._fault(f"启用失败：{exc}")
                raise
            now = self.clock()
            self.owner = owner
            self.armed = True
            self.mode = "armed"
            self.error = ""
            self.last_unload_verified = None
            self.last_unload_error = ""
            self._last_heartbeat = now
            self._last_step = now
            self._last_send = now
            self._last_sent = tuple(current)
            self._arm_fingerprint = hardware_fingerprint(snapshot)
            for motor in self.snapshot["motors"]:
                motor["torque_enabled"] = 1
            return self.status()

    def heartbeat(self, client_id):
        with self.lock:
            self._require_owner(client_id)
            self._last_heartbeat = self.clock()
            return {"accepted": True}

    def _fault(self, reason):
        self.emergency_event.set()
        self.estop_latched = True
        self.error = reason
        self._clear_motion()
        self._release()
        # Torque is already off before any recording file IO.
        self._save_pending_follow("紧急停止前保存跟随录制")
        self.mode = "fault"

    def estop(self, reason="操作员紧急卸力"):
        # Signal before waiting for the runtime/serial locks; queued goals are fenced.
        self.emergency_event.set()
        with self.lock:
            self._fault(reason)
            return self.status()

    def reset_estop(self):
        with self.lock:
            if self.armed:
                raise SafetyError("仍处于动作使能状态")
            if self.connected:
                snapshot = self._observe()
                if any(motor["torque_enabled"] != 0 for motor in snapshot["motors"]):
                    raise SafetyError("尚未确认全部卸力，不能解除锁存")
                if self.last_unload_verified is False:
                    self.last_unload_verified = None
                    self.last_unload_error = ""
                    self.owns_torque = False
            elif self.owns_torque:
                raise SafetyError("卸力尚未确认；请恢复连接并确认状态，或现场断电")
            self.emergency_event.clear()
            self.estop_latched = False
            self.error = ""
            self._clear_motion()
            self.mode = "observing" if self.connected else "disconnected"
            return self.status()

    def disarm(self):
        with self.lock:
            self._clear_motion()
            self._release()
            self._save_pending_follow("退出动作前保存跟随录制")
            self.mode = "fault" if self.estop_latched else ("observing" if self.connected else "disconnected")
            return self.status()

    def _validate_target(self, values):
        result = six_positions(values, integer=True)
        if not self.limits["ready"]:
            raise SafetyError(self.limits["reason"])
        for name, value, limit in zip(JOINT_NAMES, result, self.limits["joints"]):
            if not limit["min"] <= value <= limit["max"]:
                raise SafetyError(f"{name} 目标 {value} 超出软件范围 {limit['min']}..{limit['max']}")
        return result

    def _make_segment(self, start, target, minimum):
        return plan_segment(start, target, self.settings["max_velocity_deg_s"],
                            self.settings["max_acceleration_deg_s2"], minimum)

    def _begin_segment(self, target, minimum, *, start=None):
        if start is None:
            start = [motor["raw"] for motor in self.snapshot["motors"]]
        self._active_segment = self._make_segment(start, target, minimum)
        self._segment_started = self.clock()
        self.mode = "playing" if self._playback["active"] else "moving"

    def set_target(self, positions, client_id=""):
        with self.lock:
            self._require_owner(client_id)
            if self.teleop_follow:
                raise SafetyError("正在主从跟随；请先停止跟随再下发目标")
            # Validate the complete request before any serial IO.
            target = self._validate_target(positions)
            if self._active_segment or self._playback["active"] or self._playback["paused"]:
                raise SafetyError("已有动作或暂停的回放；请等待完成或停止并卸力")
            self._observe()
            self._validate_target(target)
            self._begin_segment(target, self.settings["soft_start_s"])
            return self.status()

    def configure_ai_key(self, value):
        if not isinstance(value, str) or not re.fullmatch(r"[!-~]{1,256}", value.strip()):
            raise ValueError("请输入有效的 DeepSeek API 密钥。")
        with self.lock:
            self._ai_key = value.strip()
        return {"configured": True}

    def _require_ai_idle(self, client_id):
        if not self.connected or self.bus is None:
            raise SafetyError("请先连接从臂，以便读取当前姿态。")
        if self.estop_latched or self.emergency_event.is_set():
            raise SafetyError("紧急卸力已锁存，请先检查现场。")
        if self.armed:
            self._require_owner(client_id)
        if (self.teleop_follow or self._active_segment or self._queue or self._recording
                or self._playback["active"] or self._playback["paused"]):
            raise SafetyError("请等当前动作完成，并结束跟随、录制或回放后再规划。")

    def _ai_pose(self, intent, presets, current):
        kind = intent.get("type")
        if kind == "preset" and set(intent) == {"type", "id"}:
            preset = next((row for row in presets if row["id"] == intent["id"]), None)
            if preset is not None:
                return self._validate_target(preset["raw"]), f"移动到「{preset['name']}」", []
        if kind == "joints":
            changes = joint_changes(intent, JOINT_NAMES)
            target = list(current)
            automatic_joints = []
            for index, name in enumerate(JOINT_NAMES):
                if name not in changes:
                    continue
                mode, degrees = changes[name]
                if mode == "relative":
                    target[index] += round(degrees * TICKS_PER_DEG)
                elif mode == "absolute":
                    target[index] = round(degrees * TICKS_PER_DEG)
                elif mode == "relative_auto":
                    limit = self.limits["joints"][index]
                    requested = current[index] + round(degrees * TICKS_PER_DEG)
                    target[index] = max(limit["min"], min(limit["max"], requested))
                    if target[index] == current[index]:
                        raise SafetyError(f"{name} 朝该方向已达到软件限位，请更换方向。")
                    automatic_joints.append(name)
                else:
                    limit = self.limits["joints"][index]
                    target[index] = limit["max" if mode == "open" else "min"]
            label = "调整关节姿态"
            if changes == {"gripper": ("open", None)}:
                label = "张开夹爪"
            elif changes == {"gripper": ("close", None)}:
                label = "合拢夹爪"
            return self._validate_target(target), label, automatic_joints
        raise ValueError("这条指令还无法生成目标。可指定已有预设、夹爪开合，或给出关节及编码器增减方向。")

    def plan_ai_pose(self, command, client_id):
        client_id = self._client(client_id)
        if not isinstance(command, str) or not 1 <= len(command.strip()) <= MAX_COMMAND_LENGTH:
            raise ValueError(f"请输入 1～{MAX_COMMAND_LENGTH} 字的目标姿态。")
        if not self._ai_request_lock.acquire(blocking=False):
            raise SafetyError("正在生成动作，请等待当前请求完成。")
        try:
            with self.lock:
                self._ai_plan = None
                key = self._ai_key
                if not key:
                    raise ValueError("请先在 AI 控制区设置 DeepSeek API 密钥。")
                self._require_ai_idle(client_id)
                bus = self.bus
                snapshot = self._observe()
                fingerprint = hardware_fingerprint(snapshot)
                current = self._validate_target([motor["raw"] for motor in snapshot["motors"]])
                presets = [row for row in self.list_presets()
                           if row["id"] not in ("builtin_grip_open", "builtin_grip_close")]
                context = {
                    "joints": [
                        {
                            "name": limit["name"], "encoder_deg": round(raw / TICKS_PER_DEG, 2),
                            "min_deg": round(limit["min"] / TICKS_PER_DEG, 2),
                            "max_deg": round(limit["max"] / TICKS_PER_DEG, 2),
                        }
                        for raw, limit in zip(current, self.limits["joints"])
                    ],
                    "presets": [{"id": row["id"], "name": row["name"]} for row in presets],
                }
            # External inference must not hold the serial lock or delay emergency release.
            intent = deepseek_intent(key, command.strip(), context)
            with self.lock:
                self._require_ai_idle(client_id)
                if self.bus is not bus:
                    raise SafetyError("从臂连接已变化，请重新生成动作。")
                snapshot = self._observe()
                fresh = self._validate_target([motor["raw"] for motor in snapshot["motors"]])
                if hardware_fingerprint(snapshot) != fingerprint or any(
                    abs(a - b) > TICKS_PER_DEG for a, b in zip(current, fresh)
                ):
                    raise SafetyError("从臂状态已变化，请重新生成动作。")
                allowed_ids = {row["id"] for row in presets}
                live_presets = [row for row in self.list_presets() if row["id"] in allowed_ids]
                target, label, automatic = self._ai_pose(intent, live_presets, fresh)
                if target == fresh:
                    raise ValueError("从臂已经处于目标姿态。")
                plan_id = secrets.token_urlsafe(24)
                self._ai_plan = {
                    "id": plan_id, "client_id": client_id, "bus": bus, "fingerprint": fingerprint,
                    "start": fresh, "target": target,
                }
                return {"id": plan_id, "label": label, "start": fresh, "target": target,
                        "automatic_joints": automatic}
        finally:
            self._ai_request_lock.release()

    def execute_ai_pose(self, plan_id, client_id):
        with self.lock:
            self._require_owner(client_id)
            self._require_ai_idle(client_id)
            plan = self._ai_plan
            if (not plan or plan["id"] != plan_id or plan["client_id"] != client_id
                    or plan["bus"] is not self.bus):
                raise SafetyError("这张动作按钮已失效，请重新生成。")
            snapshot = self._observe()
            current = self._validate_target([motor["raw"] for motor in snapshot["motors"]])
            if hardware_fingerprint(snapshot) != plan["fingerprint"] or any(
                abs(a - b) > TICKS_PER_DEG for a, b in zip(plan["start"], current)
            ):
                self._ai_plan = None
                raise SafetyError("从臂已离开规划起点，请重新生成动作。")
            positions = [goal if goal != start else now
                         for start, goal, now in zip(plan["start"], plan["target"], current)]
            target = self._validate_target(positions)
            self._begin_segment(target, self.settings["soft_start_s"], start=current)
            self._ai_plan = None
            return {"accepted": True}

    def jog(self, joint, delta_deg, client_id=""):
        with self.lock:
            self._require_owner(client_id)
            if self.teleop_follow:
                raise SafetyError("正在主从跟随；请先停止跟随再点动")
            if isinstance(joint, bool) or not isinstance(joint, int) or not 0 <= joint < 6:
                raise ValueError("关节序号应为 0..5")
            delta = finite_number(delta_deg, "点动角度", -2, 2)
            if delta == 0:
                raise ValueError("点动角度不能为 0")
            if self._active_segment or self._playback["active"] or self._playback["paused"]:
                raise SafetyError("已有动作，请等待完成或停止并卸力")
            self._observe()
            target = [motor["raw"] for motor in self.snapshot["motors"]]
            target[joint] += round(delta * TICKS_PER_DEG)
            self._validate_target(target)
            self._begin_segment(target, self.settings["soft_start_s"])
            return self.status()

    def export_snapshot(self):
        with self.lock:
            if self.armed:
                raise SafetyError("请先停止并卸力，再导出基准快照")
            snapshot = self._observe()
            self.snapshots_dir.mkdir(parents=True, exist_ok=True)
            path = self.snapshots_dir / ("snapshot_" + datetime.now().strftime("%Y%m%d_%H%M%S_") + uuid.uuid4().hex[:8] + ".json")
            save_snapshot(snapshot, path)
            return {"path": str(path), "name": path.name, "snapshot": snapshot}

    def _append_recording(self, now):
        if not self._recording or not self.snapshot:
            return
        record = self._recording
        if hardware_fingerprint(self.snapshot) != record["hardware_fingerprint"]:
            self._save_recording("基准参数发生变化，录制已停止")
            return
        elapsed = max(0.0, now - record["_started"])
        if record["frames"] and elapsed <= record["frames"][-1]["t"]:
            return
        record["frames"].append({"t": round(elapsed, 6), "raw": [motor["raw"] for motor in self.snapshot["motors"]]})
        if len(record["frames"]) >= MAX_RECORDING_FRAMES or elapsed >= MAX_RECORDING_SECONDS:
            self._save_recording("达到单次录制上限")

    @staticmethod
    def _recording_name(value):
        if not isinstance(value, str):
            raise ValueError("动作名称必须是字符串")
        name = value.strip()
        if not 1 <= len(name) <= 80:
            raise ValueError("动作名称需为 1..80 个字符")
        if any(ord(char) < 32 or ord(char) == 127 for char in name):
            raise ValueError("动作名称不能包含控制字符")
        return name

    def start_recording(self, name, follow=False):
        with self.lock:
            if self._recording:
                raise SafetyError("已经在录制")
            if self.teleop_follow and not follow:
                raise SafetyError("正在主从跟随；请使用边跟边录或先停止跟随")
            if follow and not self.teleop_follow:
                raise SafetyError("边跟边录需要先开启主从跟随")
            if self._playback["active"] or self._playback["paused"]:
                raise SafetyError("请先结束回放再录制")
            recording_name = self._recording_name(name)
            snapshot = self._observe()
            now = self.clock()
            self._recording = {
                "schema": RECORDING_SCHEMA, "id": uuid.uuid4().hex,
                "name": recording_name, "created_at": datetime.now(timezone.utc).isoformat(),
                "joint_names": list(JOINT_NAMES), "ids": list(self.ids), "units": "encoder_raw",
                "hardware_fingerprint": hardware_fingerprint(snapshot),
                "hardware": {"port": self.port, "motors": [{k: m[k] for k in ("name", "id", "model", "homing_offset", "homing_offset_raw", "min_angle_limit", "max_angle_limit", "operating_mode")} for m in snapshot["motors"]]},
                "frames": [], "_started": now,
            }
            self._teleop_recording = bool(follow)
            self._append_recording(now)
            return self.status()

    def _save_recording(self, note=""):
        record = self._recording
        if record is None:
            raise SafetyError("当前没有录制")
        payload = {key: value for key, value in record.items() if not key.startswith("_")}
        payload["note"] = note
        payload["duration_s"] = payload["frames"][-1]["t"] if payload["frames"] else 0
        self.recordings_dir.mkdir(parents=True, exist_ok=True)
        path = self.recordings_dir / (payload["id"] + ".json")
        with path.open("x", encoding="utf-8", newline="\n") as handle:
            json.dump(payload, handle, ensure_ascii=False, allow_nan=False, indent=2)
            handle.write("\n")
        self._recording = None
        self._teleop_recording = False
        return {"recording_id": payload["id"], "name": payload["name"], "path": str(path), "samples": len(payload["frames"])}

    def stop_recording(self):
        with self.lock:
            if self._recording is None:
                raise SafetyError("当前没有录制")
            self._observe()
            self._append_recording(self.clock())
            if self._recording is None:
                return {"saved": True, "message": "录制已达到上限并保存"}
            return self._save_recording()

    def _record_path(self, recording_id):
        if not isinstance(recording_id, str) or not re.fullmatch(r"[0-9a-f]{32}", recording_id):
            raise ValueError("无效动作 ID")
        path = self.recordings_dir / (recording_id + ".json")
        if path.is_symlink() or path.resolve().parent != self.recordings_dir.resolve():
            raise ValueError("无效动作文件位置")
        return path

    def get_recording(self, recording_id):
        path = self._record_path(recording_id)
        if path.is_symlink() or not path.is_file():
            raise ValueError("没有这个动作文件")
        if path.stat().st_size > 4 * 1024 * 1024:
            raise ValueError("动作文件超过 4 MiB")
        with path.open("r", encoding="utf-8-sig") as handle:
            payload = json.load(handle)
        if not isinstance(payload, dict) or payload.get("schema") != RECORDING_SCHEMA or payload.get("id") != recording_id:
            raise ValueError("动作格式或 ID 不匹配")
        return payload

    def list_recordings(self):
        rows = []
        if self.recordings_dir.is_dir():
            for path in sorted(self.recordings_dir.glob("*.json"), reverse=True):
                try:
                    item = self.get_recording(path.stem)
                    rows.append({"id": item["id"], "name": item.get("name", path.stem),
                                 "created_at": item.get("created_at", ""),
                                 "samples": len(item.get("frames", [])),
                                 "duration_s": item.get("duration_s", 0)})
                except (ValueError, OSError, TypeError):
                    continue
        return rows

    def rename_recording(self, recording_id, name):
        with self.lock:
            path = self._record_path(recording_id)
            if path.is_symlink():
                raise ValueError("无效动作文件位置")
            payload = self.get_recording(recording_id)
            payload["name"] = self._recording_name(name)
            payload["renamed_at"] = datetime.now(timezone.utc).isoformat()
            encoded = json.dumps(payload, ensure_ascii=False, allow_nan=False, indent=2) + "\n"
            temporary = path.with_name(path.name + ".tmp")
            try:
                with temporary.open("w", encoding="utf-8", newline="\n") as handle:
                    handle.write(encoded)
                    handle.flush()
                    os.fsync(handle.fileno())
                os.replace(temporary, path)
            finally:
                if temporary.exists():
                    try:
                        temporary.unlink()
                    except OSError:
                        pass
            return {"recording_id": recording_id, "name": payload["name"],
                    "recordings": self.list_recordings()}

    def delete_recording(self, recording_id):
        with self.lock:
            path = self._record_path(recording_id)
            if path.is_symlink() or not path.is_file():
                raise ValueError("没有这个动作文件")
            if path.resolve().parent != self.recordings_dir.resolve():
                raise ValueError("无效动作文件位置")
            if self._playback.get("active") and self._playback.get("recording_id") == recording_id:
                raise SafetyError("该动作正在回放；请先停止")
            if self._recording and self._recording.get("id") == recording_id:
                raise SafetyError("该动作正在录制")
            path.unlink()
            return {"deleted": recording_id, "recordings": self.list_recordings()}

    def _replay_targets(self, payload):
        if payload.get("joint_names") != list(JOINT_NAMES) or payload.get("ids") != list(self.ids) or payload.get("units") != "encoder_raw":
            raise SafetyError("动作的关节、ID 或单位不匹配")
        frames = payload.get("frames")
        if not isinstance(frames, list) or not 2 <= len(frames) <= MAX_RECORDING_FRAMES:
            raise ValueError("回放动作需要至少两帧，且不超过录制上限")
        previous_t = -1.0
        result = []
        for index, frame in enumerate(frames):
            if not isinstance(frame, dict):
                raise ValueError("动作帧必须为对象")
            stamp = finite_number(frame.get("t"), "动作时间", 0, MAX_RECORDING_SECONDS + 1)
            if stamp <= previous_t:
                raise ValueError("动作时间必须严格递增")
            values = self._validate_target(frame.get("raw"))
            minimum = self.settings["soft_start_s"] if index == 0 else max(self.settings["min_segment_s"], stamp - previous_t)
            result.append((values, minimum))
            previous_t = stamp
        return result

    def play(self, recording_id, client_id=""):
        with self.lock:
            self._require_owner(client_id)
            if self.teleop_follow:
                raise SafetyError("正在主从跟随；请先停止跟随再回放")
            if self._active_segment or self._playback["active"] or self._playback["paused"] or self._recording:
                raise SafetyError("请先结束当前动作或录制")
            payload = self.get_recording(recording_id)
            targets = self._replay_targets(payload)  # Validate every frame before IO/motion.
            snapshot = self._observe()
            if payload.get("hardware_fingerprint") != hardware_fingerprint(snapshot):
                raise SafetyError("动作与当前端口／舵机零偏／限位／模式不匹配；请重新确认并录制")
            # Revalidate after fresh hardware limits before scheduling even the first point.
            targets = self._replay_targets(payload)
            self._playback = {"active": True, "paused": False, "index": 0, "total": len(targets),
                              "recording_id": recording_id, "kind": "recording"}
            self._queue = deque(targets[1:])
            self._begin_segment(*targets[0])
            return self.status()

    def _preset_raw(self, preset_id):
        for builtin_id, _name, raw in BUILTIN_PRESETS:
            if builtin_id == preset_id:
                return self._builtin_preset_raw(builtin_id, raw)
        for row in self._presets:
            if row["id"] == preset_id:
                return list(row["raw"])
        raise ValueError("没有这个预设")

    def run_trajectory(self, waypoints, client_id="", segment_seconds=None):
        """Schedule a short validated waypoint sequence through the safe queue.

        Every point is checked against the same soft limits and discrete-step
        budget as single targets; the first segment keeps the >=3s soft start.
        """
        with self.lock:
            self._require_owner(client_id)
            if self.teleop_follow:
                raise SafetyError("正在主从跟随；请先停止跟随再下发轨迹")
            if self._active_segment or self._playback["active"] or self._playback["paused"] or self._recording:
                raise SafetyError("已有动作、回放或录制；请先结束")
            if not isinstance(waypoints, list) or not 2 <= len(waypoints) <= MAX_TRAJECTORY_POINTS:
                raise ValueError(f"轨迹需要 2..{MAX_TRAJECTORY_POINTS} 个关键点")
            seconds = None
            if segment_seconds is not None:
                if not isinstance(segment_seconds, list) or len(segment_seconds) != len(waypoints) - 1:
                    raise ValueError("分段时长数量必须等于关键点数量减一")
                seconds = [finite_number(value, "分段时长", 0.0, 60.0) for value in segment_seconds]
            targets = [self._validate_target(point) for point in waypoints]
            self._observe()
            targets = [self._validate_target(point) for point in waypoints]
            queue = []
            for index, target in enumerate(targets[1:], start=1):
                requested = seconds[index - 1] if seconds else 0.0
                minimum = max(self.settings["min_segment_s"], requested)
                queue.append((target, minimum))
            self._playback = {"active": True, "paused": False, "index": 0,
                              "total": len(targets), "recording_id": "", "kind": "trajectory"}
            self._queue = deque(queue)
            self._begin_segment(targets[0], self.settings["soft_start_s"])
            return self.status()

    def _product_payloads(self, actions):
        payloads = {}
        for action in actions:
            if action["type"] != "recording":
                continue
            ident = action["id"]
            if ident not in payloads:
                payloads[ident] = self.get_recording(ident)
        return payloads

    def run_product(self, actions, loops=1, client_id=""):
        """Run saved recordings and/or presets as one looped work order."""
        with self.lock:
            self._require_owner(client_id)
            if self.teleop_follow:
                raise SafetyError("正在主从跟随；请先停止跟随再执行工单")
            if self._active_segment or self._playback["active"] or self._playback["paused"] or self._recording:
                raise SafetyError("已有动作、回放或录制；请先结束")
            if not isinstance(actions, list) or not 1 <= len(actions) <= MAX_PRODUCT_ACTIONS:
                raise ValueError(f"工单需要 1..{MAX_PRODUCT_ACTIONS} 个动作段")
            normalized = []
            for action in actions:
                if not isinstance(action, dict):
                    raise ValueError("工单动作段必须为对象")
                kind = action.get("type")
                ident = action.get("id")
                if kind not in ("recording", "preset"):
                    raise ValueError("动作段类型只能是 recording 或 preset")
                if not isinstance(ident, str) or not ident:
                    raise ValueError("动作段缺少有效 ID")
                normalized.append({"type": kind, "id": ident})
            if isinstance(loops, bool) or not isinstance(loops, int) or not 1 <= loops <= MAX_PRODUCT_LOOPS:
                raise ValueError(f"循环次数应为 1..{MAX_PRODUCT_LOOPS}")
            payloads = self._product_payloads(normalized)
            # Validate all saved frames before any serial IO.
            for payload in payloads.values():
                self._replay_targets(payload)
            for action in normalized:
                if action["type"] == "preset":
                    self._validate_target(self._preset_raw(action["id"]))
            self._observe()
            for payload in payloads.values():
                if payload.get("hardware_fingerprint") != hardware_fingerprint(self.snapshot):
                    raise SafetyError("工单中的动作与当前端口／舵机零偏／限位／模式不匹配")
            segments = []
            soft_limit_hit = False
            for loop in range(loops):
                for action_index, action in enumerate(normalized):
                    if action["type"] == "recording":
                        targets = self._replay_targets(payloads[action["id"]])
                        for frame_index, (raw, minimum) in enumerate(targets):
                            if not segments:
                                minimum = self.settings["soft_start_s"]
                            segments.append((raw, minimum))
                    else:
                        raw = self._validate_target(self._preset_raw(action["id"]))
                        minimum = self.settings["soft_start_s"] if not segments else self.settings["min_segment_s"]
                        segments.append((raw, minimum))
                    if len(segments) > MAX_PRODUCT_SEGMENTS:
                        raise ValueError("工单动作段超过安全上限，请减少动作或循环次数")
            soft_limit_hit = any(
                value <= limit["min"] or value >= limit["max"]
                for raw, _minimum in segments
                for value, limit in zip(raw, self.limits["joints"])
            )
            self._playback = {"active": True, "paused": False, "index": 0,
                              "total": len(segments), "recording_id": "", "kind": "product"}
            self._queue = deque(segments[1:])
            self._begin_segment(segments[0][0], segments[0][1])
            self._product = {
                "active": True, "actions": copy.deepcopy(normalized), "loops": loops,
                "segments": len(segments), "remaining": len(segments) - 1,
                "started": self.clock(), "max_error_deg": 0.0,
                "soft_limit_hit": soft_limit_hit,
            }
            self.last_product_summary = None
            return self.status()

    def _track_product_error(self):
        product = self._product
        if not product or not product.get("active") or self._last_sent is None or not self.snapshot:
            return
        errors = [abs(motor["raw"] - target) for motor, target in zip(self.snapshot["motors"], self._last_sent)]
        if errors:
            product["max_error_deg"] = max(product["max_error_deg"], max(errors) / TICKS_PER_DEG)
        product["remaining"] = len(self._queue) + (1 if self._active_segment is not None else 0)

    def _finish_product(self, aborted=False):
        product = self._product
        if not product or not product.get("active"):
            return None
        elapsed = max(0.0, self.clock() - product["started"])
        summary = {
            "duration_s": round(elapsed, 2),
            "segments": int(product["segments"]),
            "max_tracking_error_deg": round(float(product["max_error_deg"]), 2),
            "soft_limit_hit": bool(product["soft_limit_hit"]),
            "loops": int(product["loops"]),
            "action_count": len(product["actions"]),
            "aborted": bool(aborted),
            "finished_at": datetime.now(timezone.utc).isoformat(),
        }
        self.last_product_summary = summary
        product["active"] = False
        return summary

    def pause(self):
        with self.lock:
            if not self._playback["active"] or self._active_segment is None:
                raise SafetyError("没有正在回放的动作")
            if self._playback.get("kind") not in (None, "recording"):
                raise SafetyError("工单或工位轨迹只能停止，不支持暂停")
            pending = [(tuple(round(v) for v in self._active_segment.target), self.settings["soft_start_s"])] + list(self._queue)
            self._active_segment = None
            self._queue.clear()
            self._paused_targets = pending
            self._playback["active"] = False
            self._playback["paused"] = True
            self._release()
            self.mode = "paused_released"
            return self.status()

    def resume(self, client_id=""):
        with self.lock:
            self._require_owner(client_id)
            if self.teleop_follow:
                raise SafetyError("正在主从跟随；请先停止跟随再继续回放")
            if not self._playback["paused"] or not self._paused_targets:
                raise SafetyError("没有暂停的回放")
            if self._playback.get("kind") not in (None, "recording"):
                raise SafetyError("工单或工位轨迹不能继续，只能重新执行")
            payload = self.get_recording(self._playback["recording_id"])
            snapshot = self._observe()
            if payload.get("hardware_fingerprint") != hardware_fingerprint(snapshot):
                raise SafetyError("暂停期间基准参数发生变化，禁止继续")
            for target, _duration in self._paused_targets:
                self._validate_target(list(target))
            first = self._paused_targets[0][0]
            self._queue = deque(self._paused_targets[1:])
            self._paused_targets = []
            self._playback["active"] = True
            self._playback["paused"] = False
            self._begin_segment(first, self.settings["soft_start_s"])
            return self.status()

    def stop(self):
        return self.disarm()

    def _check_feedback(self):
        if hardware_fingerprint(self.snapshot) != self._arm_fingerprint:
            raise SafetyError("动作期间舵机基准发生变化")
        if not self.limits["ready"]:
            raise SafetyError(self.limits["reason"])
        if any(motor["torque_enabled"] != 1 for motor in self.snapshot["motors"]):
            raise SafetyError("动作期间检测到力矩状态异常")
        if self._last_sent:
            maximum_deg = self.settings["max_tracking_error_deg"]
            maximum = maximum_deg * TICKS_PER_DEG
            for label, motor, target in zip(("底座", "肩部", "肘部", "腕俯仰", "腕旋转", "夹爪"), self.snapshot["motors"], self._last_sent):
                error = abs(motor["raw"] - target)
                if error > maximum:
                    raise SafetyError(
                        f"位置跟踪误差超限：{label} "
                        f"{error / TICKS_PER_DEG:.1f}°（上限 {maximum_deg:g}°）。"
                        "请检查夹持物、负载或机械阻挡，勿提高限值继续运行。"
                    )

    def step(self, now=None):
        with self.lock:
            now = self.clock() if now is None else float(now)
            if not self.connected and not self.leader_connected:
                return
            try:
                if self.armed:
                    if self.emergency_event.is_set():
                        raise SafetyError("紧急卸力请求")
                    if now - self._last_heartbeat > self.settings["heartbeat_timeout_s"]:
                        raise SafetyError("控制页心跳超时，已停止并请求卸力")
                    if self._last_step is not None and now - self._last_step > self.settings["max_control_gap_s"]:
                        raise SafetyError("控制循环延迟超限，禁止追赶旧轨迹")
                    self._last_step = now
                if self.leader_connected:
                    self._poll_leader(now)
                if not self.connected:
                    return
                control_started = now if (not self.leader_connected or self.teleop_follow) else max(now, self.clock())
                if now - self._last_observe_attempt >= self.settings["record_interval_s"]:
                    self._observe(now)
                    self._append_recording(now)
                    self._track_product_error()
                if not self.armed:
                    return
                # Re-check time after serial IO; stale feedback never authorizes motion.
                live_now = max(now, self.clock())
                if live_now - self._last_heartbeat > self.settings["heartbeat_timeout_s"]:
                    raise SafetyError("串口查询后控制页心跳已超时")
                if live_now - self._last_feedback > self.settings["feedback_timeout_s"]:
                    raise SafetyError("有效位置反馈已超时")
                if live_now - control_started > self.settings["max_control_gap_s"]:
                    raise SafetyError("串口读回耗时超限")
                if self.teleop_follow:
                    self._step_teleop(live_now)
                    return
                if self._active_segment is None:
                    return
                segment = self._active_segment
                elapsed = live_now - self._segment_started
                values = tuple(int(round(v)) for v in segment.position_at(elapsed))
                self._validate_target(list(values))
                since_send = max(0.0, live_now - (self._last_send if self._last_send is not None else live_now))
                if self._last_sent is not None:
                    budget = self.settings["max_velocity_deg_s"] * TICKS_PER_DEG * since_send + 1.000001
                    if any(abs(v - old) > budget for v, old in zip(values, self._last_sent)):
                        raise SafetyError("离散目标步长超限")
                if self.emergency_event.is_set():
                    raise SafetyError("紧急卸力请求")
                self.bus.write_positions(dict(zip(self.ids, values)))
                self._last_sent = values
                self._last_send = live_now
                if elapsed >= segment.duration:
                    self._active_segment = None
                    if self._playback["active"]:
                        self._playback["index"] += 1
                    if self._queue:
                        target, minimum = self._queue.popleft()
                        self._begin_segment(target, minimum, start=values)
                    else:
                        self._playback["active"] = False
                        self.mode = "armed"
                        self._finish_product()
            except Exception as exc:
                if self.armed or self.owns_torque:
                    self._fault(str(exc))
                elif self.estop_latched:
                    # _observe already latched and attempted release; retain
                    # its cause and unload verification, never relabel as read-only.
                    self.mode = "fault"
                else:
                    self._last_observe_attempt = now
                    self.error = f"只读反馈失败：{exc}"
                    self.mode = "read_error"
                    # A dead OS handle cannot recover, unlike packet timeouts.
                    if isinstance(exc, SerialHandleLost):
                        bus, self.bus = self.bus, None
                        self.connected = False
                        self.snapshot = None
                        self._last_feedback = -math.inf
                        self._update_limits()
                        self.mode = "disconnected"
                        if bus is not None:
                            try:
                                bus.close()
                            except Exception:
                                pass
                    # Never issue torque writes to recover a purely read-only connection.
                    if self._recording:
                        self._save_recording(self.error)

    def _worker(self):
        period = 1.0 / self.settings["update_hz"]
        while not self.shutdown_event.wait(period):
            try:
                self.step()
            except Exception as exc:
                # For example, saving a recording can fail while handling an
                # earlier read error. Never silently lose the watchdog thread.
                with self.lock:
                    reason = f"后台执行异常：{exc}"
                    if self.armed or self.owns_torque:
                        self._fault(reason)
                    else:
                        self.emergency_event.set()
                        self.estop_latched = True
                        self._clear_motion()
                        self.error = reason
                        self.mode = "fault"

    def close(self):
        self.shutdown_event.set()
        # An owned motion session must not wait for another scheduled goal to stop.
        if self.armed or self.owns_torque:
            self.emergency_event.set()
        if self._thread and self._thread is not threading.current_thread():
            self._thread.join(timeout=2.0)
        self.disconnect()
        self.disconnect_leader()  # Close only; a leader bus never receives a write.


class ConsoleServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = False

    def __init__(self, runtime, port):
        self.runtime = runtime
        super().__init__(("127.0.0.1", port), Handler)


class Handler(BaseHTTPRequestHandler):
    server_version = "SO101Local/1.0"
    protocol_version = "HTTP/1.1"

    def setup(self):
        super().setup()
        self.connection.settimeout(15.0)

    def send_error(self, code, message=None, explain=None):
        self.close_connection = True
        super().send_error(code, message, explain)

    def _write_connection_headers(self):
        if self.close_connection:
            self.send_header("Connection", "close")
        elif self.request_version >= "HTTP/1.1":
            self.send_header("Connection", "keep-alive")
            self.send_header("Keep-Alive", "timeout=10")

    def _write_body(self, raw):
        if self.command == "HEAD":
            return
        try:
            self.wfile.write(raw)
        except (BrokenPipeError, ConnectionAbortedError, ConnectionResetError):
            self.close_connection = True

    def _send(self, payload, status=200):
        raw = json.dumps(payload, ensure_ascii=False, allow_nan=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(raw)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self._write_connection_headers()
        self.end_headers()
        self._write_body(raw)

    def _send_bytes(self, raw, content_type):
        self.send_response(200)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(raw)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self._write_connection_headers()
        self.end_headers()
        self._write_body(raw)

    def _serve_asset(self, path, *, public=False):
        try:
            raw, mime = static_resource(path)
        except FileNotFoundError:
            self._send({"ok": False, "error": "not found"}, 404)
            return
        except PermissionError as exc:
            self._send({"ok": False, "error": str(exc)}, 403)
            return
        if public and mime.startswith("text/html"):
            raw = raw.replace(b"<body>", b"<body data-public-view>", 1)
        self.send_response(200)
        self.send_header("Content-Type", mime)
        self.send_header("Content-Length", str(len(raw)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Content-Security-Policy", CONTENT_SECURITY_POLICY)
        if public:
            self.send_header("Permissions-Policy", "camera=(), microphone=()")
        self._write_connection_headers()
        self.end_headers()
        self._write_body(raw)

    def _same_origin(self, write=False):
        port = self.server.server_address[1]
        allowed_hosts = {f"127.0.0.1:{port}", f"localhost:{port}"}
        host = self.headers.get("Host", "")
        if host not in allowed_hosts:
            raise PermissionError("仅允许本机控制台地址")
        origin = self.headers.get("Origin")
        if origin is not None and origin != "http://" + host:
            raise PermissionError("拒绝跨站控制请求")
        if self.headers.get("Sec-Fetch-Site", "") not in ("", "none", "same-origin"):
            raise PermissionError("拒绝跨站请求")
        if write:
            token = self.headers.get("X-SO101-Token", "")
            if not hmac.compare_digest(token, self.server.runtime.csrf_token):
                raise PermissionError("控制页已失效，请刷新本机页面")

    def do_GET(self):
        try:
            self._same_origin()
            path = urlsplit(self.path).path
            runtime = self.server.runtime
            if path == "/api/status":
                self._send({"ok": True, "state": runtime.status(), "csrf_token": runtime.csrf_token})
            elif path == "/api/ports":
                ports = discover_ports()
                self._send({
                    "ok": True, "ports": ports,
                    "legacy_count": sum(1 for row in ports if row.get("legacy")),
                })
            elif path == "/api/recordings":
                self._send({"ok": True, "recordings": runtime.list_recordings()})
            elif path == "/api/cameras":
                self._send({"ok": True, **runtime.list_cameras()})
            elif path == "/api/camera/frame":
                frame, info = runtime.camera_frame()
                if frame is None:
                    self._send({"ok": True, "frame_ready": False, **(info or {})})
                else:
                    self._send_bytes(frame, "image/jpeg")
            elif re.fullmatch(r"/api/recordings/[0-9a-f]{32}", path):
                self._send({"ok": True, "recording": runtime.get_recording(path.rsplit("/", 1)[-1])})
            elif path == "/favicon.ico":
                self.send_response(204)
                self.send_header("Content-Length", "0")
                self.send_header("Cache-Control", "no-store")
                self.send_header("X-Content-Type-Options", "nosniff")
                self._write_connection_headers()
                self.end_headers()
            elif not path.startswith("/api/"):
                self._serve_asset(path)
            else:
                self._send({"ok": False, "error": "not found"}, 404)
        except PermissionError as exc:
            self._send({"ok": False, "error": str(exc)}, 403)
        except (OSError, ValueError, SerialError) as exc:
            self._send({"ok": False, "error": str(exc)}, 400)

    def do_POST(self):
        body_consumed = False
        try:
            self._same_origin(write=True)
            if self.headers.get("Transfer-Encoding"):
                raise ValueError("不支持分块请求正文")
            if self.headers.get("Content-Type", "").split(";", 1)[0].strip().lower() != "application/json":
                raise ValueError("请求需使用 application/json")
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 <= length <= MAX_BODY:
                raise ValueError("请求正文超过限制")
            raw_body = self.rfile.read(length)
            if len(raw_body) != length:
                raise ValueError("请求正文不完整")
            body_consumed = True
            body = json.loads(raw_body.decode("utf-8") or "{}")
            if not isinstance(body, dict):
                raise ValueError("请求正文必须为对象")
            path = urlsplit(self.path).path
            runtime = self.server.runtime
            routes = {
                "/api/connect": lambda: runtime.connect(body.get("port")),
                "/api/disconnect": runtime.disconnect,
                "/api/snapshot": runtime.export_snapshot,
                "/api/arm": lambda: runtime.arm(body.get("confirm", False), body.get("client_id", "")),
                "/api/disarm": runtime.disarm,
                "/api/estop": runtime.estop,
                "/api/reset-estop": runtime.reset_estop,
                "/api/heartbeat": lambda: runtime.heartbeat(body.get("client_id", "")),
                "/api/target": lambda: runtime.set_target(body.get("positions"), body.get("client_id", "")),
                "/api/ai/key": lambda: runtime.configure_ai_key(body.get("key")),
                "/api/ai/plan": lambda: runtime.plan_ai_pose(body.get("command"), body.get("client_id", "")),
                "/api/ai/execute": lambda: runtime.execute_ai_pose(body.get("plan_id"), body.get("client_id", "")),
                "/api/jog": lambda: runtime.jog(body.get("joint"), body.get("delta_deg"), body.get("client_id", "")),
                "/api/record/start": lambda: runtime.start_recording(body.get("name", "")),
                "/api/record/stop": runtime.stop_recording,
                "/api/play": lambda: runtime.play(body.get("recording_id", ""), body.get("client_id", "")),
                "/api/pause": runtime.pause,
                "/api/resume": lambda: runtime.resume(body.get("client_id", "")),
                "/api/stop": runtime.stop,
                "/api/leader/connect": lambda: runtime.connect_leader(body.get("port")),
                "/api/leader/disconnect": runtime.disconnect_leader,
                "/api/teleop/follow": lambda: runtime.set_teleop_follow(body.get("enabled"), body.get("client_id", "")),
                "/api/presets/save": lambda: runtime.save_preset(body.get("name", ""), body.get("positions")),
                "/api/presets/delete": lambda: runtime.delete_preset(body.get("preset_id", "")),
                "/api/camera/config": lambda: runtime.configure_camera(
                    body.get("index"), body.get("mirror"), body.get("width"), body.get("height")),
                "/api/trajectory": lambda: runtime.run_trajectory(
                    body.get("waypoints"), body.get("client_id", ""), body.get("segment_seconds")),
                "/api/recordings/rename": lambda: runtime.rename_recording(
                    body.get("recording_id", ""), body.get("name", "")),
                "/api/recordings/delete": lambda: runtime.delete_recording(body.get("recording_id", "")),
                "/api/product/run": lambda: runtime.run_product(
                    body.get("actions"), body.get("loops", 1), body.get("client_id", "")),
                "/api/teleop/config": lambda: runtime.set_teleop_config(
                    body.get("deadband_raw"), body.get("smoothing")),
                "/api/teleop/record": lambda: runtime.start_follow_recording(body.get("name", "")),
            }
            action = routes.get(path)
            if action is None:
                self._send({"ok": False, "error": "not found"}, 404)
                return
            result = action()
            payload = {"ok": True, "result": result, "state": runtime.status()}
            # Convenient top-level fields for downloads/snapshot labels.
            if isinstance(result, dict):
                for key in ("path", "name", "recording_id", "samples"):
                    if key in result:
                        payload[key] = result[key]
            self._send(payload)
        except PermissionError as exc:
            if not body_consumed:
                self.close_connection = True
            self._send({"ok": False, "error": str(exc)}, 403)
        except (SafetyError, SerialError) as exc:
            if not body_consumed:
                self.close_connection = True
            self._send({"ok": False, "error": str(exc)}, 409)
        except (ValueError, OSError, TypeError) as exc:
            if not body_consumed:
                self.close_connection = True
            self._send({"ok": False, "error": str(exc)}, 400)

    def do_OPTIONS(self):
        self.close_connection = True
        self._send({"ok": False, "error": "不接受跨站预检"}, 403)

    def log_message(self, fmt, *args):
        # No credentials, calibration body or hardware dumps are written to logs.
        print("[%s] %s" % (time.strftime("%H:%M:%S"), fmt % args))


def make_server(runtime, port=0):
    if isinstance(port, bool) or not isinstance(port, int) or not 0 <= port <= 65535:
        raise ValueError("HTTP 端口无效")
    return ConsoleServer(runtime, port)


class PublicViewHandler(Handler):
    """Serve original workbench assets without constructing a hardware runtime."""

    assets = re.compile(
        r"/(?:|index\.html|app\.js|style\.css|static/(?:so101_viewer\.js|"
        r"vendor/[\w.-]+\.js|meshes/[\w.-]+\.stl))", re.ASCII
    )

    def do_GET(self):
        path = urlsplit(self.path).path
        if not self.assets.fullmatch(path):
            self._send({"ok": False, "error": "公开入口仅提供数字孪生界面。"}, 404)
            return
        self._serve_asset(path, public=True)

    do_HEAD = do_GET

    def do_POST(self):
        self.close_connection = True
        self._send({"ok": False, "error": "请通过本机控制台操作设备。"}, 405)


def serve_public_view(port):
    with ThreadingHTTPServer(("127.0.0.1", port), PublicViewHandler) as server:
        print(f"SO-101 公开浏览入口：http://127.0.0.1:{server.server_port}", flush=True)
        try:
            server.serve_forever(poll_interval=0.2)
        except KeyboardInterrupt:
            pass
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description="SO-101 Windows 单臂本机控制台")
    parser.add_argument("--config", default=str(ROOT / "config.yaml"))
    parser.add_argument("--open-browser", action="store_true")
    parser.add_argument("--public-view-port", type=int, help="在独立回环端口提供公开浏览页面")
    args = parser.parse_args(argv)
    if args.public_view_port is not None:
        if not 1 <= args.public_view_port <= 65535:
            parser.error("浏览端口必须为 1 到 65535")
        return serve_public_view(args.public_view_port)
    runtime = Runtime(args.config)
    port = int(runtime.config["runtime"].get("port", 8765))
    server = None
    try:
        server = make_server(runtime, port)
        url = f"http://127.0.0.1:{server.server_address[1]}"
        print(f"SO-101 单臂控制台：{url}")
        print("本机免登录；启动尚未连接机械臂。无校准文件可只读验机、导出和录制。")
        print("请保持此控制台窗口开启；关闭此窗口会导致网页端提示“服务通信中断”。")
        if args.open_browser:
            webbrowser.open(url)
        server.serve_forever(poll_interval=0.2)
    except KeyboardInterrupt:
        print("正在停止本地服务。")
    except OSError as exc:
        existing_url = f"http://127.0.0.1:{port}"
        if args.open_browser and port > 0:
            try:
                with urllib.request.urlopen(f"{existing_url}/api/status", timeout=1.5) as resp:
                    payload = json.loads(resp.read().decode("utf-8"))
                if isinstance(payload, dict) and payload.get("ok") is True:
                    print(f"本机控制台已在运行，直接为您打开网页：{existing_url}")
                    webbrowser.open(existing_url)
                    time.sleep(1.5)
                    return 0
            except Exception:
                pass
        print(f"无法启动本地服务（可能端口被占用）：{exc}")
        return 2
    finally:
        runtime.close()
        if server:
            server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
