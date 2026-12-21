"""Small SO-101 STS bus with an explicit read-only capability.

The packet construction and six motor names are extracted from the project's
mint_follower_demo/app.py. Transport, validation and lifecycle are rewritten:
opening/closing a bus never changes motor registers. No EEPROM write API exists.

Register source: Feetech's SMS_STS.h, blob
8422f7caab17527b49c05622688788c7ee160184:
https://github.com/ftservo/FTServo_Arduino/blob/main/src/SMS_STS.h
Offset sign magnitude bit 11 follows LeRobot's Feetech definition; present
position uses bit 15. The existing offset is reported, never applied twice.
https://github.com/huggingface/lerobot/blob/main/src/lerobot/motors/motors_bus.py
Encoder scale: https://docs.waveshare.com/ST3215_Servo (4096 counts/revolution).
"""

from __future__ import annotations

import copy
import hashlib
import json
import math
import os
from pathlib import Path
import re
import threading
import time
from datetime import datetime, timezone
from typing import Any, Iterable, Mapping


JOINT_NAMES = (
    "shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"
)
RESOLUTION = 4096
MODEL_STS3215 = 777
ADDR_MODEL = 3
ADDR_MIN_LIMIT = 9
ADDR_MAX_LIMIT = 11
ADDR_HOMING_OFFSET = 31
ADDR_OPERATING_MODE = 33
ADDR_TORQUE_ENABLE = 40
ADDR_GOAL_POSITION = 42
ADDR_PRESENT_POSITION = 56
INST_PING = 0x01
INST_READ = 0x02
INST_SYNC_WRITE = 0x83
BROADCAST_ID = 0xFE
MAX_READ_BYTES = 64
SNAPSHOT_SCHEMA = "so101.read_only_snapshot.v1"


class SerialError(RuntimeError):
    """Serial transport or device availability failure."""


class SerialHandleLost(SerialError):
    """The current transport handle cannot be used again."""


def _transport_error(exc: Exception, message: str) -> SerialError:
    # pyserial on Windows often embeds the OS error in a SerialException string.
    detail = str(exc).casefold()
    if (getattr(exc, "winerror", None) in (5, 6, 1167)
            or getattr(exc, "errno", None) in (6, 9, 19)
            or any(token in detail for token in (
                "permissionerror(13", "winerror 5", "winerror 6", "invalid handle",
                "invalid file descriptor", "拒绝访问", "句柄无效", "设备未连接",
            ))):
        return SerialHandleLost("串口连接已失效。请检查 USB 线、扩展坞和供电，重插后刷新串口并重新连接。")
    return SerialError(message)


class ProtocolError(SerialError):
    """A response was absent, incomplete or not a valid STS status packet."""


class NoServoResponse(ProtocolError):
    """The adapter is present but no servo responded to the request."""


class _ServoStatusError(ProtocolError):
    """Non-zero hardware status byte returned by a servo; not retried."""


class SafetyError(RuntimeError):
    """A requested operation is outside the configured capabilities."""


class ConfigError(ValueError):
    """Invalid client configuration or existing calibration file."""


def _integer(value: Any, label: str, low: int, high: int) -> int:
    if isinstance(value, bool) or not isinstance(value, int) or not low <= value <= high:
        raise ConfigError(f"{label} 必须是 {low}..{high} 的整数")
    return value


def _number(value: Any, label: str, low: float, high: float) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ConfigError(f"{label} 必须是有限数值")
    number = float(value)
    if not math.isfinite(number) or not low <= number <= high:
        raise ConfigError(f"{label} 必须在 {low}..{high} 范围内")
    return number


def _six_ids(values: Any, label: str) -> tuple[int, ...]:
    if not isinstance(values, (list, tuple)) or len(values) != len(JOINT_NAMES):
        raise ConfigError(f"{label} 必须按五关节和夹爪顺序给出 6 个 ID")
    result = tuple(_integer(value, "舵机 ID", 1, 253) for value in values)
    if len(set(result)) != len(result):
        raise ConfigError("六个舵机 ID 不能重复")
    return result


def expected_ids(config: Mapping[str, Any]) -> tuple[int, ...]:
    return _six_ids(config.get("serial", {}).get("expected_ids", [1, 2, 3, 4, 5, 6]),
                    "serial.expected_ids")


def expected_leader_ids(config: Mapping[str, Any]) -> tuple[int, ...]:
    """Leader bus IDs. The key is optional; an old config keeps 1..6."""
    return _six_ids(config.get("serial", {}).get("leader_expected_ids", [1, 2, 3, 4, 5, 6]),
                    "serial.leader_expected_ids")


def load_config(path: str | Path) -> dict[str, Any]:
    """Read a UTF-8 YAML file. A missing local calibration is explicitly valid."""
    try:
        import yaml
    except ImportError as exc:
        raise ConfigError("缺少 PyYAML；请先运行 setup_and_run.bat 安装依赖") from exc

    source = Path(path).expanduser().resolve()
    if source.stat().st_size > 1024 * 1024:
        raise ConfigError("配置文件超过 1 MiB")
    try:
        with source.open("r", encoding="utf-8-sig") as handle:
            payload = yaml.safe_load(handle)
    except yaml.YAMLError as exc:
        raise ConfigError(f"配置文件 YAML 格式无效：{exc}") from exc
    if not isinstance(payload, dict):
        raise ConfigError("config.yaml 顶层必须是对象")
    cfg = copy.deepcopy(payload)
    for key in ("serial", "calibration", "runtime", "motion"):
        if key not in cfg:
            cfg[key] = {}
        if not isinstance(cfg[key], dict):
            raise ConfigError(f"{key} 必须是对象")
    serial = cfg["serial"]
    serial.setdefault("backend", "pyserial")
    if serial["backend"] != "pyserial":
        raise ConfigError("此发布包仅支持 pyserial 后端")
    serial.setdefault("follower_port", "auto")
    serial.setdefault("follower_usb_serial", None)
    serial.setdefault("baudrate", 1000000)
    serial.setdefault("expected_ids", [1, 2, 3, 4, 5, 6])
    serial.setdefault("timeout_s", 0.12)
    serial.setdefault("write_timeout_s", 0.12)
    serial.setdefault("dtr", False)
    serial.setdefault("rts", False)
    # Optional 7.4V leader arm. Absent keys stay absent in old configs' meaning:
    # no leader port is configured, so a manual COM choice is required.
    serial.setdefault("leader_port", None)
    serial.setdefault("leader_usb_serial", None)
    serial.setdefault("leader_expected_ids", [1, 2, 3, 4, 5, 6])
    _integer(serial["baudrate"], "serial.baudrate", 9600, 1000000)
    _number(serial["timeout_s"], "serial.timeout_s", 0.01, 0.5)
    _number(serial["write_timeout_s"], "serial.write_timeout_s", 0.01, 0.5)
    expected_ids(cfg)
    for key in ("dtr", "rts"):
        if type(serial[key]) is not bool:
            raise ConfigError(f"serial.{key} 必须为 true 或 false")
    if not isinstance(serial["follower_port"], str):
        raise ConfigError("serial.follower_port 必须为 COM 号或 auto")
    if serial["follower_usb_serial"] is not None and not isinstance(serial["follower_usb_serial"], str):
        raise ConfigError("serial.follower_usb_serial 必须为字符串或 null")
    if serial["leader_port"] is not None:
        if not isinstance(serial["leader_port"], str):
            raise ConfigError("serial.leader_port 必须为明确的 COM 号或 null")
        if serial["leader_port"].strip().lower() == "auto":
            raise ConfigError("主臂不支持 auto：serial.leader_port 请填写明确 COM 号，或改用 leader_usb_serial")
        _com_name(serial["leader_port"])
    if serial["leader_usb_serial"] is not None and not isinstance(serial["leader_usb_serial"], str):
        raise ConfigError("serial.leader_usb_serial 必须为字符串或 null")
    expected_leader_ids(cfg)
    cfg["calibration"].setdefault("follower_file", None)
    cfg["calibration"].setdefault("policy", "existing_read_only")
    if cfg["calibration"]["policy"] != "existing_read_only":
        raise ConfigError("校准策略只能是 existing_read_only；此包没有校准写入功能")
    calibration_path = cfg["calibration"]["follower_file"]
    if calibration_path is not None and not isinstance(calibration_path, str):
        raise ConfigError("calibration.follower_file 必须是路径或 null")
    runtime = cfg["runtime"]
    runtime.setdefault("host", "127.0.0.1")
    runtime.setdefault("port", 8765)
    runtime.setdefault("auto_connect", False)
    runtime.setdefault("auto_reconnect", False)
    if runtime["host"] != "127.0.0.1":
        raise ConfigError("免密发布包仅允许监听 127.0.0.1")
    _integer(runtime["port"], "runtime.port", 1024, 65535)
    if runtime["auto_connect"] is not False or runtime["auto_reconnect"] is not False:
        raise ConfigError("此发布包不支持自动连接或自动恢复动作")
    cfg["_path"] = str(source)
    cfg["_root"] = str(source.parent)
    return cfg


def calibration_path(config: Mapping[str, Any]) -> Path | None:
    value = config.get("calibration", {}).get("follower_file")
    if value is None or value == "":
        return None
    if not isinstance(value, str):
        raise ConfigError("calibration.follower_file 必须是路径或 null")
    result = Path(os.path.expandvars(value)).expanduser()
    if not result.is_absolute():
        result = Path(config.get("_root", Path(__file__).resolve().parent)) / result
    return result.resolve()


def file_sha256(path: str | Path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def load_calibration(config: Mapping[str, Any]) -> dict[str, Any] | None:
    """Load a supplied calibration without writing or generating a fallback.

    None means no file, which is valid for read-only observation and recording.
    A readback snapshot is deliberately not accepted as a motion calibration.
    """
    source = calibration_path(config)
    if source is None:
        return None
    if not source.is_file():
        raise ConfigError(f"指定校准文件不存在：{source}；没有本地文件时请设 follower_file: null")
    if source.stat().st_size > 1024 * 1024:
        raise ConfigError("校准文件超过 1 MiB")
    with source.open("r", encoding="utf-8-sig") as handle:
        if source.suffix.lower() in (".yaml", ".yml"):
            try:
                import yaml
            except ImportError as exc:
                raise ConfigError("缺少 PyYAML；请先运行 setup_and_run.bat 安装依赖") from exc
            try:
                payload = yaml.safe_load(handle)
            except yaml.YAMLError as exc:
                raise ConfigError(f"校准文件 YAML 格式无效：{exc}") from exc
        else:
            payload = json.load(handle)
    if not isinstance(payload, dict) or payload.get("schema") == SNAPSHOT_SCHEMA:
        raise ConfigError("需提供六关节校准对象；只读快照不是经过确认的运动校准")
    ids = expected_ids(config)
    result: dict[str, Any] = {}
    for name, motor_id in zip(JOINT_NAMES, ids):
        row = payload.get(name)
        if not isinstance(row, dict):
            raise ConfigError(f"校准缺少关节 {name}")
        if _integer(row.get("id"), f"{name}.id", 1, 253) != motor_id:
            raise ConfigError(f"{name}.id 与 serial.expected_ids 不一致")
        low = _integer(row.get("range_min"), f"{name}.range_min", 0, 4095)
        high = _integer(row.get("range_max"), f"{name}.range_max", 0, 4095)
        if low >= high:
            raise ConfigError(f"{name} 的 range_min 必须小于 range_max")
        mode = _integer(row.get("drive_mode", 0), f"{name}.drive_mode", 0, 1)
        offset = _integer(row.get("homing_offset"), f"{name}.homing_offset", -2047, 2047)
        result[name] = {"id": motor_id, "drive_mode": mode, "homing_offset": offset,
                        "range_min": low, "range_max": high}
    return result


# Read-only list metadata below. It only labels and orders enumeration rows:
# no port is opened, probed or written, and no selection or safety rule reads it.
_USB_HINTS = (
    "USB", "VID:PID", "CH340", "CH341", "CH9102", "FTDI", "FT232",
    "CP210", "SILICON LABS", "UART", "WAVESHARE", "FEETECH",
)
_USB_DEVICE_PREFIXES = ("/dev/ttyUSB", "/dev/ttyACM", "/dev/cu.usb")
_VIRTUAL_HINTS = ("BLUETOOTH", "VIRTUAL")
_NA_DESCRIPTIONS = ("", "N/A", "NA")
_LEGACY_DEVICE = re.compile(r"/dev/ttyS\d+")
_PORT_TIER = {"usb": 0, "com": 1, "virtual": 2, "legacy": 3}


def _port_category(row: Mapping[str, Any]) -> str:
    """Classify one enumeration row: usb | com | virtual | legacy."""
    device = str(row.get("device") or "")
    description = str(row.get("description") or "")
    hwid = str(row.get("hwid") or "")
    vid = row.get("vid")
    pid = row.get("pid")
    upper = (description + "\n" + hwid).upper()
    legacy_path = bool(_LEGACY_DEVICE.fullmatch(device))
    if legacy_path and vid is None and pid is None and "USB" not in hwid.upper():
        return "legacy"
    bluetooth = "BLUETOOTH" in upper
    usb_feature = (
        vid is not None or pid is not None
        or any(hint in upper for hint in _USB_HINTS)
        or device.startswith(_USB_DEVICE_PREFIXES)
    )
    if usb_feature and not bluetooth and not legacy_path:
        return "usb"
    if (bluetooth or any(hint in upper for hint in _VIRTUAL_HINTS)
            or description.strip().upper() in _NA_DESCRIPTIONS):
        return "virtual"
    return "com"


def _natural_key(device: str) -> tuple[tuple[int, int, str], ...]:
    """Numeric-aware key: COM3 before COM10, /dev/ttyS0 before /dev/ttyS10."""
    parts: list[tuple[int, int, str]] = []
    for chunk in re.split(r"(\d+)", device):
        if not chunk:
            continue
        if chunk.isdigit():
            parts.append((0, int(chunk), ""))
        else:
            parts.append((1, 0, chunk.upper()))
    return tuple(parts)


def _port_sort_key(row: Mapping[str, Any]) -> tuple:
    """USB serial first, then ordinary COM, then virtual, then legacy ttyS."""
    device = str(row.get("device") or "")
    category = row.get("category") or _port_category(row)
    return (_PORT_TIER.get(category, 1), _natural_key(device), device)


def discover_ports() -> list[dict[str, Any]]:
    """List devices only; enumerating never opens or probes a port."""
    try:
        from serial.tools import list_ports
    except ImportError as exc:
        raise SerialError("缺少 pyserial；请先运行 setup_and_run.bat 安装依赖") from exc
    try:
        ports = list_ports.comports()
    except Exception as exc:
        raise SerialError(f"无法枚举串口：{exc}") from exc
    rows: list[dict[str, Any]] = []
    for item in ports:
        row = {
            "device": item.device, "description": item.description or "",
            "hwid": item.hwid or "", "vid": item.vid, "pid": item.pid,
            "serial_number": item.serial_number, "location": item.location,
        }
        category = _port_category(row)
        row["preferred"] = category == "usb"
        row["legacy"] = category == "legacy"
        row["category"] = category
        rows.append(row)
    return sorted(rows, key=_port_sort_key)


def _com_name(value: str) -> str:
    value = value.strip()
    if value.startswith("\\\\.\\"):
        value = value[4:]
    if not re.fullmatch(r"COM[1-9][0-9]*", value, flags=re.IGNORECASE):
        raise ConfigError("此 Windows 包请指定 COM3 / COM10 等端口；不接受 URL 或 Linux 路径")
    return value.upper()


def resolve_port(config: Mapping[str, Any], override: str | None = None) -> str:
    """An explicit COM is deliberate. Auto never probes arbitrary devices."""
    serial = config.get("serial", {})
    selected = override if override is not None else serial.get("follower_port", "auto")
    if not isinstance(selected, str):
        raise ConfigError("串口必须是 COM 名或 auto")
    if selected.strip().lower() != "auto":
        return _com_name(selected)
    candidates = [row for row in discover_ports() if re.fullmatch(r"COM[1-9][0-9]*", row["device"], re.I)]
    wanted = serial.get("follower_usb_serial")
    if wanted:
        candidates = [row for row in candidates if row.get("serial_number") == wanted]
    if not candidates:
        raise SerialError("没有匹配的 COM 口；请检查设备管理器、USB 驱动及连接")
    if len(candidates) != 1:
        names = ", ".join(row["device"] for row in candidates)
        raise SerialError(f"存在多个串口候选（{names}）；请明确选定 follower_port 或使用 --port")
    return _com_name(candidates[0]["device"])


def resolve_leader_port(config: Mapping[str, Any], override: str | None = None) -> str:
    """Resolve the leader COM. A leader port is never guessed by scanning.

    Only a standard COM name is accepted (Linux paths and URLs are refused).
    Without an explicit override, the port must come from serial.leader_port or
    from an exact serial.leader_usb_serial match; otherwise the operator has to
    choose the leader COM by hand.
    """
    serial = config.get("serial", {})
    selected: Any = override
    if selected is None or (isinstance(selected, str) and selected.strip().lower() in ("", "auto")):
        selected = serial.get("leader_port")
    if selected is None or (isinstance(selected, str) and not selected.strip()):
        wanted = serial.get("leader_usb_serial")
        if not wanted:
            raise ConfigError(
                "未配置主臂串口：请在页面手动选择主臂 COM，或在 config.yaml 填写 "
                "serial.leader_port / serial.leader_usb_serial；本包不会盲扫串口"
            )
        if not isinstance(wanted, str):
            raise ConfigError("serial.leader_usb_serial 必须为字符串或 null")
        candidates = [row for row in discover_ports()
                      if re.fullmatch(r"COM[1-9][0-9]*", row["device"], re.I)
                      and row.get("serial_number") == wanted]
        if not candidates:
            raise SerialError("没有匹配 leader_usb_serial 的 COM 口；请检查设备管理器、USB 驱动及连接")
        if len(candidates) != 1:
            names = ", ".join(row["device"] for row in candidates)
            raise SerialError(f"存在多个匹配 leader_usb_serial 的串口（{names}）；请明确选定 leader_port")
        return _com_name(candidates[0]["device"])
    if not isinstance(selected, str):
        raise ConfigError("主臂串口必须是 COM 名")
    return _com_name(selected)


def decode_sign_magnitude(value: int, sign_bit: int) -> int:
    mask = (1 << sign_bit) - 1
    return -(value & mask) if value & (1 << sign_bit) else value & mask


def _packet(motor_id: int, instruction: int, params: bytes = b"") -> bytes:
    tail = bytes((motor_id, len(params) + 2, instruction)) + params
    return b"\xff\xff" + tail + bytes(((~sum(tail)) & 0xFF,))


class STSBus:
    """One serialized STS transaction stream. Close/open have no motor writes.

    Only PING/READ are available on a read-only instance. The two narrow control
    methods write Torque_Enable (only 0/1) and Goal_Position in RAM, and cannot
    address EEPROM, calibration commands, ID, mode or the EEPROM lock register.
    SYNC_WRITE has no acknowledgement: callers must confirm by readback.
    """

    def __init__(self, transport: Any, motor_ids: Iterable[int] = (1, 2, 3, 4, 5, 6),
                 read_only: bool = True, timeout: float = 0.12, port: str = "") -> None:
        self.motor_ids = tuple(motor_ids)
        if not self.motor_ids or len(set(self.motor_ids)) != len(self.motor_ids):
            raise ConfigError("motor_ids 不能为空或重复")
        for value in self.motor_ids:
            _integer(value, "motor_id", 1, 253)
        if type(read_only) is not bool:
            raise ConfigError("read_only 必须是布尔值")
        self._read_only = read_only
        self.timeout = _number(timeout, "串口超时", 0.001, 0.5)
        self.transport = transport
        self.port = port or str(getattr(transport, "port", ""))
        self.lock = threading.RLock()
        self.closed = False

    @property
    def read_only(self) -> bool:
        return self._read_only

    def _id(self, motor_id: int) -> int:
        _integer(motor_id, "motor_id", 1, 253)
        if motor_id not in self.motor_ids:
            raise SafetyError(f"ID {motor_id} 不在配置的总线 ID 中")
        return motor_id

    def _ensure_open(self) -> None:
        if self.closed:
            raise SerialError("串口已经关闭")

    def _send(self, payload: bytes) -> None:
        self._ensure_open()
        try:
            count = self.transport.write(payload)
        except Exception as exc:
            raise _transport_error(exc, "无法向串口发送数据，请检查 USB 连接。") from exc
        if count != len(payload):
            raise SerialError(f"串口发生短写：{count}/{len(payload)}")

    def _read_exact(self, count: int, deadline: float) -> bytes:
        data = bytearray()
        while len(data) < count:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                if not data and count == 4:
                    raise NoServoResponse("USB 串口无舵机应答（0/4 字节）。请检查机械臂独立 DC 供电、排插开关和通信线；COM 口出现不代表舵机已通电。")
                raise ProtocolError(f"等待舵机响应超时，收到 {len(data)}/{count} 字节")
            try:
                if hasattr(self.transport, "timeout"):
                    self.transport.timeout = min(remaining, self.timeout)
                chunk = self.transport.read(count - len(data))
            except Exception as exc:
                raise _transport_error(exc, "无法从串口读取数据，请检查 USB 连接。") from exc
            if not isinstance(chunk, (bytes, bytearray)):
                raise ProtocolError("串口返回了非字节数据")
            if len(chunk) > count - len(data):
                raise ProtocolError("串口返回了超出请求长度的数据")
            if chunk:
                data.extend(chunk)
            else:
                time.sleep(min(0.001, max(0.0, remaining)))
        return bytes(data)

    def _query_once(self, motor_id: int, request: bytes, data_length: int) -> bytes:
        try:
            self.transport.reset_input_buffer()
        except Exception as exc:
            raise _transport_error(exc, "无法清理串口缓冲，请检查 USB 连接。") from exc
        self._send(request)
        deadline = time.monotonic() + self.timeout
        header = self._read_exact(4, deadline)
        if header[:2] != b"\xff\xff":
            raise ProtocolError("舵机响应帧头错误；本次读取已拒绝")
        if header[2] != motor_id:
            raise ProtocolError(f"响应 ID {header[2]} 与请求 ID {motor_id} 不一致")
        if header[3] != data_length + 2:
            raise ProtocolError(f"ID {motor_id} 响应 LEN 错误：{header[3]}")
        tail = self._read_exact(header[3], deadline)
        response = header + tail
        if response == request:
            raise ProtocolError("收到查询请求的回显，并非舵机状态响应")
        if ((sum(response[2:]) & 0xFF) != 0xFF):
            raise ProtocolError(f"ID {motor_id} 响应校验和错误")
        if tail[0] != 0:
            raise _ServoStatusError(f"ID {motor_id} 返回舵机错误码 0x{tail[0]:02X}")
        return tail[1:-1]

    def _query(self, motor_id: int, instruction: int, params: bytes, data_length: int) -> bytes:
        motor_id = self._id(motor_id)
        if instruction not in (INST_PING, INST_READ):
            raise SafetyError("查询接口仅允许 PING 和 READ")
        request = _packet(motor_id, instruction, params)
        with self.lock:
            self._ensure_open()
            # Idempotent read queries tolerate a single transient framing/timeout glitch
            # (e.g. passive USB hub micro-dropout); OS serial errors and servo status
            # error flags are never retried, and writes are never retried.
            for attempt in range(2):
                try:
                    return self._query_once(motor_id, request, data_length)
                except _ServoStatusError:
                    raise
                except ProtocolError:
                    if attempt == 1 or self.closed:
                        raise

    def ping(self, motor_id: int) -> None:
        self._query(motor_id, INST_PING, b"", 0)

    def read_bytes(self, motor_id: int, address: int, length: int) -> bytes:
        _integer(address, "读取地址", 0, 255)
        _integer(length, "读取长度", 1, MAX_READ_BYTES)
        if address + length > 256:
            raise ConfigError("读取范围超出控制表")
        return self._query(motor_id, INST_READ, bytes((address, length)), length)

    def read_u8(self, motor_id: int, address: int) -> int:
        return self.read_bytes(motor_id, address, 1)[0]

    def read_u16(self, motor_id: int, address: int) -> int:
        return int.from_bytes(self.read_bytes(motor_id, address, 2), "little")

    def read_present_positions(self, ids: Iterable[int] | None = None) -> dict[int, int]:
        selected = self.motor_ids if ids is None else tuple(ids)
        return {self._id(mid): decode_sign_magnitude(self.read_u16(mid, ADDR_PRESENT_POSITION), 15)
                for mid in selected}

    def _sync_ram(self, address: int, values: Mapping[int, bytes], size: int) -> None:
        if self._read_only:
            raise SafetyError("只读总线禁止所有寄存器写入，包括卸力矩")
        # This is intentionally a whitelist of exact ranges, not address >= 40.
        # Torque=128 is a calibration instruction and must never pass through.
        if (address, size) not in ((ADDR_TORQUE_ENABLE, 1), (ADDR_GOAL_POSITION, 2)):
            raise SafetyError("只允许力矩开关和目标位置的 RAM 写入；禁止 EEPROM/校准写入")
        if not values or len(values) > len(self.motor_ids):
            raise SafetyError("写入 ID 列表无效")
        params = bytearray((address, size))
        for motor_id, encoded in sorted(values.items()):
            self._id(motor_id)
            if not isinstance(encoded, bytes) or len(encoded) != size:
                raise SafetyError("写入数据长度无效")
            if address == ADDR_TORQUE_ENABLE and encoded not in (b"\x00", b"\x01"):
                raise SafetyError("力矩寄存器只允许 0/1，禁止中位校准等特殊指令")
            if address == ADDR_GOAL_POSITION and int.from_bytes(encoded, "little") > 4095:
                raise SafetyError("位置目标必须在单圈编码器 0..4095 范围")
            params.append(motor_id)
            params.extend(encoded)
        with self.lock:
            self._send(_packet(BROADCAST_ID, INST_SYNC_WRITE, bytes(params)))

    def set_torque(self, enabled: bool, ids: Iterable[int] | None = None) -> None:
        if type(enabled) is not bool:
            raise SafetyError("力矩操作只能使用 True/False；禁止特殊校准值")
        selected = self.motor_ids if ids is None else tuple(ids)
        if len(set(selected)) != len(selected):
            raise SafetyError("写入 ID 不能重复")
        self._sync_ram(ADDR_TORQUE_ENABLE, {self._id(mid): bytes((int(enabled),)) for mid in selected}, 1)

    def release_torque(self, ids: Iterable[int] | None = None) -> None:
        """Explicit control action; never called by close or the read-only CLI."""
        self.set_torque(False, ids)

    def write_positions(self, goals: Mapping[int, int]) -> None:
        if not isinstance(goals, Mapping):
            raise SafetyError("位置目标必须按 ID 提供")
        encoded = {}
        for motor_id, value in goals.items():
            self._id(motor_id)
            _integer(value, f"ID {motor_id} 位置目标", 0, 4095)
            encoded[motor_id] = value.to_bytes(2, "little")
        self._sync_ram(ADDR_GOAL_POSITION, encoded, 2)

    def close(self) -> None:
        with self.lock:
            if not self.closed:
                self.closed = True
                try:
                    self.transport.close()
                except Exception as exc:
                    raise SerialError(f"关闭串口失败：{exc}") from exc

    def __enter__(self) -> "STSBus":
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        self.close()


def open_bus(config: Mapping[str, Any], port: str | None = None, read_only: bool = True) -> STSBus:
    """Open the explicitly resolved COM without scans, torque or register writes."""
    try:
        import serial
    except ImportError as exc:
        raise SerialError("缺少 pyserial；请运行 setup_and_run.bat") from exc
    selected = resolve_port(config, port)
    settings = config.get("serial", {})
    timeout = _number(settings.get("timeout_s", 0.12), "serial.timeout_s", 0.01, 0.5)
    writer_timeout = _number(settings.get("write_timeout_s", 0.12), "serial.write_timeout_s", 0.01, 0.5)
    settle_s = _number(settings.get("settle_s", 0.05), "serial.settle_s", 0.0, 1.0)
    baud = _integer(settings.get("baudrate", 1000000), "serial.baudrate", 9600, 1000000)
    transport = None
    try:
        transport = serial.Serial(port=None, baudrate=baud, bytesize=8, parity="N", stopbits=1,
                                  timeout=timeout, write_timeout=writer_timeout,
                                  xonxoff=False, rtscts=False, dsrdtr=False)
        transport.dtr = bool(settings.get("dtr", False))
        transport.rts = bool(settings.get("rts", False))
        transport.port = selected
        transport.open()
        if settle_s > 0:
            time.sleep(settle_s)
        if hasattr(transport, "reset_input_buffer"):
            transport.reset_input_buffer()
        return STSBus(transport, expected_ids(config), read_only=read_only, timeout=timeout, port=selected)
    except Exception as exc:
        if transport is not None:
            try:
                transport.close()
            except Exception:
                pass
        if isinstance(exc, (ConfigError, SafetyError, SerialError)):
            raise
        raise SerialError(f"无法打开 {selected}：{exc}；请检查端口占用、USB 驱动和连接") from exc


def read_arm_snapshot(bus: STSBus, config: Mapping[str, Any]) -> dict[str, Any]:
    """Read current register state, even without any host-side calibration.

    This is an observation, not a calibration or automatic source of safe motion
    limits. Existing torque states, offsets and limits are never changed.
    """
    motors: list[dict[str, Any]] = []
    for name, motor_id in zip(JOINT_NAMES, expected_ids(config)):
        model = bus.read_u16(motor_id, ADDR_MODEL)
        if model != MODEL_STS3215:
            raise SafetyError(f"ID {motor_id} 型号为 {model}，此包只验证 STS3215 型号 777；未改写任何寄存器")
        data = bus.read_bytes(motor_id, ADDR_MIN_LIMIT, 49)
        def u8(address: int) -> int:
            return data[address - ADDR_MIN_LIMIT]
        def u16(address: int) -> int:
            offset = address - ADDR_MIN_LIMIT
            return int.from_bytes(data[offset:offset + 2], "little")
        position_register = u16(ADDR_PRESENT_POSITION)
        raw = decode_sign_magnitude(position_register, 15)
        offset_register = u16(ADDR_HOMING_OFFSET)
        offset = decode_sign_magnitude(offset_register, 11)
        torque = u8(ADDR_TORQUE_ENABLE)
        warnings = []
        if torque not in (0, 1):
            warnings.append("力矩寄存器不是普通 0/1 状态，动作模式必须拒绝")
        if not 0 <= raw < RESOLUTION:
            warnings.append("位置不在单圈范围；只展示原始值，动作模式必须拒绝")
        if u8(ADDR_OPERATING_MODE) != 0:
            warnings.append("舵机不是位置模式；此包不会修改模式")
        if offset_register & ~0x0FFF:
            warnings.append("Homing_Offset 含未知高位，需核实型号或固件")
        motors.append({
            "name": name, "id": motor_id, "model": model,
            "raw": raw, "raw_register": position_register,
            "encoder_deg": round(raw * 360.0 / RESOLUTION, 6),
            "angle_reference": "reported_encoder_zero_not_urdf_joint_zero",
            "torque_enabled": torque, "homing_offset": offset,
            "homing_offset_raw": offset_register,
            "min_angle_limit": u16(ADDR_MIN_LIMIT), "max_angle_limit": u16(ADDR_MAX_LIMIT),
            "operating_mode": u8(ADDR_OPERATING_MODE), "warnings": warnings,
        })
    source = calibration_path(config)
    return {
        "schema": SNAPSHOT_SCHEMA, "captured_at": datetime.now(timezone.utc).isoformat(),
        "port": bus.port, "read_only": True,
        "calibration_file": str(source) if source else None,
        "calibration_claim": "observed_registers_only_not_new_calibration",
        "encoder_counts_per_turn": RESOLUTION,
        "motor_register_writes": 0,
        "motors": motors,
    }


def export_snapshot(snapshot: Mapping[str, Any], path: str | Path) -> Path:
    """Create a new UTF-8 snapshot file; never replace an existing file."""
    if not isinstance(snapshot, Mapping) or snapshot.get("schema") != SNAPSHOT_SCHEMA:
        raise ConfigError("只能导出本工具的只读基准快照")
    encoded = json.dumps(snapshot, ensure_ascii=False, allow_nan=False, indent=2) + "\n"
    target = Path(path).expanduser()
    target.parent.mkdir(parents=True, exist_ok=True)
    # 'x' also refuses existing symlinks. No overwrite, rename or backup pathway.
    with target.open("x", encoding="utf-8", newline="\n") as handle:
        handle.write(encoded)
        handle.flush()
        os.fsync(handle.fileno())
    return target.resolve()
