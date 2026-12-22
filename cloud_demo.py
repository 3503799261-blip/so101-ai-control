"""Public simulation with the Windows console's original UI and motion planner."""

import argparse
from http.server import ThreadingHTTPServer
import re
from urllib.parse import urlsplit

from app import BUILTIN_PRESETS, Handler, Runtime
from so101_serial import (
    ADDR_GOAL_POSITION, ADDR_MAX_LIMIT, ADDR_MODEL, ADDR_PRESENT_POSITION,
    ADDR_TORQUE_ENABLE, JOINT_NAMES, MODEL_STS3215, RESOLUTION,
)


class VirtualBus:
    port = "虚拟从臂"

    def __init__(self):
        self.goals = dict(enumerate(BUILTIN_PRESETS[1][2], 1))
        self.positions = self.goals.copy()
        self.enabled = set()

    def read_bytes(self, motor_id, address, size):
        registers = bytearray(ADDR_PRESENT_POSITION + 2)
        registers[ADDR_TORQUE_ENABLE] = self.read_u8(motor_id, ADDR_TORQUE_ENABLE)
        for offset, value in (
            (ADDR_MAX_LIMIT, RESOLUTION - 1),
            (ADDR_PRESENT_POSITION, self.positions[motor_id]),
        ):
            registers[offset:offset + 2] = value.to_bytes(2, "little")
        return registers[address:address + size]

    def read_u8(self, motor_id, address):
        if address != ADDR_TORQUE_ENABLE:
            raise ValueError("未模拟此寄存器")
        return int(motor_id in self.enabled)

    def read_u16(self, motor_id, address):
        if address == ADDR_MODEL:
            return MODEL_STS3215
        if address == ADDR_GOAL_POSITION:
            return self.goals[motor_id]
        raise ValueError("未模拟此寄存器")

    def set_torque(self, enabled, ids):
        if enabled:
            self.enabled.update(ids)
        else:
            self.release_torque(ids)

    def release_torque(self, ids):
        self.enabled.difference_update(ids)

    def write_positions(self, goals):
        self.goals.update(goals)
        self.positions.update((motor_id, raw) for motor_id, raw in goals.items() if motor_id in self.enabled)

    def close(self):
        self.enabled.clear()


AXES = dict(zip(("底座", "肩部", "肘部", "腕俯仰", "腕旋转", "夹爪"), JOINT_NAMES))
DEGREES = r"(?:\s*(\d{1,3}(?:\.\d+)?)\s*(?:°|度))?"
AMOUNTS = {"一点": "slight", "多一点": "more", "": "normal"}


def demo_intent(command, context):
    command = command.removeprefix("请").removeprefix("让").strip().rstrip("。！")
    for preset in context["presets"]:
        if command in (preset["name"], "移动到" + preset["name"]):
            return {"type": "preset", "id": preset["id"]}
    match = re.fullmatch(r"夹爪(张开|合拢|夹紧)(多一点|一点)?", command)
    if match:
        action, amount = match.groups()
        opened = action == "张开"
        change = {"joint": "gripper", "mode": "open" if opened else "close"}
        if amount:
            change.update(mode="relative_auto", direction="increase" if opened else "decrease", amount=AMOUNTS[amount])
        return {"type": "joints", "changes": [change]}
    match = re.fullmatch(r"(底座|肩部|肘部|腕俯仰|腕旋转|夹爪)(?:编码器)?(增加|减少)(多一点|一点)?" + DEGREES, command)
    if not match or (match[3] and match[4]):
        return {"type": "unsupported"}
    axis, direction, amount, degrees = match.groups()
    change = {"joint": AXES[axis]}
    if degrees:
        change.update(mode="relative", degrees=float(degrees) * (1 if direction == "增加" else -1))
    else:
        change.update(mode="relative_auto", direction="increase" if direction == "增加" else "decrease",
                      amount=AMOUNTS[amount or ""])
    return {"type": "joints", "changes": [change]}


class DemoRuntime(Runtime):
    def __init__(self):
        # These ranges describe only the virtual device. No customer configuration is loaded.
        config = {"motion": {"soft_limits": {name: [900, 3100] for name in JOINT_NAMES}}}
        super().__init__(config=config, bus_factory=lambda *args, **kwargs: VirtualBus(),
                         intent_resolver=demo_intent)
        self.connect()

    def status(self):
        return {**super().status(), "hosted": True}


DEMO_ACTIONS = {
    "/api/arm", "/api/disarm", "/api/estop", "/api/reset-estop", "/api/heartbeat",
    "/api/target", "/api/jog", "/api/ai/plan", "/api/ai/execute",
}
DEMO_READS = {"/api/status", "/api/ports", "/api/recordings"}


class DemoHandler(Handler):
    def _browser_origin(self, host):
        if host.lower() != self.server.public_host:
            raise PermissionError("请使用演示站点的访问地址。")
        return self.server.public_origin

    def _same_origin(self, write=False):
        super()._same_origin(write=write)
        path = urlsplit(self.path).path
        if path.startswith("/api/") and path not in (DEMO_ACTIONS if write else DEMO_READS):
            raise PermissionError("这个功能在 Windows 控制台使用。")

    def _list_ports(self):
        return []


class DemoServer(ThreadingHTTPServer):
    daemon_threads = True

    def __init__(self, runtime, port, origin, bind="127.0.0.1"):
        if not isinstance(runtime, DemoRuntime):
            raise ValueError("公网服务只能使用虚拟从臂。")
        self.runtime = runtime
        self.public_origin = origin
        self.public_host = urlsplit(origin).netloc
        super().__init__((bind, port), DemoHandler)


def parse_origin(value):
    candidate = value.lower().removesuffix("/")
    if re.fullmatch(r"https?://[a-z0-9.-]+(?::[0-9]+)?", candidate):
        try:
            if urlsplit(candidate).port != 0:
                return candidate
        except ValueError:
            pass
    raise argparse.ArgumentTypeError("请输入浏览器使用的 HTTP 或 HTTPS 地址，可带端口。")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--origin", type=parse_origin, required=True)
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--container", action="store_true")
    args = parser.parse_args()
    runtime = DemoRuntime()
    try:
        bind = "0.0.0.0" if args.container else "127.0.0.1"
        with DemoServer(runtime, args.port, args.origin, bind) as server:
            server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        runtime.close()


if __name__ == "__main__":
    main()
