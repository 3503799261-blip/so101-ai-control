"""SO-101 read-only first-contact check; no local calibration is required.

Only PING/READ are possible on the bus opened by this program. A snapshot export
is a new local UTF-8 document and never an EEPROM or calibration write.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
import time
from typing import Any, Callable, Mapping

from so101_serial import (
    ConfigError, SerialError, SafetyError, calibration_path, discover_ports,
    export_snapshot, file_sha256, load_calibration, load_config, open_bus,
    read_arm_snapshot,
)


def preflight(config: Mapping[str, Any]) -> dict[str, Any]:
    """Local files only. Never enumerate, open or communicate with hardware."""
    calibration = load_calibration(config)
    source = calibration_path(config)
    return {"ok": True, "hardware_contacted": False,
            "calibration_file": str(source) if source else None,
            "calibration_loaded": calibration is not None,
            "calibration_sha256": file_sha256(source) if source else None,
            "mode": "existing_file_read_only" if source else "register_readback_without_local_file"}


def format_snapshot(snapshot: Mapping[str, Any]) -> str:
    lines = [f"只读验机 {snapshot['port']} | {snapshot['captured_at']}",
             "名称                  ID  型号    raw    编码器轴角°  力矩  Homing_Offset  EEPROM限位"]
    for row in snapshot["motors"]:
        lines.append(f"{row['name']:<21} {row['id']:>2}  {row['model']:>4} {row['raw']:>6}"
                     f" {row['encoder_deg']:>11.3f} {row['torque_enabled']:>5}"
                     f" {row['homing_offset']:>14}  {row['min_angle_limit']}..{row['max_angle_limit']}")
        for warning in row.get("warnings", []):
            lines.append(f"  提示：{warning}")
    lines.append("角度为当前编码器轴角，非 URDF 关节零位；第六通道是夹爪电机轴角。")
    if any(row["torque_enabled"] != 0 for row in snapshot["motors"]):
        lines.append("检测到已有非零力矩状态：仅报告，不使能、卸力或改写；请勿强行手动拖动。")
    lines.append("本次查询没有舵机寄存器写入；快照也不代表重新校准或机械安全范围。")
    return "\n".join(lines)


def run_check(config: Mapping[str, Any], port: str | None = None, samples: int = 1,
              interval: float = 1.0, export_path: str | Path | None = None,
              bus_factory: Callable[..., Any] = open_bus,
              output: Callable[[str], Any] = print) -> dict[str, Any]:
    if isinstance(samples, bool) or not isinstance(samples, int) or not 1 <= samples <= 100:
        raise ConfigError("samples 必须在 1..100 范围")
    if not isinstance(interval, (int, float)) or not 0.1 <= interval <= 10.0:
        raise ConfigError("interval 必须在 0.1..10 秒范围")
    check = preflight(config)
    source = calibration_path(config)
    if export_path is not None and Path(export_path).expanduser().exists():
        raise FileExistsError(f"快照目标已经存在，禁止覆盖：{export_path}")
    bus = None
    snapshot = None
    try:
        bus = bus_factory(config, port=port, read_only=True)
        if not bus.read_only:
            raise SafetyError("只读验机拒绝使用可写总线")
        for index in range(samples):
            if index:
                time.sleep(interval)
            snapshot = read_arm_snapshot(bus, config)
            output(format_snapshot(snapshot))
        # Verify the customer file before creating an export and again in finally.
        if source and file_sha256(source) != check["calibration_sha256"]:
            raise SafetyError("校准文件在验机期间发生变化；本程序没有写入，已停止")
        if export_path is not None:
            saved = export_snapshot(snapshot, export_path)
            output(f"已创建只读基准快照：{saved}")
        return snapshot
    finally:
        if bus is not None:
            bus.close()  # Close only. Never torque off, even on errors/Ctrl+C.
        if source and file_sha256(source) != check["calibration_sha256"]:
            raise SafetyError("校准原件哈希发生变化，请检查其他占用该文件的程序")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path(__file__).with_name("config.yaml"))
    parser.add_argument("--port", help="明确选择 COM 口，例如 COM3；不自动改写 config.yaml")
    parser.add_argument("--list-ports", action="store_true", help="只列出串口，不打开或探测")
    parser.add_argument("--preflight", action="store_true", help="只检查配置和可选校准文件，不接触硬件")
    parser.add_argument("--samples", type=int, default=1, help="有限采样次数，默认 1，最大 100")
    parser.add_argument("--interval", type=float, default=1.0, help="两次完整读取之间的秒数")
    parser.add_argument("--export", type=Path, metavar="NEW_JSON", help="另存当前只读基准快照，拒绝覆盖已有文件")
    args = parser.parse_args(argv)
    try:
        config = load_config(args.config)
        if args.list_ports:
            print(json.dumps(discover_ports(), ensure_ascii=False, indent=2))
            return 0
        if args.preflight:
            print(json.dumps(preflight(config), ensure_ascii=False, indent=2))
            return 0
        run_check(config, port=args.port, samples=args.samples, interval=args.interval,
                  export_path=args.export)
        return 0
    except KeyboardInterrupt:
        print("\n已中断，只关闭串口；未发送卸力矩或校准指令。", file=sys.stderr)
        return 130
    except (OSError, ValueError, SerialError, SafetyError) as exc:
        print(f"只读验机未通过：{exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
