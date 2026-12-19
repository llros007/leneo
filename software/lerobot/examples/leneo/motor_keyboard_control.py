#!/usr/bin/env python3
"""
JH_FOC_42V3 电机键盘控制
通过 USB 串口速度环实现正转 / 反转 / 调速 / 急停

当前默认按【60 电机】启动，不写入弱磁。需要时才用 --config-wk。
"""

from __future__ import annotations

import argparse
import os
import re
import sys
import termios
import threading
import time
import tty
from typing import Optional

TELEMETRY_RE = re.compile(
    r"s:([-+]?\d+(?:\.\d+)?)p:([-+]?\d+(?:\.\d+)?)a:([-+]?\d+(?:\.\d+)?)e:([-+]?\d+(?:\.\d+)?)q:([-+]?\d+(?:\.\d+)?)",
    re.I,
)
SPEED_RE = re.compile(r"speed\s*([-+]?\d+(?:\.\d+)?)", re.I)
POS_RE = re.compile(r"pos\s*([-+]?\d+(?:\.\d+)?)", re.I)
ENC_RE = re.compile(r"encoder\s*([-+]?\d+(?:\.\d+)?)", re.I)

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    if __name__ == "__main__":
        raise SystemExit("缺少依赖，请先安装: pip install pyserial") from None
    raise


DEFAULT_PORT = "/dev/ttyACM1"
DEFAULT_BAUD = 115200
DEFAULT_SPEED = 100.0
DEFAULT_ACC = 500.0
# 最大输出电流决定最大扭矩，驱动板范围 0~3A；过小会感觉“没劲”
DEFAULT_CURRENT = 2.5
CURRENT_STEP = 0.2
MAX_CURRENT = 3.0
SPEED_STEP = 20.0
MAX_SPEED = 3000.0

# 默认按 60 电机启动（不是 42）
DEFAULT_MOTOR = "60"

# 弱磁参考临界速度：JH0+ConfigWK+第一步+第二步（停机+空闲写入，重启后生效）
# 实际生效约：wk1+(vol-12)*15 、 wk2+(vol-12)*10
MOTOR_PRESETS = {
    "42": {
        "name": "42步进电机",
        "wk1": 380,
        "wk2": 1000,
        "current": 2.0,
        "acc": 500.0,
        "speed": 100.0,
    },
    # 60 电机：机身更大、惯量更大，弱磁临界略提前，高速更稳
    "60": {
        "name": "60步进电机",
        "wk1": 300,
        "wk2": 800,
        "current": 2.5,
        "acc": 400.0,
        "speed": 80.0,
    },
}


class JHFocMotor:
    def __init__(self, port: str, baud: int = DEFAULT_BAUD, timeout: float = 0.3):
        self.port = port
        self.baud = baud
        self.timeout = timeout
        self.ser = serial.Serial(port=port, baudrate=baud, timeout=timeout)
        time.sleep(0.2)
        self.ser.reset_input_buffer()
        self._lock = threading.Lock()
        self.speed_cmd = 0.0
        self.current = DEFAULT_CURRENT
        self.accel = DEFAULT_ACC
        self.wk1 = MOTOR_PRESETS[DEFAULT_MOTOR]["wk1"]
        self.wk2 = MOTOR_PRESETS[DEFAULT_MOTOR]["wk2"]
        self.motor_name = MOTOR_PRESETS[DEFAULT_MOTOR]["name"]
        self.running = True
        self.log_enabled = True
        self.log_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "jh_foc_run.log")
        self.log_interval = 0.2
        self.fb_speed = 0.0
        self.fb_pos = 0.0
        self.fb_angle = 0.0
        self.fb_encoder = 0.0
        self.fb_torque = 0.0
        self._last_log_t = 0.0
        self._slip_count = 0

        self._reader = threading.Thread(target=self._read_loop, daemon=True)
        self._reader.start()

    def _read_loop(self) -> None:
        while self.running:
            try:
                if not self.ser or not self.ser.is_open:
                    time.sleep(0.05)
                    continue
                line = self.ser.readline()
                if not line:
                    continue
                text = line.decode("utf-8", errors="ignore").strip()
                if not text:
                    continue
                if self._try_parse_telemetry(text):
                    self._maybe_print_log()
                    continue
                print(f"\r[驱动板] {text}".ljust(70))
                if "Protect" in text or "Limit" in text:
                    self._write_log(f"WARN {text}")
                self._print_status()
            except Exception:
                if not self.running:
                    break
                time.sleep(0.05)

    def _try_parse_telemetry(self, text: str) -> bool:
        m = TELEMETRY_RE.search(text.replace(" ", ""))
        if m:
            self.fb_speed = float(m.group(1))
            self.fb_pos = float(m.group(2))
            self.fb_angle = float(m.group(3))
            self.fb_encoder = float(m.group(4))
            self.fb_torque = float(m.group(5))
            return True
        handled = False
        m = SPEED_RE.search(text)
        if m:
            self.fb_speed = float(m.group(1))
            handled = True
        m = POS_RE.search(text)
        if m:
            self.fb_pos = float(m.group(1))
            handled = True
        m = ENC_RE.search(text)
        if m:
            self.fb_encoder = float(m.group(1))
            handled = True
        return handled

    def _slip_flag(self) -> str:
        cmd = self.speed_cmd
        act = self.fb_speed
        err = act - cmd
        if abs(cmd) < 15:
            self._slip_count = 0
            return "停/低速"
        # 指令在转，实际远小于目标：堵转或失步趋势
        if abs(act) < max(8.0, 0.4 * abs(cmd)):
            self._slip_count += 1
            if self._slip_count >= 3:
                return "可能失步/堵转"
            return "加速中/偏差大"
        if abs(err) > max(40.0, 0.25 * abs(cmd)):
            return "未跟上"
        self._slip_count = 0
        return "正常"

    def _maybe_print_log(self) -> None:
        if not self.log_enabled:
            return
        now = time.time()
        if now - self._last_log_t < self.log_interval:
            return
        self._last_log_t = now
        flag = self._slip_flag()
        err = self.fb_speed - self.speed_cmd
        line = (
            f"LOG t={time.strftime('%H:%M:%S')} "
            f"目标={self.speed_cmd:+7.1f}rpm "
            f"实际={self.fb_speed:+7.1f}rpm "
            f"误差={err:+6.1f} "
            f"位置={self.fb_pos:9.2f}deg "
            f"编码器={self.fb_encoder:7.0f} "
            f"力矩={self.fb_torque:5.2f} "
            f"[{flag}]"
        )
        print("\r" + line)
        self._write_log(line)

    def _write_log(self, line: str) -> None:
        if not self.log_path:
            return
        try:
            with open(self.log_path, "a", encoding="utf-8") as fh:
                fh.write(line + "\n")
        except OSError:
            pass

    def start_telemetry(self, hz: int = 10) -> None:
        hz = max(1, min(50, int(hz)))
        self.send(f"JH0+StartRD+{hz}", wait=0.08)
        print(f"已开启回传 {hz}Hz，LOG 目标/实际转速、位置，用于看是否失步")
        print(f"同时写入: {self.log_path}")

    def stop_telemetry(self) -> None:
        try:
            self.send("JH0+StopRD", wait=0.05)
        except Exception:
            pass

    def send(self, cmd: str, wait: float = 0.05) -> None:
        payload = (cmd.strip() + "\n").encode("utf-8")
        with self._lock:
            self.ser.write(payload)
            self.ser.flush()
        time.sleep(wait)

    def enter_speed_mode(self, current: float, accel: float) -> None:
        self.current = max(0.0, min(MAX_CURRENT, current))
        self.accel = accel
        self.send("JH0+Mode+IDLE")
        self.send(f"JH0+SetCurr+{self.current:.2f}")
        self.send("JH0+Mode+Speed")
        self.send(f"JH0+SAcc+{accel:.0f}")
        self.send("JH0+Speed+0")
        self.start_telemetry(10)

    def set_current(self, amps: float) -> None:
        """设置最大输出电流（扭矩上限），范围 0~3A。"""
        amps = max(0.0, min(MAX_CURRENT, amps))
        self.current = amps
        self.send(f"JH0+SetCurr+{amps:.2f}")
        self._print_status()

    def set_speed(self, rpm: float) -> None:
        rpm = max(-MAX_SPEED, min(MAX_SPEED, rpm))
        self.speed_cmd = rpm
        self.send(f"JH0+Speed+{rpm:.0f}")
        self._print_status()

    def stop(self) -> None:
        self.speed_cmd = 0.0
        self.send("JH0+STOP")
        self.send("JH0+Speed+0")
        self._print_status()

    def idle(self) -> None:
        self.speed_cmd = 0.0
        self.stop_telemetry()
        self.send("JH0+STOP")
        self.send("JH0+Mode+IDLE")

    def config_weak_field(self, wk1: int, wk2: int) -> None:
        """
        设置弱磁参考临界速度（60/42 电机启动参数）。
        指令: JH0+ConfigWK+第一步+第二步
        必须停机并处于空闲模式；调用后需重启驱动板才生效。
        """
        self.wk1 = int(wk1)
        self.wk2 = int(wk2)
        self.send("JH0+Mode+IDLE", wait=0.1)
        self.send(f"JH0+ConfigWK+{self.wk1}+{self.wk2}", wait=0.15)
        print(
            f"\n已写入弱磁参数（{self.motor_name}）: "
            f"WK1={self.wk1}, WK2={self.wk2}"
        )

    def reboot(self) -> None:
        """重启驱动板，使 ConfigWK 等 ROM 配置生效。"""
        print("正在重启驱动板以使弱磁参数生效...")
        try:
            self.send("JH0+RESETMCU", wait=0.05)
        except Exception:
            pass

    def reopen_after_reboot(self, wait_s: float = 2.5, retries: int = 15) -> None:
        """USB 重启后重新打开串口。"""
        self.running = False
        try:
            if self.ser and self.ser.is_open:
                self.ser.close()
        except Exception:
            pass
        time.sleep(wait_s)

        last_err: Optional[Exception] = None
        for i in range(retries):
            try:
                self.ser = serial.Serial(
                    port=self.port, baudrate=self.baud, timeout=self.timeout
                )
                time.sleep(0.3)
                self.ser.reset_input_buffer()
                self.running = True
                self._reader = threading.Thread(target=self._read_loop, daemon=True)
                self._reader.start()
                print(f"串口已重连: {self.port}")
                return
            except Exception as exc:
                last_err = exc
                time.sleep(0.4)
                print(f"等待串口恢复... ({i + 1}/{retries})")
        raise RuntimeError(f"重启后无法打开串口 {self.port}: {last_err}")

    def apply_weak_field_and_reboot(self, wk1: int, wk2: int) -> None:
        """60 电机启动流程：写弱磁 → 重启 → 重连。"""
        self.config_weak_field(wk1, wk2)
        self.reboot()
        self.reopen_after_reboot()

    def _print_status(self) -> None:
        direction = "停止"
        if self.speed_cmd > 0:
            direction = "正转"
        elif self.speed_cmd < 0:
            direction = "反转"
        print(
            f"\r状态: {direction} | 速度: {self.speed_cmd:+.0f} rpm"
            f" | 电流: {self.current:.2f}A"
            f" | 实际: {self.fb_speed:+.1f}rpm"
            f" | {self.motor_name}".ljust(90),
            end="",
            flush=True,
        )

    def close(self) -> None:
        self.running = False
        try:
            self.idle()
        except Exception:
            pass
        time.sleep(0.1)
        try:
            if self.ser and self.ser.is_open:
                self.ser.close()
        except Exception:
            pass


def list_serial_ports() -> list[str]:
    return [p.device for p in list_ports.comports()]


def auto_select_port(preferred: Optional[str] = None) -> str:
    # 未指定时默认 /dev/ttyACM0
    if preferred:
        return preferred
    ports = list_serial_ports()
    if DEFAULT_PORT in ports:
        return DEFAULT_PORT
    if not ports:
        return DEFAULT_PORT
    for keyword in ("ACM", "USB", "CH340", "CP210", "UART"):
        for p in list_ports.comports():
            desc = f"{p.device} {p.description} {p.manufacturer or ''}"
            if keyword.lower() in desc.lower():
                return p.device
    return ports[0]


def getch() -> str:
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        ch = sys.stdin.read(1)
        # 处理方向键转义序列
        if ch == "\x1b":
            ch2 = sys.stdin.read(1)
            if ch2 == "[":
                ch3 = sys.stdin.read(1)
                return {"A": "UP", "B": "DOWN", "C": "RIGHT", "D": "LEFT"}.get(ch3, ch)
        return ch
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)


def print_help(speed: float, step: float, current: float, motor_name: str, wk1: int, wk2: int) -> None:
    print(
        """
========== JH_FOC 键盘控制（{motor}启动）==========
  W / ↑     正转（正速度）
  S / ↓     反转（负速度）
  A / ←     减速（绝对值减小）
  D / →     加速（绝对值增大）
  + / =     加速
  - / _     减速
  ] / I     加大电流（扭矩更大，最大 3A）
  [ / K     减小电流（扭矩更小）
  Space     急停
  0         速度归零（保持速度模式）
  R         重新进入速度环
  L         开关 LOG 打印
  H         显示本帮助
  Q / Esc   退出（电机进入空闲）
------------------------------------------
电机: {motor}
LOG: 目标转速 vs 实际转速/位置，误差大会标 [可能失步/堵转]
弱磁: 默认不配置（加 --config-wk 才会写入 WK1={wk1} WK2={wk2}）
速度基准: {speed:.0f} rpm，步进: {step:.0f} rpm，电流: {current:.2f} A
==========================================
""".format(
            motor=motor_name,
            wk1=wk1,
            wk2=wk2,
            speed=speed,
            step=step,
            current=current,
        )
    )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="JH_FOC 键盘调速控制（默认 60 电机，不配置弱磁）"
    )
    parser.add_argument(
        "-p",
        "--port",
        default=DEFAULT_PORT,
        help=f"串口设备（默认 {DEFAULT_PORT}）",
    )
    parser.add_argument("-b", "--baud", type=int, default=DEFAULT_BAUD, help="波特率")
    parser.add_argument(
        "--motor",
        choices=sorted(MOTOR_PRESETS.keys()),
        default=DEFAULT_MOTOR,
        help="电机型号预设：60=60电机启动（默认），42=42电机",
    )
    parser.add_argument(
        "--wk1",
        type=int,
        default=None,
        help="第一步弱磁参考临界速度（覆盖预设；60电机默认 300）",
    )
    parser.add_argument(
        "--wk2",
        type=int,
        default=None,
        help="第二步弱磁参考临界速度（覆盖预设；60电机默认 800）",
    )
    parser.add_argument(
        "--config-wk",
        action="store_true",
        help="启动时写入弱磁并重启（默认不配弱磁）",
    )
    parser.add_argument(
        "-s",
        "--speed",
        type=float,
        default=None,
        help="初始速度绝对值 rpm（默认跟随电机预设）",
    )
    parser.add_argument(
        "--step",
        type=float,
        default=SPEED_STEP,
        help=f"加减速度步进 rpm（默认 {SPEED_STEP}）",
    )
    parser.add_argument(
        "--acc",
        type=float,
        default=None,
        help="速度环加速度 rpm/s（默认跟随电机预设）",
    )
    parser.add_argument(
        "--current",
        type=float,
        default=None,
        help="最大电流 A（默认跟随电机预设）",
    )
    parser.add_argument("--list", action="store_true", help="仅列出串口后退出")
    parser.add_argument(
        "--no-log",
        action="store_true",
        help="关闭目标/实际转速 LOG",
    )
    parser.add_argument(
        "--log-file",
        default=None,
        help="LOG 文件路径（默认脚本目录 jh_foc_run.log）",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()

    if args.list:
        ports = list(list_ports.comports())
        if not ports:
            print("未发现串口设备")
            return 1
        print("可用串口:")
        for p in ports:
            print(f"  {p.device:20s}  {p.description}")
        return 0

    preset = MOTOR_PRESETS[args.motor]
    motor_name = preset["name"]
    wk1 = args.wk1 if args.wk1 is not None else int(preset["wk1"])
    wk2 = args.wk2 if args.wk2 is not None else int(preset["wk2"])
    current = args.current if args.current is not None else float(preset["current"])
    accel = args.acc if args.acc is not None else float(preset["acc"])
    base_speed = abs(args.speed if args.speed is not None else float(preset["speed"]))
    step = abs(args.step)

    try:
        port = auto_select_port(args.port)
    except RuntimeError as exc:
        print(exc)
        return 1

    print("=" * 50)
    print(f"【{motor_name}启动】串口: {port} @ {args.baud}")
    print("弱磁: 不配置")
    print(f"电流={current}A, 加速度={accel}rpm/s, 初始速度={base_speed}rpm")
    print("=" * 50)

    motor = JHFocMotor(port, baud=args.baud)
    motor.motor_name = motor_name
    motor.wk1 = wk1
    motor.wk2 = wk2
    motor.log_enabled = not args.no_log
    if args.log_file:
        motor.log_path = args.log_file

    try:
        if args.config_wk:
            print(f"按请求写入弱磁 WK1={wk1}, WK2={wk2} 并重启")
            motor.apply_weak_field_and_reboot(wk1, wk2)
        else:
            print("不配置弱磁，直接进入速度环")

        motor.enter_speed_mode(current=current, accel=accel)
        print_help(base_speed, step, motor.current, motor_name, wk1, wk2)
        motor._print_status()

        while True:
            key = getch()
            if key in ("q", "Q", "\x1b", "\x03"):
                print("\n退出中...")
                break

            if key in ("h", "H"):
                print()
                print_help(base_speed, step, motor.current, motor_name, wk1, wk2)
                motor._print_status()
                continue

            if key in (" ",):
                motor.stop()
                continue

            if key in ("0",):
                motor.set_speed(0)
                continue

            if key in ("l", "L"):
                motor.log_enabled = not motor.log_enabled
                print(f"\nLOG {'开启' if motor.log_enabled else '关闭'}")
                continue

            if key in ("r", "R"):
                motor.enter_speed_mode(current=motor.current, accel=motor.accel)
                motor.set_speed(motor.speed_cmd)
                continue

            if key in ("]", "i", "I"):
                motor.set_current(motor.current + CURRENT_STEP)
                continue

            if key in ("[", "k", "K"):
                motor.set_current(motor.current - CURRENT_STEP)
                continue

            if key in ("w", "W", "UP"):
                spd = abs(motor.speed_cmd) if motor.speed_cmd != 0 else base_speed
                motor.set_speed(spd)
                continue

            if key in ("s", "S", "DOWN"):
                spd = abs(motor.speed_cmd) if motor.speed_cmd != 0 else base_speed
                motor.set_speed(-spd)
                continue

            if key in ("d", "D", "RIGHT", "+", "="):
                if motor.speed_cmd == 0:
                    motor.set_speed(step)
                elif motor.speed_cmd > 0:
                    motor.set_speed(motor.speed_cmd + step)
                else:
                    motor.set_speed(motor.speed_cmd - step)
                continue

            if key in ("a", "A", "LEFT", "-", "_"):
                if motor.speed_cmd == 0:
                    continue
                if abs(motor.speed_cmd) <= step:
                    motor.set_speed(0)
                elif motor.speed_cmd > 0:
                    motor.set_speed(motor.speed_cmd - step)
                else:
                    motor.set_speed(motor.speed_cmd + step)
                continue

    except KeyboardInterrupt:
        print("\n收到中断，停止电机")
    except Exception as exc:
        print(f"\n错误: {exc}")
        return 1
    finally:
        motor.close()
        print("已断开，电机进入空闲模式")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
