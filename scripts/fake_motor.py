#!/usr/bin/env python3
"""在没有实车时用 vcan 模拟四个 M3508，验证 rm_hw + hero_chassis_controller 链路。

模型：指令 raw -> 转子力矩 -> 转动惯量 + 粘性阻尼 -> 积分得到转速。
速度由力矩积分得到，而不是"指令直接映射成速度"，因此闭环行为更接近真实电机：
纯 P 控制会有少量稳态误差，加 I 后收敛。

用法：
  sudo modprobe vcan
  sudo ip link add dev vcan0 type vcan
  sudo ip link set up vcan0
  ./fake_motor.py --iface vcan0
  roslaunch hero_chassis_controller run_real_robot.launch can_bus:=vcan0

默认参数对应 M3508 量级：
  满指令转子力矩 0.3125 N*m（rm_hw 系数 act2effort * 16384）
  空载转子转速约 9000 rpm
  机械时间常数 0.15 s

注意：这只是个假对象，能验证配置、话题、符号和控制器逻辑，不能代替实车调参。

反馈帧格式（C620）：
  byte0-1 转子机械角度 0~8191
  byte2-3 转子转速 rpm（int16）
  byte4-5 实际转矩电流原始值（int16）
  byte6   温度（uint8）
  byte7   保留
"""
import argparse
import math
import socket
import struct
import time

CAN_RAW = 1
CAN_EFF_MASK = 0x1FFFFFFF

# 反馈帧 ID -> actuator（与 config/hero_hw.yaml 中的键名顺序一致）
FEEDBACK_IDS = [0x201, 0x202, 0x203, 0x204]

RPM_TO_RAD_S = 2.0 * math.pi / 60.0
REDUCTION = 19.2032


class FakeMotor:
    def __init__(self, feedback_id, max_torque, max_speed_rpm, tau):
        self.feedback_id = feedback_id
        self.max_torque = max_torque
        # 满指令时的空载角速度，用来确定粘性阻尼系数
        self.max_speed = max_speed_rpm * RPM_TO_RAD_S
        self.damping = max_torque / self.max_speed
        # 机械时间常数 tau = J / damping
        self.inertia = tau * self.damping

        self.omega = 0.0          # 转子角速度 (rad/s)
        self.angle = 0.0          # 转子角度 (rad)
        self.torque = 0.0         # 当前指令力矩 (N*m)
        self.command_raw = 0
        self.temperature = 30.0
        self.last_command = time.monotonic()

    def command(self, raw):
        self.command_raw = raw
        self.torque = raw / 16384.0 * self.max_torque
        self.last_command = time.monotonic()

    def update(self, dt):
        # 命令停止后撤掉力矩，电机靠阻尼自然减速
        if time.monotonic() - self.last_command > 0.2:
            self.torque = 0.0
            self.command_raw = 0
        dt = min(max(dt, 0.0), 0.02)  # 防止偶发卡顿导致显式积分发散
        acceleration = (self.torque - self.damping * self.omega) / self.inertia
        self.omega += acceleration * dt
        self.angle += self.omega * dt
        self.temperature += (abs(self.command_raw) / 16384.0 * 0.2 - 0.02) * dt

    def feedback_frame(self):
        encoder = int(self.angle / (2.0 * math.pi) * 8192.0) % 8192
        rpm = self.omega / RPM_TO_RAD_S
        rpm_raw = max(-32768, min(32767, int(round(rpm))))
        current = max(-32768, min(32767, int(round(self.command_raw))))
        temperature = max(0, min(255, int(round(self.temperature))))
        data = struct.pack(">HhhBx", encoder, rpm_raw, current, temperature)
        return struct.pack("=IB3x8s", self.feedback_id, 8, data)


def main():
    parser = argparse.ArgumentParser(description="vcan 上的四个假 M3508")
    parser.add_argument("--iface", default="vcan0")
    parser.add_argument("--max-torque", type=float, default=0.3125,
                        help="满指令时的转子力矩 (N*m)")
    parser.add_argument("--max-speed", type=float, default=9000.0,
                        help="满指令时的空载转子转速 (rpm)")
    parser.add_argument("--max-rpm", type=float, default=None,
                        help="（已弃用）等价于 --max-speed")
    parser.add_argument("--tau", type=float, default=0.15,
                        help="机械时间常数 (s)")
    parser.add_argument("--rate", type=float, default=1000.0,
                        help="反馈帧发送频率 (Hz)，默认与 C620 的 1kHz 一致；"
                             "CPU 吃紧时可降到 200~500")
    args = parser.parse_args()

    max_speed = args.max_rpm if args.max_rpm is not None else args.max_speed

    if not args.iface.startswith("vcan"):
        print("警告：%s 不是 vcan 接口，可能和真实电机抢控制权！" % args.iface)

    sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    try:
        sock.bind((args.iface,))
    except OSError as error:
        print("绑定 %s 失败：%s" % (args.iface, error))
        print("先执行：sudo modprobe vcan && sudo ip link add dev %s type vcan "
              "&& sudo ip link set up %s" % (args.iface, args.iface))
        return 1
    # 非阻塞：每轮只处理有限数量的命令帧，避免 rm_hw 的 1kHz 命令流
    # 把接收队列堆满时，反馈帧发不出去（那会造成很大的控制延迟）
    sock.setblocking(False)

    motors = {
        fid: FakeMotor(fid, args.max_torque, max_speed, args.tau)
        for fid in FEEDBACK_IDS
    }
    period = 1.0 / args.rate
    last_time = time.monotonic()
    next_status = last_time + 1.0
    sent_window = 0
    window_start = last_time

    print("fake_motor：在 %s 上模拟 4 个 M3508（力矩 %.3f N*m，空载 %.0f rpm，tau %.2fs）"
          % (args.iface, args.max_torque, max_speed, args.tau), flush=True)

    try:
        while True:
            now = time.monotonic()

            # 读取 rm_hw 发出的命令帧（每轮最多 32 帧，保证反馈优先发出）
            for _ in range(32):
                try:
                    buffer = sock.recv(16)
                except BlockingIOError:
                    break
                can_id, dlc = struct.unpack_from("=IB", buffer, 0)
                can_id &= CAN_EFF_MASK
                data = buffer[8:8 + dlc]
                if len(data) < 8:
                    continue
                if can_id not in (0x200, 0x1FF):
                    continue
                base = 0 if can_id == 0x200 else 4
                for index in range(4):
                    raw = struct.unpack_from(">h", data, 2 * index)[0]
                    feedback_id = 0x201 + base + index
                    if feedback_id in motors:
                        motors[feedback_id].command(raw)

            # 推进模型并回发反馈帧
            dt = max(0.0, now - last_time)
            last_time = now
            for motor in motors.values():
                motor.update(dt)
                sock.send(motor.feedback_frame())
            sent_window += len(motors)

            if now >= next_status:
                window_rate = sent_window / (now - window_start)
                window_start = now
                sent_window = 0
                next_status = now + 1.0
                status = ", ".join(
                    "0x%03X:%+.0frpm/%+0.1frad/s" %
                    (motor.feedback_id,
                     motor.omega / RPM_TO_RAD_S,
                     motor.omega / REDUCTION)
                    for motor in motors.values())
                print("[%.0fHz] %s" % (window_rate, status), flush=True)

            sleep_time = period - (time.monotonic() - now)
            if sleep_time > 0:
                time.sleep(sleep_time)
    except KeyboardInterrupt:
        pass
    finally:
        sock.close()
        print("\nfake_motor 退出")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
