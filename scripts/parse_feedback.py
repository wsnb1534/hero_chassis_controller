#!/usr/bin/env python3
"""解析 candump 日志并输出 CSV（对应考核第 2 题）。

用法：
  candump -L can0 > candump.log          # 记录时推荐 -L 格式
  ./parse_feedback.py candump.log -o feedback.csv

也兼容 candump 默认输出格式和带 -ta 时间戳的格式。

反馈帧（0x201~0x208，C620）字段：
  byte0-1 转子机械角度 0~8191
  byte2-3 转子转速 rpm（int16，有符号）
  byte4-5 实际转矩电流原始值（int16，-16384~16384 对应 -20~20A）
  byte6   温度（uint8）
  byte7   保留
"""
import argparse
import re
import struct
import sys

LOG_LINE = re.compile(r"^\((\d+\.\d+)\)\s+(\S+)\s+([0-9A-Fa-f]{3,8})#([0-9A-Fa-f]*)$")
TIMESTAMP = re.compile(r"\((\d+\.\d+)\)")
HEX_ID = re.compile(r"[0-9A-Fa-f]{3,8}")
BRACKET = re.compile(r"\[(\d+)\]")


def parse_line(line):
    line = line.strip()
    if not line or line.startswith("#"):
        return None

    match = LOG_LINE.match(line)
    if match:
        timestamp = float(match.group(1))
        can_id = int(match.group(3), 16)
        payload = match.group(4)
        if len(payload) % 2:
            return None
        return timestamp, can_id, bytes.fromhex(payload)

    tokens = line.split()
    for i in range(len(tokens) - 3):
        if not HEX_ID.fullmatch(tokens[i + 1]):
            continue
        bracket = BRACKET.fullmatch(tokens[i + 2])
        if not bracket:
            continue
        dlc = int(bracket.group(1))
        if i + 3 + dlc > len(tokens):
            return None
        try:
            data = bytes(int(token, 16) for token in tokens[i + 3:i + 3 + dlc])
        except ValueError:
            return None
        timestamp = 0.0
        if i > 0:
            stamp = TIMESTAMP.fullmatch(tokens[i - 1])
            if stamp:
                timestamp = float(stamp.group(1))
        return timestamp, int(tokens[i + 1], 16), data
    return None


def decode(data):
    if len(data) < 7:
        return None
    encoder = (data[0] << 8) | data[1]
    rpm = struct.unpack(">h", bytes(data[2:4]))[0]
    current_raw = struct.unpack(">h", bytes(data[4:6]))[0]
    temperature = data[6]
    current = current_raw * 20.0 / 16384.0
    return encoder, rpm, current_raw, current, temperature


def main():
    parser = argparse.ArgumentParser(description="把 candump 日志解析成 CSV")
    parser.add_argument("logfile", nargs="?", help="candump 日志，缺省读 stdin")
    parser.add_argument("-o", "--output", help="输出 CSV，缺省写 stdout")
    args = parser.parse_args()

    source = open(args.logfile, "r", encoding="utf-8") if args.logfile else sys.stdin
    target = open(args.output, "w", encoding="utf-8") if args.output else sys.stdout

    target.write("time,can_id,encoder,rpm,current_raw,current_a,temperature\n")

    stats = {}
    frames = 0
    try:
        for line in source:
            parsed = parse_line(line)
            if not parsed:
                continue
            timestamp, can_id, data = parsed
            if not 0x201 <= can_id <= 0x208:
                continue
            values = decode(data)
            if not values:
                continue
            encoder, rpm, current_raw, current, temperature = values
            target.write("%.6f,0x%03X,%d,%d,%d,%.3f,%d\n" %
                         (timestamp, can_id, encoder, rpm, current_raw, current, temperature))
            frames += 1
            stat = stats.setdefault(can_id, {
                "frames": 0, "min_rpm": rpm, "max_rpm": rpm,
                "max_current": abs(current), "max_temp": temperature,
            })
            stat["frames"] += 1
            stat["min_rpm"] = min(stat["min_rpm"], rpm)
            stat["max_rpm"] = max(stat["max_rpm"], rpm)
            stat["max_current"] = max(stat["max_current"], abs(current))
            stat["max_temp"] = max(stat["max_temp"], temperature)
    finally:
        if source is not sys.stdin:
            source.close()
        if target is not sys.stdout:
            target.close()

    print("共解析 %d 帧反馈" % frames, file=sys.stderr)
    for can_id in sorted(stats):
        stat = stats[can_id]
        print("  0x%03X: %d 帧, rpm [%d, %d], |I|max %.2f A, Tmax %d C" %
              (can_id, stat["frames"], stat["min_rpm"], stat["max_rpm"],
               stat["max_current"], stat["max_temp"]), file=sys.stderr)


if __name__ == "__main__":
    main()
