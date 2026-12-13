#!/usr/bin/env python3
"""抓取 STM32 的 VOFA FireWater 遥测并落成 CSV。

固件侧 main.c 的 SendData_Proc() 每 20ms 发一行：
    bal:p0,p1,...,p13\\n

14 个通道（顺序写死在 main.c，改通道数记得同步这里的表）：

    0  pitch_deg         融合倾角（°）        ← 直立环的输入
    1  gyro_dps          Gy 去零偏（°/s）     ← 角速度环的输入
    2  theta_dot_ref     角度环输出
    3  theta_dot_dot_ref 角速度环输出
    4  omega_ref         轮速设定 rad/s
    5  omega_L           左轮实测 rad/s
    6  omega_R           右轮实测 rad/s
    7  pitch_acc_deg     加速度计单独解算的倾角（°）← 诊断关键
    8  gyro_bias_dps     Gy 零偏（°/s）
    9  motor_en          0/1
    10 cmd_turn          收到的转向指令
    11 cmd_move          收到的移动指令
    12 gz_rad            实测偏航角速度 rad/s
    13 omega_diff        转向差速输出 rad/s

用法：
    python app/tools/capture_telemetry.py --port COM37 --sec 60

★ 打开端口后立刻把 DTR/RTS 拉低：CH340 板子的这两个脚常常接到模块的
  复位/BOOT 脚上，pyserial 默认会在 open 时把它们拉高，等于给板子按了复位。
"""

import argparse
import csv
import sys
import time

import serial

COLUMNS = [
    "pitch_deg", "gyro_dps", "theta_dot_ref", "theta_dot_dot_ref",
    "omega_ref", "omega_L", "omega_R", "pitch_acc_deg",
    "gyro_bias_dps", "motor_en", "cmd_turn", "cmd_move",
    "gz_rad", "omega_diff",
]


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM37")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--sec", type=float, default=60.0)
    ap.add_argument("--out", default="telemetry.csv")
    args = ap.parse_args()

    try:
        ser = serial.Serial(args.port, args.baud, timeout=0.05)
    except Exception as exc:                      # noqa: BLE001
        print(f"打开 {args.port} 失败: {exc}", file=sys.stderr)
        return 1

    try:
        ser.dtr = False
        ser.rts = False
    except Exception:                             # noqa: BLE001
        pass

    t_end = time.time() + args.sec
    buf = b""
    rows = 0
    dropped = 0

    with open(args.out, "w", newline="", encoding="utf-8") as fp:
        wr = csv.writer(fp)
        wr.writerow(["t"] + COLUMNS)

        while time.time() < t_end:
            chunk = ser.read(4096)
            if not chunk:
                continue
            buf += chunk

            # 按 '\n' 切行；最后一段留着等下一批
            *lines, buf = buf.split(b"\n")
            if len(buf) > 8192:                   # 对端不发换行时别把内存吃光
                buf = b""

            for raw in lines:
                text = raw.decode("utf-8", "replace").strip()
                if not text:
                    continue
                if ":" in text:
                    text = text.split(":", 1)[1]
                parts = text.split(",")
                if len(parts) < len(COLUMNS):
                    dropped += 1
                    continue
                try:
                    vals = [float(x) for x in parts[:len(COLUMNS)]]
                except ValueError:
                    dropped += 1
                    continue
                wr.writerow([f"{time.time():.4f}"] + vals)
                rows += 1

            fp.flush()

    ser.close()
    print(f"抓取结束：{rows} 行有效，{dropped} 行丢弃 -> {args.out}")
    return 0 if rows else 2


if __name__ == "__main__":
    raise SystemExit(main())
