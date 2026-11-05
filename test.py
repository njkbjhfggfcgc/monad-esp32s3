#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ESP32-S3 双核 100Hz 高性能黑匣子录制监控与安全停止控制器
用于监控 ESP32-S3 运行状态，并在按 Ctrl+C 时通知开发板安全封口 MCAP 文件写入 Footer。
"""

import argparse
import sys
import time

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    print("[错误] 未安装 pyserial 库，请使用以下命令安装：")
    print("    pip install pyserial")
    sys.exit(1)


def find_default_port():
    """自动查找可能的 ESP32 串口设备"""
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        return None

    keywords = ["usb", "uart", "cp210", "ch340", "espressif", "acm"]
    for p in ports:
        desc = (p.description or "").lower()
        hwid = (p.hwid or "").lower()
        dev = p.device.lower()
        if any(k in desc or k in hwid or k in dev for k in keywords):
            return p.device

    return ports[0].device


def list_all_ports():
    """列出系统所有串口"""
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        print("未检测到任何串口设备。")
        return
    print("可用串口列表:")
    for p in ports:
        print(f"  - {p.device}: {p.description} [{p.hwid}]")


def main():
    parser = argparse.ArgumentParser(description="ESP32-S3 100Hz 高性能黑匣子录制控制器")
    parser.add_argument("-p", "--port", type=str, default=None, help="串口端口号 (如 /dev/ttyACM0 或 COM3)")
    parser.add_argument("-b", "--baud", type=int, default=460800, help="波特率 (默认 460800)")
    parser.add_argument("--list", action="store_true", help="列出所有可用串口并退出")
    args = parser.parse_args()

    if args.list:
        list_all_ports()
        return

    port = args.port or find_default_port()
    if not port:
        print("[错误] 未找到可用串口，请连接 ESP32-S3 或手动使用 -p 参数指定端口。")
        list_all_ports()
        sys.exit(1)

    print("==================================================")
    print(f"正在连接 ESP32-S3: {port} (波特率: {args.baud})")
    print("工作模式: 高性能黑匣子录制 (100Hz Protobuf 二进制写入 SD 卡)")
    print("随时按 Ctrl+C 发送安全停止指令并写入 MCAP Footer")
    print("==================================================")

    try:
        ser = serial.Serial(port, args.baud, timeout=1.0)
    except Exception as e:
        print(f"[错误] 无法打开串口 {port}: {e}")
        list_all_ports()
        sys.exit(1)

    start_time = time.time()
    try:
        while True:
            line_bytes = ser.readline()
            if not line_bytes:
                continue

            try:
                line = line_bytes.decode("utf-8", errors="ignore").strip()
            except Exception:
                continue

            if line:
                print(f"[ESP32] {line}")

    except KeyboardInterrupt:
        print("\n" + "=" * 50)
        print("检测到 Ctrl+C，正在通知 ESP32 安全封口 MCAP 文件 (写入 Footer)...")
        try:
            ser.write(b"q\n")
            ser.flush()
            stop_deadline = time.time() + 2.0
            while time.time() < stop_deadline:
                line_bytes = ser.readline()
                if line_bytes:
                    text = line_bytes.decode("utf-8", errors="ignore").strip()
                    if text:
                        print(f"[ESP32] {text}")
                    if "Safe to remove SD card" in text or "finalized successfully" in text:
                        break
        except Exception as e:
            print(f"[警告] 发送停止指令异常: {e}")
    finally:
        ser.close()
        duration = time.time() - start_time
        print(f"监视结束，运行持续时间: {duration:.1f} 秒。")
        print("提示: 拔出 SD 卡后，直接将 .mcap 文件拖入 PlotJuggler 即可绘制全部波形！")


if __name__ == "__main__":
    main()
