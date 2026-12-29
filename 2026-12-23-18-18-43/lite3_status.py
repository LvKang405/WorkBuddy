#!/usr/bin/env python3
"""云深处绝影 Lite3 一键查询电池状态。

从运动主机 BMS 实时日志（deeprcs.*.log）中读取最新 [Battery] 记录，
输出电量 SoC、电压、温度及采样时间。

用法:
    python lite3_status.py                 # 查询一次
    python lite3_status.py --watch 5       # 每 5 秒自动刷新
    python lite3_status.py --json          # 输出 JSON，便于程序调用
    python lite3_status.py --host 192.168.2.1 --user ysc

依赖: paramiko (pip install paramiko)
凭据: 默认使用官方手册《Lite3_MotionSDK README_ZH.md》4.2 节的出厂默认账号；
      可用环境变量 LITE3_SSH_PASSWORD 覆盖 ysc 的密码。
"""

import argparse
import json
import re
import socket
import sys
import time

try:
    import paramiko
except ImportError:
    sys.exit("缺少依赖 paramiko，请先执行: python -m pip install paramiko")

# 官方手册给出的三组默认凭据（密码来源：Lite3_MotionSDK README_ZH.md 4.2 节）
DEFAULT_CREDENTIALS = [
    ("ysc", "'"),
    ("user", "123456"),
    ("firefly", "firefly"),
]
DEFAULT_HOSTS = ["192.168.2.1", "192.168.1.120"]
PORT = 22
BATTERY_RE = re.compile(
    r"\[(\d{4}-\d{2}-\d{2} \d{2}:\d{2}:\d{2}\.\d+(?:\.\d+)?)\].*"
    r"\[Battery\]\s*SoC\s*=\s*(\d+)\s*%,\s*Volt\s*=\s*([+-]?[\d.]+)V,\s*Temp\s*([+-]?\d+)",
    re.IGNORECASE,
)


def connect(host, user, password, timeout=5):
    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    client.connect(
        host, port=PORT, username=user, password=password,
        timeout=timeout, allow_agent=False, look_for_keys=False,
    )
    return client


def open_connection(host=None, user=None, password=None):
    hosts = [host] if host else DEFAULT_HOSTS
    creds = []
    if user:
        creds.append((user, password if password is not None else "'"))
    else:
        env_pwd = __import__("os").environ.get("LITE3_SSH_PASSWORD")
        creds = [("ysc", env_pwd or DEFAULT_CREDENTIALS[0][1])] + DEFAULT_CREDENTIALS[1:]

    errors = []
    for h in hosts:
        for u, p in creds:
            try:
                return connect(h, u, p), h, u
            except Exception as e:  # noqa: BLE001
                errors.append(f"{u}@{h}: {type(e).__name__}: {e}")
    raise RuntimeError("无法连接运动主机，请检查网络与凭据：\n" + "\n".join(errors[:6]))


def fetch_battery(client):
    cmd = (
        "date '+%Y-%m-%d %H:%M:%S'; "
        "f=$(ls -t ~/jy_exe/log/*/deeprcs.*.log 2>/dev/null | head -1); "
        "echo \"LOGFILE=$f\"; "
        "if [ -n \"$f\" ]; then grep -i '\\[Battery\\]' \"$f\" | tail -1; fi"
    )
    _, stdout, stderr = client.exec_command(cmd, timeout=10)
    out = stdout.read().decode(errors="replace")
    err = stderr.read().decode(errors="replace")
    lines = [l.strip() for l in out.splitlines() if l.strip()]
    host_time = lines[0] if lines else ""
    logfile = next((l.split("=", 1)[1] for l in lines if l.startswith("LOGFILE=")), "")
    line = next((l for l in lines if "[Battery]" in l), "")
    m = BATTERY_RE.search(line)
    if not m:
        raise RuntimeError(f"未解析到电池记录；主机时间={host_time} 日志={logfile} 原始行={line} stderr={err[:200]}")
    return {
        "soc_percent": int(m.group(2)),
        "voltage_v": float(m.group(3)),
        "temperature_c": int(m.group(4)),
        "sample_time": m.group(1),
        "host_time": host_time,
        "logfile": logfile,
    }


def main():
    ap = argparse.ArgumentParser(description="查询云深处绝影 Lite3 机器狗电量")
    ap.add_argument("--host", help="运动主机 IP，默认自动探测 192.168.2.1 / 192.168.1.120")
    ap.add_argument("--user", help="SSH 用户名，默认自动尝试官方默认账号")
    ap.add_argument("--password", help="SSH 密码，默认使用官方默认密码或环境变量 LITE3_SSH_PASSWORD")
    ap.add_argument("--watch", type=float, metavar="SEC", help="每隔 SEC 秒持续刷新")
    ap.add_argument("--json", action="store_true", help="以 JSON 格式输出")
    args = ap.parse_args()
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(line_buffering=True)

    client, host, user = open_connection(args.host, args.user, args.password)
    try:
        while True:
            try:
                info = fetch_battery(client)
                info["motion_host"] = host
                if args.json:
                    print(json.dumps(info, ensure_ascii=False))
                else:
                    print(
                        f"电量: {info['soc_percent']}%  |  电压: {info['voltage_v']:+.1f} V  |  "
                        f"电池温度: {info['temperature_c']} °C"
                    )
                    print(
                        f"采样时间: {info['sample_time']}  (运动主机 {host}, 用户 {user})\n"
                        f"日志来源: {info['logfile']}"
                    )
            except Exception as e:  # noqa: BLE001
                print(f"读取失败: {e}", file=sys.stderr)
            if not args.watch:
                break
            time.sleep(args.watch)
    except KeyboardInterrupt:
        pass
    finally:
        client.close()


if __name__ == "__main__":
    main()
