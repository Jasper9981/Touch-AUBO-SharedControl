#!/usr/bin/env python3
"""只检查地址、路由与 TCP 连通性；不登录 SDK、不发送机器人控制数据。"""
import argparse
import ipaddress
import json
import shutil
import socket
import subprocess
import sys
from pathlib import Path


def command(args):
    try:
        result = subprocess.run(args, capture_output=True, text=True, timeout=5)
        return result.returncode, result.stdout.strip(), result.stderr.strip()
    except (OSError, subprocess.TimeoutExpired) as exc:
        return -1, '', str(exc)


def tunnel_route(route):
    """隧道接口并非机器人有线直连，TCP 成功也不能确认控制柜身份。"""
    return bool(route) and str(route.get('dev', '')).startswith(('tun', 'tap', 'wg'))


def neighbors(ip, address, route):
    """TCP/Ping 触发邻居解析后，检查直连目标的 ARP 状态；不扫描其他地址。"""
    if not ip or not route or route.get('gateway') or not route.get('dev') or tunnel_route(route):
        return
    print('\nARP 邻居检查（直连目标）:', flush=True)
    code, out, err = command([ip, '-j', 'neigh', 'show', 'to', str(address), 'dev', route['dev']])
    if code != 0:
        print(err or out or '读取失败', flush=True)
        return
    try:
        entries = json.loads(out)
    except ValueError:
        print(out or '无输出', flush=True)
        return
    if not entries:
        print('没有邻居记录，尚不能确认目标的二层连通性。', flush=True)
    for entry in entries:
        raw = entry.get('state', [])
        states = raw if isinstance(raw, list) else [raw]
        mac = entry.get('lladdr')
        print('IP=%s MAC=%s 状态=%s' % (entry.get('dst'), mac or '未解析', ','.join(states)), flush=True)
        if any(s in ('FAILED', 'INCOMPLETE') for s in states):
            print('目标 MAC 尚未成功解析。先核对示教器当前 IP、控制柜网口和网线连接；此时不能只归因于 SDK 服务。', flush=True)
        elif mac:
            print('已有目标 MAC 记录；若 Ping 成功而 TCP 超时，重点核对控制柜 SDK 服务、端口或访问过滤。', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('robot_ip', nargs='?', default='192.168.10.2')
    parser.add_argument('port', nargs='?', type=int, default=8899)
    parser.add_argument('--route-only', action='store_true', help='仅检查路由，不 Ping、不建立 TCP 连接')
    args = parser.parse_args()
    try:
        address = ipaddress.IPv4Address(args.robot_ip)
    except ipaddress.AddressValueError:
        parser.error('请输入有效 IPv4 地址')
    if not 1 <= args.port <= 65535:
        parser.error('端口应在 1–65535 范围内')
    mode = '仅路由检查，不建立连接' if args.route_only else '仅网络检查，不发送机器人控制数据'
    print('目标: %s:%d（%s）' % (address, args.port, mode), flush=True)
    ip = shutil.which('ip')
    route = None
    if ip:
        code, out, err = command([ip, '-br', '-4', 'addr', 'show'])
        print('\n本机 IPv4 地址:\n' + (out or err or '无输出'), flush=True)
        code, out, err = command([ip, '-j', '-4', 'route', 'get', str(address)])
        print('\n到机器人的路由:', flush=True)
        if code == 0:
            try:
                route = json.loads(out)[0]
                print('网卡=%s 本机源地址=%s 网关=%s' %
                      (route.get('dev', '?'), route.get('prefsrc', route.get('src', '?')),
                       route.get('gateway', '直连')), flush=True)
                if not tunnel_route(route):
                    try:
                        carrier = (Path('/sys/class/net') / route.get('dev', '') / 'carrier').read_text().strip()
                        print('网卡物理链路: ' + ('已连接' if carrier == '1' else '未连接'), flush=True)
                    except OSError:
                        pass
                if tunnel_route(route):
                    print('提示：当前走隧道接口，请核对机器人网段是否被 VPN/TUN 路由接管。', flush=True)
            except (ValueError, IndexError, TypeError):
                print(out, flush=True)
        else:
            print(err or out or '无法获得路由', flush=True)
    else:
        print('未找到 ip 命令，跳过地址/路由检查。', flush=True)
    if args.route_only:
        if not route or not route.get('dev'):
            print('ROUTE_UNKNOWN：无法确认机器人路由，请在本机终端检查网络配置。', flush=True)
            return 2
        if tunnel_route(route) or route.get('dev') == 'lo':
            print('ROUTE_BLOCKED：当前未走机器人有线链路，已阻止 SDK 登录；请先核对机器人网卡地址及路由。', flush=True)
            return 2
        print('ROUTE_OK：未发现 TUN/TAP/WireGuard/回环路径；尚未验证 SDK 登录。', flush=True)
        return 0
    ping = shutil.which('ping')
    if ping:
        print('\nPing 检查（失败不一定代表主机离线，可能禁用了 ICMP）:', flush=True)
        code, out, err = command([ping, '-n', '-c', '2', '-W', '1', str(address)])
        print(out or err or '无输出', flush=True)
    print('\nTCP 服务检查:', flush=True)
    try:
        with socket.create_connection((str(address), args.port), timeout=3):
            if tunnel_route(route):
                print('TCP_ROUTE_UNCONFIRMED：隧道路由返回可连接，仍未确认连接到机器人。请先核对有线网卡地址与路由。', flush=True)
                return 2
            print('TCP_OK：端口可建立连接；尚未验证 SDK 登录或控制权限。', flush=True)
        neighbors(ip, address, route)
        return 0
    except ConnectionRefusedError:
        reason = '连接被拒绝：目标或中间设备拒绝该端口，请核对控制柜 SDK 服务和端口。'
    except (socket.timeout, TimeoutError):
        reason = '连接超时：核对网线、IP/子网、路由、防火墙以及控制柜 SDK 服务。'
    except PermissionError:
        reason = '当前环境禁止创建网络套接字，请在本机普通桌面终端运行此脚本。'
    except OSError as exc:
        reason = '网络错误：%s' % exc
    print('TCP_FAILED：' + reason, flush=True)
    neighbors(ip, address, route)
    return 1


if __name__ == '__main__':
    sys.exit(main())
