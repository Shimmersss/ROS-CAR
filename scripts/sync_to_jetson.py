#!/usr/bin/env python3
"""Allowlisted one-way sync. Defaults to dry-run; no deletion or remote execution.

Only files Git tracks, or would track (untracked but not ignored), under the allowlist are sent:
anything .gitignore / .git/info/exclude ignores, such as aiui.cfg or .pytest_cache, stays local.
"""
import argparse
import fnmatch
import ipaddress
import os
from pathlib import Path
import platform
import re
import shlex
import socket
import subprocess
import sys
import tempfile

# Clash/Surge-style TUN proxies: fake-IP range and tunnel interfaces.
FAKE_IP = ipaddress.ip_network('198.18.0.0/15')


def route_of(address):
    """(interface, gateway) the system uses for address, or None when it cannot be determined."""
    try:
        if platform.system() == 'Darwin':
            text = subprocess.check_output(['route', '-n', 'get', address], text=True, timeout=3)
            fields = dict(line.strip().split(': ', 1) for line in text.splitlines() if ': ' in line)
            return fields.get('interface', ''), fields.get('gateway', '')
        words = subprocess.check_output(['ip', 'route', 'get', address], text=True, timeout=3).split()
        pick = lambda key: words[words.index(key)+1] if key in words[:-1] else ''
        return pick('dev'), pick('via')
    except (OSError, subprocess.SubprocessError):
        return None


def tunnel_reason(host):
    """Why a LAN target is not reached directly (proxy TUN), or '' when the route looks direct."""
    try:
        address = ipaddress.ip_address(socket.gethostbyname(host))
    except (OSError, ValueError):
        return ''  # e.g. an ssh_config alias; leave it to ssh
    if address in FAKE_IP:
        return f'{host} 解析到代理假 IP {address}'
    if not address.is_private or address.is_loopback:
        return ''
    route = route_of(str(address))
    if route is None:
        return ''
    interface, gateway = route
    try:
        fake_gateway = ipaddress.ip_address(gateway) in FAKE_IP
    except ValueError:  # empty or a link-local name such as link#14
        fake_gateway = False
    if interface.startswith(('utun', 'tun')) or fake_gateway:
        return f'去往 {address} 的流量走 {interface}（网关 {gateway or "无"}），像是代理 TUN 接管了局域网'
    return ''


# ros2_ws/src includes roscar_interfaces/roscar_api; docs includes the public API manual.
PATHS = ['README.md', 'AGENTS.md', 'WORKLOG.md', '人体跟随感知方案.md',
         'ros2_ws/src', 'scripts', 'tests', 'docs', 'foxglove',
         'deploy/README.md', 'deploy/humble-test.Dockerfile', 'deploy/radar-test.Dockerfile', 'deploy/navigation-test.Dockerfile', 'deploy/chassis-test.Dockerfile', 'deploy/systemd', 'deploy/patches', 'deploy/udev',
         'models/manifest.json', 'models/weights/README.md',
         'data/catalog', 'data/recordings/README.md']
# Kept on top of the Git filter, both in the planned list and as rsync excludes.
EXCLUDES = ['__pycache__', '*.pyc', '.DS_Store', 'local.*', '.env', '.env.*']


def planned_files(root, paths=PATHS):
    """Sorted relative paths to send: tracked or untracked-but-not-ignored files under paths."""
    try:
        listed = subprocess.run(
            ['git', '-C', str(root), 'ls-files', '-z', '--cached', '--others', '--exclude-standard',
             '--', *paths], check=True, capture_output=True).stdout
    except (OSError, subprocess.CalledProcessError) as exc:
        raise SystemExit(f'无法用 git 列出待同步文件（{exc}）；同步必须在 Git 工作区内运行以排除被忽略的文件。')
    files = set()
    for raw in listed.split(b'\0'):
        name = os.fsdecode(raw)
        if not name or '\n' in name:
            continue
        if any(fnmatch.fnmatch(part, pattern) for part in name.split('/') for pattern in EXCLUDES):
            continue
        full = Path(root, name)
        # Skip tracked files deleted from the working tree, and submodule or nested-repo directories.
        if full.is_symlink() or full.is_file():
            files.add(name)
    return sorted(files)


def rsync_command(list_file, host, dest, apply=False):
    """rsync reading the planned list; no --delete of any kind."""
    cmd = ['rsync', '-azR', '--itemize-changes', f'--files-from={list_file}']
    cmd += [f'--exclude={pattern}' for pattern in EXCLUDES]
    if not apply:
        cmd.append('--dry-run')
    return cmd + ['.', f'{host}:{dest.rstrip("/")}/']


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', required=True, help='user@hostname or user@IPv4')
    parser.add_argument('--dest', required=True, help='absolute dedicated project directory')
    parser.add_argument('--apply', action='store_true')
    parser.add_argument('--allow-tunnel', action='store_true',
                        help='目标确实经 VPN 隧道可达时跳过代理路由检查')
    args = parser.parse_args()
    if not re.fullmatch(r'[A-Za-z0-9_][A-Za-z0-9_.-]*@[A-Za-z0-9][A-Za-z0-9.-]*', args.host):
        parser.error('host 必须为 user@hostname 或 user@IPv4')
    if not re.fullmatch(r'/[A-Za-z0-9_./-]+', args.dest):
        parser.error('dest 必须为不含空格的绝对项目路径')
    dest = Path(args.dest)
    if '..' in dest.parts or len(dest.parts) < 4 or dest.name in {'.', '..'}:
        parser.error('请指定如 /home/user/ROSCAR 的专用项目子目录')
    reason = '' if args.allow_tunnel else tunnel_reason(args.host.split('@', 1)[1])
    if reason:
        sys.exit(f'{reason}。SSH 会被代理接住而连不到小车：关闭代理 TUN/增强模式或设局域网直连后重试；'
                 '确属 VPN 可加 --allow-tunnel。')
    root = Path(__file__).resolve().parents[1]
    files = planned_files(root)
    if not files:
        sys.exit('白名单内没有可同步的文件。')
    with tempfile.TemporaryDirectory(prefix='roscar-sync-') as folder:
        list_file = Path(folder, 'files.txt')
        list_file.write_bytes(b''.join(os.fsencode(name) + b'\n' for name in files))
        cmd = rsync_command(list_file, args.host, args.dest, args.apply)
        print(('实际同步' if args.apply else '同步预览') + f'（{len(files)} 个 Git 未忽略文件）: '
              + shlex.join(cmd), flush=True)
        try:
            subprocess.run(cmd, cwd=root, check=True)
        except subprocess.CalledProcessError as exc:
            sys.exit(f'rsync 失败（退出码 {exc.returncode}）；255 通常是 SSH 连不上：检查小车是否开机、地址和路由。')


if __name__ == '__main__':
    main()
