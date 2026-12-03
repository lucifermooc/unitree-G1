#!/usr/bin/env python3
"""持续按秒采样当前系统所有 CPU 占用（默认 1s 采样一次，直到 Ctrl+C 结束），
汇总后先单独展示当前工程 ROS 2 节点总占用（均值与峰值），再展示其余高占用节点与分时曲线。

零第三方依赖（仅 Python 标准库），可直接拷到机器人宿主机或 Docker 容器中运行，
也支持在开发机上通过 `--ssh` 远端持续采集并在 Ctrl+C 结束时自动在本地生成 HTML 报告。

用法示例:
  python3 ros2_cpu_stat.py                         # 本地 1s/次持续采样，Ctrl+C 结束并生成 HTML
  python3 ros2_cpu_stat.py --ssh g1-orin           # 远端 1s/次持续采样，Ctrl+C 后本地生成 HTML
  python3 ros2_cpu_stat.py --ssh g1-orin -d 10     # 1s/次采样共 10 秒后自动结束
  python3 ros2_cpu_stat.py -i 0.5 -o report.html   # 每 0.5s 采样一次，指定输出路径
  python3 ros2_cpu_stat.py -f markdown             # 输出 Markdown 表格到终端
  python3 ros2_cpu_stat.py -f tsv                  # 输出制表符分隔（可粘入 Excel）
  python3 ros2_cpu_stat.py -f json                 # 输出完整聚合 JSON（含逐秒时间序列）
"""

import argparse
from datetime import datetime
import html
import json
import os
from pathlib import Path
import re
import select
import shlex
import shutil
import signal
import subprocess
import sys
import threading
import time
import unicodedata

DEFAULT_WORKSPACE_HINTS = (
    '/opt/G1/',
    'lighting_ws',
    'lightning_ws',
    'unitree-G1',
)

SYSTEM_PACKAGES = {
    'aid_costmap_plugin',
    'aid_nav_shim_controller',
    'aid_navigation2',
    'aid_robot_py',
    'g1_nav_bridge',
    'g1_sim',
    'lightning',
    'livox_ros_driver2',
    'loc_global_init',
    'point_filter',
    'realsense2_camera',
    'robot_bringup',
    'robot_state_publisher',
    'rosapi',
    'rosbridge_server',
    'semantic_map_ros',
}

KNOWN_EXE_NODE_ALIASES = {
    'run_slam_online': ('/lightning_slam',),
    'run_loc_online': ('/lightning_slam', '/lightning_loc'),
    'xinyuan-ros-shared': ('/xinyuan_realsense',),
}

PYTHON_BIN_RE = re.compile(r'^python(?:\d+(?:\.\d+)*)?$')
PKG_EXE_RE = re.compile(
    r'(?:^|/)(?:install|opt/ros)/[^/]+/lib/([^/]+)/([^/]+)$'
)


def display_width(text):
    """计算字符串在终端中的显示宽度（中日韩全角字符占 2 列）。"""
    width = 0
    for ch in text:
        if unicodedata.combining(ch):
            continue
        width += 2 if unicodedata.east_asian_width(ch) in ('W', 'F') else 1
    return width


def pad_cell(text, target_width, align='left'):
    """按终端显示宽度补齐空格。"""
    text = str(text)
    pad = max(0, target_width - display_width(text))
    if align == 'right':
        return ' ' * pad + text
    if align == 'center':
        left = pad // 2
        return ' ' * left + text + ' ' * (pad - left)
    return text + ' ' * pad


def read_cpu_stat():
    """读取 /proc/stat 中整机及各核 jiffies。"""
    stats = {}
    with open('/proc/stat', 'r', encoding='utf-8') as f:
        for line in f:
            if not line.startswith('cpu'):
                break
            parts = line.split()
            vals = [int(x) for x in parts[1:]]
            total = sum(vals)
            idle = vals[3] + (vals[4] if len(vals) > 4 else 0)
            user = vals[0] + (vals[1] if len(vals) > 1 else 0)
            sys_t = vals[2] if len(vals) > 2 else 0
            irq = (vals[5] if len(vals) > 5 else 0) + (
                vals[6] if len(vals) > 6 else 0
            )
            stats[parts[0]] = (total, idle, user, sys_t, irq)
    return stats


def read_meminfo_mib():
    """读取 /proc/meminfo 内存概览（MiB）。"""
    info = {}
    try:
        with open('/proc/meminfo', 'r', encoding='utf-8') as f:
            for line in f:
                parts = line.split()
                if len(parts) >= 2:
                    info[parts[0].rstrip(':')] = int(parts[1]) / 1024.0
    except OSError:
        pass
    total = info.get('MemTotal', 0.0)
    avail = info.get('MemAvailable', info.get('MemFree', 0.0))
    return total, max(0.0, total - avail), avail


def read_uptime_str():
    """读取系统运行时长与负载均值。"""
    uptime_str = ''
    load_str = ''
    try:
        secs = int(float(Path('/proc/uptime').read_text().split()[0]))
        days, rem = divmod(secs, 86400)
        hours, rem = divmod(rem, 3600)
        mins = rem // 60
        uptime_str = (f'{days}d ' if days else '') + f'{hours}h {mins}m'
    except (OSError, ValueError, IndexError):
        pass
    try:
        parts = Path('/proc/loadavg').read_text().split()
        load_str = ', '.join(parts[:3])
    except (OSError, IndexError):
        pass
    return uptime_str, load_str


def read_hardware_meta():
    """读取 CPU 频率与 Jetson 功耗模式（best-effort）。"""
    freqs = []
    for p in sorted(Path('/sys/devices/system/cpu').glob('cpu[0-9]*/cpufreq/scaling_cur_freq')):
        try:
            freqs.append(int(p.read_text().strip()) / 1000.0)
        except (OSError, ValueError):
            pass
    freq_str = f'{(sum(freqs) / len(freqs)) / 1000.0:.2f} GHz' if freqs else ''

    power_mode = ''
    if shutil.which('nvpmodel'):
        try:
            res = subprocess.run(
                ['nvpmodel', '-q'],
                capture_output=True, text=True, timeout=2, check=False,
            )
            for line in res.stdout.splitlines():
                if 'NV Power Mode:' in line:
                    power_mode = line.split(':', 1)[1].strip()
                    break
        except (OSError, subprocess.TimeoutExpired):
            pass
    return freq_str, power_mode


def parse_proc_stat(pid):
    """解析 /proc/<pid>/stat（安全处理带空格或括号的 comm）。"""
    with open(f'/proc/{pid}/stat', 'r', encoding='utf-8', errors='replace') as f:
        raw = f.read()
    rp = raw.rfind(')')
    lp = raw.find('(')
    if rp == -1 or lp == -1:
        raise ValueError('malformed stat')
    comm = raw[lp + 1:rp]
    rest = raw[rp + 2:].split()
    ppid = int(rest[1])
    utime = int(rest[11])
    stime = int(rest[12])
    threads = int(rest[17])
    starttime = int(rest[19])
    rss_pages = int(rest[21])
    return comm, ppid, utime + stime, threads, starttime, rss_pages


def read_cmdline(pid):
    """读取 /proc/<pid>/cmdline 为参数列表。"""
    with open(f'/proc/{pid}/cmdline', 'rb') as f:
        data = f.read()
    if not data:
        return []
    return [
        tok.decode('utf-8', 'replace')
        for tok in data.rstrip(b'\x00').split(b'\x00')
        if tok
    ]


def read_cgroup(pid):
    """读取 /proc/<pid>/cgroup。"""
    try:
        with open(f'/proc/{pid}/cgroup', 'r', encoding='utf-8', errors='replace') as f:
            return f.read().strip()
    except OSError:
        return ''


def read_maps_is_ros(pid):
    """通过 /proc/<pid>/maps 判断进程是否加载了 ROS 2 运行时库。"""
    markers = (
        'librcl',
        'rclpy',
        'rmw_cyclonedds',
        'rmw_fastrtps',
        'rmw_zenoh',
        'librcutils',
        '/opt/ros/',
    )
    try:
        with open(f'/proc/{pid}/maps', 'r', encoding='utf-8', errors='replace') as f:
            for line in f:
                if any(m in line for m in markers):
                    return True
    except OSError:
        pass
    return False


def snapshot_counters():
    """轻量快照：仅读取 /proc/<pid>/stat（用于 1s 周期循环内低开销采样）。"""
    procs = {}
    for entry in os.listdir('/proc'):
        if not entry.isdigit():
            continue
        pid = int(entry)
        try:
            comm, ppid, ticks, threads, starttime, rss_pages = parse_proc_stat(pid)
            procs[pid] = {
                'pid': pid,
                'comm': comm,
                'ppid': ppid,
                'ticks': ticks,
                'threads': threads,
                'starttime': starttime,
                'rss_pages': rss_pages,
            }
        except (OSError, ValueError, IndexError):
            continue
    return procs


def get_ancestors(procs, pid):
    """返回 pid 的所有祖先 PID 集合（含自身）。"""
    seen = set()
    cur = pid
    while cur > 1 and cur not in seen:
        seen.add(cur)
        info = procs.get(cur)
        if not info:
            break
        cur = info['ppid']
    return seen


def is_launcher_or_cli(argv, cmd):
    """判断是否为 ros2 launch / ros2cli / docker exec 外壳而非 ROS 2 节点本体。"""
    if not argv:
        return False
    if 'ros2cli.daemon' in cmd:
        return True
    if os.path.basename(argv[0]) == 'docker' and 'exec' in argv[1:3]:
        return True
    if any(a.endswith('/bin/ros2') or a == 'ros2' for a in argv[:2]):
        return True
    return False


def is_ros2_process(pid, argv, cmd, excluded_pids):
    """判断一个进程是否为 ROS 2 节点进程。"""
    if pid in excluded_pids:
        return False
    if not cmd or is_launcher_or_cli(argv, cmd):
        return False
    if read_maps_is_ros(pid):
        return True
    if '--ros-args' in argv or '/opt/ros/' in cmd:
        return True
    if '/install/' in cmd and '/lib/' in cmd:
        return True
    return False


def extract_exe_and_pkg(argv, comm):
    """从命令行提取真实可执行文件路径、包名与可执行名。"""
    if not argv:
        return '', comm, '', comm
    idx = 0
    first = os.path.basename(argv[0])
    if first == 'env' and len(argv) > 1:
        idx = 1
        first = os.path.basename(argv[idx])
    if PYTHON_BIN_RE.match(first) and len(argv) > idx + 1:
        for cand in argv[idx + 1:]:
            if not cand.startswith('-'):
                exe_path = cand
                break
        else:
            exe_path = argv[0]
    else:
        exe_path = argv[0]

    exe_name = os.path.basename(exe_path) or comm
    pkg = ''
    m = PKG_EXE_RE.search(exe_path)
    if m:
        pkg, exe_name = m.group(1), m.group(2)
    else:
        m2 = re.search(r'/install/([^/]+)/', exe_path)
        if m2:
            pkg = m2.group(1)

    if pkg and pkg == exe_name:
        pkg_exe = pkg
    elif pkg:
        pkg_exe = f'{pkg} / {exe_name}'
    else:
        pkg_exe = exe_name
    return exe_path, exe_name, pkg, pkg_exe


def extract_ros_node_from_argv(argv):
    """从 --ros-args 中解析 __node:= 与 __ns:= 构成的完整节点名。"""
    node_name = None
    ns = ''
    for i, tok in enumerate(argv):
        pair = None
        if tok in ('-r', '--remap') and i + 1 < len(argv):
            pair = argv[i + 1]
        elif ':=' in tok:
            pair = tok
        if not pair:
            continue
        if pair.startswith('__node:='):
            node_name = pair.split(':=', 1)[1].strip()
        elif pair.startswith('__ns:='):
            ns = pair.split(':=', 1)[1].strip()
    if not node_name:
        return None
    if node_name.startswith('/'):
        return node_name
    ns = ns.strip('/')
    return f'/{ns}/{node_name}' if ns else f'/{node_name}'


def detect_docker_containers():
    """读取运行中的 Docker 容器 ID 前缀与名称映射（best-effort）。"""
    mapping = {}
    if not shutil.which('docker'):
        return mapping
    try:
        res = subprocess.run(
            ['docker', 'ps', '--no-trunc', '--format', '{{.ID}}\t{{.Names}}'],
            capture_output=True, text=True, timeout=3, check=False,
        )
        if res.returncode == 0:
            for line in res.stdout.splitlines():
                parts = line.split('\t', 1)
                if len(parts) == 2:
                    cid, name = parts[0].strip(), parts[1].strip()
                    if cid and name:
                        mapping[cid[:12]] = name
    except (OSError, subprocess.TimeoutExpired):
        pass
    return mapping


def detect_env_tag(cgroup, docker_map):
    """从 cgroup 推断进程运行环境标签（宿主机 / 容器名）。"""
    for short_id, cname in docker_map.items():
        if short_id in cgroup:
            return cname
    if 'docker' in cgroup:
        return 'docker'
    return 'host'


def detect_ros2_node_list(container_hint=''):
    """无守护进程地查询当前活跃 `ros2 node list --no-daemon -a`。"""
    ros_cmd = (
        '[ -f /etc/g1_env.sh ] && source /etc/g1_env.sh >/dev/null 2>&1 || true; '
        'for s in /opt/ros/*/setup.bash; do [ -f "$s" ] && source "$s"; done; '
        'for ws in /opt/G1/lighting_ws /opt/G1/lightning_ws; do '
        '  [ -f "$ws/install/setup.bash" ] && source "$ws/install/setup.bash"; '
        'done; '
        'timeout 8 ros2 node list --no-daemon -a 2>/dev/null'
    )
    commands = []
    if shutil.which('docker'):
        containers = []
        if container_hint:
            containers.append(container_hint)
        else:
            try:
                res = subprocess.run(
                    ['docker', 'ps', '--format', '{{.Names}}'],
                    capture_output=True, text=True, timeout=3, check=False,
                )
                if res.returncode == 0:
                    names = [n.strip() for n in res.stdout.splitlines() if n.strip()]
                    containers = sorted(names, key=lambda n: (0 if n == 'g1' else 1, n))
            except (OSError, subprocess.TimeoutExpired):
                pass
        for cname in containers:
            commands.append(['docker', 'exec', cname, 'bash', '-c', ros_cmd])

    if shutil.which('ros2') or os.path.isdir('/opt/ros'):
        local_cmd = ['bash', '-c', ros_cmd]
        if container_hint:
            commands.append(local_cmd)
        elif os.path.exists('/.dockerenv'):
            commands.insert(0, local_cmd)
        else:
            commands.append(local_cmd)

    for cmd in commands:
        try:
            res = subprocess.run(
                cmd, capture_output=True, text=True, timeout=15, check=False,
            )
        except (OSError, subprocess.TimeoutExpired):
            continue
        if res.returncode != 0:
            continue
        nodes = []
        for line in res.stdout.splitlines():
            line = line.strip()
            if not line.startswith('/'):
                continue
            if line.startswith('/_ros2cli_') or line.startswith('/_ros2_daemon'):
                continue
            nodes.append(line)
        if nodes:
            return sorted(set(nodes))
    return []


def match_node_names(metas, active_nodes, occupied_names=()):
    """用 `ros2 node list` 补全命令行里未显式指定 `__node:=` 的进程节点名。"""
    known = set(occupied_names) | {m['node_name'] for m in metas if m['node_name']}
    unmatched_nodes = [n for n in active_nodes if n not in known]

    for m in metas:
        if m['node_name']:
            continue
        exe_name = m['exe_name']
        stem = os.path.splitext(exe_name)[0]
        matched = None

        for cand in KNOWN_EXE_NODE_ALIASES.get(exe_name, ()):
            if cand in unmatched_nodes:
                matched = cand
                break

        if not matched:
            for cand in unmatched_nodes:
                tail = cand.rsplit('/', 1)[-1]
                if tail in (exe_name, stem):
                    matched = cand
                    break

        if not matched:
            head_tok = re.split(r'[-_]', stem)[0].lower()
            if len(head_tok) >= 4:
                cands = [
                    n for n in unmatched_nodes
                    if head_tok in n.rsplit('/', 1)[-1].lower()
                ]
                if len(cands) == 1:
                    matched = cands[0]

        if matched:
            m['node_name'] = matched
            m['node_inferred'] = False
            unmatched_nodes.remove(matched)
        else:
            m['node_name'] = f'/{stem}'
            m['node_inferred'] = True

    return unmatched_nodes


def classify_system_node(meta, cmd_lookup, workspace_hints):
    """判断 ROS 2 节点是否属于当前工程（工作区路径、launch 祖先链或已知工程包）。"""
    exe_path = meta['exe_path']
    cmd = meta['cmd']
    if any(h and (h in exe_path or h in cmd) for h in workspace_hints):
        return True
    if meta['pkg'] in SYSTEM_PACKAGES or meta['pkg'].startswith('nav2_'):
        return True
    cur = meta['ppid']
    seen = set()
    while cur > 1 and cur not in seen:
        seen.add(cur)
        parent = cmd_lookup.get(cur)
        if not parent:
            break
        pcmd, pppid = parent
        if any(h and h in pcmd for h in workspace_hints):
            return True
        if any(pkg in pcmd for pkg in SYSTEM_PACKAGES):
            return True
        cur = pppid
    return False


def detect_running_mode(cmds):
    """根据当前存活的 launch/节点推断运行模式。"""
    joined = '\n'.join(cmds)
    modes = []
    if 'run_slam_online' in joined or 'g1_mapping.launch.py' in joined:
        modes.append('mapping（建图）')
    if 'run_loc_online' in joined or 'g1_localization.launch.py' in joined:
        modes.append('localization（定位）')
    if 'g1_navigation' in joined or 'controller_server' in joined:
        modes.append('navigation（导航）')
    return ' + '.join(modes) if modes else 'unknown / custom'


class ProcessInspector:
    """缓存进程静态元数据，避免 1s 循环内重复读 /proc/<pid>/maps 与 cmdline。"""

    def __init__(self, args, docker_map):
        self.args = args
        self.docker_map = docker_map
        self.workspace_hints = tuple(DEFAULT_WORKSPACE_HINTS) + tuple(args.workspace or ())
        self.cache = {}  # (pid, starttime) -> meta dict
        self.active_nodes = [] if args.no_ros2_cli else detect_ros2_node_list(args.container)
        self.unmatched_nodes = list(self.active_nodes)

    def inspect_snapshot(self, procs, excluded_pids):
        """解析快照中新出现的进程并补全节点名。"""
        cmd_lookup = {}
        new_ros = []
        for pid, p in procs.items():
            key = (pid, p['starttime'])
            if key in self.cache:
                meta = self.cache[key]
                cmd_lookup[pid] = (meta['cmd'], p['ppid'])
                continue

            try:
                argv = read_cmdline(pid)
                cg = read_cgroup(pid)
            except OSError:
                argv, cg = [], ''
            cmd = ' '.join(argv)
            cmd_lookup[pid] = (cmd, p['ppid'])

            if pid in excluded_pids:
                meta = {'kind': 'ignored', 'key': f'{pid}:{p["starttime"]}', 'pid': pid, 'cmd': cmd}
                self.cache[key] = meta
                continue

            if is_launcher_or_cli(argv, cmd):
                meta = {'kind': 'launcher', 'key': f'{pid}:{p["starttime"]}', 'pid': pid, 'cmd': cmd}
                self.cache[key] = meta
                continue

            if is_ros2_process(pid, argv, cmd, excluded_pids):
                exe_path, exe_name, pkg, pkg_exe = extract_exe_and_pkg(argv, p['comm'])
                node_name = extract_ros_node_from_argv(argv)
                meta = {
                    'kind': 'ros2',
                    'key': f'{pid}:{p["starttime"]}',
                    'pid': pid,
                    'ppid': p['ppid'],
                    'env': detect_env_tag(cg, self.docker_map),
                    'exe_path': exe_path,
                    'exe_name': exe_name,
                    'pkg': pkg,
                    'pkg_exe': pkg_exe,
                    'node_name': node_name,
                    'node_inferred': False,
                    'cmd': cmd,
                }
                new_ros.append(meta)
                self.cache[key] = meta
            else:
                is_kernel = not argv
                exe_path, exe_name, _, _ = extract_exe_and_pkg(argv, p['comm'])
                meta = {
                    'kind': 'kernel' if is_kernel else 'service',
                    'key': f'{pid}:{p["starttime"]}',
                    'pid': pid,
                    'ppid': p['ppid'],
                    'env': 'kernel' if is_kernel else detect_env_tag(cg, self.docker_map),
                    'name': p['comm'] if is_kernel else exe_name,
                    'exe_path': exe_path,
                    'cmd': cmd or f"[{p['comm']}]",
                }
                self.cache[key] = meta

        for m in new_ros:
            m['is_system'] = classify_system_node(m, cmd_lookup, self.workspace_hints)

        if new_ros and self.active_nodes:
            alive_ros = [
                self.cache[(pid, p['starttime'])]
                for pid, p in procs.items()
                if (pid, p['starttime']) in self.cache and self.cache[(pid, p['starttime'])].get('kind') == 'ros2'
            ]
            occupied = {m['node_name'] for m in alive_ros if m['node_name']}
            self.unmatched_nodes = match_node_names(alive_ros, self.active_nodes, occupied)
        elif new_ros:
            for m in new_ros:
                if not m['node_name']:
                    m['node_name'] = '/' + os.path.splitext(m['exe_name'])[0]
                    m['node_inferred'] = True

        return [self.cache[(pid, p['starttime'])] for pid, p in procs.items() if (pid, p['starttime']) in self.cache]


def compute_interval_sample(idx, c1, p1, t1, c2, p2, t2, inspector, excluded_pids, hz, page_size):
    """计算一个采样周期（默认 1s）内的整机、分核与全部进程瞬时数据。"""
    dt = max(1e-6, t2 - t1)
    core_keys = sorted((k for k in c2 if k != 'cpu' and k in c1), key=lambda x: int(x[3:]))
    ncpus = max(1, len(core_keys))

    def cpu_pct_tuple(k):
        tot = max(1, c2[k][0] - c1[k][0])
        idl = c2[k][1] - c1[k][1]
        usr = c2[k][2] - c1[k][2]
        sys_t = c2[k][3] - c1[k][3]
        irq = c2[k][4] - c1[k][4]
        return {
            'core': k,
            'total_pct': 100.0 * (tot - idl) / tot,
            'user_pct': 100.0 * usr / tot,
            'sys_pct': 100.0 * sys_t / tot,
            'irq_pct': 100.0 * irq / tot,
        }

    overall_cpu = cpu_pct_tuple('cpu')
    per_core = [cpu_pct_tuple(k) for k in core_keys]
    mem_total_mib, mem_used_mib, mem_avail_mib = read_meminfo_mib()

    inspector.inspect_snapshot(p2, excluded_pids)

    proc_entries = []
    for pid, v2 in p2.items():
        key = (pid, v2['starttime'])
        v1 = p1.get(pid)
        if not v1 or v1['starttime'] != v2['starttime']:
            continue
        meta = inspector.cache.get(key)
        if not meta or meta['kind'] in ('ignored', 'launcher'):
            continue

        dticks = max(0, v2['ticks'] - v1['ticks'])
        cpu_1core = 100.0 * (dticks / hz) / dt
        cpu_all = cpu_1core / ncpus
        rss_mb = v2['rss_pages'] * page_size / (1024.0 * 1024.0)

        entry = {
            'key': meta['key'],
            'kind': meta['kind'],
            'pid': pid,
            'threads': v2['threads'],
            'cpu_1core': cpu_1core,
            'cpu_all': cpu_all,
            'rss_mb': rss_mb,
            'env': meta['env'],
            'cmd': meta['cmd'],
        }
        if meta['kind'] == 'ros2':
            entry.update({
                'node_name': meta['node_name'],
                'node_inferred': meta['node_inferred'],
                'pkg_exe': meta['pkg_exe'],
                'is_system': meta['is_system'],
            })
        else:
            entry.update({
                'name': meta['name'],
                'exe_path': meta['exe_path'],
            })
        proc_entries.append(entry)

    return {
        'idx': idx,
        'ts': datetime.now().strftime('%H:%M:%S'),
        'dt': dt,
        'ncpus': ncpus,
        'overall_cpu': overall_cpu,
        'per_core': per_core,
        'memory': {
            'total_mib': mem_total_mib,
            'used_mib': mem_used_mib,
            'avail_mib': mem_avail_mib,
        },
        'unmatched_nodes': list(inspector.unmatched_nodes),
        'mode': detect_running_mode([m['cmd'] for m in inspector.cache.values()]),
        'procs': proc_entries,
    }


def format_live_line(sample):
    """格式化终端实时 1s 刷新状态行。"""
    ncpus = sample['ncpus']
    procs = sample['procs']
    proj = [p for p in procs if p['kind'] == 'ros2' and p.get('is_system')]
    proj_1c = sum(p['cpu_1core'] for p in proj)
    proj_all = proj_1c / ncpus
    other_1c = sum(
        p['cpu_1core'] for p in procs
        if (p['kind'] == 'ros2' and not p.get('is_system')) or (p['kind'] != 'ros2' and p['cpu_1core'] >= 1.0)
    )
    top_node = max(proj, key=lambda p: p['cpu_1core'], default=None)
    top_str = f" | Top: {top_node['node_name']} {top_node['cpu_1core']:.1f}%" if top_node else ''
    return (
        f"[{sample['ts']} #{sample['idx']:02d} | {sample['dt']:.2f}s] "
        f"本工程 ROS2: {proj_1c:6.1f}% ({proj_all:5.2f}%/{ncpus}核) | "
        f"其余高占用: {other_1c:5.1f}% | "
        f"整机CPU: {sample['overall_cpu']['total_pct']:5.2f}%{top_str}"
    )


def aggregate_samples(host_meta, samples, args):
    """把多次 1s 采样汇总为均值、峰值与时间序列，保持同一套渲染模型。"""
    if not samples:
        raise RuntimeError('未采集到任何有效采样数据')

    ncpus = host_meta['ncpus']
    total_dt = sum(s['dt'] for s in samples)
    n_samples = len(samples)

    # 整机 CPU 加权平均与峰值
    ov_total_avg = sum(s['overall_cpu']['total_pct'] * s['dt'] for s in samples) / total_dt
    ov_user_avg = sum(s['overall_cpu']['user_pct'] * s['dt'] for s in samples) / total_dt
    ov_sys_avg = sum(s['overall_cpu']['sys_pct'] * s['dt'] for s in samples) / total_dt
    ov_irq_avg = sum(s['overall_cpu']['irq_pct'] * s['dt'] for s in samples) / total_dt
    ov_total_peak = max(s['overall_cpu']['total_pct'] for s in samples)

    # 分核 CPU 平均与峰值
    core_acc = {}
    for s in samples:
        for c in s['per_core']:
            st = core_acc.setdefault(c['core'], {
                'tot': 0.0, 'usr': 0.0, 'sys': 0.0, 'irq': 0.0, 'peak': 0.0, 'dt': 0.0,
            })
            st['tot'] += c['total_pct'] * s['dt']
            st['usr'] += c['user_pct'] * s['dt']
            st['sys'] += c['sys_pct'] * s['dt']
            st['irq'] += c['irq_pct'] * s['dt']
            st['peak'] = max(st['peak'], c['total_pct'])
            st['dt'] += s['dt']

    per_core = []
    for k in sorted(core_acc, key=lambda x: int(x[3:])):
        st = core_acc[k]
        d = max(1e-6, st['dt'])
        per_core.append({
            'core': k,
            'total_pct': st['tot'] / d,
            'peak_pct': st['peak'],
            'user_pct': st['usr'] / d,
            'sys_pct': st['sys'] / d,
            'irq_pct': st['irq'] / d,
        })

    # 内存均值
    mem_total_mib = samples[-1]['memory']['total_mib']
    mem_used_mib = sum(s['memory']['used_mib'] for s in samples) / n_samples
    mem_avail_mib = sum(s['memory']['avail_mib'] for s in samples) / n_samples

    # 进程级汇总（按 (pid:starttime) 聚合）
    proc_map = {}
    timeline = []
    elapsed = 0.0
    for s in samples:
        elapsed += s['dt']
        proj_1c_tick = 0.0
        ext_1c_tick = 0.0
        svc_1c_tick = 0.0
        tick_nodes = {}

        for p in s['procs']:
            k = p['key']
            agg = proc_map.get(k)
            if not agg:
                agg = {
                    'key': k,
                    'kind': p['kind'],
                    'pid': p['pid'],
                    'env': p['env'],
                    'cmd': p['cmd'],
                    'threads': p['threads'],
                    'rss_sum': 0.0,
                    'rss_max': 0.0,
                    'cpu_dt_sum': 0.0,
                    'peak_1core': 0.0,
                    'min_1core': p['cpu_1core'],
                    'active_dt': 0.0,
                    'seen_samples': 0,
                }
                if p['kind'] == 'ros2':
                    agg.update({
                        'node_name': p['node_name'],
                        'node_inferred': p['node_inferred'],
                        'pkg_exe': p['pkg_exe'],
                        'is_system': p['is_system'],
                    })
                else:
                    agg.update({
                        'name': p['name'],
                        'exe_path': p['exe_path'],
                    })
                proc_map[k] = agg

            agg['threads'] = max(agg['threads'], p['threads'])
            agg['rss_sum'] += p['rss_mb']
            agg['rss_max'] = max(agg['rss_max'], p['rss_mb'])
            agg['cpu_dt_sum'] += p['cpu_1core'] * s['dt']
            agg['peak_1core'] = max(agg['peak_1core'], p['cpu_1core'])
            agg['min_1core'] = min(agg['min_1core'], p['cpu_1core'])
            agg['active_dt'] += s['dt']
            agg['seen_samples'] += 1

            if p['kind'] == 'ros2' and p.get('is_system'):
                proj_1c_tick += p['cpu_1core']
                tick_nodes[p['node_name']] = tick_nodes.get(p['node_name'], 0.0) + p['cpu_1core']
            elif p['kind'] == 'ros2':
                ext_1c_tick += p['cpu_1core']
            elif p['kind'] == 'service':
                svc_1c_tick += p['cpu_1core']

        timeline.append({
            'idx': s['idx'],
            'ts': s['ts'],
            'elapsed_s': round(elapsed, 2),
            'overall_pct': s['overall_cpu']['total_pct'],
            'project_1core': proj_1c_tick,
            'project_all': proj_1c_tick / ncpus,
            'ext_all': ext_1c_tick / ncpus,
            'svc_all': svc_1c_tick / ncpus,
            'nodes': tick_nodes,
        })

    ros2_records = []
    other_records = []
    for agg in proc_map.values():
        avg_1core = agg['cpu_dt_sum'] / total_dt
        alive_avg_1core = agg['cpu_dt_sum'] / max(1e-6, agg['active_dt'])
        rec = {
            'kind': agg['kind'],
            'pid': agg['pid'],
            'threads': agg['threads'],
            'cpu_1core': avg_1core,
            'alive_avg_1core': alive_avg_1core,
            'peak_1core': agg['peak_1core'],
            'min_1core': agg['min_1core'],
            'cpu_all': avg_1core / ncpus,
            'peak_all': agg['peak_1core'] / ncpus,
            'rss_mb': agg['rss_sum'] / agg['seen_samples'],
            'rss_max_mb': agg['rss_max'],
            'seen_samples': agg['seen_samples'],
            'total_samples': n_samples,
            'env': agg['env'],
            'cmd': agg['cmd'],
        }
        if agg['kind'] == 'ros2':
            rec.update({
                'node_name': agg['node_name'],
                'node_inferred': agg['node_inferred'],
                'pkg_exe': agg['pkg_exe'],
                'is_system': agg['is_system'],
            })
            ros2_records.append(rec)
        else:
            rec.update({
                'name': agg['name'],
                'exe_path': agg['exe_path'],
            })
            other_records.append(rec)

    ros2_records.sort(key=lambda r: (-r['cpu_1core'], -r['peak_1core'], r['node_name']))
    other_records.sort(key=lambda r: (-r['cpu_1core'], -r['peak_1core'], r['name']))

    for r in ros2_records:
        r['filtered_out'] = r['cpu_1core'] < args.min_cpu

    other_high = []
    for r in ros2_records:
        if not r['is_system'] and r['cpu_1core'] >= args.other_min_cpu:
            other_high.append({
                'category': '外部 ROS 2 节点',
                'category_key': 'ext_ros2',
                'name': r['node_name'],
                'detail': r['pkg_exe'],
                'env': r['env'],
                'pid': r['pid'],
                'threads': r['threads'],
                'cpu_1core': r['cpu_1core'],
                'peak_1core': r['peak_1core'],
                'cpu_all': r['cpu_all'],
                'rss_mb': r['rss_mb'],
                'seen_samples': r['seen_samples'],
                'total_samples': n_samples,
                'cmd': r['cmd'],
            })
    for r in other_records:
        if r['cpu_1core'] >= args.other_min_cpu:
            is_kern = r['kind'] == 'kernel'
            other_high.append({
                'category': '内核 / 驱动线程' if is_kern else '非 ROS 服务进程',
                'category_key': 'kernel' if is_kern else 'service',
                'name': r['name'],
                'detail': 'Linux kernel thread' if is_kern else (r['exe_path'] or r['name']),
                'env': r['env'],
                'pid': r['pid'],
                'threads': r['threads'],
                'cpu_1core': r['cpu_1core'],
                'peak_1core': r['peak_1core'],
                'cpu_all': r['cpu_all'],
                'rss_mb': r['rss_mb'],
                'seen_samples': r['seen_samples'],
                'total_samples': n_samples,
                'cmd': r['cmd'],
            })
    other_high.sort(key=lambda r: (-r['cpu_1core'], -r['peak_1core'], r['name']))

    project_nodes = [r for r in ros2_records if r['is_system']]
    ext_ros2_nodes = [r for r in ros2_records if not r['is_system']]
    proj_peak_1c = max((t['project_1core'] for t in timeline), default=0.0)

    # 选出 Top 4 热点节点用于趋势图
    top_chart_nodes = [r['node_name'] for r in project_nodes[:4]]

    return {
        'generated_at': datetime.now().strftime('%Y-%m-%d %H:%M:%S'),
        'host': host_meta['host'],
        'arch': host_meta['arch'],
        'ncpus': ncpus,
        'interval_s': args.interval,
        'sample_count': n_samples,
        'duration_s': total_dt,
        'uptime': host_meta['uptime'],
        'loadavg': host_meta['loadavg'],
        'cpu_freq': host_meta['cpu_freq'],
        'power_mode': host_meta['power_mode'],
        'mode': samples[-1]['mode'],
        'overall_cpu': {
            'total_pct': ov_total_avg,
            'peak_pct': ov_total_peak,
            'user_pct': ov_user_avg,
            'sys_pct': ov_sys_avg,
            'irq_pct': ov_irq_avg,
            'total_1core_equiv': ov_total_avg * ncpus,
        },
        'per_core': per_core,
        'memory': {
            'total_mib': mem_total_mib,
            'used_mib': mem_used_mib,
            'avail_mib': mem_avail_mib,
        },
        'records': ros2_records,
        'project_nodes': project_nodes,
        'ext_ros2_nodes': ext_ros2_nodes,
        'other_records': other_records,
        'other_high': other_high,
        'unmatched_nodes': samples[-1]['unmatched_nodes'],
        'timeline': timeline,
        'top_chart_nodes': top_chart_nodes,
        'summary': {
            'project_count': len(project_nodes),
            'project_cpu_1core': sum(r['cpu_1core'] for r in project_nodes),
            'project_peak_1core': proj_peak_1c,
            'project_peak_all': proj_peak_1c / ncpus,
            'project_cpu_all': sum(r['cpu_all'] for r in project_nodes),
            'project_rss_mb': sum(r['rss_mb'] for r in project_nodes),
            'ext_ros2_count': len(ext_ros2_nodes),
            'ext_ros2_cpu_1core': sum(r['cpu_1core'] for r in ext_ros2_nodes),
            'ext_ros2_cpu_all': sum(r['cpu_all'] for r in ext_ros2_nodes),
            'other_high_count': len(other_high),
            'other_high_cpu_1core': sum(r['cpu_1core'] for r in other_high),
            'other_high_cpu_all': sum(r['cpu_all'] for r in other_high),
            'other_svc_all': sum(r['cpu_all'] for r in other_records if r['kind'] == 'service'),
        },
    }


def make_headers(ncpus):
    return [
        '#',
        'ROS 2 节点名',
        '所属包 / 可执行文件',
        'PID',
        '线程数',
        f'均值 CPU（单核，满分 {ncpus * 100}%）',
        '峰值 Peak（单核）',
        f'均值 CPU（占整机 {ncpus} 核）',
        '内存 (RSS)',
    ]


def row_cells(idx, rec):
    return [
        str(idx),
        rec['node_name'],
        rec['pkg_exe'],
        str(rec['pid']),
        str(rec['threads']),
        f"{rec['cpu_1core']:.2f}%",
        f"{rec['peak_1core']:.2f}%",
        f"{rec['cpu_all']:.2f}%",
        f"{rec['rss_mb']:.1f} MB",
    ]


def render_markdown_table(headers, rows, aligns):
    """渲染终端与 Markdown 均对齐的表格。"""
    widths = [max(3, display_width(h)) for h in headers]
    for row in rows:
        for i, cell in enumerate(row):
            widths[i] = max(widths[i], display_width(cell))

    def fmt_line(cells):
        padded = [pad_cell(c, widths[i], aligns[i]) for i, c in enumerate(cells)]
        return '| ' + ' | '.join(padded) + ' |'

    sep = []
    for i, w in enumerate(widths):
        if aligns[i] == 'center':
            sep.append(':' + '-' * max(1, w - 2) + ':')
        elif aligns[i] == 'right':
            sep.append('-' * max(2, w - 1) + ':')
        else:
            sep.append('-' * max(3, w))

    lines = [fmt_line(headers), '| ' + ' | '.join(sep) + ' |']
    lines.extend(fmt_line(r) for r in rows)
    return '\n'.join(lines)


def format_markdown(data, args):
    ncpus = data['ncpus']
    headers = make_headers(ncpus)
    node_aligns = ['center', 'left', 'left', 'right', 'right', 'right', 'right', 'right', 'right']
    s = data['summary']
    ov = data['overall_cpu']
    mem = data['memory']

    proj_shown = [
        r for r in (data['records'] if args.no_split else data['project_nodes'])
        if not r['filtered_out']
    ]

    out = []
    out.append(
        f"### CPU 占用统计（{data['host']} / {ncpus} 核 {data['arch']}，"
        f"每 {data['interval_s']:.1f}s 采样 · 共 {data['sample_count']} 次 / {data['duration_s']:.1f}s）"
    )
    out.append(
        f"- **当前模式**: `{data['mode']}`"
        f" | **整机 CPU 均值**: **{ov['total_pct']:.2f}%**（峰值 **{ov['peak_pct']:.2f}%**；"
        f"`us {ov['user_pct']:.1f}%` / `sy {ov['sys_pct']:.1f}%` / `irq {ov['irq_pct']:.1f}%`）"
        f" | **内存**: {mem['used_mib']:.0f} / {mem['total_mib']:.0f} MiB"
    )
    out.append(
        f"- **当前工程 ROS 2 总占用**: 均值 **{s['project_cpu_1core']:.2f}%**（占整机 {ncpus} 核 **{s['project_cpu_all']:.2f}%**），"
        f"峰值 **{s['project_peak_1core']:.2f}%**（占整机 **{s['project_peak_all']:.2f}%**），共 {s['project_count']} 个节点，RSS {s['project_rss_mb']:.1f} MB"
    )
    out.append('')

    title = '#### 一、当前工程 ROS 2 节点' if not args.no_split else '#### 一、全部 ROS 2 节点'
    out.append(f"{title}（共 {len(proj_shown)} 个）")
    if proj_shown:
        rows = [row_cells(i, r) for i, r in enumerate(proj_shown, 1)]
        out.append(render_markdown_table(headers, rows, node_aligns))

    if data['unmatched_nodes']:
        out.append('')
        out.append(
            '> 注：进程内附带节点（无独立 PID）：'
            + '、'.join(f'`{n}`' for n in data['unmatched_nodes'])
        )

    other_shown = [r for r in data['other_high'] if not (args.no_split and r['category_key'] == 'ext_ros2')]
    if other_shown:
        out.append('')
        out.append(f"#### 二、其余高占用节点与进程（均值 ≥ {args.other_min_cpu:.1f}%，共 {len(other_shown)} 个）")
        oh_headers = ['#', '节点 / 进程名', '类别', '环境', 'PID', '线程数',
                      f'均值（单核，满分 {ncpus * 100}%）', '峰值 Peak', f'均值（占整机 {ncpus} 核）', '内存 (RSS)']
        oh_rows = [
            [str(i), r['name'], r['category'], r['env'], str(r['pid']),
             str(r['threads']), f"{r['cpu_1core']:.2f}%", f"{r['peak_1core']:.2f}%",
             f"{r['cpu_all']:.2f}%", f"{r['rss_mb']:.1f} MB"]
            for i, r in enumerate(other_shown, 1)
        ]
        out.append(render_markdown_table(
            oh_headers, oh_rows,
            ['center', 'left', 'left', 'center', 'right', 'right', 'right', 'right', 'right', 'right'],
        ))

    return '\n'.join(out)


def format_tsv(data, args):
    ncpus = data['ncpus']
    headers = make_headers(ncpus)[1:]
    headers.append('归属')
    lines = ['\t'.join(headers)]
    for r in data['records']:
        if r['filtered_out']:
            continue
        cells = row_cells(0, r)[1:]
        cells.append('当前工程' if r['is_system'] else '外部ROS2')
        lines.append('\t'.join(cells))
    for r in data['other_high']:
        if r['category_key'] == 'ext_ros2':
            continue
        lines.append('\t'.join([
            r['name'], r['detail'], str(r['pid']), str(r['threads']),
            f"{r['cpu_1core']:.2f}%", f"{r['peak_1core']:.2f}%", f"{r['cpu_all']:.2f}%",
            f"{r['rss_mb']:.1f} MB", r['category'],
        ]))
    s = data['summary']
    lines.append(
        f"# 当前工程 ROS2 均值 ({s['project_count']}个): 单核 {s['project_cpu_1core']:.2f}% "
        f"(峰值 {s['project_peak_1core']:.2f}%) | 占{ncpus}核 {s['project_cpu_all']:.2f}% | "
        f"整机CPU均值 {data['overall_cpu']['total_pct']:.2f}% | 采样 {data['sample_count']}次/{data['duration_s']:.1f}s"
    )
    return '\n'.join(lines)


def build_timeline_svg(timeline, top_nodes, ncpus):
    """生成内置 SVG 实时 CPU 时序趋势图（零外部库）。"""
    if len(timeline) < 2:
        return '<div class="empty-box">仅采样 1 次，采样 ≥ 2 秒时将自动绘制逐秒变化趋势图。</div>'

    w, h = 1120, 260
    pad_l, pad_r, pad_t, pad_b = 52, 24, 18, 36
    pw = w - pad_l - pad_r
    ph = h - pad_t - pad_b

    series_defs = [
        ('整机总 CPU (%)', '#0f172a', [t['overall_pct'] for t in timeline], '2.5'),
        ('当前工程 ROS 2 (占整机 %)', '#2563eb', [t['project_all'] for t in timeline], '2.5'),
    ]
    palette = ['#ef4444', '#f59e0b', '#0d9488', '#8b5cf6']
    for idx, nname in enumerate(top_nodes[:4]):
        series_defs.append((
            f'{nname} (占整机 %)',
            palette[idx % len(palette)],
            [t['nodes'].get(nname, 0.0) / ncpus for t in timeline],
            '1.6',
        ))

    max_y = max([10.0] + [v for _, _, vals, _ in series_defs for v in vals])
    # 向上取整到 10 的倍数，上限 100
    y_top = min(100.0, max(10.0, ((int(max_y) // 10) + 1) * 10.0))

    n = len(timeline)
    def xy(i, val):
        x = pad_l + (pw * i / max(1, n - 1))
        y = pad_t + ph * (1.0 - min(y_top, max(0.0, val)) / y_top)
        return x, y

    grid_lines = []
    for step in range(5):
        yv = y_top * step / 4.0
        _, gy = xy(0, yv)
        grid_lines.append(
            f'<line x1="{pad_l}" y1="{gy:.1f}" x2="{w - pad_r}" y2="{gy:.1f}" stroke="#e2e8f0" stroke-dasharray="3,3"/>'
            f'<text x="{pad_l - 8}" y="{gy + 4:.1f}" text-anchor="end" font-size="11" fill="#64748b" class="mono">{yv:.0f}%</text>'
        )

    x_ticks = []
    tick_indices = sorted(set([0, n // 4, n // 2, (3 * n) // 4, n - 1]))
    for ti in tick_indices:
        tx, _ = xy(ti, 0)
        label = f"{timeline[ti]['elapsed_s']:.0f}s ({timeline[ti]['ts']})"
        x_ticks.append(
            f'<text x="{tx:.1f}" y="{h - 10}" text-anchor="middle" font-size="11" fill="#64748b" class="mono">{html.escape(label)}</text>'
        )

    polylines = []
    for label, color, vals, sw in series_defs:
        pts = ' '.join(f'{xy(i, v)[0]:.1f},{xy(i, v)[1]:.1f}' for i, v in enumerate(vals))
        polylines.append(
            f'<polyline fill="none" stroke="{color}" stroke-width="{sw}" stroke-linejoin="round" stroke-linecap="round" points="{pts}"/>'
        )

    legends = ''.join(
        f'<span class="legend-item"><i class="dot" style="background:{color}"></i>{html.escape(label)}</span>'
        for label, color, _, _ in series_defs
    )

    return f"""
    <div class="svg-wrap">
      <svg viewBox="0 0 {w} {h}" width="100%" preserveAspectRatio="xMidYMid meet">
        {''.join(grid_lines)}
        {''.join(x_ticks)}
        {''.join(polylines)}
      </svg>
    </div>
    <div class="legend" style="margin-top:8px;">{legends}</div>
    """


def format_html(data, args):
    """生成高颜值、零外部依赖、含均值/峰值与逐秒时序曲线的单文件 HTML 报告。"""
    esc = html.escape
    ncpus = data['ncpus']
    s = data['summary']
    ov = data['overall_cpu']
    mem = data['memory']
    n_samples = data['sample_count']

    proj_nodes = [
        r for r in (data['records'] if args.no_split else data['project_nodes'])
        if not r['filtered_out']
    ]
    other_nodes = [
        r for r in data['other_high']
        if not (args.no_split and r['category_key'] == 'ext_ros2')
    ]

    proj_pct = max(0.0, s['project_cpu_all'])
    ext_ros_pct = max(0.0, s['ext_ros2_cpu_all']) if not args.no_split else 0.0
    other_svc_pct = max(0.0, s['other_svc_all'])
    other_kern_pct = max(0.0, ov['total_pct'] - proj_pct - ext_ros_pct - other_svc_pct)
    idle_pct = max(0.0, 100.0 - ov['total_pct'])

    max_proj_1c = max([r['cpu_1core'] for r in proj_nodes] + [1.0])
    max_other_1c = max([r['cpu_1core'] for r in other_nodes] + [1.0])

    meta_chips = [
        f"主机 {data['host']}",
        f"{ncpus} 核 {data['arch']}" + (f" @ {data['cpu_freq']}" if data['cpu_freq'] else ''),
        f"模式: {data['mode']}",
        f"每 {data['interval_s']:.1f}s 采样 · 共 {n_samples} 次 ({data['duration_s']:.1f}s)",
    ]
    if data['power_mode']:
        meta_chips.append(f"功耗模式: {data['power_mode']}")
    if data['uptime']:
        meta_chips.append(f"运行时长: {data['uptime']}")
    if data['loadavg']:
        meta_chips.append(f"Load: {data['loadavg']}")
    meta_chips.append(f"生成于: {data['generated_at']}")

    proj_rows_html = []
    for idx, r in enumerate(proj_nodes, 1):
        bar_w = min(100.0, max(2.0, 100.0 * r['cpu_1core'] / max(max_proj_1c, 1.0)))
        hot_cls = 'hot' if r['cpu_1core'] >= 20.0 else ('warm' if r['cpu_1core'] >= 8.0 else 'cool')
        inferred_tag = '<span class="tag tag-muted" title="未从命令行显式获取 __node:=，按可执行名推断">推断</span>' if r.get('node_inferred') else ''
        life_tag = (
            f'<span class="tag tag-amber" title="仅在部分采样窗口内存活">{r["seen_samples"]}/{n_samples}次</span>'
            if r['seen_samples'] < n_samples else ''
        )
        proj_rows_html.append(f"""
        <tr data-search="{esc((r['node_name'] + ' ' + r['pkg_exe'] + ' ' + r['cmd']).lower())}">
          <td class="num muted">{idx}</td>
          <td>
            <div class="node-cell">
              <span class="mono strong">{esc(r['node_name'])}</span>
              {inferred_tag}{life_tag}
            </div>
          </td>
          <td>
            <div class="pkg-cell" title="{esc(r['cmd'])}">
              <span class="mono">{esc(r['pkg_exe'])}</span>
              <span class="env-pill">{esc(r['env'])}</span>
            </div>
          </td>
          <td class="num mono">{r['pid']}</td>
          <td class="num mono">{r['threads']}</td>
          <td class="bar-cell" data-val="{r['cpu_1core']:.4f}">
            <div class="bar-wrap">
              <div class="bar-track"><div class="bar-fill {hot_cls}" style="width:{bar_w:.1f}%"></div></div>
              <span class="mono val-strong">{r['cpu_1core']:.2f}%</span>
            </div>
          </td>
          <td class="num mono muted" data-val="{r['peak_1core']:.4f}">{r['peak_1core']:.2f}%</td>
          <td class="num mono" data-val="{r['cpu_all']:.4f}">{r['cpu_all']:.2f}%</td>
          <td class="num mono" data-val="{r['rss_mb']:.2f}">{r['rss_mb']:.1f} MB</td>
        </tr>""")

    other_rows_html = []
    for idx, r in enumerate(other_nodes, 1):
        bar_w = min(100.0, max(2.0, 100.0 * r['cpu_1core'] / max(max_other_1c, 1.0)))
        cat_cls = {
            'ext_ros2': 'tag-purple',
            'service': 'tag-amber',
            'kernel': 'tag-slate',
        }.get(r['category_key'], 'tag-slate')
        life_tag = (
            f'<span class="tag tag-muted">{r["seen_samples"]}/{n_samples}次</span>'
            if r['seen_samples'] < n_samples else ''
        )
        other_rows_html.append(f"""
        <tr data-search="{esc((r['name'] + ' ' + r['detail'] + ' ' + r['category'] + ' ' + r['cmd']).lower())}">
          <td class="num muted">{idx}</td>
          <td>
            <div class="node-cell">
              <span class="mono strong">{esc(r['name'])}</span>{life_tag}
            </div>
            <div class="cmd-sub mono" title="{esc(r['cmd'])}">{esc(r['cmd'])}</div>
          </td>
          <td><span class="tag {cat_cls}">{esc(r['category'])}</span></td>
          <td class="center"><span class="env-pill">{esc(r['env'])}</span></td>
          <td class="num mono">{r['pid']}</td>
          <td class="num mono">{r['threads']}</td>
          <td class="bar-cell" data-val="{r['cpu_1core']:.4f}">
            <div class="bar-wrap">
              <div class="bar-track"><div class="bar-fill other" style="width:{bar_w:.1f}%"></div></div>
              <span class="mono val-strong">{r['cpu_1core']:.2f}%</span>
            </div>
          </td>
          <td class="num mono muted" data-val="{r['peak_1core']:.4f}">{r['peak_1core']:.2f}%</td>
          <td class="num mono" data-val="{r['cpu_all']:.4f}">{r['cpu_all']:.2f}%</td>
          <td class="num mono" data-val="{r['rss_mb']:.2f}">{r['rss_mb']:.1f} MB</td>
        </tr>""")

    cores_html = []
    for c in data['per_core']:
        us_w = min(100.0, c['user_pct'])
        sy_w = min(100.0 - us_w, c['sys_pct'])
        iq_w = min(100.0 - us_w - sy_w, c['irq_pct'])
        cores_html.append(f"""
        <div class="core-card">
          <div class="core-top">
            <span class="mono strong">{esc(c['core'])}</span>
            <span class="mono core-pct">{c['total_pct']:.1f}% <small class="muted" style="font-weight:400;">(峰 {c['peak_pct']:.0f}%)</small></span>
          </div>
          <div class="core-bar">
            <div class="seg-us" style="width:{us_w:.1f}%"></div>
            <div class="seg-sy" style="width:{sy_w:.1f}%"></div>
            <div class="seg-iq" style="width:{iq_w:.1f}%"></div>
          </div>
          <div class="core-sub mono">us {c['user_pct']:.1f}% · sy {c['sys_pct']:.1f}% · irq {c['irq_pct']:.1f}%</div>
        </div>""")

    unmatched_note = ''
    if data['unmatched_nodes']:
        badges = ' '.join(f'<code class="inline-code">{esc(n)}</code>' for n in data['unmatched_nodes'])
        unmatched_note = (
            f'<div class="info-banner"><strong>进程内附带 ROS 2 节点</strong>（无独立 PID，CPU 已计入所属父进程）：'
            f'{badges}</div>'
        )

    other_section_empty = (
        f'<div class="empty-box">未检测到均值或峰值 CPU ≥ {args.other_min_cpu:.1f}% 的非本工程进程。</div>'
        if not other_rows_html else ''
    )

    proj_section_title = '一、当前工程 ROS 2 节点占用明细' if not args.no_split else '一、全部 ROS 2 节点占用明细'
    md_payload = json.dumps(format_markdown(data, args), ensure_ascii=False)
    mem_pct = (100.0 * mem['used_mib'] / mem['total_mib']) if mem['total_mib'] > 0 else 0.0
    timeline_svg = build_timeline_svg(data['timeline'], data['top_chart_nodes'], ncpus)

    return f"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>ROS 2 &amp; 整机 CPU 持续采样报告 — {esc(data['host'])}</title>
<style>
  :root {{
    --bg: #f4f6fa; --surface: #ffffff; --surface-2: #f8fafc; --border: #e2e8f0;
    --text: #0f172a; --muted: #64748b; --blue: #2563eb; --purple: #7c3aed;
    --purple-soft: #f5f3ff; --amber: #d97706; --amber-soft: #fffbeb;
    --radius: 14px; --shadow: 0 1px 3px rgba(15, 23, 42, 0.05), 0 8px 24px rgba(15, 23, 42, 0.04);
  }}
  * {{ box-sizing: border-box; }}
  body {{
    margin: 0; padding: 28px 20px 56px; background: var(--bg); color: var(--text);
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", "PingFang SC", "Microsoft YaHei", "Noto Sans CJK SC", sans-serif;
    line-height: 1.5; -webkit-font-smoothing: antialiased;
  }}
  .container {{ max-width: 1260px; margin: 0 auto; }}
  .mono {{
    font-family: ui-monospace, SFMono-Regular, Menlo, Monaco, Consolas, "Liberation Mono", monospace;
    font-variant-numeric: tabular-nums;
  }}
  .strong {{ font-weight: 600; }}
  .muted {{ color: var(--muted); }}
  .num {{ text-align: right; white-space: nowrap; }}
  .center {{ text-align: center; }}

  .header {{ display: flex; flex-wrap: wrap; justify-content: space-between; align-items: flex-start; gap: 16px; margin-bottom: 22px; }}
  .title {{ margin: 0 0 8px; font-size: 24px; font-weight: 700; letter-spacing: -0.02em; }}
  .chips {{ display: flex; flex-wrap: wrap; gap: 8px; }}
  .chip {{
    display: inline-flex; align-items: center; padding: 4px 10px; border-radius: 999px;
    background: var(--surface); border: 1px solid var(--border); font-size: 12px; color: #334155;
  }}
  .actions {{ display: flex; gap: 10px; align-items: center; }}
  .btn {{
    border: 1px solid var(--border); background: var(--surface); color: var(--text);
    padding: 8px 14px; border-radius: 10px; font-size: 13px; font-weight: 500;
    cursor: pointer; transition: all 0.15s ease;
  }}
  .btn:hover {{ border-color: #cbd5e1; background: #f8fafc; }}
  .btn-primary {{ background: var(--blue); border-color: var(--blue); color: #fff; }}
  .btn-primary:hover {{ background: #1d4ed8; border-color: #1d4ed8; }}

  .kpi-grid {{ display: grid; grid-template-columns: repeat(4, minmax(0, 1fr)); gap: 16px; margin-bottom: 20px; }}
  @media (max-width: 960px) {{ .kpi-grid {{ grid-template-columns: repeat(2, minmax(0, 1fr)); }} }}
  @media (max-width: 560px) {{ .kpi-grid {{ grid-template-columns: 1fr; }} }}

  .kpi {{
    background: var(--surface); border: 1px solid var(--border); border-radius: var(--radius);
    padding: 18px 20px; box-shadow: var(--shadow);
  }}
  .kpi.hero {{ background: linear-gradient(135deg, #1e3a8a 0%, #2563eb 100%); border-color: #1d4ed8; color: #ffffff; }}
  .kpi.hero .kpi-label {{ color: rgba(255,255,255,0.82); }}
  .kpi.hero .kpi-sub {{ color: rgba(255,255,255,0.9); }}
  .kpi-label {{ font-size: 12.5px; font-weight: 600; color: var(--muted); margin-bottom: 8px; }}
  .kpi-value {{ font-size: 28px; font-weight: 700; line-height: 1.15; margin-bottom: 6px; }}
  .kpi-value small {{ font-size: 14px; font-weight: 500; opacity: 0.85; margin-left: 6px; }}
  .kpi-sub {{ font-size: 12.5px; color: var(--muted); }}

  .card {{
    background: var(--surface); border: 1px solid var(--border); border-radius: var(--radius);
    padding: 20px 22px; box-shadow: var(--shadow); margin-bottom: 20px;
  }}
  .card-head {{ display: flex; flex-wrap: wrap; justify-content: space-between; align-items: center; gap: 12px; margin-bottom: 14px; }}
  .card-title {{ margin: 0; font-size: 16.5px; font-weight: 700; }}
  .card-sub {{ font-size: 13px; color: var(--muted); }}

  .stack-bar {{ height: 18px; width: 100%; border-radius: 999px; overflow: hidden; background: #e2e8f0; display: flex; margin: 12px 0 14px; }}
  .stack-seg {{ height: 100%; }}
  .seg-proj {{ background: #2563eb; }}
  .seg-ext {{ background: #7c3aed; }}
  .seg-svc {{ background: #f59e0b; }}
  .seg-kern {{ background: #64748b; }}
  .seg-idle {{ background: #e2e8f0; }}

  .legend {{ display: flex; flex-wrap: wrap; gap: 16px; font-size: 12.5px; color: #334155; }}
  .legend-item {{ display: inline-flex; align-items: center; gap: 7px; }}
  .dot {{ width: 10px; height: 10px; border-radius: 3px; display: inline-block; }}
  .svg-wrap {{ width: 100%; overflow-x: auto; }}

  .search-input {{
    padding: 7px 12px; border: 1px solid var(--border); border-radius: 9px;
    font-size: 13px; width: 240px; outline: none; background: var(--surface-2);
  }}
  .search-input:focus {{ border-color: var(--blue); background: #fff; }}

  .table-wrap {{ overflow-x: auto; }}
  table {{ width: 100%; border-collapse: collapse; font-size: 13.5px; }}
  thead th {{
    text-align: left; padding: 10px 12px; font-size: 12px; font-weight: 600;
    color: var(--muted); background: var(--surface-2); border-bottom: 1px solid var(--border);
    white-space: nowrap; cursor: pointer; user-select: none;
  }}
  thead th.num {{ text-align: right; }}
  thead th.center {{ text-align: center; }}
  tbody td {{ padding: 10px 12px; border-bottom: 1px solid #f1f5f9; vertical-align: middle; }}
  tbody tr:hover {{ background: #f8fafc; }}
  tfoot td {{ padding: 12px; font-weight: 700; background: #eff6ff; border-top: 2px solid #bfdbfe; color: #1e3a8a; }}

  .node-cell, .pkg-cell {{ display: flex; align-items: center; gap: 8px; flex-wrap: wrap; }}
  .cmd-sub {{ font-size: 11.5px; color: var(--muted); max-width: 440px; overflow: hidden; text-overflow: ellipsis; white-space: nowrap; margin-top: 2px; }}
  .env-pill {{ font-size: 11px; padding: 1px 7px; border-radius: 999px; background: #f1f5f9; color: #475569; border: 1px solid #e2e8f0; }}
  .tag {{ display: inline-block; font-size: 11.5px; font-weight: 600; padding: 2px 8px; border-radius: 999px; white-space: nowrap; }}
  .tag-purple {{ background: var(--purple-soft); color: var(--purple); }}
  .tag-amber {{ background: var(--amber-soft); color: #b45309; }}
  .tag-slate {{ background: #f1f5f9; color: #475569; }}
  .tag-muted {{ background: #f1f5f9; color: #64748b; font-weight: 500; }}

  .bar-cell {{ min-width: 165px; }}
  .bar-wrap {{ display: flex; align-items: center; justify-content: flex-end; gap: 10px; }}
  .bar-track {{ flex: 1; max-width: 96px; height: 8px; border-radius: 999px; background: #e2e8f0; overflow: hidden; }}
  .bar-fill {{ height: 100%; border-radius: 999px; }}
  .bar-fill.hot {{ background: linear-gradient(90deg, #ef4444, #f97316); }}
  .bar-fill.warm {{ background: linear-gradient(90deg, #f59e0b, #3b82f6); }}
  .bar-fill.cool {{ background: linear-gradient(90deg, #3b82f6, #0ea5e9); }}
  .bar-fill.other {{ background: linear-gradient(90deg, #8b5cf6, #ec4899); }}
  .val-strong {{ font-weight: 600; min-width: 58px; text-align: right; }}

  .info-banner {{ margin-top: 14px; padding: 10px 14px; border-radius: 10px; background: var(--surface-2); border: 1px solid var(--border); font-size: 12.5px; color: #334155; }}
  .inline-code {{ background: #e2e8f0; padding: 1px 6px; border-radius: 5px; font-size: 12px; font-family: ui-monospace, SFMono-Regular, Menlo, monospace; }}
  .empty-box {{ padding: 20px; text-align: center; color: var(--muted); font-size: 13.5px; background: var(--surface-2); border-radius: 10px; }}

  .cores-grid {{ display: grid; grid-template-columns: repeat(4, minmax(0, 1fr)); gap: 12px; }}
  @media (max-width: 860px) {{ .cores-grid {{ grid-template-columns: repeat(2, minmax(0, 1fr)); }} }}
  .core-card {{ background: var(--surface-2); border: 1px solid var(--border); border-radius: 10px; padding: 12px 14px; }}
  .core-top {{ display: flex; justify-content: space-between; align-items: center; margin-bottom: 8px; }}
  .core-pct {{ font-weight: 700; font-size: 14px; }}
  .core-bar {{ height: 8px; border-radius: 999px; background: #e2e8f0; overflow: hidden; display: flex; margin-bottom: 6px; }}
  .seg-us {{ background: #2563eb; }}
  .seg-sy {{ background: #f59e0b; }}
  .seg-iq {{ background: #ef4444; }}
  .core-sub {{ font-size: 11px; color: var(--muted); }}

  @media print {{
    body {{ background: #fff; padding: 0; }}
    .actions, .search-input {{ display: none !important; }}
    .card, .kpi {{ box-shadow: none; break-inside: avoid; }}
  }}
</style>
</head>
<body>
<div class="container">
  <div class="header">
    <div>
      <h1 class="title">ROS 2 &amp; 整机 CPU 持续采样报告</h1>
      <div class="chips">{''.join(f'<span class="chip">{esc(c)}</span>' for c in meta_chips)}</div>
    </div>
    <div class="actions">
      <button class="btn" onclick="copyMarkdown(this)">复制 Markdown</button>
      <button class="btn btn-primary" onclick="window.print()">打印 / 存 PDF</button>
    </div>
  </div>

  <div class="kpi-grid">
    <div class="kpi hero">
      <div class="kpi-label">当前工程 ROS 2 节点总占用（均值）</div>
      <div class="kpi-value mono">{s['project_cpu_1core']:.1f}%<small>单核 / {ncpus * 100}%</small></div>
      <div class="kpi-sub">占整机 {ncpus} 核 <strong>{s['project_cpu_all']:.2f}%</strong> · 峰值 {s['project_peak_1core']:.1f}% ({s['project_peak_all']:.2f}%) · {s['project_count']} 个节点</div>
    </div>
    <div class="kpi">
      <div class="kpi-label">整机总 CPU 占用（均值）</div>
      <div class="kpi-value mono">{ov['total_pct']:.2f}%<small>峰值 {ov['peak_pct']:.2f}%</small></div>
      <div class="kpi-sub">us {ov['user_pct']:.1f}% · sy {ov['sys_pct']:.1f}% · irq {ov['irq_pct']:.1f}% · 空闲 {idle_pct:.1f}%</div>
    </div>
    <div class="kpi">
      <div class="kpi-label">其余高占用节点 / 进程</div>
      <div class="kpi-value mono">{s['other_high_cpu_1core']:.1f}%<small>单核均值</small></div>
      <div class="kpi-sub">占整机 {ncpus} 核 <strong>{s['other_high_cpu_all']:.2f}%</strong> · {s['other_high_count']} 个（外部 ROS 2 {s['ext_ros2_count']} 个）</div>
    </div>
    <div class="kpi">
      <div class="kpi-label">整机平均内存占用</div>
      <div class="kpi-value mono">{mem['used_mib'] / 1024.0:.2f} GiB<small>({mem_pct:.1f}%)</small></div>
      <div class="kpi-sub">总内存 {mem['total_mib'] / 1024.0:.2f} GiB · 可用 {mem['avail_mib'] / 1024.0:.2f} GiB</div>
    </div>
  </div>

  <div class="card">
    <div class="card-head">
      <h2 class="card-title">整机 {ncpus} 核平均算力构成（100% 视图）</h2>
      <span class="card-sub">全程 {n_samples} 次采样（{data['duration_s']:.1f}s）的时间加权均值对比</span>
    </div>
    <div class="stack-bar">
      <div class="stack-seg seg-proj" style="width:{proj_pct:.2f}%"></div>
      <div class="stack-seg seg-ext" style="width:{ext_ros_pct:.2f}%"></div>
      <div class="stack-seg seg-svc" style="width:{other_svc_pct:.2f}%"></div>
      <div class="stack-seg seg-kern" style="width:{other_kern_pct:.2f}%"></div>
      <div class="stack-seg seg-idle" style="width:{idle_pct:.2f}%"></div>
    </div>
    <div class="legend">
      <span class="legend-item"><i class="dot seg-proj"></i>当前工程 ROS 2: <strong class="mono">{proj_pct:.2f}%</strong>（{s['project_cpu_1core']:.1f}% 单核）</span>
      {f'<span class="legend-item"><i class="dot seg-ext"></i>外部 ROS 2: <strong class="mono">{ext_ros_pct:.2f}%</strong>（{s["ext_ros2_cpu_1core"]:.1f}% 单核）</span>' if ext_ros_pct > 0 else ''}
      <span class="legend-item"><i class="dot seg-svc"></i>非 ROS 服务进程: <strong class="mono">{other_svc_pct:.2f}%</strong></span>
      <span class="legend-item"><i class="dot seg-kern"></i>内核态 / 中断 / 其他: <strong class="mono">{other_kern_pct:.2f}%</strong></span>
      <span class="legend-item"><i class="dot seg-idle"></i>空闲 Idle: <strong class="mono">{idle_pct:.2f}%</strong></span>
    </div>
  </div>

  <div class="card">
    <div class="card-head">
      <div>
        <h2 class="card-title">逐秒 CPU 占用变化曲线（{data['interval_s']:.1f}s 粒度）</h2>
        <div class="card-sub">展示整机、当前工程 ROS 2 总计与前 4 热点节点随时间的波动</div>
      </div>
    </div>
    {timeline_svg}
  </div>

  <div class="card">
    <div class="card-head">
      <div>
        <h2 class="card-title">{proj_section_title}（{len(proj_nodes)} 个）</h2>
        <div class="card-sub">均值为全采样周期平均；Peak 为单次 1s 窗口最高值；点击表头可排序</div>
      </div>
      <input class="search-input" type="search" placeholder="筛选节点名 / 包名..." oninput="filterTable('proj-table', this.value)">
    </div>
    <div class="table-wrap">
      <table id="proj-table">
        <thead>
          <tr>
            <th class="num" onclick="sortTable('proj-table', 0, true)">#</th>
            <th onclick="sortTable('proj-table', 1, false)">ROS 2 节点名</th>
            <th onclick="sortTable('proj-table', 2, false)">所属包 / 可执行文件</th>
            <th class="num" onclick="sortTable('proj-table', 3, true)">PID</th>
            <th class="num" onclick="sortTable('proj-table', 4, true)">线程数</th>
            <th class="num" onclick="sortTable('proj-table', 5, true)">均值 CPU（单核，满分 {ncpus * 100}%）</th>
            <th class="num" onclick="sortTable('proj-table', 6, true)">峰值 Peak（单核）</th>
            <th class="num" onclick="sortTable('proj-table', 7, true)">均值 CPU（占整机 {ncpus} 核）</th>
            <th class="num" onclick="sortTable('proj-table', 8, true)">内存 (RSS)</th>
          </tr>
        </thead>
        <tbody>
          {''.join(proj_rows_html) if proj_rows_html else '<tr><td colspan="9" class="center muted">无符合条件的当前工程 ROS 2 节点</td></tr>'}
        </tbody>
        <tfoot>
          <tr>
            <td></td>
            <td>当前工程合计（{s['project_count']} 个节点）</td>
            <td class="muted" style="font-weight:500;">均值约 {s['project_cpu_1core'] / 100.0:.2f} 个满载核心</td>
            <td></td>
            <td class="num mono">{sum(r['threads'] for r in data['project_nodes'])}</td>
            <td class="num mono">{s['project_cpu_1core']:.2f}%</td>
            <td class="num mono">{s['project_peak_1core']:.2f}%</td>
            <td class="num mono">{s['project_cpu_all']:.2f}%</td>
            <td class="num mono">{s['project_rss_mb']:.1f} MB</td>
          </tr>
        </tfoot>
      </table>
    </div>
    {unmatched_note}
  </div>

  <div class="card">
    <div class="card-head">
      <div>
        <h2 class="card-title">二、其余高占用节点与进程（均值 CPU ≥ {args.other_min_cpu:.1f}%，共 {len(other_nodes)} 个）</h2>
        <div class="card-sub">包括同机其他项目 ROS 2 节点、宿主机/容器服务进程及高负载内核线程</div>
      </div>
      <input class="search-input" type="search" placeholder="筛选进程 / 命令..." oninput="filterTable('other-table', this.value)">
    </div>
    {other_section_empty if other_section_empty else f'''
    <div class="table-wrap">
      <table id="other-table">
        <thead>
          <tr>
            <th class="num" onclick="sortTable('other-table', 0, true)">#</th>
            <th onclick="sortTable('other-table', 1, false)">节点 / 进程名 &amp; 命令</th>
            <th onclick="sortTable('other-table', 2, false)">类别</th>
            <th class="center" onclick="sortTable('other-table', 3, false)">环境</th>
            <th class="num" onclick="sortTable('other-table', 4, true)">PID</th>
            <th class="num" onclick="sortTable('other-table', 5, true)">线程数</th>
            <th class="num" onclick="sortTable('other-table', 6, true)">均值 CPU（单核，满分 {ncpus * 100}%）</th>
            <th class="num" onclick="sortTable('other-table', 7, true)">峰值 Peak（单核）</th>
            <th class="num" onclick="sortTable('other-table', 8, true)">均值 CPU（占整机 {ncpus} 核）</th>
            <th class="num" onclick="sortTable('other-table', 9, true)">内存 (RSS)</th>
          </tr>
        </thead>
        <tbody>{''.join(other_rows_html)}</tbody>
        <tfoot>
          <tr>
            <td></td>
            <td>其余高占用合计（{len(other_nodes)} 个）</td>
            <td></td><td></td><td></td>
            <td class="num mono">{sum(r['threads'] for r in other_nodes)}</td>
            <td class="num mono">{sum(r['cpu_1core'] for r in other_nodes):.2f}%</td>
            <td class="num mono">-</td>
            <td class="num mono">{sum(r['cpu_all'] for r in other_nodes):.2f}%</td>
            <td class="num mono">{sum(r['rss_mb'] for r in other_nodes):.1f} MB</td>
          </tr>
        </tfoot>
      </table>
    </div>'''}
  </div>

  <div class="card">
    <div class="card-head">
      <h2 class="card-title">三、分核 CPU 平均负载分布（{ncpus} 核）</h2>
      <div class="legend">
        <span class="legend-item"><i class="dot seg-us"></i>用户态 (us)</span>
        <span class="legend-item"><i class="dot seg-sy"></i>内核态 (sy)</span>
        <span class="legend-item"><i class="dot seg-iq"></i>中断 (irq/softirq)</span>
      </div>
    </div>
    <div class="cores-grid">{''.join(cores_html)}</div>
  </div>
</div>

<script>
const MARKDOWN_REPORT = {md_payload};
function copyMarkdown(btn) {{
  navigator.clipboard.writeText(MARKDOWN_REPORT).then(() => {{
    const prev = btn.textContent;
    btn.textContent = '已复制 ✓';
    setTimeout(() => btn.textContent = prev, 1800);
  }}).catch(() => alert('当前上下文不允许自动复制，请改用 -f markdown。'));
}}
function filterTable(tableId, query) {{
  const q = query.trim().toLowerCase();
  for (const row of document.querySelectorAll('#' + tableId + ' tbody tr')) {{
    const hay = row.dataset.search || row.textContent.toLowerCase();
    row.style.display = !q || hay.includes(q) ? '' : 'none';
  }}
}}
function sortTable(tableId, colIdx, numeric) {{
  const table = document.getElementById(tableId);
  const tbody = table.querySelector('tbody');
  const rows = Array.from(tbody.querySelectorAll('tr'));
  const asc = table.dataset.sortCol == colIdx && table.dataset.sortDir === 'desc';
  table.dataset.sortCol = colIdx;
  table.dataset.sortDir = asc ? 'asc' : 'desc';
  rows.sort((a, b) => {{
    const ca = a.children[colIdx], cb = b.children[colIdx];
    if (numeric) {{
      const va = parseFloat(ca.dataset.val ?? ca.textContent.replace(/[^0-9.-]/g, '')) || 0;
      const vb = parseFloat(cb.dataset.val ?? cb.textContent.replace(/[^0-9.-]/g, '')) || 0;
      return asc ? va - vb : vb - va;
    }}
    return asc ? ca.textContent.trim().localeCompare(cb.textContent.trim())
               : cb.textContent.trim().localeCompare(ca.textContent.trim());
  }});
  rows.forEach(r => tbody.appendChild(r));
}}
</script>
</body>
</html>
"""


def default_html_path(data):
    stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    host = re.sub(r'[^A-Za-z0-9_.-]+', '_', data['host'])
    return Path.cwd() / f'ros2_cpu_report_{host}_{stamp}.html'


def print_terminal_brief(data, html_path):
    """在终端打印汇总摘要与报告路径。"""
    s = data['summary']
    ov = data['overall_cpu']
    ncpus = data['ncpus']
    print(
        f"主机: {data['host']} ({ncpus} 核 {data['arch']}) | 模式: {data['mode']} | "
        f"采样: {data['sample_count']} 次 ({data['duration_s']:.1f}s)"
    )
    print(
        f"当前工程 ROS 2 节点均值 ({s['project_count']} 个): "
        f"单核口径 {s['project_cpu_1core']:.2f}% (峰值 {s['project_peak_1core']:.2f}%) / "
        f"占整机 {ncpus} 核 {s['project_cpu_all']:.2f}% | RSS {s['project_rss_mb']:.1f} MB"
    )
    top_other = data['other_high'][:5]
    if top_other:
        brief = ', '.join(f"{r['name']}({r['cpu_1core']:.1f}%)" for r in top_other)
        print(f"其余高占用 Top5 (均值): {brief}")
    print(
        f"整机总 CPU 均值: {ov['total_pct']:.2f}% "
        f"(峰值 {ov['peak_pct']:.2f}% / 空闲 {max(0.0, 100.0 - ov['total_pct']):.2f}%)"
    )
    if html_path:
        print(f"HTML 报告已生成: {html_path}")


def emit_output(data, args):
    """按 --format 和 --output 输出最终报告。"""
    if args.format == 'json':
        content = json.dumps(data, ensure_ascii=False, indent=2)
    elif args.format == 'tsv':
        content = format_tsv(data, args)
    elif args.format == 'markdown':
        content = format_markdown(data, args)
    else:
        content = format_html(data, args)

    if args.output == '-':
        print(content)
        return 0

    if args.output:
        out_path = Path(args.output).expanduser().resolve()
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(content + ('\n' if not content.endswith('\n') else ''), encoding='utf-8')
        if args.format == 'html':
            print_terminal_brief(data, out_path)
        else:
            print(f'已写入: {out_path}')
        return 0

    if args.format == 'html':
        out_path = default_html_path(data)
        out_path.write_text(content, encoding='utf-8')
        print_terminal_brief(data, out_path)
        return 0

    print(content)
    return 0


def install_stop_handlers(stop_event):
    """注册 SIGINT / SIGTERM 处理器，触发优雅收尾。"""
    def _handler(_signum, _frame):
        stop_event.set()

    signal.signal(signal.SIGINT, _handler)
    signal.signal(signal.SIGTERM, _handler)


def run_local_sampling(args):
    """本地持续按间隔采样（默认 1s/次），直到 Ctrl+C 或达到 --duration。"""
    stop_event = threading.Event()
    install_stop_handlers(stop_event)

    print('正在探测 ROS 2 节点列表，请稍候...', file=sys.stderr, flush=True)
    docker_map = detect_docker_containers()
    inspector = ProcessInspector(args, docker_map)

    if stop_event.is_set():
        print('\n已取消。', file=sys.stderr)
        return 130

    c1 = read_cpu_stat()
    p1 = snapshot_counters()
    t_start = time.monotonic()
    t1 = t_start

    core_keys = [k for k in c1 if k != 'cpu']
    ncpus = max(1, len(core_keys))
    hz = os.sysconf('SC_CLK_TCK')
    page_size = os.sysconf('SC_PAGESIZE')
    excluded_pids = get_ancestors(p1, os.getpid())
    uptime_str, load_str = read_uptime_str()
    freq_str, power_mode = read_hardware_meta()
    host_meta = {
        'host': os.uname().nodename,
        'arch': os.uname().machine,
        'ncpus': ncpus,
        'uptime': uptime_str,
        'loadavg': load_str,
        'cpu_freq': freq_str,
        'power_mode': power_mode,
    }

    if args.stream_ndjson:
        try:
            print(json.dumps({'type': 'meta', 'host_meta': host_meta}, ensure_ascii=False), flush=True)
        except BrokenPipeError:
            return 0
    else:
        limit_msg = f'共 {args.duration:.1f}s' if args.duration > 0 else '按 Ctrl+C 停止并生成报告'
        print(f"开始持续采样（每 {args.interval:.1f}s 一次，{limit_msg}）...", file=sys.stderr, flush=True)

    samples = []
    idx = 0
    while not stop_event.is_set():
        if args.duration > 0:
            rem = (t_start + args.duration) - time.monotonic()
            if rem <= 0.05:
                break
            wait_s = min(args.interval, rem)
        else:
            wait_s = args.interval

        stop_event.wait(wait_s)
        c2 = read_cpu_stat()
        p2 = snapshot_counters()
        t2 = time.monotonic()
        if (t2 - t1) < 0.1 and samples:
            break

        idx += 1
        sample = compute_interval_sample(
            idx, c1, p1, t1, c2, p2, t2, inspector, excluded_pids, hz, page_size,
        )
        if args.stream_ndjson:
            try:
                print(json.dumps({'type': 'sample', 'sample': sample}, ensure_ascii=False), flush=True)
            except BrokenPipeError:
                return 0
        else:
            samples.append(sample)
            print(format_live_line(sample), file=sys.stderr, flush=True)

        c1, p1, t1 = c2, p2, t2
        if args.duration > 0 and (t2 - t_start) >= args.duration - 0.05:
            break

    if args.stream_ndjson:
        return 0

    if not samples:
        print('\n未完成任何有效采样窗口，已退出。', file=sys.stderr)
        return 1

    print(f'\n正在汇总 {len(samples)} 次采样并生成报告...', file=sys.stderr, flush=True)
    data = aggregate_samples(host_meta, samples, args)
    return emit_output(data, args)


def run_via_ssh(args):
    """通过 SSH 流式接收远端每秒 NDJSON 采样，Ctrl+C 时立即用本地已收样本生成报告。"""
    stop_event = threading.Event()
    install_stop_handlers(stop_event)

    raw_args = sys.argv[1:]
    forwarded = []
    skip_next = False
    for a in raw_args:
        if skip_next:
            skip_next = False
            continue
        if a in ('--ssh', '-o', '--output', '-f', '--format'):
            skip_next = True
            continue
        if a.startswith(('--ssh=', '--output=', '--format=')):
            continue
        forwarded.append(a)
    forwarded.append('--stream-ndjson')

    script_src = Path(__file__).read_bytes()
    remote_cmd = ' '.join(shlex.quote(x) for x in ('python3', '-', *forwarded))
    cmd = ['ssh', *shlex.split(args.ssh), remote_cmd]

    proc = subprocess.Popen(
        cmd,
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=None,
    )
    try:
        proc.stdin.write(script_src)
        proc.stdin.close()
    except OSError as exc:
        print(f'向远端发送采集脚本失败: {exc}', file=sys.stderr)
        proc.terminate()
        proc.wait()
        return 1

    limit_msg = f'共 {args.duration:.1f}s' if args.duration > 0 else '按 Ctrl+C 停止并生成本地报告'
    print(f"已连接远端，等待每秒采样数据（每 {args.interval:.1f}s 一次，{limit_msg}）...", file=sys.stderr, flush=True)

    host_meta = None
    samples = []
    fd = proc.stdout.fileno()
    buf = b''

    try:
        while not stop_event.is_set():
            rlist, _, _ = select.select([fd], [], [], 0.2)
            if not rlist:
                if proc.poll() is not None:
                    break
                continue
            chunk = os.read(fd, 65536)
            if not chunk:
                break
            buf += chunk
            while b'\n' in buf:
                raw_line, buf = buf.split(b'\n', 1)
                line = raw_line.decode('utf-8', 'replace').strip()
                if not line:
                    continue
                msg = json.loads(line)
                if msg.get('type') == 'meta':
                    host_meta = msg['host_meta']
                elif msg.get('type') == 'sample':
                    s = msg['sample']
                    samples.append(s)
                    print(format_live_line(s), file=sys.stderr, flush=True)
    finally:
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()

    if not host_meta or not samples:
        print('\n未收到完整采样数据，已退出。', file=sys.stderr)
        return proc.returncode or 1

    print(f'\n正在汇总 {len(samples)} 次采样并生成报告...', file=sys.stderr, flush=True)
    data = aggregate_samples(host_meta, samples, args)
    return emit_output(data, args)


def main():
    parser = argparse.ArgumentParser(
        description='每 1s 持续采样全机 CPU 占用直到 Ctrl+C，先统计当前工程 ROS 2 节点总占用，再统计其余高占用节点并输出 HTML 报告。'
    )
    parser.add_argument(
        '-i', '--interval', type=float, default=1.0,
        help='采样周期（秒，默认 1.0，即每秒采样一次）',
    )
    parser.add_argument(
        '-d', '--duration', type=float, default=0.0,
        help='可选最长采样总时长（秒，默认 0 表示持续采样直到 Ctrl+C 结束）',
    )
    parser.add_argument(
        '--min-cpu', type=float, default=0.0,
        help='当前工程 ROS 2 节点明细表的最低单核 CPU%% 过滤阈值（默认 0 显示全部）',
    )
    parser.add_argument(
        '--other-min-cpu', type=float, default=1.0,
        help='“其余高占用节点与进程”表的最低单核均值 CPU%% 阈值（默认 1.0）',
    )
    parser.add_argument(
        '-f', '--format', choices=('html', 'markdown', 'tsv', 'json'), default='html',
        help='输出格式：html（默认）/ markdown / tsv / json',
    )
    parser.add_argument(
        '-o', '--output', default='',
        help='输出文件路径（html 默认生成到当前目录 ros2_cpu_report_*.html；传 - 表示输出到标准输出）',
    )
    parser.add_argument(
        '--workspace', action='append', default=[],
        help='追加工作区路径或关键字以归类为“当前工程”（可重复）',
    )
    parser.add_argument(
        '--container', default='',
        help='当 ros2 命令在容器内时指定容器名（默认自动探测 g1 等容器）',
    )
    parser.add_argument(
        '--no-split', action='store_true',
        help='不区分当前工程与外部 ROS 2 节点',
    )
    parser.add_argument(
        '--no-ros2-cli', action='store_true',
        help='跳过 ros2 node list 查询，仅从 /proc 命令行解析节点名',
    )
    parser.add_argument(
        '--ssh', metavar='TARGET',
        help='通过 SSH 在远端机器上持续采集（如 g1-orin 或 "-p 30524 unitree@47.108.223.180"）',
    )
    parser.add_argument('--stream-ndjson', action='store_true', help=argparse.SUPPRESS)
    args = parser.parse_args()

    if args.interval <= 0:
        parser.error('--interval 必须大于 0')
    if args.duration < 0:
        parser.error('--duration 不能小于 0')

    if args.ssh:
        sys.exit(run_via_ssh(args))
    sys.exit(run_local_sampling(args))


if __name__ == '__main__':
    main()
