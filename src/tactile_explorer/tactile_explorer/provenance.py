"""这一局是用什么程序、什么命令跑出来的。只在开局时调用一次，不影响控制。"""
import hashlib
import platform
import shlex
import subprocess
import sys
from pathlib import Path

PACKAGE = Path(__file__).resolve().parent


def _git(*args):
    try:
        r = subprocess.run(['git', '-C', str(PACKAGE), *args], capture_output=True, text=True, timeout=5)
    except (OSError, subprocess.TimeoutExpired):
        return None
    return r.stdout.strip() if r.returncode == 0 else None


def file_sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()[:16]


def code_sha256():
    """实际在运行的 Python 源码。提交号相同但这个值不同，说明装的是旧包或有未提交的修改。"""
    digest = hashlib.sha256()
    for f in sorted(PACKAGE.glob('*.py')):
        digest.update(f.name.encode() + b'\0' + f.read_bytes().replace(b'\r\n', b'\n'))
    return digest.hexdigest()[:16]


def _parent_command():
    """用 ros2 launch 启动时，父进程的命令行才是用户输入的命令。只有 Linux 上能读到。"""
    try:
        status = Path('/proc/self/status').read_text()
        parent = next(line.split()[1] for line in status.splitlines() if line.startswith('PPid:'))
        words = Path(f'/proc/{parent}/cmdline').read_bytes().decode(errors='replace').split('\0')
    except (OSError, StopIteration):
        return None
    return shlex.join(w for w in words if w) if any(w == 'launch' for w in words) else None


def program_info():
    status = _git('status', '--porcelain', '--untracked-files=no')
    return {
        'git_sha': _git('rev-parse', 'HEAD'),             # None = 不在 Git 仓库里
        'git_dirty': None if status is None else bool(status),
        'code_sha256': code_sha256(),
        'command': shlex.join(sys.argv),
        'launch_command': _parent_command(),
        'python': platform.python_version(),
        'system': platform.platform(),
    }
