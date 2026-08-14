from __future__ import annotations

"""Read-only audit for a zero-command kernel telemetry tap on the CD1 host."""

import shlex
import sys
from pathlib import Path

import paramiko


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from controller.connection_defaults import load_cd1_connection_defaults


def main() -> int:
    settings = load_cd1_connection_defaults()
    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    client.connect(
        hostname=str(settings["identity_host"]),
        port=int(settings["port"]),
        username=str(settings["username"]),
        password=str(settings["ssh_password"]),
        timeout=10,
        allow_agent=False,
        look_for_keys=False,
    )
    script = """
set -u
echo KERNEL
uname -a
echo TOOLS
for tool in bpftrace bpftool clang gcc perf strace pahole; do
  command -v "$tool" 2>/dev/null || true
done
echo FILES
for file in /sys/kernel/btf/vmlinux /sys/kernel/debug/tracing/trace_pipe /sys/kernel/tracing/trace_pipe /proc/config.gz /boot/config-$(uname -r); do
  test -e "$file" && ls -l "$file"
done
echo SYSCTLS
for file in /proc/sys/kernel/unprivileged_bpf_disabled /proc/sys/kernel/perf_event_paranoid /proc/sys/kernel/kptr_restrict; do
  test -r "$file" && printf '%s=' "$file" && cat "$file"
done
echo BPF_FS
mount | grep -E 'bpf|debugfs|tracefs' || true
echo HEADERS
for dir in /lib/modules/$(uname -r)/build /usr/src/linux-headers-$(uname -r) /usr/include/bpf; do
  test -e "$dir" && ls -ld "$dir"
done
echo TRACEPOINTS
for file in /sys/kernel/debug/tracing/events/syscalls/sys_enter_recvfrom/id /sys/kernel/debug/tracing/events/syscalls/sys_exit_recvfrom/id /sys/kernel/tracing/events/syscalls/sys_enter_recvfrom/id /sys/kernel/tracing/events/syscalls/sys_exit_recvfrom/id; do
  test -r "$file" && printf '%s=' "$file" && cat "$file"
done
echo SUDO_BPF_FEATURE
if command -v bpftool >/dev/null 2>&1; then
  bpftool feature probe kernel 2>&1 | head -160 || true
fi
"""
    command = "sudo -S -p '' bash -lc " + shlex.quote(script)
    try:
        stdin, stdout, stderr = client.exec_command(command, timeout=25)
        stdin.write(str(settings["sudo_password"]) + "\n")
        stdin.flush()
        output = stdout.read() + stderr.read()
        code = stdout.channel.recv_exit_status()
        print(output.decode("utf-8", errors="replace"), end="")
        return code
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
