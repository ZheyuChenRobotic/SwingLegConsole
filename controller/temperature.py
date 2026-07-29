from __future__ import annotations

import hashlib
import re
import shlex
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Mapping

import paramiko

class TemperatureReadError(RuntimeError):
    """The read-only CD1 temperature endpoint could not provide a snapshot."""


@dataclass(frozen=True)
class JointTemperature:
    motor_celsius: float
    driver_celsius: float


@dataclass(frozen=True)
class TemperatureSnapshot:
    captured_at: datetime
    control_host: str
    frames: int
    joints: Mapping[tuple[int, int], JointTemperature]


_FRAMES_RE = re.compile(r"^TEMP_CAPTURE_FRAMES=(\d+)$", re.MULTILINE)
_RESULT_RE = re.compile(
    r"^TEMP_RESULT leg=(\d+) joint=(\d+) "
    r"motor_max=([+-]?[0-9.]+)C driver_max=([+-]?[0-9.]+)C$",
    re.MULTILINE,
)


def parse_temperature_capture(output: str, control_host: str) -> TemperatureSnapshot:
    frames_match = _FRAMES_RE.search(output)
    frames = int(frames_match.group(1)) if frames_match else 0
    joints: dict[tuple[int, int], JointTemperature] = {}
    for leg_text, joint_text, motor_text, driver_text in _RESULT_RE.findall(output):
        joints[(int(leg_text), int(joint_text))] = JointTemperature(
            motor_celsius=float(motor_text),
            driver_celsius=float(driver_text),
        )
    if frames <= 0 or len(joints) != 16:
        compact = " ".join(output.strip().split())[-500:]
        raise TemperatureReadError(
            "温度节点未返回完整16路关节反馈"
            + f"（frames={frames}，joints={len(joints)}/16）"
            + (f"：{compact}" if compact else "")
        )
    return TemperatureSnapshot(
        captured_at=datetime.now(timezone.utc),
        control_host=control_host,
        frames=frames,
        joints=joints,
    )


def _connection_kwargs(
    *,
    host: str,
    port: int,
    username: str,
    auth_mode: str,
    password: str,
    key_path: str,
) -> dict[str, object]:
    kwargs: dict[str, object] = {
        "hostname": host,
        "port": int(port),
        "username": username,
        "timeout": 8,
        "banner_timeout": 8,
        "auth_timeout": 8,
    }
    if auth_mode == "password":
        if not password:
            raise TemperatureReadError("温度连接缺少 SSH 密码")
        kwargs.update(password=password, allow_agent=False, look_for_keys=False)
    elif auth_mode == "key":
        path = Path(key_path).expanduser()
        if not path.is_file():
            raise TemperatureReadError("温度连接找不到 SSH 私钥")
        kwargs.update(
            key_filename=str(path),
            passphrase=password or None,
            allow_agent=False,
            look_for_keys=False,
        )
    elif auth_mode == "agent":
        kwargs.update(allow_agent=True, look_for_keys=True)
    else:
        raise TemperatureReadError("温度连接认证方式无效")
    return kwargs


def read_temperature_snapshot(
    *,
    identity_host: str,
    port: int,
    username: str,
    auth_mode: str,
    password: str,
    key_path: str,
    known_hosts_path: Path,
    capture_source: Path,
    duration: float = 1.5,
) -> TemperatureSnapshot:
    """Read one all-joint temperature snapshot from the connected CD1 host.

    The caller owns scheduling.  This function deliberately creates and closes
    one independent SSH client, so it never shares the motion controller's
    Paramiko transport or background reader thread.

    The former implementation rewrote a ``.103`` identity address to ``.106``.
    On the current CD1 image the live ECAN/DDS publisher is on the identity
    host (including the ``10.21.41.1`` Wi-Fi entry), while ``.106`` has no
    ``/JOINTS_DATA`` topic.  Keep the user-selected host unchanged.
    """
    if not capture_source.is_file():
        raise TemperatureReadError(f"温度采集脚本不存在：{capture_source}")
    control_host = identity_host.strip()
    if not control_host:
        raise TemperatureReadError("温度连接缺少当前 CD1 主机地址")
    remote_dir = "/home/user/swing-leg-test"
    remote_source = remote_dir + "/cd1_temperature_capture.py"
    local_hash = hashlib.sha256(capture_source.read_bytes()).hexdigest()
    client = paramiko.SSHClient()
    if known_hosts_path.exists():
        client.load_host_keys(str(known_hosts_path))
    # The selected host is the current CD1 control/feedback endpoint.  Persist
    # its key after first use but do not create a second SSH connection.
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    try:
        client.connect(
            **_connection_kwargs(
                host=control_host,
                port=port,
                username=username,
                auth_mode=auth_mode,
                password=password,
                key_path=key_path,
            )
        )
        known_hosts_path.parent.mkdir(parents=True, exist_ok=True)
        client.save_host_keys(str(known_hosts_path))
        check = (
            f"test -r {shlex.quote(remote_source)} && "
            f"sha256sum {shlex.quote(remote_source)} | awk '{{print $1}}'"
        )
        _stdin, stdout, _stderr = client.exec_command(check, timeout=10)
        remote_hash = stdout.read().decode("utf-8", errors="replace").strip()
        if remote_hash != local_hash:
            client.exec_command("mkdir -p " + shlex.quote(remote_dir), timeout=10)[1].channel.recv_exit_status()
            sftp = client.open_sftp()
            try:
                temporary = remote_source + ".upload"
                sftp.put(str(capture_source), temporary)
                sftp.chmod(temporary, 0o700)
                sftp.posix_rename(temporary, remote_source)
            finally:
                sftp.close()
        command = "bash -lc " + shlex.quote(
            "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; "
            f"exec python3 -u {shlex.quote(remote_source)} --duration {duration:.3f}"
        )
        _stdin, stdout, stderr = client.exec_command(command, timeout=duration + 14)
        output = (stdout.read() + stderr.read()).decode("utf-8", errors="replace")
        code = stdout.channel.recv_exit_status()
        if code != 0:
            compact = " ".join(output.strip().split())[-500:]
            raise TemperatureReadError(
                f"温度采集进程退出，exit={code}" + (f"：{compact}" if compact else "")
            )
        return parse_temperature_capture(output, control_host)
    except TemperatureReadError:
        raise
    except Exception as exc:
        raise TemperatureReadError(f"温度控制节点 {control_host}:{port} 不可用：{exc}") from exc
    finally:
        client.close()
