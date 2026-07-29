from __future__ import annotations

import base64
import hashlib
import json
import math
import re
import shlex
import socket
import tempfile
import threading
import time
from collections import deque
from pathlib import Path, PurePosixPath
from typing import Any

import paramiko

from .archive import extract_payload, render_ini


CD1_REQUIRED_SERVICES = ("motion_master.service", "robot_server.service")
CD1_STOP_SERVICES = ("motion_master.service",)
CD1_RESTORE_SERVICES = ("motion_master.service", "robot_server.service")

_COUNTDOWN_START_LINE = re.compile(r"^\s*\d+\s*s\s*后测试开始", re.IGNORECASE)


def _finite_between(name: str, value: Any, minimum: float, maximum: float) -> float:
    try:
        result = float(value)
    except (TypeError, ValueError) as exc:
        raise RobotError(f"{name} 必须是数字") from exc
    if not math.isfinite(result) or not minimum <= result <= maximum:
        raise RobotError(f"{name} 必须在 {minimum:g} 到 {maximum:g} 之间")
    return result


def build_sdk_motion_args(
    legs: list[int] | tuple[int, ...],
    joints: list[int] | tuple[int, ...],
    parameters: dict[str, Any],
) -> list[str]:
    """Validate GUI values and build arguments for the on-robot SDK controller."""
    selected_legs = tuple(sorted(set(int(value) for value in legs)))
    selected_joints = tuple(sorted(set(int(value) for value in joints)))
    if not selected_legs or any(value < 1 or value > 4 for value in selected_legs):
        raise RobotError("至少选择一条腿，腿编号只能是 1～4")
    if not selected_joints or any(value < 1 or value > 4 for value in selected_joints):
        raise RobotError("至少选择一个关节，关节编号只能是 1～4")

    values = {
        "duration": _finite_between("运行时间", parameters.get("motion_seconds"), 1.0, 15.0),
        "amplitude": _finite_between("腿关节摆幅", parameters.get("motion_amplitude"), 0.001, 0.10),
        "wheel_amplitude": _finite_between(
            "轮关节摆幅", parameters.get("wheel_amplitude"), 0.001, 0.20
        ),
        "frequency": _finite_between("摆动频率", parameters.get("swing_freq"), 0.05, 0.50),
        "kp": _finite_between("腿关节 P", parameters.get("kp"), 0.0, 180.0),
        "kd": _finite_between("腿关节 D", parameters.get("kd"), 0.0, 12.0),
        "wheel_kp": _finite_between("轮关节 P", parameters.get("kp1"), 0.0, 30.0),
        "wheel_kd": _finite_between("轮关节 D", parameters.get("kd1"), 0.0, 3.0),
        "torque_limit": _finite_between(
            "腿关节扭矩观察阈值", parameters.get("torque_limit"), 0.05, 20.0
        ),
        "wheel_torque_limit": _finite_between(
            "轮关节扭矩观察阈值", parameters.get("wheel_torque_limit"), 0.05, 20.0
        ),
        "velocity_limit": _finite_between(
            "速度上限", parameters.get("velocity_limit"), 0.01, 1.0
        ),
        "temperature_limit": _finite_between(
            "温度上限", parameters.get("temperature_limit"), 45.0, 75.0
        ),
        "position_margin": _finite_between(
            "位置保护余量", parameters.get("position_margin"), 0.005, 0.10
        ),
        "feedback_timeout": _finite_between(
            "反馈丢失超时", parameters.get("feedback_timeout", 1.5), 0.3, 5.0
        ),
    }
    ordered = (
        ("--duration", values["duration"]),
        ("--amplitude", values["amplitude"]),
        ("--wheel-amplitude", values["wheel_amplitude"]),
        ("--frequency", values["frequency"]),
        ("--kp", values["kp"]),
        ("--kd", values["kd"]),
        ("--wheel-kp", values["wheel_kp"]),
        ("--wheel-kd", values["wheel_kd"]),
        ("--torque-limit", values["torque_limit"]),
        ("--wheel-torque-limit", values["wheel_torque_limit"]),
        ("--velocity-limit", values["velocity_limit"]),
        ("--temperature-limit", values["temperature_limit"]),
        ("--position-margin", values["position_margin"]),
        ("--feedback-timeout", values["feedback_timeout"]),
    )
    result = ["--legs", ",".join(map(str, selected_legs)), "--joints", ",".join(map(str, selected_joints))]
    for flag, value in ordered:
        result.extend((flag, f"{value:g}"))
    result.extend(("--sdk-rate", "200"))
    return result


def build_direct_cycle_args(
    legs: list[int] | tuple[int, ...],
    joints: list[int] | tuple[int, ...],
    parameters: dict[str, Any],
) -> list[str]:
    """Build the forgiving direct-ECAN cycle controller command line."""
    selected_legs = tuple(sorted(set(int(value) for value in legs)))
    selected_joints = tuple(sorted(set(int(value) for value in joints)))
    if not selected_legs or any(value < 1 or value > 4 for value in selected_legs):
        raise RobotError("至少选择一条腿，腿编号只能是 1～4")
    if not selected_joints or any(value < 1 or value > 4 for value in selected_joints):
        raise RobotError("至少选择一个关节，关节编号只能是 1～4")

    def forgiving_value(
        key: str,
        fallback: float,
        minimum: float,
        maximum: float,
    ) -> float:
        try:
            value = float(parameters.get(key, fallback))
        except (TypeError, ValueError):
            value = fallback
        if not math.isfinite(value):
            value = fallback
        return max(minimum, min(maximum, value))

    try:
        raw_count = float(parameters.get("cycle_count", 10))
        count_value = int(raw_count) if math.isfinite(raw_count) and raw_count.is_integer() else 10
    except (TypeError, ValueError):
        count_value = 10
    count_value = max(1, min(1000, count_value))

    values = {
        "max_travel": forgiving_value("motion_amplitude", 0.10, 0.002, 1.50),
        "frequency": forgiving_value("swing_freq", 0.10, 0.02, 0.50),
        "kp": forgiving_value("kp", 80.0, 0.0, 200.0),
        "kd": forgiving_value("kd", 4.0, 0.0, 20.0),
        "torque_limit": forgiving_value("torque_limit", 3.0, 0.05, 30.0),
        "stall_velocity": forgiving_value("velocity_limit", 0.03, 0.001, 0.20),
        "tracking_error": forgiving_value("tracking_error", 0.01, 0.002, 0.20),
        "backoff": forgiving_value("position_margin", 0.015, 0.002, 0.10),
        "wheel_speed": forgiving_value("wheel_speed", 0.50, 0.05, 3.0),
        "wheel_kd": forgiving_value("kd1", 1.0, 0.0, 10.0),
        "wheel_torque_limit": forgiving_value(
            "wheel_torque_limit", 2.0, 0.05, 30.0
        ),
        "feedback_timeout": forgiving_value("feedback_timeout", 1.5, 0.10, 5.0),
    }
    result = [
        "--cycle",
        "--legs",
        ",".join(map(str, selected_legs)),
        "--joints",
        ",".join(map(str, selected_joints)),
        "--count",
        str(count_value),
    ]
    for flag, key in (
        ("--max-travel", "max_travel"),
        ("--frequency", "frequency"),
        ("--kp", "kp"),
        ("--kd", "kd"),
        ("--torque-limit", "torque_limit"),
        ("--stall-velocity", "stall_velocity"),
        ("--tracking-error", "tracking_error"),
        ("--backoff", "backoff"),
        ("--wheel-speed", "wheel_speed"),
        ("--wheel-kd", "wheel_kd"),
        ("--wheel-torque-limit", "wheel_torque_limit"),
        ("--feedback-timeout", "feedback_timeout"),
    ):
        result.extend((flag, f"{values[key]:g}"))
    return result


def build_factory_motion_settings(
    legs: list[int] | tuple[int, ...],
    joints: list[int] | tuple[int, ...],
    parameters: dict[str, Any],
) -> dict[str, float | int]:
    """Build the first-release settings for the proven vendor motion path."""
    selected_legs = tuple(sorted(set(int(value) for value in legs)))
    selected_joints = tuple(sorted(set(int(value) for value in joints)))
    if not selected_legs or any(value < 1 or value > 4 for value in selected_legs):
        raise RobotError("至少选择一条腿，腿编号只能是 1～4")
    if not selected_joints or any(value < 1 or value > 4 for value in selected_joints):
        raise RobotError("至少选择一个关节，关节编号只能是 1～4")

    def finite_value(key: str, fallback: float, minimum: float, maximum: float) -> float:
        try:
            value = float(parameters.get(key, fallback))
        except (TypeError, ValueError):
            value = fallback
        if not math.isfinite(value):
            value = fallback
        return max(minimum, min(maximum, value))

    try:
        count = int(float(parameters.get("cycle_count", 10)))
    except (TypeError, ValueError):
        count = 10
    count = max(1, min(1000, count))
    frequency = finite_value("swing_freq", 0.10, 0.05, 0.50)

    # CD1's thigh (J2) and calf (J3) use one vendor trajectory.  Leaving the
    # other slot passive is the documented failure path: it can hold still or
    # keep pushing in one direction.  The UI may still show the joint the user
    # chose, but the deployed packet mask must retain both slots.
    j23_coupled = bool({2, 3}.intersection(selected_joints))
    effective_joints = tuple(
        sorted(set(selected_joints).union((2, 3)))
        if j23_coupled
        else selected_joints
    )

    legs_mask = sum(1 << (leg - 1) for leg in selected_legs)
    joints_mask = sum(1 << (joint - 1) for joint in effective_joints)
    body_limit_search = any(joint in (1, 2, 3) for joint in effective_joints)
    if effective_joints == (4,):
        base_seconds = 12.0
    elif body_limit_search:
        # A completed scan exits early after both ends are confirmed.  This is
        # only the no-contact / no-feedback ceiling, not a fixed oscillation
        # duration or a user-tuned parameter.
        base_seconds = 70.0
    elif len(selected_legs) == 1 and len(effective_joints) == 1:
        base_seconds = max(10.0, 1.0 / frequency)
    else:
        base_seconds = 20.0
    return {
        "legs_mask": legs_mask,
        "joints_mask": joints_mask,
        "j23_coupled": int(j23_coupled),
        "count": count,
        "frequency": frequency,
        "seconds": min(21600.0, base_seconds if body_limit_search else base_seconds * count),
        # J1~J3 default to a two-sided hardware-limit scan.  The isolator
        # will not arm until every selected axis has fresh feedback, detects a
        # contact from resistance + speed collapse, backs off, reverses, then
        # returns to the midpoint of the two recorded endpoints.
        "amplitude": finite_value("motion_amplitude", 0.25, 0.02, 0.60),
        "joint1_kp": 400,
        "joint1_kd": 20,
        "joint23_kp": 800,
        "joint23_kd": 40,
        # The isolator enforces control=60 for J4.  Keep it here as profile
        # metadata so the formal backend and its tests describe the whole mode.
        "wheel_control": 60,
        "wheel_speed": finite_value("wheel_speed", 2.0, 0.05, 3.0),
        "wheel_kd": 100,
        "wheel_alternate": 1,
        "limit_bounce": int(body_limit_search),
        "limit_speed": 0.55,
        "joint1_limit_speed": 0.50,
        "joint1_limit_max_travel": 1.50,
        "joint23_limit_max_travel": 2.50,
        "limit_arm_delay": 0.0,
        "limit_approach_seconds": 30.0,
        "start_reverse": 0,
        "j1_one_sided": 0,
        "position_center_shift": 0.0,
        "use_factory_trajectory": 0,
        "use_factory_j23": 0,
        "j23_return_on_stall": 1,
    }


def _is_motion_start_marker(line: str) -> bool:
    """识别真正的动作开始行，不把 5～1 秒倒计时当成开始。"""
    text = line.strip()
    return "测试开始" in text and not _COUNTDOWN_START_LINE.search(text)


class RobotError(RuntimeError):
    pass


class HostKeyConfirmationRequired(RobotError):
    def __init__(self, host: str, key_type: str, fingerprint: str):
        super().__init__(f"首次连接 {host}，需要确认主机密钥 {fingerprint}")
        self.host = host
        self.key_type = key_type
        self.fingerprint = fingerprint


class HostKeyMismatch(RobotError):
    pass


def _remote_dir(value: str) -> str:
    value = value.strip()
    if not re.fullmatch(r"/[A-Za-z0-9._/-]+", value):
        raise RobotError("远程目录必须是仅含字母、数字、点、横线和下划线的绝对路径")
    if ".." in PurePosixPath(value).parts or value == "/":
        raise RobotError("远程目录不能是根目录，也不能包含 ..")
    return value.rstrip("/")


def _sha256_fingerprint(key: paramiko.PKey) -> str:
    digest = hashlib.sha256(key.asbytes()).digest()
    return "SHA256:" + base64.b64encode(digest).decode("ascii").rstrip("=")


class RobotConnection:
    """One SSH connection and one controlled swing-leg process."""

    def __init__(self, known_hosts_path: Path):
        self.known_hosts_path = known_hosts_path
        self._client: paramiko.SSHClient | None = None
        self._host_label = ""
        self._lock = threading.RLock()
        self._run_channel: paramiko.Channel | None = None
        self._sdk_daemon_channel: paramiko.Channel | None = None
        self._sdk_daemon_ready = threading.Event()
        self._sdk_daemon_dir = ""
        self._sdk_command_seq = 0
        self._running = False
        self._run_exit_code: int | None = None
        self._logs: deque[tuple[int, str]] = deque(maxlen=4000)
        self._log_sequence = 0
        self._deployed_dir = ""
        self._exclusive_control = False
        self._exclusive_ready = threading.Event()
        self._stop_requested = threading.Event()

    @property
    def connected(self) -> bool:
        client = self._client
        transport = client.get_transport() if client else None
        return bool(transport and transport.is_active())

    @property
    def running(self) -> bool:
        with self._lock:
            return self._running

    @property
    def host_label(self) -> str:
        return self._host_label

    def _append_log(self, line: str) -> None:
        line = line.rstrip("\r\n")
        if not line:
            return
        with self._lock:
            self._log_sequence += 1
            self._logs.append((self._log_sequence, line))

    def logs_after(self, sequence: int) -> tuple[int, list[str]]:
        with self._lock:
            rows = [line for seq, line in self._logs if seq > sequence]
            return self._log_sequence, rows

    def _probe_server_key(self, host: str, port: int, timeout: float = 8.0) -> paramiko.PKey:
        sock = socket.create_connection((host, port), timeout=timeout)
        transport = paramiko.Transport(sock)
        try:
            transport.start_client(timeout=timeout)
            return transport.get_remote_server_key()
        finally:
            transport.close()
            sock.close()

    def connect(
        self,
        host: str,
        port: int,
        username: str,
        auth_mode: str,
        password: str = "",
        key_path: str = "",
        accept_host_key: bool = False,
    ) -> dict[str, str]:
        host = host.strip()
        username = username.strip()
        if not host or not username:
            raise RobotError("IP/主机名和 SSH 用户不能为空")
        if not 1 <= int(port) <= 65535:
            raise RobotError("SSH 端口必须在 1 到 65535 之间")

        self.disconnect()
        alias = host if int(port) == 22 else f"[{host}]:{int(port)}"
        host_keys = paramiko.HostKeys()
        if self.known_hosts_path.exists():
            host_keys.load(str(self.known_hosts_path))
        known = host_keys.lookup(alias)
        if not known:
            server_key = self._probe_server_key(host, int(port))
            if not accept_host_key:
                raise HostKeyConfirmationRequired(
                    alias,
                    server_key.get_name(),
                    _sha256_fingerprint(server_key),
                )
            self.known_hosts_path.parent.mkdir(parents=True, exist_ok=True)
            host_keys.add(alias, server_key.get_name(), server_key)
            host_keys.save(str(self.known_hosts_path))

        client = paramiko.SSHClient()
        client.load_host_keys(str(self.known_hosts_path))
        client.set_missing_host_key_policy(paramiko.RejectPolicy())
        kwargs: dict[str, Any] = {
            "hostname": host,
            "port": int(port),
            "username": username,
            "timeout": 10,
            "banner_timeout": 10,
            "auth_timeout": 12,
        }
        if auth_mode == "password":
            if not password:
                raise RobotError("密码认证时 SSH 密码不能为空")
            kwargs.update(password=password, allow_agent=False, look_for_keys=False)
        elif auth_mode == "key":
            local_key = Path(key_path).expanduser()
            if not local_key.is_file():
                raise RobotError("找不到 SSH 私钥文件")
            kwargs.update(
                key_filename=str(local_key),
                passphrase=password or None,
                allow_agent=False,
                look_for_keys=False,
            )
        elif auth_mode == "agent":
            kwargs.update(allow_agent=True, look_for_keys=True)
        else:
            raise RobotError("不支持的 SSH 认证方式")
        try:
            client.connect(**kwargs)
        except paramiko.BadHostKeyException as exc:
            client.close()
            raise HostKeyMismatch(
                f"{alias} 的 SSH 主机密钥与历史记录不一致；为防止误连设备，已拒绝连接"
            ) from exc
        except Exception:
            client.close()
            raise
        self._client = client
        self._host_label = f"{username}@{host}:{int(port)}"
        self._append_log(f"[连接] 已连接 {self._host_label}")
        transport = client.get_transport()
        assert transport is not None
        return {
            "host": self._host_label,
            "fingerprint": _sha256_fingerprint(transport.get_remote_server_key()),
        }

    def disconnect(self) -> None:
        with self._lock:
            channel = self._run_channel
            self._run_channel = None
            daemon_channel = self._sdk_daemon_channel
            self._sdk_daemon_channel = None
            self._running = False
        if channel:
            channel.close()
        if daemon_channel:
            try:
                daemon_channel.sendall((json.dumps({"action": "shutdown"}) + "\n").encode("utf-8"))
                time.sleep(0.25)
            except Exception:
                pass
            daemon_channel.close()
        if self._client:
            self._client.close()
        self._client = None
        self._host_label = ""
        self._deployed_dir = ""
        self._sdk_daemon_dir = ""
        self._sdk_daemon_ready.clear()
        self._exclusive_control = False
        self._exclusive_ready.clear()
        self._stop_requested.set()

    def _transport(self) -> paramiko.Transport:
        if not self.connected:
            raise RobotError("尚未连接机器人")
        assert self._client is not None
        transport = self._client.get_transport()
        assert transport is not None
        return transport

    def _run(self, script: str, timeout: float = 20, stdin_text: str = "") -> tuple[int, str]:
        command = "sh -lc " + shlex.quote(script)
        channel = self._transport().open_session(timeout=timeout)
        channel.settimeout(timeout)
        channel.exec_command(command)
        if stdin_text:
            channel.sendall(stdin_text.encode("utf-8"))
        channel.shutdown_write()
        stdout = bytearray()
        stderr = bytearray()
        deadline = time.monotonic() + timeout
        try:
            while True:
                if channel.recv_ready():
                    stdout.extend(channel.recv(65536))
                if channel.recv_stderr_ready():
                    stderr.extend(channel.recv_stderr(65536))
                if channel.exit_status_ready() and not channel.recv_ready() and not channel.recv_stderr_ready():
                    break
                if time.monotonic() >= deadline:
                    raise RobotError("远程命令执行超时")
                time.sleep(0.02)
            code = channel.recv_exit_status()
        finally:
            channel.close()
        combined = (stdout + stderr).decode("utf-8", errors="replace").strip()
        return code, combined

    def preflight(self) -> list[dict[str, Any]]:
        checks: list[dict[str, Any]] = []

        def check(name: str, script: str, expected: str = "") -> None:
            code, output = self._run(script, timeout=12)
            ok = code == 0 and (not expected or expected in output)
            checks.append({"name": name, "ok": ok, "detail": output or f"exit={code}"})

        ros_prefix = "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; "
        check("CPU 架构", "uname -m", "aarch64")
        check(
            "ROS 关节接口",
            "bash -lc "
            + shlex.quote(
                ros_prefix
                + "python3 -c 'from drdds.msg import JointsData,JointsDataCmd; from drdds.srv import StdSrvInt32; print(\"ready\")'"
            ),
            "ready",
        )
        check(
            "/SDK_MODE 服务",
            "bash -lc "
            + shlex.quote(ros_prefix + "ros2 service type /SDK_MODE 2>/dev/null"),
            "drdds/srv/StdSrvInt32",
        )
        check(
            "/JOINTS/POWER service",
            "bash -lc "
            + shlex.quote(ros_prefix + "ros2 service type /JOINTS/POWER 2>/dev/null"),
            "drdds/srv/StdSrvInt32",
        )
        check(
            "/JOINTS_DATA 反馈",
            "bash -lc "
            + shlex.quote(
                ros_prefix
                + "sample=$(timeout 8 ros2 topic echo /JOINTS_DATA_10HZ --once 2>/dev/null || true); "
                "count=$(printf '%s\\n' \"$sample\" | grep -c 'status_word:'); "
                "test \"$count\" -eq 16 && "
                "echo \"ready topic=/JOINTS_DATA_10HZ joints=$count\""
            ),
            "ready",
        )
        check(
            "控制进程互斥",
            "test -z \"$(pgrep -x swing_leg_run 2>/dev/null)\" && "
            "conflicts=$(ps -eo comm=,args= | awk "
            "'$1 == \"python3\" && "
            "$0 ~ /cd1_joint_motion_test[.]txt/ && "
            "$0 !~ / --server$/ {print}'); "
            "test -z \"$conflicts\" && echo ready",
            "ready",
        )
        ok_count = sum(1 for item in checks if item["ok"])
        self._append_log(f"[预检] {ok_count}/{len(checks)} 项通过")
        return checks

    def deploy_sdk_program(self, local_program: Path, remote_dir: str) -> dict[str, str]:
        """Upload the feedback-guarded ROS 2 controller used by the one-click UI."""
        if self.running:
            raise RobotError("测试运行中，不能覆盖控制程序")
        if not local_program.is_file():
            raise RobotError(f"找不到 SDK 控制程序: {local_program}")
        remote_dir = _remote_dir(remote_dir)
        remote_program = f"{remote_dir}/cd1_joint_motion_test.txt"
        expected_hash = hashlib.sha256(local_program.read_bytes()).hexdigest()
        code, output = self._run(f"umask 077 && mkdir -p -- {shlex.quote(remote_dir)}")
        if code != 0:
            raise RobotError(f"创建远程目录失败: {output}")
        code, output = self._run(
            f"test -f {shlex.quote(remote_program)} && "
            f"test \"$(sha256sum {shlex.quote(remote_program)} | awk '{{print $1}}')\" = "
            f"{shlex.quote(expected_hash)} && echo ready",
            timeout=5,
        )
        if code == 0 and "ready" in output:
            self._deployed_dir = remote_dir
            self._append_log("[部署] 远端控制程序已是当前版本，跳过重复上传")
            return {"remote_dir": remote_dir, "program": remote_program, "sha256": expected_hash}
        assert self._client is not None
        sftp = self._client.open_sftp()
        temporary = remote_program + ".upload"
        try:
            sftp.put(str(local_program), temporary)
            sftp.chmod(temporary, 0o700)
            try:
                sftp.posix_rename(temporary, remote_program)
            except OSError:
                code, output = self._run(
                    f"mv -f -- {shlex.quote(temporary)} {shlex.quote(remote_program)}"
                )
                if code != 0:
                    raise RobotError(f"替换远程 SDK 控制程序失败: {output}")
        finally:
            sftp.close()
        validate = (
            f"test \"$(sha256sum {shlex.quote(remote_program)} | awk '{{print $1}}')\" = "
            f"{shlex.quote(expected_hash)} && "
            f"python3 -c \"compile(open('{remote_program}', encoding='utf-8').read(), "
            f"'{remote_program}', 'exec')\" && echo ready"
        )
        code, output = self._run(validate, timeout=15)
        if code != 0 or "ready" not in output:
            raise RobotError(f"SDK 控制程序校验失败: {output}")
        self._deployed_dir = remote_dir
        self._append_log(f"[部署] 安全 SDK 控制程序已上传到 {remote_program}")
        return {"remote_dir": remote_dir, "program": remote_program, "sha256": expected_hash}

    def prepare_direct_cycle_controller(
        self,
        local_base_source: Path,
        local_cycle_source: Path,
        remote_dir: str,
    ) -> dict[str, str]:
        """Upload and compile the direct ECAN cycle controller on the CD1."""
        if self.running:
            raise RobotError("测试运行中，不能覆盖控制程序")
        for source in (local_base_source, local_cycle_source):
            if not source.is_file():
                raise RobotError(f"找不到直连控制器源码: {source}")
        remote_dir = _remote_dir(remote_dir)
        remote_base = f"{remote_dir}/cd1_direct_controller.cpp"
        remote_cycle = f"{remote_dir}/cd1_cycle_controller.cpp"
        remote_binary = f"{remote_dir}/cd1_cycle_controller"
        remote_stamp = f"{remote_dir}/.cd1_cycle.sha256"
        expected_hash = hashlib.sha256(
            local_base_source.read_bytes() + b"\0" + local_cycle_source.read_bytes()
        ).hexdigest()

        code, output = self._run(f"umask 077 && mkdir -p -- {shlex.quote(remote_dir)}")
        if code != 0:
            raise RobotError(f"创建远程目录失败: {output}")
        code, output = self._run(
            f"test -x {shlex.quote(remote_binary)} && "
            f"test \"$(cat {shlex.quote(remote_stamp)} 2>/dev/null)\" = "
            f"{shlex.quote(expected_hash)} && echo ready",
            timeout=8,
        )
        if code == 0 and "ready" in output:
            self._deployed_dir = remote_dir
            self._append_log("[控制器] 直连循环控制器已是当前版本")
            return {
                "remote_dir": remote_dir,
                "program": remote_binary,
                "sha256": expected_hash,
            }

        assert self._client is not None
        sftp = self._client.open_sftp()
        temporary_files = (
            (local_base_source, remote_base + ".upload", remote_base),
            (local_cycle_source, remote_cycle + ".upload", remote_cycle),
        )
        try:
            for local_source, temporary, target in temporary_files:
                sftp.put(str(local_source), temporary)
                sftp.chmod(temporary, 0o600)
                try:
                    sftp.posix_rename(temporary, target)
                except OSError:
                    move_code, move_output = self._run(
                        f"mv -f -- {shlex.quote(temporary)} {shlex.quote(target)}"
                    )
                    if move_code != 0:
                        raise RobotError(f"替换远程控制器源码失败: {move_output}")
        finally:
            sftp.close()

        build_script = (
            f"cd -- {shlex.quote(remote_dir)} && "
            "g++ -std=c++17 -O2 -Wall -Wextra -pedantic "
            "cd1_cycle_controller.cpp -o cd1_cycle_controller.upload -pthread && "
            "chmod 700 cd1_cycle_controller.upload && "
            "mv -f cd1_cycle_controller.upload cd1_cycle_controller && "
            f"printf '%s' {shlex.quote(expected_hash)} > {shlex.quote(remote_stamp)} && "
            "./cd1_cycle_controller --help"
        )
        code, output = self._run(build_script, timeout=60)
        if code != 0 or "joint 4 is always treated as a wheel" not in output:
            raise RobotError(f"直连控制器编译或校验失败:\n{output}")
        self._deployed_dir = remote_dir
        self._append_log(f"[控制器] 直连循环控制器已部署到 {remote_binary}")
        return {
            "remote_dir": remote_dir,
            "program": remote_binary,
            "sha256": expected_hash,
        }

    def prepare_factory_isolator_controller(
        self,
        archive_path: Path,
        isolator_source: Path,
        sniffer_source: Path,
        remote_dir: str,
        *,
        factory_binary_path: Path | None = None,
        factory_config_path: Path | None = None,
    ) -> dict[str, str]:
        """Deploy the vendor binary plus the tested joint-selection filter."""
        if self.running:
            raise RobotError("测试运行中，不能覆盖控制程序")
        sources = [archive_path, isolator_source, sniffer_source]
        if (factory_binary_path is None) != (factory_config_path is None):
            raise RobotError("快速原厂程序和已验证配置必须同时提供")
        if factory_binary_path is not None and factory_config_path is not None:
            sources.extend((factory_binary_path, factory_config_path))
        for source in sources:
            if not source.is_file():
                raise RobotError(f"找不到原厂控制载荷: {source}")
        remote_dir = _remote_dir(remote_dir)
        remote_binary = f"{remote_dir}/swing_leg_run"
        remote_ini = f"{remote_dir}/swing_leg_run.ini"
        remote_isolator_source = f"{remote_dir}/cd1_factory_joint_isolator.cpp"
        remote_isolator = f"{remote_dir}/libcd1_factory_joint_isolator.so"
        remote_sniffer_source = f"{remote_dir}/cd1_direct_controller.cpp"
        remote_sniffer = f"{remote_dir}/cd1_feedback_sniffer"
        remote_stamp = f"{remote_dir}/.factory_isolator.sha256"

        with tempfile.TemporaryDirectory(prefix="swing-leg-factory-") as temp_dir:
            if factory_binary_path is not None and factory_config_path is not None:
                binary, ini = factory_binary_path, factory_config_path
            else:
                binary, ini = extract_payload(archive_path, Path(temp_dir))
            expected_hash = hashlib.sha256(
                binary.read_bytes()
                + b"\0"
                + ini.read_bytes()
                + b"\0"
                + isolator_source.read_bytes()
                + b"\0"
                + sniffer_source.read_bytes()
            ).hexdigest()

            code, output = self._run(
                f"umask 077 && mkdir -p -- {shlex.quote(remote_dir)} && "
                f"if test -x {shlex.quote(remote_binary)} && "
                f"test -x {shlex.quote(remote_sniffer)} && "
                f"test -r {shlex.quote(remote_isolator)} && "
                f"test \"$(cat {shlex.quote(remote_stamp)} 2>/dev/null)\" = "
                f"{shlex.quote(expected_hash)}; then echo ready; fi",
                timeout=15,
            )
            if code != 0:
                raise RobotError(f"检查远程控制器失败: {output}")
            if code == 0 and "ready" in output:
                self._deployed_dir = remote_dir
                self._append_log("[控制器] 原厂隔离控制器已是当前版本")
                return {
                    "remote_dir": remote_dir,
                    "program": remote_binary,
                    "sha256": expected_hash,
                }

            assert self._client is not None
            sftp = self._client.open_sftp()
            uploads = (
                (binary, remote_binary, 0o700),
                (ini, remote_ini, 0o600),
                (isolator_source, remote_isolator_source, 0o600),
                (sniffer_source, remote_sniffer_source, 0o600),
            )
            try:
                for local_path, target, mode in uploads:
                    temporary = target + ".upload"
                    sftp.put(str(local_path), temporary)
                    sftp.chmod(temporary, mode)
                    try:
                        sftp.posix_rename(temporary, target)
                    except OSError:
                        move_code, move_output = self._run(
                            f"mv -f -- {shlex.quote(temporary)} {shlex.quote(target)}"
                        )
                        if move_code != 0:
                            raise RobotError(
                                f"替换远程原厂控制文件失败: {move_output}"
                            )
            finally:
                sftp.close()

        build_script = (
            f"cd -- {shlex.quote(remote_dir)} && "
            "g++ -std=c++17 -O2 -Wall -Wextra -pedantic -shared -fPIC "
            "cd1_factory_joint_isolator.cpp "
            "-o libcd1_factory_joint_isolator.upload.so -ldl -pthread && "
            "chmod 700 libcd1_factory_joint_isolator.upload.so && "
            "mv -f libcd1_factory_joint_isolator.upload.so "
            "libcd1_factory_joint_isolator.so && "
            "g++ -std=c++17 -O2 -Wall -Wextra -pedantic "
            "cd1_direct_controller.cpp -o cd1_feedback_sniffer.upload -pthread && "
            "chmod 700 cd1_feedback_sniffer.upload && "
            "mv -f cd1_feedback_sniffer.upload cd1_feedback_sniffer && "
            f"printf '%s' {shlex.quote(expected_hash)} > {shlex.quote(remote_stamp)} && "
            "env LD_PRELOAD=./libcd1_factory_joint_isolator.so /bin/true && "
            "file swing_leg_run libcd1_factory_joint_isolator.so "
            "cd1_feedback_sniffer"
        )
        code, output = self._run(build_script, timeout=70)
        if (
            code != 0
            or "ARM aarch64" not in output
            or "shared object" not in output
        ):
            raise RobotError(f"原厂隔离控制器编译或校验失败:\n{output}")
        self._deployed_dir = remote_dir
        self._append_log(f"[控制器] 原厂隔离控制器已部署到 {remote_dir}")
        return {
            "remote_dir": remote_dir,
            "program": remote_binary,
            "sha256": expected_hash,
        }

    def ensure_sdk_controller(self, remote_dir: str) -> None:
        remote_dir = _remote_dir(remote_dir)
        if self._deployed_dir != remote_dir:
            raise RobotError("常驻控制程序尚未部署")
        with self._lock:
            channel = self._sdk_daemon_channel
            if channel is not None and not channel.exit_status_ready() and self._sdk_daemon_ready.is_set():
                return
        remote_program = f"{remote_dir}/cd1_joint_motion_test.txt"
        root_script = (
            "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; "
            f"cd -- {shlex.quote(remote_dir)}; "
            f"exec python3 -u {shlex.quote(remote_program)} --server"
        )
        channel = self._transport().open_session(timeout=10)
        channel.exec_command("bash -lc " + shlex.quote(root_script))
        self._sdk_daemon_ready.clear()
        with self._lock:
            self._sdk_daemon_channel = channel
            self._sdk_daemon_dir = remote_dir
        threading.Thread(target=self._read_sdk_daemon_output, args=(channel,), daemon=True).start()
        if not self._sdk_daemon_ready.wait(8.0):
            channel.close()
            with self._lock:
                if self._sdk_daemon_channel is channel:
                    self._sdk_daemon_channel = None
            raise RobotError("常驻控制器启动超时")

    def prepare_sdk_controller(self, local_program: Path, remote_dir: str) -> None:
        remote_dir = _remote_dir(remote_dir)
        remote_program = f"{remote_dir}/cd1_joint_motion_test.txt"
        pattern = f"^python3 -u {remote_program} --server$"
        code, output = self._run(
            f"pids=$(pgrep -f {shlex.quote(pattern)} 2>/dev/null || true); "
            "if test -n \"$pids\"; then "
            "kill -TERM $pids 2>/dev/null || true; "
            "i=0; while test -n \"$(pgrep -f "
            f"{shlex.quote(pattern)}"
            " 2>/dev/null)\" && test $i -lt 20; do "
            "sleep 0.05; i=$((i+1)); done; "
            "fi; "
            "test -z \"$(pgrep -f "
            f"{shlex.quote(pattern)}"
            " 2>/dev/null)\" && echo ready",
            timeout=5,
        )
        if code != 0 or "ready" not in output:
            raise RobotError("无法清理设备上的旧控制器进程")
        self.deploy_sdk_program(local_program, remote_dir)
        self.ensure_sdk_controller(remote_dir)

    def _read_sdk_daemon_output(self, channel: paramiko.Channel) -> None:
        stdout_pending = b""
        stderr_pending = b""

        def handle_line(line: str, prefix: str = "") -> None:
            text = prefix + line.rstrip("\r")
            if not text:
                return
            self._append_log(text)
            if line == "SERVER_READY":
                self._sdk_daemon_ready.set()
            elif line.startswith("RUN_STARTED "):
                with self._lock:
                    self._running = True
            elif line.startswith("RUN_FINISHED "):
                match = re.search(r"code=(\d+)", line)
                code = int(match.group(1)) if match else -1
                with self._lock:
                    self._run_exit_code = code
                    self._running = False
                if code == 0:
                    self._append_log("[结果] 关节反馈确认成功")
                elif code == 3:
                    self._append_log("[结果] 有指令但反馈幅度不足")
                elif code == 130:
                    self._append_log("[结果] 测试已停止")
                else:
                    self._append_log(f"[结果] 测试失败，exit={code}")

        def consume(data: bytes, pending: bytes, prefix: str = "") -> bytes:
            merged = pending + data
            lines = merged.split(b"\n")
            for raw in lines[:-1]:
                handle_line(raw.decode("utf-8", errors="replace"), prefix)
            return lines[-1]

        try:
            while True:
                if channel.recv_ready():
                    stdout_pending = consume(channel.recv(65536), stdout_pending)
                if channel.recv_stderr_ready():
                    stderr_pending = consume(channel.recv_stderr(65536), stderr_pending, "[stderr] ")
                if channel.exit_status_ready() and not channel.recv_ready() and not channel.recv_stderr_ready():
                    break
                time.sleep(0.02)
            if stdout_pending:
                handle_line(stdout_pending.decode("utf-8", errors="replace"))
            if stderr_pending:
                handle_line(stderr_pending.decode("utf-8", errors="replace"), "[stderr] ")
        except Exception as exc:
            self._append_log(f"[控制器] 日志通道中断: {exc}")
        finally:
            self._sdk_daemon_ready.clear()
            with self._lock:
                if self._sdk_daemon_channel is channel:
                    self._sdk_daemon_channel = None
                    self._sdk_daemon_dir = ""
                self._running = False
            channel.close()

    def start_sdk_motion(
        self,
        remote_dir: str,
        legs: list[int] | tuple[int, ...],
        joints: list[int] | tuple[int, ...],
        parameters: dict[str, Any],
    ) -> None:
        remote_dir = _remote_dir(remote_dir)
        if self.running:
            raise RobotError("测试已经在运行")
        if self._deployed_dir != remote_dir:
            raise RobotError("安全 SDK 控制程序尚未部署")
        args = build_sdk_motion_args(legs, joints, parameters)
        duration = float(parameters["motion_seconds"])
        self.ensure_sdk_controller(remote_dir)
        with self._lock:
            channel = self._sdk_daemon_channel
            if channel is None or channel.exit_status_ready():
                raise RobotError("常驻控制器连接已断开")
            self._sdk_command_seq += 1
            seq = self._sdk_command_seq
            self._running = True
            self._run_exit_code = None
            self._exclusive_control = False
        self._stop_requested.clear()
        payload = json.dumps({"action": "run", "seq": seq, "argv": args}, separators=(",", ":")) + "\n"
        try:
            channel.sendall(payload.encode("utf-8"))
        except Exception as exc:
            with self._lock:
                self._running = False
                self._run_exit_code = -1
            self._stop_requested.set()
            raise RobotError("动作参数发送失败，控制器连接已中断") from exc
        self._append_log(
            f"[运行] SDK 测试已启动：腿 {','.join(map(str, legs))}；"
            f"关节 {','.join(map(str, joints))}；{duration:g} 秒后自动停止"
        )

    def start_factory_motion(
        self,
        remote_dir: str,
        legs: list[int] | tuple[int, ...],
        joints: list[int] | tuple[int, ...],
        parameters: dict[str, Any],
        sudo_password: str,
    ) -> None:
        """Run the proven vendor binary with selected packet slots enabled."""
        remote_dir = _remote_dir(remote_dir)
        if self.running:
            raise RobotError("测试已经在运行")
        if self._deployed_dir != remote_dir:
            raise RobotError("原厂隔离控制器尚未部署")
        values = build_factory_motion_settings(legs, joints, parameters)
        seconds = float(values["seconds"])
        # J2/J3 retain the vendor's coupled gain ramp.  Its preparation time
        # is not part of the requested test window; cutting it off at +18 s
        # produced FACTORY_EXIT=130 before ISOLATED_MOTION_END.
        command_timeout = int(math.ceil(seconds)) + (
            90 if int(values["limit_bounce"])
            else 60 if int(values["j23_coupled"]) else 18
        )
        sniff_timeout = command_timeout + 2
        remote_binary = f"{remote_dir}/swing_leg_run"
        remote_ini = f"{remote_dir}/swing_leg_run.ini"
        remote_isolator = f"{remote_dir}/libcd1_factory_joint_isolator.so"
        remote_sniffer = f"{remote_dir}/cd1_feedback_sniffer"
        sudo_runner = "sudo -S -p ''" if sudo_password else "sudo -n"

        root_script = (
            f"cd -- {shlex.quote(remote_dir)}; "
            "test \"$(systemctl is-active motion_master.service)\" = active; "
            "test \"$(systemctl is-active robot_server.service)\" = active; "
            "ip -brief link show eth1 | grep -q LOWER_UP; "
            "test -z \"$(pgrep -x swing_leg_run 2>/dev/null)\"; "
            "sed -i -E "
            + shlex.quote(
                f"s/^enable_legs_mask=.*/enable_legs_mask=0x{int(values['legs_mask']):X}/"
            )
            + " "
            + shlex.quote(remote_ini)
            + "; "
            "rm -f .factory_feedback.log; "
            f"timeout --signal=INT --kill-after=3s {sniff_timeout}s "
            f"{shlex.quote(remote_sniffer)} --sniff {sniff_timeout - 1} "
            ">.factory_feedback.log 2>&1 & sniff_pid=$!; "
            "sleep 0.5; "
            "set +e; "
            f"timeout --signal=INT --kill-after=4s {command_timeout}s "
            "env "
            f"LD_PRELOAD={shlex.quote(remote_isolator)} "
            f"CD1_LEGS_MASK={int(values['legs_mask'])} "
            f"CD1_JOINTS_MASK={int(values['joints_mask'])} "
            f"CD1_TEST_SECONDS={seconds:.3f} "
            f"CD1_POSITION_AMPLITUDE={float(values['amplitude']):.3f} "
            f"CD1_POSITION_FREQUENCY={float(values['frequency']):.3f} "
            f"CD1_BODY_KP={int(values['joint1_kp'])} "
            f"CD1_BODY_KD={int(values['joint1_kd'])} "
            f"CD1_J23_KP={int(values['joint23_kp'])} "
            f"CD1_J23_KD={int(values['joint23_kd'])} "
            f"CD1_WHEEL_SPEED={float(values['wheel_speed']):.3f} "
            f"CD1_WHEEL_KD={int(values['wheel_kd'])} "
            f"CD1_WHEEL_ALTERNATE={int(values['wheel_alternate'])} "
            f"CD1_LIMIT_BOUNCE={int(values['limit_bounce'])} "
            f"CD1_LIMIT_SPEED={float(values['limit_speed']):.3f} "
            f"CD1_J1_LIMIT_SPEED={float(values['joint1_limit_speed']):.3f} "
            f"CD1_J1_LIMIT_MAX_TRAVEL={float(values['joint1_limit_max_travel']):.3f} "
            f"CD1_J23_LIMIT_MAX_TRAVEL={float(values['joint23_limit_max_travel']):.3f} "
            f"CD1_LIMIT_ARM_DELAY={float(values['limit_arm_delay']):.3f} "
            f"CD1_LIMIT_APPROACH_SECONDS={float(values['limit_approach_seconds']):.3f} "
            f"CD1_START_REVERSE={int(values['start_reverse'])} "
            f"CD1_J1_ONE_SIDED={int(values['j1_one_sided'])} "
            f"CD1_POSITION_CENTER_SHIFT={float(values['position_center_shift']):.3f} "
            f"CD1_USE_FACTORY_TRAJECTORY={int(values['use_factory_trajectory'])} "
            f"CD1_USE_FACTORY_J23={int(values['use_factory_j23'])} "
            f"CD1_J23_RETURN_ON_STALL={int(values['j23_return_on_stall'])} "
            f"{shlex.quote(remote_binary)}; "
            "factory_rc=$?; "
            "kill -INT \"$sniff_pid\" 2>/dev/null || true; "
            "wait \"$sniff_pid\"; sniff_rc=$?; "
            "echo FACTORY_EXIT=$factory_rc SNIFFER_EXIT=$sniff_rc; "
            "cat .factory_feedback.log; "
            "exit 0"
        )
        command = "sh -lc " + shlex.quote(
            f"exec {sudo_runner} sh -c {shlex.quote(root_script)}"
        )
        channel = self._transport().open_session(timeout=15)
        channel.exec_command(command)
        if sudo_password:
            channel.sendall((sudo_password + "\n").encode("utf-8"))
        channel.shutdown_write()
        with self._lock:
            self._run_channel = channel
            self._running = True
            self._run_exit_code = None
            self._exclusive_control = False
        self._stop_requested.clear()
        self._append_log(
            f"[运行] 原厂隔离测试已启动：腿 {','.join(map(str, legs))}；"
            f"关节 {','.join(map(str, joints))}；循环 {int(values['count'])} 次；"
            "J1=单侧展开回摆，J4=速度正反转"
            + ("；J2/J3已自动联动" if values["j23_coupled"] else "")
        )
        threading.Thread(
            target=self._read_factory_output,
            args=(channel,),
            daemon=True,
        ).start()

    def _read_factory_output(self, channel: paramiko.Channel) -> None:
        stdout_pending = b""
        stderr_pending = b""
        reached_motion = False
        reached_end = False

        def consume(data: bytes, pending: bytes, prefix: str = "") -> bytes:
            nonlocal reached_motion, reached_end
            merged = pending + data
            lines = merged.split(b"\n")
            for raw in lines[:-1]:
                line = raw.decode("utf-8", errors="replace").rstrip("\r")
                if "ISOLATED_MOTION_BEGIN" in line:
                    reached_motion = True
                if "ISOLATED_MOTION_END" in line:
                    reached_end = True
                self._append_log(prefix + line)
            return lines[-1]

        try:
            while True:
                if channel.recv_ready():
                    stdout_pending = consume(channel.recv(65536), stdout_pending)
                if channel.recv_stderr_ready():
                    stderr_pending = consume(
                        channel.recv_stderr(65536), stderr_pending, "[stderr] "
                    )
                if (
                    channel.exit_status_ready()
                    and not channel.recv_ready()
                    and not channel.recv_stderr_ready()
                ):
                    break
                time.sleep(0.03)
            if stdout_pending:
                consume(stdout_pending + b"\n", b"")
            if stderr_pending:
                consume(stderr_pending + b"\n", b"", "[stderr] ")
            code = channel.recv_exit_status()
            if code == 0 and reached_motion and reached_end:
                self._append_log("[结果] 所选关节循环完成")
            elif code == 0 and reached_motion:
                self._append_log("[结果] 动作已启动，但在完成前结束")
            else:
                self._append_log(
                    f"[结果] 原厂隔离控制器退出，exit={code}，"
                    f"motion={int(reached_motion)}"
                )
        except Exception as exc:
            code = -1
            self._append_log(f"[运行] 原厂隔离日志通道中断: {exc}")
        finally:
            self._stop_requested.set()
            channel.close()
            with self._lock:
                if self._run_channel is channel:
                    self._run_channel = None
                self._run_exit_code = code
                self._running = False
                self._exclusive_control = False

    def start_direct_cycle_motion(
        self,
        remote_dir: str,
        legs: list[int] | tuple[int, ...],
        joints: list[int] | tuple[int, ...],
        parameters: dict[str, Any],
        sudo_password: str,
    ) -> None:
        """Start a direct cycle run without a blocking device preflight."""
        remote_dir = _remote_dir(remote_dir)
        if self.running:
            raise RobotError("测试已经在运行")
        if self._deployed_dir != remote_dir:
            raise RobotError("直连循环控制器尚未部署")
        args = build_direct_cycle_args(legs, joints, parameters)
        remote_binary = f"{remote_dir}/cd1_cycle_controller"
        sudo_runner = "sudo -S -p ''" if sudo_password else "sudo -n"
        quoted_args = " ".join(shlex.quote(item) for item in args)
        root_script = (
            f"cd -- {shlex.quote(remote_dir)}; "
            "old_pid=$(cat .cd1_cycle_controller.pid 2>/dev/null || true); "
            "if test -n \"$old_pid\" && "
            "test \"$(basename \"$(readlink -f \"/proc/$old_pid/exe\" 2>/dev/null)\" 2>/dev/null)\" "
            "= cd1_cycle_controller; then "
            "kill -INT \"$old_pid\" 2>/dev/null || true; sleep 0.2; fi; "
            "printf '%s' \"$$\" > .cd1_cycle_controller.pid; "
            "systemctl stop robot_server.service motion_master.service >/dev/null 2>&1 || "
            "echo 'WARNING 控制服务未完全停止，继续启动直连测试'; "
            "echo 'DIRECT_CONTROL_READY'; "
            f"exec stdbuf -oL -eL {shlex.quote(remote_binary)} {quoted_args}"
        )
        command = "sh -lc " + shlex.quote(
            f"exec {sudo_runner} sh -c {shlex.quote(root_script)}"
        )
        channel = self._transport().open_session(timeout=15)
        channel.exec_command(command)
        if sudo_password:
            channel.sendall((sudo_password + "\n").encode("utf-8"))
        channel.shutdown_write()
        with self._lock:
            self._run_channel = channel
            self._running = True
            self._run_exit_code = None
            self._exclusive_control = True
        self._stop_requested.clear()
        self._append_log(
            f"[运行] 已接受启动：腿 {','.join(map(str, legs))}；"
            f"关节 {','.join(map(str, joints))}；"
            f"{int(float(parameters.get('cycle_count', 10)))} 次"
        )
        threading.Thread(
            target=self._read_direct_cycle_output,
            args=(channel, sudo_password),
            daemon=True,
        ).start()

    def _read_direct_cycle_output(
        self,
        channel: paramiko.Channel,
        sudo_password: str,
    ) -> None:
        stdout_pending = b""
        stderr_pending = b""

        def consume(data: bytes, pending: bytes, prefix: str = "") -> bytes:
            merged = pending + data
            lines = merged.split(b"\n")
            for raw in lines[:-1]:
                self._append_log(
                    prefix + raw.decode("utf-8", errors="replace").rstrip("\r")
                )
            return lines[-1]

        try:
            while True:
                if channel.recv_ready():
                    stdout_pending = consume(channel.recv(65536), stdout_pending)
                if channel.recv_stderr_ready():
                    stderr_pending = consume(
                        channel.recv_stderr(65536), stderr_pending, "[stderr] "
                    )
                if (
                    channel.exit_status_ready()
                    and not channel.recv_ready()
                    and not channel.recv_stderr_ready()
                ):
                    break
                time.sleep(0.03)
            if stdout_pending:
                self._append_log(stdout_pending.decode("utf-8", errors="replace"))
            if stderr_pending:
                self._append_log(
                    "[stderr] " + stderr_pending.decode("utf-8", errors="replace")
                )
            code = channel.recv_exit_status()
            if code == 0:
                self._append_log("[结果] 所选关节循环完成")
            elif code == 130:
                self._append_log("[结果] 测试已由用户停止")
            else:
                self._append_log(f"[结果] 直连控制器退出，exit={code}")
        except Exception as exc:
            code = -1
            self._append_log(f"[运行] 直连日志通道中断: {exc}")
        finally:
            self._stop_requested.set()
            channel.close()
            with self._lock:
                if self._run_channel is channel:
                    self._run_channel = None
                self._run_exit_code = code
                restore_needed = self._exclusive_control
                self._running = False
                self._exclusive_control = False
            if restore_needed:
                try:
                    self.restore_services(sudo_password)
                    self._append_log("[恢复] 测试结束后已恢复机器人系统服务")
                except Exception as exc:
                    self._append_log(f"[恢复] 自动恢复服务失败: {exc}")

    def _read_sdk_output(self, channel: paramiko.Channel) -> None:
        stdout_pending = b""
        stderr_pending = b""

        def consume(data: bytes, pending: bytes, prefix: str = "") -> bytes:
            merged = pending + data
            lines = merged.split(b"\n")
            for raw in lines[:-1]:
                self._append_log(prefix + raw.decode("utf-8", errors="replace").rstrip("\r"))
            return lines[-1]

        try:
            while True:
                if channel.recv_ready():
                    stdout_pending = consume(channel.recv(65536), stdout_pending)
                if channel.recv_stderr_ready():
                    stderr_pending = consume(channel.recv_stderr(65536), stderr_pending, "[stderr] ")
                if channel.exit_status_ready() and not channel.recv_ready() and not channel.recv_stderr_ready():
                    break
                time.sleep(0.04)
            if stdout_pending:
                self._append_log(stdout_pending.decode("utf-8", errors="replace"))
            if stderr_pending:
                self._append_log("[stderr] " + stderr_pending.decode("utf-8", errors="replace"))
            code = channel.recv_exit_status()
            if code == 0:
                self._append_log("[结果] 关节反馈确认成功")
            elif code == 3:
                self._append_log("[结果] 有指令但反馈幅度不足，本次按失败处理")
            else:
                self._append_log(f"[结果] SDK 测试退出，exit={code}")
        except Exception as exc:
            code = -1
            self._append_log(f"[运行] 日志通道中断: {exc}")
        finally:
            channel.close()
            with self._lock:
                if self._run_channel is channel:
                    self._run_channel = None
                self._run_exit_code = code
                self._running = False
            self._stop_requested.set()

    def deploy(self, archive_path: Path, remote_dir: str, parameters: dict[str, Any]) -> dict[str, str]:
        if self.running:
            raise RobotError("测试运行中，不能覆盖程序")
        remote_dir = _remote_dir(remote_dir)
        with tempfile.TemporaryDirectory(prefix="swing-leg-") as temp_dir:
            binary, ini = extract_payload(archive_path, Path(temp_dir))
            ini.write_text(render_ini(parameters), encoding="utf-8", newline="\n")
            code, output = self._run(f"umask 077 && mkdir -p -- {shlex.quote(remote_dir)}")
            if code != 0:
                raise RobotError(f"创建远程目录失败: {output}")
            assert self._client is not None
            sftp = self._client.open_sftp()
            try:
                binary_tmp = f"{remote_dir}/.swing_leg_run.upload"
                ini_tmp = f"{remote_dir}/.swing_leg_run.ini.upload"
                sftp.put(str(binary), binary_tmp)
                sftp.put(str(ini), ini_tmp)
                sftp.chmod(binary_tmp, 0o755)
                sftp.chmod(ini_tmp, 0o644)
                for source, target in (
                    (binary_tmp, f"{remote_dir}/swing_leg_run"),
                    (ini_tmp, f"{remote_dir}/swing_leg_run.ini"),
                ):
                    try:
                        sftp.posix_rename(source, target)
                    except OSError:
                        # Some embedded SSH servers do not expose the POSIX rename extension.
                        code, output = self._run(
                            f"mv -f -- {shlex.quote(source)} {shlex.quote(target)}"
                        )
                        if code != 0:
                            raise RobotError(f"替换远程文件失败: {output}")
            finally:
                sftp.close()
        code, dependency_output = self._run(
            f"cd -- {shlex.quote(remote_dir)} && ldd ./swing_leg_run 2>&1",
            timeout=20,
        )
        if code != 0 or "not found" in dependency_output.lower():
            raise RobotError(f"程序已上传，但动态库检查未通过:\n{dependency_output}")
        self._deployed_dir = remote_dir
        self._append_log(f"[部署] 已上传到 {remote_dir}")
        return {"remote_dir": remote_dir, "dependencies": dependency_output}

    def start(
        self,
        remote_dir: str,
        sudo_password: str,
        _safety_phrase: str,
        motion_seconds: float = 8.0,
    ) -> None:
        remote_dir = _remote_dir(remote_dir)
        if self.running:
            raise RobotError("测试已经在运行")
        if self._deployed_dir != remote_dir:
            raise RobotError("请先完成本次连接的程序部署")
        try:
            motion_seconds = float(motion_seconds)
        except (TypeError, ValueError) as exc:
            raise RobotError("自动停止时间必须是数字") from exc
        if not 1.0 <= motion_seconds <= 30.0:
            raise RobotError("自动停止时间必须在 1 到 30 秒之间")

        required = " ".join(CD1_REQUIRED_SERVICES)
        code, output = self._run(
            "test -z \"$(pgrep -x swing_leg_run 2>/dev/null)\" && "
            f"for service in {required}; do "
            "test \"$(systemctl is-active \"$service\")\" = active || exit 12; done; "
            "echo START_PRECHECK_OK",
            timeout=12,
        )
        if code != 0:
            raise RobotError(
                "启动保护检查未通过：必须没有遗留 swing_leg_run，且 motion_master/robot_server 均为 active。\n"
                + output
            )

        sudo_runner = "sudo -S -p ''" if sudo_password else "sudo -n"
        root_script = (
            f"set -e; cd -- {shlex.quote(remote_dir)}; "
            "printf '%s\\n' \"$$\" > .swing_leg_run.pid; "
            "exec stdbuf -oL -eL ./swing_leg_run"
        )
        script = f"exec {sudo_runner} sh -c {shlex.quote(root_script)}"
        command = "sh -lc " + shlex.quote(script)
        channel = self._transport().open_session(timeout=15)
        channel.exec_command(command)
        if sudo_password:
            channel.sendall((sudo_password + "\n").encode("utf-8"))
        channel.shutdown_write()
        with self._lock:
            self._run_channel = channel
            self._running = True
            self._run_exit_code = None
            self._exclusive_control = False
        self._exclusive_ready.clear()
        self._stop_requested.clear()
        self._append_log("[运行] 大包已启动，等待 5 秒倒计时和“测试开始”标记")
        threading.Thread(
            target=self._read_run_output,
            args=(channel, remote_dir, sudo_password, motion_seconds),
            daemon=True,
        ).start()
        threading.Thread(
            target=self._bootstrap_watchdog,
            args=(remote_dir, sudo_password),
            daemon=True,
        ).start()

    def _bootstrap_watchdog(self, remote_dir: str, sudo_password: str) -> None:
        if self._exclusive_ready.wait(12.0) or self._stop_requested.is_set():
            return
        with self._lock:
            running = self._running
        if not running:
            return
        self._append_log("[保护] 12 秒内未进入测试阶段，自动终止大包")
        try:
            self.stop(remote_dir, sudo_password)
        except Exception as exc:
            self._append_log(f"[保护] 启动超时停止失败: {exc}")

    def _enter_exclusive_control(
        self,
        remote_dir: str,
        sudo_password: str,
        motion_seconds: float,
    ) -> None:
        with self._lock:
            if self._exclusive_control or not self._running:
                return
        sudo_validate = "sudo -S -p '' -v" if sudo_password else "sudo -n -v"
        script = (
            f"set -e; {sudo_validate}; "
            "sudo -n systemctl stop motion_master.service; "
            "test \"$(systemctl is-active motion_master.service)\" = inactive; "
            "test \"$(systemctl is-active robot_server.service)\" = active; "
            "echo EXCLUSIVE_CONTROL_READY"
        )
        code, output = self._run(
            script,
            timeout=25,
            stdin_text=(sudo_password + "\n") if sudo_password else "",
        )
        if code != 0:
            raise RobotError("无法切换为单一控制源，已拒绝继续动作：" + output)
        with self._lock:
            self._exclusive_control = True
        self._exclusive_ready.set()
        self._append_log(f"[保护] {output}；{motion_seconds:g} 秒后自动停止")
        threading.Thread(
            target=self._motion_watchdog,
            args=(remote_dir, sudo_password, motion_seconds),
            daemon=True,
        ).start()

    def _motion_watchdog(
        self,
        remote_dir: str,
        sudo_password: str,
        motion_seconds: float,
    ) -> None:
        if self._stop_requested.wait(motion_seconds):
            return
        self._append_log(f"[保护] 已达到 {motion_seconds:g} 秒运行上限，自动停止")
        try:
            self.stop(remote_dir, sudo_password)
        except Exception as exc:
            self._append_log(f"[保护] 自动停止失败: {exc}")

    def _read_run_output(
        self,
        channel: paramiko.Channel,
        remote_dir: str,
        sudo_password: str,
        motion_seconds: float,
    ) -> None:
        stdout_pending = b""
        stderr_pending = b""
        marker_handled = False

        def consume(data: bytes, pending: bytes, prefix: str = "") -> bytes:
            nonlocal marker_handled
            merged = pending + data
            lines = merged.split(b"\n")
            for raw in lines[:-1]:
                line = raw.decode("utf-8", errors="replace").rstrip("\r")
                self._append_log(prefix + line)
                if not prefix and not marker_handled and _is_motion_start_marker(line):
                    marker_handled = True
                    try:
                        self._enter_exclusive_control(
                            remote_dir, sudo_password, motion_seconds
                        )
                    except Exception as exc:
                        self._append_log(f"[保护] {exc}")
                        self.stop(remote_dir, sudo_password)
            return lines[-1]

        try:
            while True:
                if channel.recv_ready():
                    stdout_pending = consume(channel.recv(65536), stdout_pending)
                if channel.recv_stderr_ready():
                    stderr_pending = consume(channel.recv_stderr(65536), stderr_pending, "[stderr] ")
                if channel.exit_status_ready() and not channel.recv_ready() and not channel.recv_stderr_ready():
                    break
                time.sleep(0.04)
            if stdout_pending:
                self._append_log(stdout_pending.decode("utf-8", errors="replace"))
            if stderr_pending:
                self._append_log("[stderr] " + stderr_pending.decode("utf-8", errors="replace"))
            code = channel.recv_exit_status()
            self._append_log(f"[运行] 测试程序已退出，exit={code}")
        except Exception as exc:
            code = -1
            self._append_log(f"[运行] 日志通道中断: {exc}")
        finally:
            self._stop_requested.set()
            channel.close()
            restore_needed = False
            with self._lock:
                if self._run_channel is channel:
                    self._run_channel = None
                self._run_exit_code = code
                restore_needed = self._exclusive_control
            if restore_needed:
                try:
                    self.restore_services(sudo_password)
                    self._append_log("[保护] 测试结束后已自动恢复机器人系统服务")
                except Exception as exc:
                    self._append_log(f"[保护] 自动恢复服务失败: {exc}")
            with self._lock:
                self._running = False
                self._exclusive_control = False
            self._exclusive_ready.clear()

    def stop(self, remote_dir: str, sudo_password: str) -> str:
        remote_dir = _remote_dir(remote_dir)
        with self._lock:
            daemon_channel = self._sdk_daemon_channel
        if daemon_channel is not None and not daemon_channel.exit_status_ready():
            daemon_channel.sendall((json.dumps({"action": "stop"}) + "\n").encode("utf-8"))
            deadline = time.monotonic() + 3.0
            while self.running and time.monotonic() < deadline:
                time.sleep(0.03)
            result = "停止命令已发送给常驻控制器"
            self._append_log(f"[停止] {result}")
            return result
        sudo_validate = "sudo -S -p '' -v" if sudo_password else "sudo -n -v"
        script = (
            f"set -e; {sudo_validate}; "
            "pids=$(pgrep -x swing_leg_run 2>/dev/null || true); "
            "sdk_pids=$(pgrep -f '^python3 -u .*/cd1_joint_motion_test.txt ' 2>/dev/null || true); "
            "direct_pids=$(pgrep -f '[c]d1_cycle_controller --cycle' 2>/dev/null || true); "
            "sniff_pids=$(pgrep -f '[c]d1_feedback_sniffer --sniff' 2>/dev/null || true); "
            "pids=\"$pids $sdk_pids $direct_pids $sniff_pids\"; "
            "if test -n \"$pids\"; then "
            "for pid in $pids; do sudo -n kill -INT \"$pid\" 2>/dev/null || true; done; "
            "i=0; while { test -n \"$(pgrep -x swing_leg_run 2>/dev/null)\" || "
            "test -n \"$(pgrep -f '^python3 -u .*/cd1_joint_motion_test.txt ' 2>/dev/null)\" || "
            "test -n \"$(pgrep -f '[c]d1_cycle_controller --cycle' 2>/dev/null)\" || "
            "test -n \"$(pgrep -f '[c]d1_feedback_sniffer --sniff' 2>/dev/null)\"; } "
            "&& test $i -lt 30; do "
            "sleep 0.1; i=$((i+1)); done; "
            "for pid in $(pgrep -x swing_leg_run 2>/dev/null || true); do "
            "sudo -n kill -TERM \"$pid\" 2>/dev/null || true; done; sleep 0.5; "
            "for pid in $(pgrep -f '^python3 -u .*/cd1_joint_motion_test.txt ' 2>/dev/null || true); do "
            "sudo -n kill -TERM \"$pid\" 2>/dev/null || true; done; "
            "for pid in $(pgrep -f '[c]d1_cycle_controller --cycle' 2>/dev/null || true); do "
            "sudo -n kill -TERM \"$pid\" 2>/dev/null || true; done; "
            "for pid in $(pgrep -f '[c]d1_feedback_sniffer --sniff' 2>/dev/null || true); do "
            "sudo -n kill -TERM \"$pid\" 2>/dev/null || true; done; "
            "test -z \"$(pgrep -x swing_leg_run 2>/dev/null)\"; "
            "test -z \"$(pgrep -f '^python3 -u .*/cd1_joint_motion_test.txt ' 2>/dev/null)\"; "
            "test -z \"$(pgrep -f '[c]d1_cycle_controller --cycle' 2>/dev/null)\"; "
            "test -z \"$(pgrep -f '[c]d1_feedback_sniffer --sniff' 2>/dev/null)\"; "
            "echo '测试进程已停止'; else echo '进程已不在运行'; fi; "
            f"sudo -n rm -f -- {shlex.quote(remote_dir + '/.swing_leg_run.pid')} "
            f"{shlex.quote(remote_dir + '/.cd1_cycle_controller.pid')}"
        )
        self._stop_requested.set()
        code, output = self._run(
            script,
            timeout=20,
            stdin_text=(sudo_password + "\n") if sudo_password else "",
        )
        if code not in (0,):
            raise RobotError(output or "停止测试进程失败")
        self._append_log(f"[停止] {output}")
        return output

    def restore_services(self, sudo_password: str) -> str:
        if self.running and not self._stop_requested.is_set():
            raise RobotError("测试仍在运行，不能手动恢复控制服务")
        sudo_validate = "sudo -S -p '' -v" if sudo_password else "sudo -n -v"
        start_services = " ".join(
            f"sudo -n systemctl start {service};" for service in CD1_RESTORE_SERVICES
        )
        service_names = " ".join(CD1_RESTORE_SERVICES)
        script = (
            f"set -e; {sudo_validate}; "
            f"{start_services} "
            "i=0; while test -z \"$(pgrep -x motion_master 2>/dev/null)\" && test $i -lt 25; do "
            "sleep 1; i=$((i+1)); done; "
            "test -n \"$(pgrep -x motion_master 2>/dev/null)\"; "
            f"systemctl is-active {service_names}"
        )
        code, output = self._run(script, timeout=35, stdin_text=(sudo_password + "\n") if sudo_password else "")
        if code != 0:
            raise RobotError(output or "恢复机器人服务失败")
        self._append_log(f"[恢复] {output}")
        return output
