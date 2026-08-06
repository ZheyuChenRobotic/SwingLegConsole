from __future__ import annotations

import re
import socket
import subprocess
import time
from dataclasses import dataclass
from typing import Iterable


CD1_29_PROFILE = "CD1_AOS-29-5G"
CD1_WIFI_INTERFACE = "WLAN 2"


@dataclass(frozen=True)
class NetworkRecoveryResult:
    action: str
    message: str
    connected_host: str = ""

    @property
    def switched(self) -> bool:
        return self.action == "switched"


def _tcp_reachable(host: str, port: int, timeout: float = 0.8) -> bool:
    try:
        with socket.create_connection((host, port), timeout=timeout):
            return True
    except OSError:
        return False


def _run_netsh(arguments: list[str], timeout: float = 10.0) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        ["netsh", "wlan", *arguments],
        capture_output=True,
        text=True,
        errors="replace",
        timeout=timeout,
        creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
        check=False,
    )


def _ssid_is_visible(network_output: str, ssid: str) -> bool:
    pattern = re.compile(
        r"^\s*SSID\s+\d+\s*:\s*" + re.escape(ssid) + r"\s*$",
        re.MULTILINE,
    )
    return pattern.search(network_output) is not None


def recover_cd1_29_if_unreachable(
    hosts: Iterable[str],
    *,
    port: int = 22,
    profile: str = CD1_29_PROFILE,
    interface: str = CD1_WIFI_INTERFACE,
    wait_seconds: float = 15.0,
) -> NetworkRecoveryResult:
    """Switch the PC to the saved CD1-29 WLAN only after conservative checks.

    This function changes only the PC's active WLAN profile. It never runs a
    command on the robot. The current WLAN is kept whenever either CD1 endpoint
    is already reachable.
    """
    candidates = tuple(dict.fromkeys(host.strip() for host in hosts if host.strip()))
    for host in candidates:
        if _tcp_reachable(host, int(port)):
            return NetworkRecoveryResult(
                "unchanged",
                f"当前网络可连接 {host}:{int(port)}，未切换 Wi-Fi",
                host,
            )
    if not candidates:
        return NetworkRecoveryResult("failed", "没有可检测的 CD1 地址")

    try:
        profiles = _run_netsh(
            ["show", "profiles", f"interface={interface}"],
        )
        if profiles.returncode != 0 or profile not in profiles.stdout:
            return NetworkRecoveryResult(
                "unavailable",
                f"电脑未保存 Wi-Fi 配置 {profile}，保持当前网络",
            )
        networks = _run_netsh(
            ["show", "networks", "mode=bssid", f"interface={interface}"],
        )
        if networks.returncode != 0 or not _ssid_is_visible(networks.stdout, profile):
            return NetworkRecoveryResult(
                "unavailable",
                f"{profile} 当前不可见，保持当前网络",
            )
        connected = _run_netsh(
            [
                "connect",
                f"name={profile}",
                f"ssid={profile}",
                f"interface={interface}",
            ],
        )
        if connected.returncode != 0:
            detail = " ".join((connected.stdout + " " + connected.stderr).split())[-240:]
            return NetworkRecoveryResult(
                "failed",
                f"切换 {profile} 失败" + (f"：{detail}" if detail else ""),
            )
    except (OSError, subprocess.SubprocessError) as exc:
        return NetworkRecoveryResult("failed", f"检查/切换 {profile} 失败：{exc}")

    deadline = time.monotonic() + max(1.0, float(wait_seconds))
    while time.monotonic() < deadline:
        for host in candidates:
            if _tcp_reachable(host, int(port)):
                return NetworkRecoveryResult(
                    "switched",
                    f"已自动连接 {profile}，{host}:{int(port)} 可用",
                    host,
                )
        time.sleep(0.5)
    return NetworkRecoveryResult(
        "failed",
        f"已请求连接 {profile}，但 {wait_seconds:g} 秒内 CD1 SSH 仍不可达",
    )
