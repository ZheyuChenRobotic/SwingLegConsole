from __future__ import annotations

import json
import os
import re
import shlex
import socket
import subprocess
from dataclasses import asdict, dataclass, field
from datetime import datetime, timezone
from ipaddress import IPv4Address, ip_address
from pathlib import Path
from typing import Any, Callable, Iterable, Mapping

from controller.vendor_runtime_audit import (
    PROCESS_SIDE_EFFECT_HAZARD,
    UNKNOWN as RUNTIME_AUDIT_UNKNOWN,
    audit_vendor_runtime,
)


PROFILE_SCHEMA_VERSION = 2
FACTORY_ECAN_ROUTE = "factory_ecan_isolator"
FACTORY_SNIFFER_HANDOFF_ROUTE = "factory_ecan_isolator_sniffer_handoff"
STREAMED_WRITER_SHARED_LISTENER_ROUTE = "streamed_writer_direct_shared_listener"
STREAMED_WRITER_BYPASS_GAIN_ROUTE = (
    "streamed_writer_direct_shared_listener_bypass_vendor_gain_gate"
)
GLOBAL_SDK_ROUTE = "official_global_sdk"
VENDOR_NAVCMD_ROUTE = "vendor_motion_layer_navcmd"
VENDOR_STEER_STATE0_ROUTE = "vendor_motion_layer_steer_state0"
VENDOR_CART_STATE16_ROUTE = "vendor_cart_motion_state16"
NO_MOTION_ROUTE = "none"

FACTORY_SINGLE_RUN_OPERATION = "factory_single_run"
FATIGUE_RUNTIME_OPERATION = "fatigue_runtime"
LIMIT_EXPLORATION_OPERATION = "limit_exploration"
WHEEL_LOW_SPEED_OPERATION = "wheel_low_speed"

SUPPORTED = "supported"
BLOCKED = "blocked"
UNSUPPORTED_ISOLATED = "unsupported_for_isolated_joint"
FAILED_NO_EFFECTIVE_MOTION = "failed_no_effective_motion"
FAILED_FEEDBACK_LOST_BEFORE_MOTION = "failed_feedback_lost_before_motion"
FAILED_FEEDBACK_LOST_AFTER_MOTION = "failed_feedback_lost_after_motion"
FAILED_UNSAFE_NONISOLATED_MOTION = "failed_unsafe_nonisolated_motion"
PHYSICAL_LINK_CONFIRMED_BELOW_ACCEPTANCE = "physical_link_confirmed_below_acceptance"
UNVERIFIED = "unverified"

CD1_EXISTING_FACTORY_HASHES = {
    "swing_leg_run": "53387918e6d32255f01239f9477fd98230cc6153c561f3cc79acb2079f64529d",
    # The project configuration uses kp=80 and kd=4.  The single/multi-joint
    # adapter is allowed only when this exact INI is live.
    "swing_leg_run.ini": "3f57d156813574c15f7792fc49a60ec88e139902d51111ccdc7bc838442fe3a6",
    "libcd1_factory_joint_isolator.so": (
        "751098a3f370fbc74788ca705ad0b1d44727b3371a250fe258c4550c4c322bed"
    ),
    "cd1_feedback_sniffer": (
        "149a99fa0ea1c7560aebc65ae821f6d7d99e1c9cbacb0d0b5bd6db12a12366b2"
    ),
}
# Exact S10-26 legacy bundle observed on 2026-08-03.  A bounded run with
# CD1_DRY_RUN=1 proved that the preload suppresses outbound ECAN, but starting
# the vendor process still made the 106 /JOINTS_DATA_10HZ feedback go 0/16 and
# caused a transient 103 Critical state.  This is negative evidence, not a
# candidate allow-list: preserve it so a future hash update cannot accidentally
# turn this known-disruptive bundle into an auto-selected factory route.
S10_26_LEGACY_DRY_RUN_UNSAFE_HASHES = {
    "swing_leg_run": "53387918e6d32255f01239f9477fd98230cc6153c561f3cc79acb2079f64529d",
    "swing_leg_run.ini": "369432a67e02e13663b3ac20f66d1bc5deda5fcbb2709c8e2fb2655319166c86",
    "libcd1_factory_joint_isolator.so": (
        "8514f1bad818a10fe4c07b512a03f8577cccabe3d0d2ac66137814726a7e4b17"
    ),
    "cd1_feedback_sniffer": (
        "7aef46f8575b4892bd4cb2a4527e2478ca94f4a1e754143fc31f4a3e9060cb5b"
    ),
}
# Same exact 2026-08-03 bundle, separately recorded after a no-argument,
# no-preload default-INI feasibility run.  It reached the vendor test-start
# banner, then produced an rl_deploy stop failure and a transient 103 Critical
# state.  It recovered after exit, but must not be retried or used to unlock
# the entire device class.
S10_26_NOARG_VENDOR_DEFAULT_CONFIG_UNSAFE_HASHES = {
    **S10_26_LEGACY_DRY_RUN_UNSAFE_HASHES,
}
REQUIRED_ISOLATOR_CAPABILITIES = (
    "CD1_REQUIRE_EXCLUSIVE_GATE",
    "ISOLATOR_FEEDBACK_STREAM_ACTIVE",
    "TORQUE_LIMIT_CONTACT",
)
REFERENCE_RUNTIME_ISOLATOR_CAPABILITIES = (
    "CD1_LIMIT_ACCELERATION",
    "LIMIT_BACKOFF_CONFIRMED",
    "WHEEL_GROUP_FEEDBACK_LOST",
    "WHEEL_GROUP_RELEASE_CONFIRMED",
    "WHEEL_SCHEDULED_REVERSE_CONFIRMED",
    "OBSTACLE_REVERSE",
    "OBSTACLE_BACKOFF_CONFIRMED",
    "TEST_ENVIRONMENT_ACCEPTED",
    "CD1_HOLD_UNSELECTED_JOINTS",
    "UNSELECTED_HOLD_REFERENCE_READY",
    "UNSELECTED_HOLD_GUARD_TRIP",
    "backoff_target=",
    "stage=go_marker_metadata",
    "ISOLATOR_FEEDBACK_SHARED_READY",
    "REFERENCE_NORMAL_COMPLETION_SIGNAL",
    "EXCLUSIVE_HANDSHAKE_REPLAY_ABORT",
    "WHEEL_POSITION_FEEDBACK_DISCONTINUITY",
    "actual_travel_from_center=",
    "mapped_actual=",
    "CONTROL60_ALWAYS_ACTIVE",
    "COMMAND_FRAME_CHECKSUM_FAIL_CLOSED",
    "REFERENCE_SAFETY_INTERRUPT",
)
KNOWN_ISOLATOR_CAPABILITIES = tuple(
    dict.fromkeys(
        REQUIRED_ISOLATOR_CAPABILITIES
        + REFERENCE_RUNTIME_ISOLATOR_CAPABILITIES
    )
)
SHARE_AUDIENCES = ("root", "wheel", "multi_joint")

_IPV4_RE = re.compile(r"^\d{1,3}(?:\.\d{1,3}){3}$")


@dataclass(frozen=True)
class PcNetworkInterface:
    name: str
    description: str = ""
    ssid: str = ""
    ipv4: tuple[str, ...] = ()
    gateways: tuple[str, ...] = ()


@dataclass(frozen=True)
class PcNetworkProfile:
    state: str
    selected_interface: str = ""
    selected_ssid: str = ""
    local_ipv4: str = ""
    wifi_entry_host: str = ""
    identity_candidates: tuple[str, ...] = ()
    companion_candidates: tuple[str, ...] = ()
    interfaces: tuple[PcNetworkInterface, ...] = ()
    detail: str = ""


@dataclass(frozen=True)
class NodeEvidence:
    host: str
    role: str
    reachable: bool = False
    authenticated: bool = False
    fingerprint: str = ""
    hostname: str = ""
    addresses: tuple[str, ...] = ()
    services: dict[str, str] = field(default_factory=dict)
    cpu_idle_percent: float | None = None
    memory_available_mb: int | None = None
    ecan_link: str = "unknown"
    ecan_rx_delta: int | None = None
    ros2_available: bool = False
    sdk_mode_service: bool = False
    joints_command_topic: bool = False
    feedback_topic: bool = False
    feedback_topic_name: str = ""
    feedback_joint_count: int | None = None
    feedback_status_ok_count: int | None = None
    feedback_rate_hz: float | None = None
    feedback_interval_seconds: float | None = None
    conflicts: tuple[str, ...] = ()
    health_alerts: tuple[str, ...] = ()
    file_hashes: dict[str, str] = field(default_factory=dict)
    capabilities: tuple[str, ...] = ()
    runtime_service_controls: tuple[str, ...] = ()
    runtime_ecan_api_markers: tuple[str, ...] = ()
    runtime_dynamic_libraries: tuple[str, ...] = ()
    runtime_config_fields: tuple[str, ...] = ()
    runtime_audit_risk: str = RUNTIME_AUDIT_UNKNOWN
    errors: tuple[str, ...] = ()


@dataclass(frozen=True)
class RouteAssessment:
    route: str
    status: str
    reason: str
    control_host: str = ""
    feedback_host: str = ""
    verified_operations: tuple[str, ...] = ()


@dataclass(frozen=True)
class CompatibilityConclusion:
    subject: str
    status: str
    detail: str
    audiences: tuple[str, ...] = SHARE_AUDIENCES


@dataclass(frozen=True)
class CompatibilityProfile:
    schema_version: int
    generated_at: str
    device_class: str
    model_evidence: str
    topology: str
    pc_network: PcNetworkProfile
    wifi_entry_host: str
    identity_host: str
    identity_canonical_host: str
    companion_host: str
    feedback_state: str
    sleep_state: str
    identity: NodeEvidence
    companion: NodeEvidence
    factory_hashes_match: bool
    factory_capabilities_match: bool
    factory_model_verified: bool
    routes: tuple[RouteAssessment, ...]
    selected_motion_route: str
    motion_allowed: bool
    block_reason: str
    shared_motion_lock_state: str
    residual_sender_state: str
    conclusions: tuple[CompatibilityConclusion, ...]

    def route(self, name: str) -> RouteAssessment | None:
        return next((item for item in self.routes if item.route == name), None)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def _unique(values: Iterable[str]) -> tuple[str, ...]:
    return tuple(dict.fromkeys(value.strip() for value in values if value.strip()))


def _safe_ipv4(value: str) -> str:
    value = str(value or "").strip()
    try:
        parsed = ip_address(value)
    except ValueError:
        return ""
    return str(parsed) if isinstance(parsed, IPv4Address) else ""


def _derive_cd1_candidates(local_ipv4: str, gateways: Iterable[str]) -> tuple[
    tuple[str, ...], tuple[str, ...], str
]:
    gateway_list = _unique(_safe_ipv4(item) for item in gateways)
    identity: list[str] = []
    companion: list[str] = []
    entry = ""
    local = _safe_ipv4(local_ipv4)
    if local:
        octets = local.split(".")
        if octets[:3] == ["10", "21", "41"]:
            same_subnet_gateway = next(
                (item for item in gateway_list if item.startswith("10.21.41.")),
                "10.21.41.1",
            )
            entry = same_subnet_gateway
            identity.extend((same_subnet_gateway, "10.21.33.103"))
            companion.append("10.21.33.106")
        elif octets[:3] == ["10", "21", "33"]:
            entry = next(
                (item for item in gateway_list if item.startswith("10.21.33.")),
                "10.21.33.103",
            )
            identity.extend(("10.21.33.103", entry))
            companion.append("10.21.33.106")
    if not entry:
        entry = next((item for item in gateway_list if item.startswith("10.21.")), "")
    if entry:
        identity.append(entry)
    return _unique(identity), _unique(companion), entry


def parse_pc_network_json(payload: str) -> PcNetworkProfile:
    try:
        raw = json.loads(payload or "[]")
    except json.JSONDecodeError as exc:
        return PcNetworkProfile("unverified", detail=f"电脑网卡信息不是有效 JSON：{exc}")
    rows = raw if isinstance(raw, list) else [raw]
    interfaces: list[PcNetworkInterface] = []
    for row in rows:
        if not isinstance(row, Mapping):
            continue

        def strings(value: Any) -> tuple[str, ...]:
            if value is None:
                return ()
            values = value if isinstance(value, list) else [value]
            return _unique(str(item) for item in values if item is not None)

        ipv4 = tuple(
            value
            for value in (_safe_ipv4(item) for item in strings(row.get("IPv4Address")))
            if value
        )
        if not ipv4:
            continue
        interfaces.append(
            PcNetworkInterface(
                name=str(row.get("InterfaceAlias") or "").strip(),
                description=str(row.get("InterfaceDescription") or "").strip(),
                ssid=str(row.get("SSID") or "").strip(),
                ipv4=ipv4,
                gateways=tuple(
                    value
                    for value in (
                        _safe_ipv4(item) for item in strings(row.get("IPv4DefaultGateway"))
                    )
                    if value
                ),
            )
        )
    if not interfaces:
        return PcNetworkProfile("unverified", detail="没有检测到已启用的 IPv4 网卡")

    def priority(item: PcNetworkInterface) -> tuple[int, int, str]:
        label = (item.name + " " + item.description).lower()
        wifi = any(token in label for token in ("wlan", "wi-fi", "wifi", "wireless", "无线"))
        cd1 = any(address.startswith("10.21.") for address in item.ipv4)
        direct_41 = any(address.startswith("10.21.41.") for address in item.ipv4)
        return (int(direct_41), int(cd1) + int(wifi), item.name)

    selected = max(interfaces, key=priority)
    local_ipv4 = next(
        (address for address in selected.ipv4 if address.startswith("10.21.")),
        selected.ipv4[0],
    )
    identity, companion, entry = _derive_cd1_candidates(
        local_ipv4, selected.gateways
    )
    state = "detected" if entry or identity else "unverified"
    detail = (
        f"{selected.name or selected.description}"
        + (f" [{selected.ssid}]" if selected.ssid else "")
        + f": {local_ipv4}"
        + (f" -> {entry}" if entry else "")
    )
    return PcNetworkProfile(
        state=state,
        selected_interface=selected.name,
        selected_ssid=selected.ssid,
        local_ipv4=local_ipv4,
        wifi_entry_host=entry,
        identity_candidates=identity,
        companion_candidates=companion,
        interfaces=tuple(interfaces),
        detail=detail,
    )


def parse_windows_network_text(
    ipconfig_output: str,
    route_output: str,
    wlan_output: str = "",
) -> PcNetworkProfile:
    """Parse fast built-in Windows network commands without CIM/WMI."""
    route_gateways: dict[str, list[str]] = {}
    for line in route_output.splitlines():
        match = re.match(
            r"^\s*0\.0\.0\.0\s+0\.0\.0\.0\s+"
            r"(\d{1,3}(?:\.\d{1,3}){3})\s+"
            r"(\d{1,3}(?:\.\d{1,3}){3})\s+\d+\s*$",
            line,
        )
        if match:
            gateway, local = match.groups()
            route_gateways.setdefault(local, []).append(gateway)

    adapter_by_ip: dict[str, str] = {}
    current_adapter = ""
    for line in ipconfig_output.splitlines():
        heading = re.match(r"^\S.*?\badapter\s+(.+):\s*$", line, re.IGNORECASE)
        if heading:
            current_adapter = heading.group(1).strip()
            continue
        match = re.search(
            r"\bIPv4[^:]*:\s*(\d{1,3}(?:\.\d{1,3}){3})",
            line,
            re.IGNORECASE,
        )
        if match:
            adapter_by_ip[match.group(1)] = current_adapter

    ssid_by_adapter: dict[str, str] = {}
    ssids: list[str] = []
    current_wlan = ""
    for line in wlan_output.splitlines():
        name = re.match(r"^\s*(?:Name|名称)\s*:\s*(.+?)\s*$", line, re.IGNORECASE)
        if name:
            current_wlan = name.group(1).strip()
            continue
        ssid = re.match(r"^\s*SSID\s*:\s*(.+?)\s*$", line, re.IGNORECASE)
        if ssid and current_wlan:
            value = ssid.group(1).strip()
            ssid_by_adapter[current_wlan] = value
            ssids.append(value)
        elif ssid:
            ssids.append(ssid.group(1).strip())
    cd1_ssid = next(
        (
            value
            for value in ssids
            if "S10" in value.upper() or "CD1" in value.upper()
        ),
        "",
    )

    locals_found = _unique(
        tuple(route_gateways)
        + tuple(adapter_by_ip)
    )
    rows = [
        {
            "InterfaceAlias": adapter_by_ip.get(local) or f"route:{local}",
            "InterfaceDescription": "",
            "SSID": (
                ssid_by_adapter.get(adapter_by_ip.get(local, ""), "")
                or (cd1_ssid if local.startswith("10.21.") else "")
            ),
            "IPv4Address": [local],
            "IPv4DefaultGateway": route_gateways.get(local, ()),
        }
        for local in locals_found
        if _safe_ipv4(local)
    ]
    if not rows:
        return PcNetworkProfile(
            "unverified",
            detail="ipconfig/route未返回可解析的IPv4接口",
        )
    return parse_pc_network_json(json.dumps(rows))


def discover_pc_network() -> PcNetworkProfile:
    """Inspect Windows adapter state without connecting or changing Wi-Fi."""
    try:
        ipconfig = subprocess.run(
            ["ipconfig"],
            capture_output=True,
            text=True,
            errors="replace",
            timeout=4,
            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
            check=False,
        )
        routes = subprocess.run(
            ["route", "print", "-4"],
            capture_output=True,
            text=True,
            errors="replace",
            timeout=4,
            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
            check=False,
        )
        wlan = subprocess.run(
            ["netsh", "wlan", "show", "interfaces"],
            capture_output=True,
            text=True,
            errors="replace",
            timeout=4,
            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
            check=False,
        )
    except (OSError, subprocess.SubprocessError) as exc:
        return PcNetworkProfile("unverified", detail=f"电脑网卡只读检测失败：{exc}")
    if ipconfig.returncode != 0 or routes.returncode != 0:
        detail = " ".join(
            (ipconfig.stderr + " " + routes.stderr).split()
        )[-300:]
        return PcNetworkProfile(
            "unverified",
            detail="电脑网卡只读检测失败" + (f"：{detail}" if detail else ""),
        )
    return parse_windows_network_text(
        ipconfig.stdout,
        routes.stdout,
        wlan.stdout if wlan.returncode == 0 else "",
    )


def tcp_reachable(host: str, port: int = 22, timeout: float = 0.7) -> bool:
    try:
        with socket.create_connection((host, int(port)), timeout=timeout):
            return True
    except OSError:
        return False


def choose_identity_endpoint(
    explicit_host: str,
    pc_network: PcNetworkProfile,
    *,
    port: int = 22,
    reachable: Callable[[str, int], bool] = tcp_reachable,
) -> tuple[str, tuple[str, ...]]:
    """Choose the PC-reachable identity/ECAN endpoint without changing networks."""
    explicit = explicit_host.strip()
    candidates: list[str] = []
    if pc_network.local_ipv4.startswith("10.21.41.") and pc_network.wifi_entry_host:
        candidates.append(pc_network.wifi_entry_host)
    if _IPV4_RE.fullmatch(explicit) and explicit.endswith(".106"):
        candidates.append(explicit.rsplit(".", 1)[0] + ".103")
    elif explicit:
        candidates.append(explicit)
    candidates.extend(pc_network.identity_candidates)
    ordered = _unique(candidates)
    for host in ordered:
        if reachable(host, int(port)):
            return host, ordered
    return (ordered[0] if ordered else explicit), ordered


def canonical_identity_host(host: str) -> str:
    value = host.strip()
    if value.startswith("10.21.41."):
        return "10.21.33.103"
    if _IPV4_RE.fullmatch(value) and value.endswith(".106"):
        return value.rsplit(".", 1)[0] + ".103"
    return value


def companion_host_for(identity_endpoint: str, pc_network: PcNetworkProfile) -> str:
    if pc_network.companion_candidates:
        return pc_network.companion_candidates[0]
    canonical = canonical_identity_host(identity_endpoint)
    if _IPV4_RE.fullmatch(canonical) and canonical.endswith(".103"):
        return canonical.rsplit(".", 1)[0] + ".106"
    return ""


def identity_probe_script(remote_dir: str) -> str:
    """Return a read-only identity/ECAN/factory-capability probe."""
    directory = shlex.quote(remote_dir.rstrip("/"))
    files = " ".join(shlex.quote(name) for name in CD1_EXISTING_FACTORY_HASHES)
    capability_checks = " ".join(
        "strings libcd1_factory_joint_isolator.so 2>/dev/null "
        f"| grep -q {shlex.quote(marker)} "
        f"&& printf 'CAPABILITY\\t%s\\n' {shlex.quote(marker)} || true;"
        for marker in KNOWN_ISOLATOR_CAPABILITIES
    )
    runtime_audit_checks = (
        "strings swing_leg_run 2>/dev/null | "
        "grep -E '(^|sudo[[:space:]]+)systemctl[[:space:]]+"
        "(start|stop|restart|reload|try-restart|kill|disable|enable)"
        "[[:space:]]+[A-Za-z0-9_.@-]+\\.service' | "
        "sort -u | head -16 | while IFS= read -r marker; do "
        "printf 'RUNTIME_SERVICE_CONTROL\\t%s\\n' \"$marker\"; done; "
        "readelf -d swing_leg_run 2>/dev/null | "
        "awk '/Shared library:/{gsub(/[\\[\\]]/, \"\", $NF); print $NF}' | "
        "sort -u | head -32 | while IFS= read -r library; do "
        "printf 'RUNTIME_DYNAMIC_LIBRARY\\t%s\\n' \"$library\"; done; "
        "ecan_lib=$(ldd ./swing_leg_run 2>/dev/null | "
        "awk '/libecanmaster\\.so/{print $3; exit}'); "
        "if test -n \"$ecan_lib\" && test -r \"$ecan_lib\"; then "
        "strings \"$ecan_lib\" 2>/dev/null | "
        "grep -E 'SetJointsCMD|GetJointsRawData|SoftStopNotice|MotorEnable|OperationModeChange' | "
        "sort -u | head -32 | while IFS= read -r marker; do "
        "printf 'RUNTIME_ECAN_API\\t%s\\n' \"$marker\"; done; fi; "
        "awk -F= '/^[A-Za-z][A-Za-z0-9_.-]*=/{print $1}' swing_leg_run.ini "
        "2>/dev/null | sort -u | head -32 | while IFS= read -r field; do "
        "printf 'RUNTIME_CONFIG_FIELD\\t%s\\n' \"$field\"; done;"
    )
    return (
        "set +e; "
        "printf 'PROBE_VERSION\\t1\\n'; "
        "printf 'HOSTNAME\\t'; hostname 2>/dev/null || true; "
        "printf 'ADDRESSES\\t'; hostname -I 2>/dev/null || true; "
        "printf 'SERVICE\\tmotion_master.service\\t'; "
        "systemctl is-active motion_master.service 2>/dev/null || printf 'unknown\\n'; "
        "printf 'SERVICE\\trobot_server.service\\t'; "
        "systemctl is-active robot_server.service 2>/dev/null || printf 'unknown\\n'; "
        "cpu_idle=$(vmstat 1 2 2>/dev/null | tail -1 | awk '{print $15}'); "
        "printf 'CPU_IDLE_PERCENT\\t%s\\n' \"${cpu_idle:-unknown}\"; "
        "available=$(awk '/MemAvailable:/{print int($2/1024)}' "
        "/proc/meminfo 2>/dev/null); "
        "printf 'MEMORY_AVAILABLE_MB\\t%s\\n' \"${available:-unknown}\"; "
        "link=$(ip -brief link show eth1 2>/dev/null || true); "
        "case \"$link\" in *LOWER_UP*) ecan=lower_up;; *UP*) ecan=up;; "
        "*) ecan=unavailable;; esac; printf 'ECAN_LINK\\t%s\\n' \"$ecan\"; "
        "before=$(cat /sys/class/net/eth1/statistics/rx_packets 2>/dev/null || true); "
        "sleep 0.25; "
        "after=$(cat /sys/class/net/eth1/statistics/rx_packets 2>/dev/null || true); "
        "case \"$before:$after\" in *[!0-9:]*) delta=-1;; "
        "*) delta=$((after-before));; esac; printf 'ECAN_RX_DELTA\\t%s\\n' \"$delta\"; "
        "recent=$(journalctl -b -u motion_master.service "
        "-u robot_server.service --since '-20 min' --no-pager "
        "2>/dev/null || true); "
        "last_critical=$(printf '%s\\n' \"$recent\" | "
        "grep -Ea 'Critical errors detected|All critical errors resolved' "
        "| tail -1 || true); "
        "case \"$last_critical\" in *'Critical errors detected'*) "
        "printf 'ALERT\\tcore_critical_unresolved\\n';; esac; "
        "timeout_count=$(printf '%s\\n' \"$recent\" | "
        "grep -c 'Timeout occurred, no signal received' || true); "
        "if test \"$timeout_count\" -gt 0; then "
        "printf 'ALERT\\tjoint_feedback_timeout_count=%s\\n' "
        "\"$timeout_count\"; fi; "
        "conflicts=$(ps -eo comm=,args= 2>/dev/null | awk '"
        "$1 == \"swing_leg_run\" || $1 == \"AutoSetHome2\" || "
        "$1 ~ /^cd1_(cycle|direct)_controller$/ || "
        "($1 == \"ros2\" && $0 ~ /topic pub/ && $0 ~ /\\/JOINTS_CMD/) || "
        "($1 == \"python3\" && $0 ~ /cd1_joint_motion_test|"
        "four_wheel_memory_controller|live_.*sdk/) {print}' || true); "
        "if test -n \"$conflicts\"; then printf 'CONFLICT\\t%s\\n' "
        "\"$(printf '%s' \"$conflicts\" | tr '\\n\\t' '  ' | cut -c1-600)\"; fi; "
        f"if cd -- {directory} 2>/dev/null; then "
        f"for file in {files}; do "
        "if test -r \"$file\"; then "
        "printf 'HASH\\t%s\\t%s\\n' \"$file\" "
        "\"$(sha256sum \"$file\" 2>/dev/null | awk '{print $1}')\"; "
        "else printf 'HASH\\t%s\\tmissing\\n' \"$file\"; fi; done; "
        f"{capability_checks} "
        f"{runtime_audit_checks} "
        "else printf 'ERROR\\tremote_dir_unreadable\\n'; fi; "
        "printf 'PROBE_END\\tidentity\\n'"
    )


def companion_probe_script() -> str:
    """Return a ROS graph/subscription probe with no publisher or service call."""
    ros = (
        "export ROS2CLI_DISABLE_DAEMON=1 RCUTILS_LOGGING_USE_STDOUT=1 "
        "ROS_LOG_DIR=/dev/shm; "
        "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1 || true; "
    )
    inner = (
        ros
        + "if ! command -v ros2 >/dev/null 2>&1; then "
        "printf 'ROS2_AVAILABLE\\t0\\n'; exit 0; fi; "
        "printf 'ROS2_AVAILABLE\\t1\\n'; "
        "services=$(timeout 4 ros2 service list -t 2>/dev/null || true); "
        "printf '%s\\n' \"$services\" | "
        "grep -q '^/SDK_MODE .*drdds/srv/StdSrvInt32' "
        "&& printf 'SDK_MODE_SERVICE\\t1\\n' || printf 'SDK_MODE_SERVICE\\t0\\n'; "
        "topics=$(timeout 4 ros2 topic list -t 2>/dev/null || true); "
        "printf '%s\\n' \"$topics\" | grep -q '^/JOINTS_CMD ' "
        "&& printf 'JOINTS_COMMAND_TOPIC\\t1\\n' "
        "|| printf 'JOINTS_COMMAND_TOPIC\\t0\\n'; "
        "feedback_topic=''; "
        "printf '%s\\n' \"$topics\" | grep -q '^/JOINTS_DATA_10HZ ' "
        "&& feedback_topic=/JOINTS_DATA_10HZ; "
        "if test -z \"$feedback_topic\"; then "
        "printf '%s\\n' \"$topics\" | grep -q '^/JOINTS_DATA ' "
        "&& feedback_topic=/JOINTS_DATA; fi; "
        "if test -z \"$feedback_topic\"; then "
        "printf 'FEEDBACK_TOPIC\\t0\\n'; printf 'FEEDBACK_COUNT\\t0\\n'; "
        "printf 'FEEDBACK_STATUS_OK\\t0\\n'; exit 0; fi; "
        "printf 'FEEDBACK_TOPIC\\t1\\n'; "
        "printf 'FEEDBACK_TOPIC_NAME\\t%s\\n' \"$feedback_topic\"; "
        "sample=$(timeout 5 ros2 topic echo \"$feedback_topic\" --once "
        "2>/dev/null || true); "
        "count=$(printf '%s\\n' \"$sample\" | grep -c 'status_word:' || true); "
        "ok=$(printf '%s\\n' \"$sample\" | "
        "grep -Ec 'status_word:[[:space:]]*1([[:space:]]|$)' || true); "
        "printf 'FEEDBACK_COUNT\\t%s\\n' \"$count\"; "
        "printf 'FEEDBACK_STATUS_OK\\t%s\\n' \"$ok\"; "
        "rate_output=$(timeout 8 stdbuf -oL -eL "
        "ros2 topic hz \"$feedback_topic\" "
        "--window 10 2>/dev/null || true); "
        "rate=$(printf '%s\\n' \"$rate_output\" | "
        "awk '/average rate:/{value=$3} END{print value}'); "
        "interval=$(printf '%s\\n' \"$rate_output\" | "
        "awk '/average rate:/{rate=$3} END{if(rate>0) printf \"%.6f\",1/rate}'); "
        "printf 'FEEDBACK_RATE_HZ\\t%s\\n' \"${rate:-unknown}\"; "
        "printf 'FEEDBACK_INTERVAL_SECONDS\\t%s\\n' \"${interval:-unknown}\""
    )
    return (
        "set +e; printf 'PROBE_VERSION\\t1\\n'; "
        "printf 'HOSTNAME\\t'; hostname 2>/dev/null || true; "
        "printf 'ADDRESSES\\t'; hostname -I 2>/dev/null || true; "
        "cpu_idle=$(vmstat 1 2 2>/dev/null | tail -1 | awk '{print $15}'); "
        "printf 'CPU_IDLE_PERCENT\\t%s\\n' \"${cpu_idle:-unknown}\"; "
        "available=$(awk '/MemAvailable:/{print int($2/1024)}' "
        "/proc/meminfo 2>/dev/null); "
        "printf 'MEMORY_AVAILABLE_MB\\t%s\\n' \"${available:-unknown}\"; "
        "conflicts=$(ps -eo comm=,args= 2>/dev/null | awk '"
        "$1 == \"AutoSetHome2\" || $1 == \"swing_leg_run\" || "
        "($1 == \"ros2\" && $0 ~ /topic pub/ && $0 ~ /\\/JOINTS_CMD/) || "
        "($1 == \"python3\" && $0 ~ /cd1_joint_motion_test|"
        "four_wheel_memory_controller|live_.*sdk/) {print}' || true); "
        "if test -n \"$conflicts\"; then printf 'CONFLICT\\t%s\\n' "
        "\"$(printf '%s' \"$conflicts\" | tr '\\n\\t' '  ' | cut -c1-600)\"; fi; "
        "bash -lc " + shlex.quote(inner) + "; "
        "printf 'PROBE_END\\tcompanion\\n'"
    )


def parse_node_probe(
    host: str,
    role: str,
    output: str,
    *,
    reachable: bool = True,
    authenticated: bool = True,
    fingerprint: str = "",
) -> NodeEvidence:
    values: dict[str, list[list[str]]] = {}
    for line in output.splitlines():
        parts = line.rstrip("\r").split("\t")
        if not parts or not parts[0]:
            continue
        values.setdefault(parts[0], []).append(parts[1:])

    def scalar(name: str, default: str = "") -> str:
        rows = values.get(name, ())
        return rows[-1][0].strip() if rows and rows[-1] else default

    def integer(name: str) -> int | None:
        try:
            value = int(scalar(name))
        except (TypeError, ValueError):
            return None
        return value

    def number(name: str) -> float | None:
        try:
            value = float(scalar(name))
        except (TypeError, ValueError):
            return None
        return value

    services = {
        row[0]: row[1].strip()
        for row in values.get("SERVICE", ())
        if len(row) >= 2
    }
    hashes = {
        row[0]: row[1].strip()
        for row in values.get("HASH", ())
        if len(row) >= 2
    }
    runtime_service_controls = _unique(
        " ".join(row).strip()
        for row in values.get("RUNTIME_SERVICE_CONTROL", ())
    )
    runtime_ecan_api_markers = _unique(
        " ".join(row).strip()
        for row in values.get("RUNTIME_ECAN_API", ())
    )
    runtime_dynamic_libraries = _unique(
        " ".join(row).strip()
        for row in values.get("RUNTIME_DYNAMIC_LIBRARY", ())
    )
    runtime_config_fields = _unique(
        " ".join(row).strip()
        for row in values.get("RUNTIME_CONFIG_FIELD", ())
    )
    runtime_audit = audit_vendor_runtime(
        "\n".join(
            (*runtime_service_controls, *runtime_ecan_api_markers)
        ),
        "\n".join(runtime_dynamic_libraries),
        "\n".join(f"{field}=" for field in runtime_config_fields),
    )
    addresses = _unique(
        item
        for row in values.get("ADDRESSES", ())
        for item in (" ".join(row)).split()
        if _safe_ipv4(item)
    )
    return NodeEvidence(
        host=host,
        role=role,
        reachable=reachable,
        authenticated=authenticated,
        fingerprint=fingerprint,
        hostname=scalar("HOSTNAME"),
        addresses=addresses,
        services=services,
        cpu_idle_percent=number("CPU_IDLE_PERCENT"),
        memory_available_mb=integer("MEMORY_AVAILABLE_MB"),
        ecan_link=scalar("ECAN_LINK", "unknown"),
        ecan_rx_delta=integer("ECAN_RX_DELTA"),
        ros2_available=scalar("ROS2_AVAILABLE") == "1",
        sdk_mode_service=scalar("SDK_MODE_SERVICE") == "1",
        joints_command_topic=scalar("JOINTS_COMMAND_TOPIC") == "1",
        feedback_topic=scalar("FEEDBACK_TOPIC") == "1",
        feedback_topic_name=scalar("FEEDBACK_TOPIC_NAME"),
        feedback_joint_count=integer("FEEDBACK_COUNT"),
        feedback_status_ok_count=integer("FEEDBACK_STATUS_OK"),
        feedback_rate_hz=number("FEEDBACK_RATE_HZ"),
        feedback_interval_seconds=number("FEEDBACK_INTERVAL_SECONDS"),
        conflicts=tuple(
            " ".join(row).strip()
            for row in values.get("CONFLICT", ())
            if " ".join(row).strip()
        ),
        health_alerts=tuple(
            " ".join(row).strip()
            for row in values.get("ALERT", ())
            if " ".join(row).strip()
        ),
        file_hashes=hashes,
        capabilities=tuple(
            row[0].strip()
            for row in values.get("CAPABILITY", ())
            if row and row[0].strip()
        ),
        runtime_service_controls=runtime_audit.service_control_markers,
        runtime_ecan_api_markers=runtime_audit.ecan_api_markers,
        runtime_dynamic_libraries=runtime_audit.dynamic_library_markers,
        runtime_config_fields=runtime_audit.config_fields,
        runtime_audit_risk=runtime_audit.risk_classification,
        errors=tuple(
            " ".join(row).strip()
            for row in values.get("ERROR", ())
            if " ".join(row).strip()
        ),
    )


def unavailable_node(host: str, role: str, error: str) -> NodeEvidence:
    return NodeEvidence(host=host, role=role, errors=(error,))


def _feedback_state(identity: NodeEvidence, companion: NodeEvidence) -> tuple[str, str]:
    candidates = (companion, identity)
    for node in candidates:
        count = node.feedback_joint_count
        ok = node.feedback_status_ok_count
        if count == 16 and ok == 16:
            return "healthy_16_of_16", "awake"
        if count is not None and count > 0:
            return "degraded_partial_or_bad_status", "awake_degraded"
    if any(node.feedback_topic and node.feedback_joint_count == 0 for node in candidates):
        if "core_critical_unresolved" in identity.health_alerts:
            return "silent_no_frames", "critical_error_feedback_offline"
        return "silent_no_frames", "sleeping_or_feedback_silent"
    if (
        identity.services
        and any(value != "active" for value in identity.services.values())
    ):
        return "unavailable_core_service", "sleeping_or_core_service_inactive"
    return "unverified", "unverified"


def build_compatibility_profile(
    pc_network: PcNetworkProfile,
    identity: NodeEvidence,
    companion: NodeEvidence,
    *,
    wifi_entry_host: str = "",
    now: datetime | None = None,
) -> CompatibilityProfile:
    generated_at = (now or datetime.now(timezone.utc)).astimezone().isoformat(
        timespec="seconds"
    )
    hash_match = all(
        identity.file_hashes.get(name) == digest
        for name, digest in CD1_EXISTING_FACTORY_HASHES.items()
    )
    legacy_dry_run_unsafe = all(
        identity.file_hashes.get(name) == digest
        for name, digest in S10_26_LEGACY_DRY_RUN_UNSAFE_HASHES.items()
    )
    noarg_vendor_default_config_unsafe = all(
        identity.file_hashes.get(name) == digest
        for name, digest in S10_26_NOARG_VENDOR_DEFAULT_CONFIG_UNSAFE_HASHES.items()
    )
    capabilities = set(identity.capabilities)
    capability_match = all(
        capability in capabilities for capability in REQUIRED_ISOLATOR_CAPABILITIES
    )
    reference_runtime_capability_match = all(
        capability in capabilities
        for capability in REFERENCE_RUNTIME_ISOLATOR_CAPABILITIES
    )
    runtime_process_side_effect_hazard = (
        identity.runtime_audit_risk == PROCESS_SIDE_EFFECT_HAZARD
    )
    feedback_state, sleep_state = _feedback_state(identity, companion)
    core_services_ready = all(
        identity.services.get(name) == "active"
        for name in ("motion_master.service", "robot_server.service")
    )
    identity_conflict_free = not identity.conflicts
    companion_conflict_free = not companion.conflicts
    ssid = pc_network.selected_ssid.strip()
    normalized_ssid = re.sub(r"[\s_-]+", "", ssid).upper()
    known_029 = "S10PRO029" in normalized_ssid or "CD1AOS295G" in normalized_ssid
    known_026 = (
        "S10PRO026" in normalized_ssid
        or "S1026" in normalized_ssid
        or "CD1AOS265G" in normalized_ssid
    )
    factory_model_verified = known_026
    model_evidence = f"pc_wifi_ssid={ssid or 'unverified'}"

    if known_029:
        device_class = "s10_pro_029_split_sdk_like"
    elif known_026 and hash_match and capability_match:
        device_class = "s10_26_legacy_factory_compatible"
    elif known_026 and identity.runtime_audit_risk != RUNTIME_AUDIT_UNKNOWN:
        device_class = "s10_26_variant_runtime_audit_required"
    else:
        device_class = "unknown_cd1_fail_closed"

    if companion.host and companion.host != identity.host:
        topology = "split_identity_103_companion_106"
    else:
        topology = "single_or_unverified"

    factory_failures: list[str] = []
    if not identity.authenticated:
        factory_failures.append("identity/ECAN节点未完成SSH只读核验")
    if not hash_match:
        factory_failures.append("现有厂家程序或隔离器哈希不匹配")
    if legacy_dry_run_unsafe:
        factory_failures.append(
            "S10-26 legacy factory bundle has a recorded output-blocked "
            "diagnostic failure: although CD1_DRY_RUN suppressed every ECAN "
            "outbound frame, starting swing_leg_run made 106 feedback 0/16 "
            "and caused a transient 103 Critical state; physical motion and "
            "repeat dry-run remain hard-locked"
        )
    if noarg_vendor_default_config_unsafe:
        factory_failures.append(
            "S10-26 no-argument default-INI vendor run has recorded live "
            "failure: it reached test-start output, then emitted an rl_deploy "
            "stop failure and caused transient 103 Critical; postflight "
            "recovery is not route acceptance and repeat execution is hard-locked"
        )
    if runtime_process_side_effect_hazard and not hash_match:
        factory_failures.append(
            "当前厂家运行器静态审计发现会控制主机服务："
            + ",".join(identity.runtime_service_controls)
            + "；仅禁用该运行器启动路线，不把整台CD1判为不可识别"
        )
    if not capability_match:
        factory_failures.append("隔离器能力标记不完整")
    if not factory_model_verified:
        if known_029:
            factory_failures.append(
                "S10 PRO-029尚无厂家ECAN逐槽隔离实机验证，不能因文件存在而沿用旧狗能力"
            )
        else:
            factory_failures.append("当前型号未确认具有S10-26厂家ECAN逐槽隔离能力")
    if known_029:
        factory_failures.append(
            "029腿1-J2反向pause单轴轮已证实物理链路可驱动目标槽，"
            "但实体仅小幅动作、内部range约0.722rad且18.172Nm保护反退；"
            "未选body仍有0.09~0.26rad姿态变化，pause隔离失败，"
            "不得登记为安全单关节成功或限位结果"
        )
    if not core_services_ready:
        factory_failures.append("motion_master/robot_server未同时active")
    if identity.ecan_link != "lower_up":
        factory_failures.append("identity节点eth1未确认LOWER_UP")
    if (
        identity.cpu_idle_percent is not None
        and identity.cpu_idle_percent < 25.0
    ):
        factory_failures.append(
            f"identity节点CPU idle仅{identity.cpu_idle_percent:g}%"
        )
    if (
        identity.memory_available_mb is not None
        and identity.memory_available_mb < 2048
    ):
        factory_failures.append(
            f"identity节点可用内存仅{identity.memory_available_mb}MB"
        )
    if (
        companion.cpu_idle_percent is not None
        and companion.cpu_idle_percent < 25.0
    ):
        factory_failures.append(
            f"companion节点CPU idle仅{companion.cpu_idle_percent:g}%"
        )
    if (
        companion.memory_available_mb is not None
        and companion.memory_available_mb < 2048
    ):
        factory_failures.append(
            f"companion节点可用内存仅{companion.memory_available_mb}MB"
        )
    if not identity_conflict_free or not companion_conflict_free:
        factory_failures.append("检测到现有运动发送端或冲突程序")
    if identity.health_alerts:
        factory_failures.append(
            "identity节点存在未解除健康告警：" + ",".join(identity.health_alerts)
        )
    if feedback_state != "healthy_16_of_16":
        factory_failures.append("未取得16/16且status=1的新鲜反馈")
    factory_status = BLOCKED if factory_failures else SUPPORTED
    factory_reason = (
        "；".join(factory_failures)
        if factory_failures
        else "103/入口现有swing_leg_run+LD_PRELOAD隔离器哈希和能力通过，"
        "106反馈16/16正常，且无冲突发送端"
    )
    factory_sniffer_handoff_reason = (
        "S10 PRO-029腿3-J1唯一批准的厂家单槽+sniffer handoff轮在"
        "ISOLATOR_ARMED后、运动命令开始前触发TORQUE_GUARD_FEEDBACK_LOST："
        "elapsed=0、raw sniffer age=5.150s。106 ROS反馈源持续187帧，"
        "writer交接前73帧，但raw sniffer只取得27帧后停更，根因是handoff后"
        "反馈源断流。腿3-J1 range=0.000103rad/0.006144Nm，未选body "
        "max=0.000274rad、J4 max=0.000785rad，16/16齐全且无伪动作；"
        "所有运行时对象、发送端和锁均已清理恢复。该版本只能判定为"
        "failed_feedback_lost_before_motion，不能判成目标运动失败或成功"
        if known_029
        else "当前机型尚无厂家单槽+raw sniffer handoff反馈连续性实机证据"
    )
    streamed_writer_shared_listener_reason = (
        "S10 PRO-029 direct-writer/shared-listener唯一批准轮在ISOLATOR_ARMED后"
        "等待原厂Kp门约1.3秒，反馈age=1.322s超过0.75s门限，elapsed=0触发"
        "FEEDBACK_LOST且未进入BEGIN。腿3-J1 range=0.000130rad，"
        "未选body max=0.000253rad、J4 max=0.001096rad，16/16且无伪动作；"
        "清理后10Hz=10.000~10.002Hz、status=16/16、SENDERS为空、锁释放。"
        "该版本精确判为failed_feedback_lost_before_motion，不能判成运动效果失败"
        if known_029
        else "当前机型尚未验证保留原厂Kp门的streamed writer/direct shared listener"
    )
    streamed_writer_bypass_gain_reason = (
        "S10 PRO-029 streamed-writer direct gain-gate bypass burst1进入"
        "ISOLATED_MOTION_BEGIN后仅维持约5.107秒新鲜反馈，随后age=0.752s"
        "触发FEEDBACK_LOST；腿3-J1 range=0.002589rad，目标跟踪弱。"
        "burst2在BEGIN后约0.880秒即反馈丢失，腿3-J1 range=0.000247rad，"
        "未选body max=0.000253rad、J4 max=0.001443rad，证明burst会加剧"
        "反馈竞争，因此burst3被禁止。两轮退出后反馈曾整体停止更新，恢复后"
        "16/16、SENDERS空、共享锁释放；该精确路线登记为"
        "failed_feedback_lost_after_motion，不能解锁运动"
        if known_029
        else "当前机型尚未验证BYPASS_VENDOR_GAIN_GATE受限直写路线"
    )

    sdk_reason = (
        "官方全局SDK会接管16槽；实测在目标脉冲前四个J4已同时动作，"
        "SDK退出及补发command=0返回-1。该能力只能用于只读反馈，"
        "不能作为隔离单关节/多关节发送路线。电脑端审计还发现历史轮子"
        "zero-hold可能进入/MOTION_SDK_MODE；在S10 PRO-029上该路径必须固定拒绝，"
        "不能把zero-hold包装成安全的SDK入口"
    )
    vendor_navcmd_reason = (
        "S10 PRO-029实测GAIT 0x1001与NAV_CMD各实际发布58次，"
        "2秒x_vel<=0.002m/s；motion_state/gait全程为0，"
        "四J4 range=0.000310/0.000183/0.000073/0.000274rad，"
        "其余12个J1-J3 max range=0.000103rad，均为噪声级且"
        "PSEUDO_MOTION失败；异常停止实际0.5秒而非批准0.6秒，"
        "停止确认未通过且未重试。该路线可能被固件忽略或接口未激活，"
        "实机验收结论为不支持有效轮动，不能解锁运动"
        if known_029
        else "当前机型尚无GAIT+NAV_CMD实机能力与停止语义验证"
    )
    vendor_steer_state0_reason = (
        "只读反汇编确认motion_master实际DDS输入绑定包含/MOTION_STATE、"
        "/GAIT、/STEER、/REAL_STEER、/SDK_MODE；HandlerSteer读取"
        "Steer.x/y/yaw并直接调用UpdateVelocity(..., true)，构造器没有把"
        "/NAV_CMD绑定到该处理器。随后唯一批准的/GAIT+/STEER实体轮没有先把"
        "/MOTION_STATE切换到0x10，motion_state/gait全程为0；发布前确认"
        "STEER/GAIT真实订阅者均为2，GAIT/STEER各发布60次，"
        "MOTION_SDK/SDK_MODE/JOINTS_CMD/NAV均为0；"
        "四J4 range=0.000292/0.000183/0.000109/0.000256rad，"
        "其余body max=0.000144rad，均为噪声级，PSEUDO_MOTION失败。"
        "零STEER保持>=0.6秒后最终速度全部<0.05，停止确认通过；"
        "无残留发送端、锁已释放、机器狗文件0修改。该精确路线实机验收为"
        "failed_no_effective_motion，不能解锁运动"
        if known_029
        else "当前机型尚未验证MOTION_STATE保持0时的/GAIT+/STEER能力"
    )
    vendor_cart_state16_reason = (
        "MotionState接口确认为data.state:int32；只读HandlerState映射确认："
        "0=空闲、1=站立、2=软急停、3=开机阻尼、"
        "4/5=趴下相关、0x10=小车移动、0x11=RL、0x12=关节测试、0x64=SDK；"
        "/MOTION_STATE处理器直接调用UpdateTargetMode。反汇编确认0x1001名为"
        "“基础-平地”，属于腿式步态，不能用于state16轮式路线；同时确认"
        "CD1CargoPolicy、wheel_idx、switchToCargo及updateFunctionGroup存在真实调用。"
        "随后唯一cargo/state16零速入口实测在active wheel command为0时已带动"
        "所有关节：body overspeed=2.215rad/s，body range最大2.908517rad、"
        "扭矩最大51.897812Nm；四J4 range=1.534638/1.454725/1.488655/"
        "1.499448rad，峰值速度0.959420/0.799317/0.829158/0.783715rad/s。"
        "本轮MOTION_STATE发布139次、GAIT 0x5004和严格零STEER各159次，"
        "SDK/MOTION_SDK/JOINTS_CMD/NAV均0；返回state0时release_ok=0，"
        "因为零速阶段仍有约0.64rad/s运动。随后只读复核state0/gait0/velocity0、"
        "10/200Hz与16/16恢复，SENDERS空且双锁释放，已恢复可继续。"
        "该整车模式入口属于failed_unsafe_nonisolated_motion，永久不能作为"
        "逐轮、逐关节或疲劳路线；不得再用无GAIT变体盲重试"
        if known_029
        else "当前机型尚未只读确认MOTION_STATE 0x10小车模式及其STEER语义"
    )
    routes = (
        RouteAssessment(
            route=FACTORY_ECAN_ROUTE,
            status=factory_status,
            reason=factory_reason,
            control_host=identity.host,
            feedback_host=companion.host or identity.host,
            verified_operations=(
                (FACTORY_SINGLE_RUN_OPERATION,)
                if factory_status == SUPPORTED
                else ()
            ),
        ),
        RouteAssessment(
            route=FACTORY_SNIFFER_HANDOFF_ROUTE,
            status=(
                FAILED_FEEDBACK_LOST_BEFORE_MOTION
                if known_029
                else UNVERIFIED
            ),
            reason=factory_sniffer_handoff_reason,
            control_host=identity.host,
            feedback_host=companion.host or identity.host,
        ),
        RouteAssessment(
            route=STREAMED_WRITER_SHARED_LISTENER_ROUTE,
            status=(
                FAILED_FEEDBACK_LOST_BEFORE_MOTION
                if known_029
                else UNVERIFIED
            ),
            reason=streamed_writer_shared_listener_reason,
            control_host=identity.host,
            feedback_host=companion.host or identity.host,
        ),
        RouteAssessment(
            route=STREAMED_WRITER_BYPASS_GAIN_ROUTE,
            status=(
                FAILED_FEEDBACK_LOST_AFTER_MOTION
                if known_029
                else UNVERIFIED
            ),
            reason=streamed_writer_bypass_gain_reason,
            control_host=identity.host,
            feedback_host=companion.host or identity.host,
        ),
        RouteAssessment(
            route=GLOBAL_SDK_ROUTE,
            status=UNSUPPORTED_ISOLATED,
            reason=sdk_reason,
            control_host=companion.host,
            feedback_host=companion.host,
        ),
        RouteAssessment(
            route=VENDOR_NAVCMD_ROUTE,
            status=FAILED_NO_EFFECTIVE_MOTION if known_029 else UNVERIFIED,
            reason=vendor_navcmd_reason,
            control_host=companion.host,
            feedback_host=companion.host,
        ),
        RouteAssessment(
            route=VENDOR_STEER_STATE0_ROUTE,
            status=FAILED_NO_EFFECTIVE_MOTION if known_029 else UNVERIFIED,
            reason=vendor_steer_state0_reason,
            control_host=companion.host,
            feedback_host=companion.host,
        ),
        RouteAssessment(
            route=VENDOR_CART_STATE16_ROUTE,
            status=(
                FAILED_UNSAFE_NONISOLATED_MOTION
                if known_029
                else UNVERIFIED
            ),
            reason=vendor_cart_state16_reason,
            control_host=companion.host,
            feedback_host=companion.host,
        ),
    )
    motion_allowed = factory_status == SUPPORTED
    selected = FACTORY_ECAN_ROUTE if motion_allowed else NO_MOTION_ROUTE
    block_reason = "" if motion_allowed else factory_reason
    shared_motion_lock_state = (
        "not_acquired_by_compatibility_probe; external_owner=unverified"
    )
    residual_sender_state = (
        "none_detected"
        if identity_conflict_free and companion_conflict_free
        else "sender_or_conflict_detected"
    )

    network_status = "success" if pc_network.state == "detected" else UNVERIFIED
    identity_status = "success" if identity.authenticated else UNVERIFIED
    companion_status = "success" if companion.authenticated else UNVERIFIED
    feedback_conclusion = (
        "success"
        if feedback_state == "healthy_16_of_16"
        else "failed"
        if feedback_state in {"degraded_partial_or_bad_status", "unavailable_core_service"}
        else UNVERIFIED
    )
    conclusions = (
        CompatibilityConclusion(
            "pc_wifi_entry",
            network_status,
            pc_network.detail or "未识别电脑侧CD1网卡/入口",
        ),
        CompatibilityConclusion(
            "identity_ecan_node",
            identity_status,
            f"{identity.host or 'unknown'} eth1={identity.ecan_link} "
            f"rx_delta={identity.ecan_rx_delta}",
        ),
        CompatibilityConclusion(
            "ros_sdk_companion",
            companion_status,
            f"{companion.host or 'unknown'} ros2={int(companion.ros2_available)} "
            f"sdk_service={int(companion.sdk_mode_service)}",
        ),
        CompatibilityConclusion(
            "feedback_and_sleep",
            feedback_conclusion,
            f"feedback={feedback_state}; sleep={sleep_state}",
        ),
        CompatibilityConclusion(
            "identity_health_alerts",
            "failed" if identity.health_alerts else "success",
            ",".join(identity.health_alerts) or "none",
        ),
        CompatibilityConclusion(
            "cpu_and_memory",
            (
                "success"
                if (
                    identity.cpu_idle_percent is not None
                    and identity.cpu_idle_percent >= 25.0
                    and identity.memory_available_mb is not None
                    and identity.memory_available_mb >= 2048
                    and companion.cpu_idle_percent is not None
                    and companion.cpu_idle_percent >= 25.0
                    and companion.memory_available_mb is not None
                    and companion.memory_available_mb >= 2048
                )
                else UNVERIFIED
            ),
            f"identity_cpu_idle={identity.cpu_idle_percent}; "
            f"identity_memory_available_mb={identity.memory_available_mb}; "
            f"companion_cpu_idle={companion.cpu_idle_percent}; "
            f"companion_memory_available_mb={companion.memory_available_mb}",
        ),
        CompatibilityConclusion(
            "feedback_rate",
            "success" if companion.feedback_rate_hz else UNVERIFIED,
            f"topic={companion.feedback_topic_name or '-'}; "
            f"rate_hz={companion.feedback_rate_hz}; "
            f"interval_s={companion.feedback_interval_seconds}",
        ),
        CompatibilityConclusion(
            "existing_factory_chain",
            "success" if hash_match and capability_match else "failed",
            f"hashes={int(hash_match)} capabilities={int(capability_match)}",
        ),
        CompatibilityConclusion(
            "vendor_runtime_static_audit",
            (
                "failed"
                if runtime_process_side_effect_hazard
                else "success"
                if identity.runtime_audit_risk != RUNTIME_AUDIT_UNKNOWN
                else UNVERIFIED
            ),
            "risk="
            + identity.runtime_audit_risk
            + "; service_controls="
            + (",".join(identity.runtime_service_controls) or "none")
            + "; ecan_markers="
            + (",".join(identity.runtime_ecan_api_markers) or "none")
            + "; dynamic_libraries="
            + (",".join(identity.runtime_dynamic_libraries) or "none")
            + "; config_fields="
            + (",".join(identity.runtime_config_fields) or "none")
            + "; safe_for_motion=0; static_evidence_never_unlocks_motion",
        ),
        CompatibilityConclusion(
            "s10_26_noarg_vendor_default_config",
            "failed" if noarg_vendor_default_config_unsafe else UNVERIFIED,
            (
                "2026-08-03 exact bundle: no argv/no LD_PRELOAD, kp=80, kd=4, "
                "swing_freq=0.2, enable_legs_mask=0x1, 12s bound.  It reached "
                "vendor test-start output but emitted rl_deploy stop failure; "
                "103 logged Critical errors then resolved about five seconds "
                "later.  Postflight motion_master/robot_server/eth1 and 106 "
                "16/16 recovered, but no action-window independent feedback or "
                "single-joint/torque guard existed.  Treat as "
                "failed_runtime_side_effect_not_a_safe_motion_route"
                if noarg_vendor_default_config_unsafe
                else "no matching no-argument vendor default-config live evidence"
            ),
        ),
        CompatibilityConclusion(
            "reference_fatigue_runtime_capabilities",
            "success" if reference_runtime_capability_match else UNVERIFIED,
            "required="
            + ",".join(REFERENCE_RUNTIME_ISOLATOR_CAPABILITIES)
            + "; detected="
            + (",".join(identity.capabilities) or "none")
            + "; capability_presence_alone_never_unlocks_motion",
        ),
        CompatibilityConclusion(
            "factory_ecan_isolator_sniffer_handoff",
            "failed" if known_029 else UNVERIFIED,
            factory_sniffer_handoff_reason,
        ),
        CompatibilityConclusion(
            "streamed_writer_direct_shared_listener",
            "failed" if known_029 else UNVERIFIED,
            streamed_writer_shared_listener_reason,
        ),
        CompatibilityConclusion(
            "streamed_writer_direct_shared_listener_bypass_vendor_gain_gate",
            "failed" if known_029 else UNVERIFIED,
            streamed_writer_bypass_gain_reason,
        ),
        CompatibilityConclusion(
            "robot_side_memfd_compile_policy",
            "success",
            "memfd g++ shim因用户明确禁止机器狗内编译而不采用；"
            "未经新的明确授权，不得把该方案加入候选路线或执行",
        ),
        CompatibilityConclusion(
            "factory_route_model_eligibility",
            "success" if factory_model_verified else "failed",
            f"{model_evidence}; verified_for_s10_26={int(factory_model_verified)}",
        ),
        CompatibilityConclusion(
            "official_global_sdk_isolation",
            "failed",
            sdk_reason,
        ),
        CompatibilityConclusion(
            "wheel_zero_hold_sdk_hazard",
            "failed" if known_029 else UNVERIFIED,
            (
                "历史zero-hold可能进入/MOTION_SDK_MODE；电脑端轮子入口已设置"
                "LIVE_ZERO_HOLD_ENABLED=False，并以"
                "official_global_sdk_unsafe_on_s10_pro029固定拒绝；move阶段以"
                "no_verified_motion_route拒绝。该整改来自轮子任务，兼容层只记录"
                if known_029
                else "仅S10 PRO-029已确认历史zero-hold存在全局SDK危险链"
            ),
        ),
        CompatibilityConclusion(
            "wheel_high_level_only_audit",
            "success" if known_029 else UNVERIFIED,
            (
                "当前轮子controller+launcher已完全移除/MOTION_SDK_MODE、"
                "StdSrvInt32、call_motion_sdk和external-service；payload不再包含"
                "SDK进入/退出、CLI回退或zero-hold执行分支，launcher不再做服务交接。"
                "历史zero-hold参数只在电脑本地立即拒绝；"
                "MOTION_LAYER_HIGH_LEVEL_ONLY为审计标记，SDK/JOINTS_CMD/NAV计数固定为0"
                if known_029
                else "仅S10 PRO-029轮子高层控制器完成过SDK符号完全移除审计"
            ),
        ),
        CompatibilityConclusion(
            "vendor_motion_layer_navcmd",
            "failed" if known_029 else UNVERIFIED,
            vendor_navcmd_reason,
        ),
        CompatibilityConclusion(
            "vendor_motion_layer_steer_state0",
            "failed" if known_029 else UNVERIFIED,
            vendor_steer_state0_reason,
        ),
        CompatibilityConclusion(
            "vendor_cart_motion_state16",
            "failed" if known_029 else UNVERIFIED,
            vendor_cart_state16_reason,
        ),
        CompatibilityConclusion(
            "vendor_cart_motion_state16_schedule",
            "failed" if known_029 else UNVERIFIED,
            (
                "原先not_scheduled_yet状态已被后续唯一cargo/state16零速实体轮覆盖；"
                "该轮发生全身非隔离运动并且退出验收失败，路线现为永久失败，"
                "不是待调度候选。后验已恢复16/16、发送端为空、双锁释放，"
                "但恢复健康不撤销危险结论"
                if known_029
                else "当前机型没有state16 cart-probe调度记录"
            ),
        ),
        CompatibilityConclusion(
            "029_factory_single_slot_trials",
            "failed" if known_029 else UNVERIFIED,
            (
                "029腿1-J1厂家单槽三轮range="
                "0.000164/0.000616/0.000137rad，目标关节均未形成有效动作；"
                "三轮均无多轴伪动作，但这只能证明隔离器保持被动，"
                "不能登记为厂家单槽路线成功"
                if known_029
                else "仅029已有三轮厂家单槽失败证据"
            ),
        ),
        CompatibilityConclusion(
            "029_factory_leg1_j2_reverse_pause",
            PHYSICAL_LINK_CONFIRMED_BELOW_ACCEPTANCE if known_029 else UNVERIFIED,
            (
                "leg1/J2/mask=0x2，start_reverse=1，1.0rad/0.1Hz，"
                "1000/50，4s。内部range约0.722rad；18.172Nm触发保护并反退"
                "至约7.42Nm。现场确认J2实体确实小幅动作，但不足0.30rad，"
                "因此仅证明physical_link_confirmed_below_acceptance，不是成功或限位。"
                "外部未选body仍有0.09~0.26rad姿态变化，pause隔离失败保持。"
                "后验10/200Hz、16/16正常，SENDERS空，SHM和双锁均已清理；"
                "已恢复，可继续。"
                if known_029
                else "当前机型没有029腿1-J2反向pause单轴实机证据"
            ),
        ),
        CompatibilityConclusion(
            "029_feedback_recovery_history",
            "success" if known_029 else UNVERIFIED,
            (
                "/JOINTS/POWER command=1 result=0后，029反馈由silent_no_frames"
                "恢复为16/16 status=1；该调用来自其他协调任务，"
                "兼容探针只记录、不自动调用POWER，且不因此解锁厂家逐槽路线"
                if known_029
                else "该恢复方式仅在029有阶段性证据"
            ),
        ),
        CompatibilityConclusion(
            "shared_motion_lock",
            UNVERIFIED,
            shared_motion_lock_state,
        ),
        CompatibilityConclusion(
            "residual_senders",
            "success" if residual_sender_state == "none_detected" else "failed",
            residual_sender_state,
        ),
        CompatibilityConclusion(
            "selected_motion_route",
            "success" if motion_allowed else "failed",
            selected if motion_allowed else f"fail_closed: {block_reason}",
        ),
    )
    return CompatibilityProfile(
        schema_version=PROFILE_SCHEMA_VERSION,
        generated_at=generated_at,
        device_class=device_class,
        model_evidence=model_evidence,
        topology=topology,
        pc_network=pc_network,
        wifi_entry_host=wifi_entry_host or pc_network.wifi_entry_host,
        identity_host=identity.host,
        identity_canonical_host=canonical_identity_host(identity.host),
        companion_host=companion.host,
        feedback_state=feedback_state,
        sleep_state=sleep_state,
        identity=identity,
        companion=companion,
        factory_hashes_match=hash_match,
        factory_capabilities_match=capability_match,
        factory_model_verified=factory_model_verified,
        routes=routes,
        selected_motion_route=selected,
        motion_allowed=motion_allowed,
        block_reason=block_reason,
        shared_motion_lock_state=shared_motion_lock_state,
        residual_sender_state=residual_sender_state,
        conclusions=conclusions,
    )


def render_profile_text(profile: CompatibilityProfile) -> str:
    lines = [
        "CD1 CompatibilityProfile 统一检测结果",
        f"schema_version={profile.schema_version}",
        f"generated_at={profile.generated_at}",
        f"device_class={profile.device_class}",
        f"model_evidence={profile.model_evidence}",
        f"topology={profile.topology}",
        f"pc_wifi={profile.pc_network.selected_interface}",
        f"pc_wifi_ssid={profile.pc_network.selected_ssid or 'unverified'}",
        f"pc_ipv4={profile.pc_network.local_ipv4}",
        f"wifi_entry_host={profile.wifi_entry_host or 'unverified'}",
        f"identity_host={profile.identity_host or 'unverified'}",
        f"identity_canonical_host={profile.identity_canonical_host or 'unverified'}",
        f"companion_host={profile.companion_host or 'unverified'}",
        f"identity_cpu_idle_percent={profile.identity.cpu_idle_percent}",
        f"identity_memory_available_mb={profile.identity.memory_available_mb}",
        f"companion_cpu_idle_percent={profile.companion.cpu_idle_percent}",
        f"companion_memory_available_mb={profile.companion.memory_available_mb}",
        f"feedback_state={profile.feedback_state}",
        f"sleep_state={profile.sleep_state}",
        f"feedback_topic={profile.companion.feedback_topic_name or 'unverified'}",
        f"feedback_rate_hz={profile.companion.feedback_rate_hz}",
        f"feedback_interval_seconds={profile.companion.feedback_interval_seconds}",
        "identity_health_alerts="
        + (",".join(profile.identity.health_alerts) or "none"),
        f"factory_hashes_match={int(profile.factory_hashes_match)}",
        f"factory_capabilities_match={int(profile.factory_capabilities_match)}",
        "reference_runtime_capabilities_match="
        + str(
            int(
                all(
                    capability in set(profile.identity.capabilities)
                    for capability in REFERENCE_RUNTIME_ISOLATOR_CAPABILITIES
                )
            )
        ),
        "identity_capabilities="
        + (",".join(profile.identity.capabilities) or "none"),
        f"vendor_runtime_risk={profile.identity.runtime_audit_risk}",
        "vendor_runtime_service_controls="
        + (",".join(profile.identity.runtime_service_controls) or "none"),
        "vendor_runtime_ecan_api_markers="
        + (",".join(profile.identity.runtime_ecan_api_markers) or "none"),
        "vendor_runtime_dynamic_libraries="
        + (",".join(profile.identity.runtime_dynamic_libraries) or "none"),
        "vendor_runtime_config_fields="
        + (",".join(profile.identity.runtime_config_fields) or "none"),
        f"factory_model_verified={int(profile.factory_model_verified)}",
        f"selected_motion_route={profile.selected_motion_route}",
        f"motion_allowed={int(profile.motion_allowed)}",
        f"block_reason={profile.block_reason or '-'}",
        f"shared_motion_lock_state={profile.shared_motion_lock_state}",
        f"residual_sender_state={profile.residual_sender_state}",
        "",
        "发送路线能力矩阵",
    ]
    lines.extend(
        f"- {item.route}: {item.status}; control={item.control_host or '-'}; "
        f"feedback={item.feedback_host or '-'}; "
        f"verified_operations={','.join(item.verified_operations) or 'none'}; "
        f"{item.reason}"
        for item in profile.routes
    )
    lines.extend(("", "跨页面共享结论"))
    lines.extend(
        f"- [{item.status}] {item.subject}: {item.detail}; "
        f"audiences={','.join(item.audiences)}"
        for item in profile.conclusions
    )
    lines.extend(
        (
            "",
            "安全不变量",
            "- 本检测只读取电脑网卡、SSH节点状态、ROS图/一次反馈、文件哈希和能力字符串。",
            "- 不发布/JOINTS_CMD，不调用/SDK_MODE或/JOINTS/POWER，不取得共享运动锁。",
            "- 不上传、修改、删除或创建机器狗持久文件。",
            "- 任一关键证据失败或未验证时 selected_motion_route=none，运动入口闭锁。",
            "",
        )
    )
    return "\n".join(lines)


def render_profile_history_entry(profile: CompatibilityProfile) -> str:
    """Render one compact, append-only PC-side compatibility fingerprint.

    ``CompatibilityProfile.txt`` intentionally contains only the newest
    snapshot so the UI and operators have one authoritative current answer.
    This entry keeps the evidence needed to compare a later CD1 connection:
    topology, all factory hashes, observed capabilities/feedback, route
    decision and cleanup-related state.  It never includes credentials.
    """
    lines = [
        "=== CompatibilityProfile history entry ===",
        f"generated_at={profile.generated_at}",
        f"device_class={profile.device_class}",
        f"model_evidence={profile.model_evidence}",
        f"topology={profile.topology}",
        f"wifi_entry_host={profile.wifi_entry_host or 'unverified'}",
        f"identity_host={profile.identity_host or 'unverified'}",
        f"identity_fingerprint={profile.identity.fingerprint or 'unverified'}",
        f"companion_host={profile.companion_host or 'unverified'}",
        f"companion_fingerprint={profile.companion.fingerprint or 'unverified'}",
        f"feedback_state={profile.feedback_state}",
        f"sleep_state={profile.sleep_state}",
        "feedback="
        f"topic={profile.companion.feedback_topic_name or 'unverified'},"
        f"joint_count={profile.companion.feedback_joint_count},"
        f"status_ok={profile.companion.feedback_status_ok_count},"
        f"rate_hz={profile.companion.feedback_rate_hz},"
        f"interval_seconds={profile.companion.feedback_interval_seconds}",
        "identity_health="
        f"cpu_idle_percent={profile.identity.cpu_idle_percent},"
        f"memory_available_mb={profile.identity.memory_available_mb},"
        f"ecan_link={profile.identity.ecan_link},"
        f"ecan_rx_delta={profile.identity.ecan_rx_delta},"
        f"alerts={','.join(profile.identity.health_alerts) or 'none'}",
        "factory_hashes="
        + ",".join(
            f"{name}:{digest}"
            for name, digest in sorted(profile.identity.file_hashes.items())
        ),
        "identity_capabilities="
        + (",".join(profile.identity.capabilities) or "none"),
        f"vendor_runtime_risk={profile.identity.runtime_audit_risk}",
        "vendor_runtime_service_controls="
        + (",".join(profile.identity.runtime_service_controls) or "none"),
        "vendor_runtime_ecan_api_markers="
        + (",".join(profile.identity.runtime_ecan_api_markers) or "none"),
        "vendor_runtime_dynamic_libraries="
        + (",".join(profile.identity.runtime_dynamic_libraries) or "none"),
        "vendor_runtime_config_fields="
        + (",".join(profile.identity.runtime_config_fields) or "none"),
        f"factory_hashes_match={int(profile.factory_hashes_match)}",
        f"factory_capabilities_match={int(profile.factory_capabilities_match)}",
        f"factory_model_verified={int(profile.factory_model_verified)}",
        f"selected_motion_route={profile.selected_motion_route}",
        f"motion_allowed={int(profile.motion_allowed)}",
        f"block_reason={profile.block_reason or '-'}",
        f"shared_motion_lock_state={profile.shared_motion_lock_state}",
        f"residual_sender_state={profile.residual_sender_state}",
    ]
    lines.extend(
        "route="
        f"{route.route};status={route.status};"
        f"verified_operations={','.join(route.verified_operations) or 'none'}"
        for route in profile.routes
    )
    lines.append("")
    return "\n".join(lines)


def write_profile_bundle(
    profile: CompatibilityProfile,
    output_dir: Path,
) -> dict[str, Path]:
    """Persist the shared profile only on the PC."""
    output_dir.mkdir(parents=True, exist_ok=True)
    json_path = output_dir / "CompatibilityProfile.json"
    text_path = output_dir / "CompatibilityProfile.txt"
    events_path = output_dir / "CompatibilityConclusions.jsonl"
    history_path = output_dir / "CompatibilityProfileHistory.txt"
    json_payload = json.dumps(
        profile.to_dict(), ensure_ascii=False, indent=2, sort_keys=True
    ) + "\n"
    text_payload = render_profile_text(profile)
    for target, payload in ((json_path, json_payload), (text_path, text_payload)):
        temporary = target.with_suffix(target.suffix + ".tmp")
        temporary.write_text(payload, encoding="utf-8", newline="\n")
        os.replace(temporary, target)
    with events_path.open("a", encoding="utf-8", newline="\n") as stream:
        for item in profile.conclusions:
            stream.write(
                json.dumps(
                    {
                        "generated_at": profile.generated_at,
                        **asdict(item),
                    },
                    ensure_ascii=False,
                    sort_keys=True,
                )
                + "\n"
            )
    with history_path.open("a", encoding="utf-8", newline="\n") as stream:
        stream.write(render_profile_history_entry(profile))
    return {
        "json": json_path,
        "txt": text_path,
        "events": events_path,
        "history": history_path,
    }
