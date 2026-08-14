from __future__ import annotations

import json
import os
from ipaddress import IPv4Address, ip_address
from pathlib import Path
from typing import Any


DEFAULT_CONNECTION_SETTINGS_PATH = Path(
    os.environ.get(
        "HOST_TEST_SETTINGS_PATH",
        str(Path.home() / "Desktop" / "host_test_backend_2" / "runtime_settings.json"),
    )
)
DEFAULT_M20_SETTINGS_PATH = DEFAULT_CONNECTION_SETTINGS_PATH

# These values are deliberately bundled with the application so a newly
# exported one-file EXE can connect without depending on a developer-machine
# settings file.  A successfully used operator profile is persisted by the UI
# and always takes precedence over these first-run defaults.
BUILTIN_CD1_CONNECTION_DEFAULTS: dict[str, Any] = {
    "host": "10.21.33.103",
    "identity_host": "10.21.33.103",
    "port": 22,
    "username": "user",
    "auth_mode": "password",
    "ssh_password": "'",
    "sudo_password": "'",
    "key_path": "",
    "remote_dir": "/home/user",
    "source": "bundled",
    "profile": "CD1",
}


class ConnectionDefaultsError(ValueError):
    pass


def derive_cd1_aos_control_host(identity_host: str) -> str:
    """Resolve the SDK-capable companion node used by split CD1 AOS systems."""
    value = identity_host.strip()
    try:
        address = ip_address(value)
    except ValueError:
        return value
    if isinstance(address, IPv4Address) and address.packed[-1] == 103:
        octets = list(address.packed)
        octets[-1] = 106
        return str(IPv4Address(bytes(octets)))
    return value


def load_m20_connection_defaults(path: Path = DEFAULT_M20_SETTINGS_PATH) -> dict[str, Any]:
    """Read M20 credentials without copying them into this application's source/config."""
    try:
        payload = json.loads(path.read_text(encoding="utf-8"))
    except FileNotFoundError as exc:
        raise ConnectionDefaultsError(f"找不到 M20 连接配置：{path}") from exc
    except (OSError, json.JSONDecodeError) as exc:
        raise ConnectionDefaultsError(f"无法读取 M20 连接配置：{path}") from exc

    try:
        profile = payload["model_profiles"]["M20"]
    except (KeyError, TypeError) as exc:
        raise ConnectionDefaultsError("连接配置中缺少 model_profiles.M20") from exc

    required = ("ssh_host", "ssh_username", "ssh_password", "sudo_password")
    missing = [key for key in required if not str(profile.get(key, "")).strip()]
    if missing:
        raise ConnectionDefaultsError("M20 连接配置缺少：" + "、".join(missing))

    return {
        "host": str(profile["ssh_host"]).strip(),
        "port": 22,
        "username": str(profile["ssh_username"]).strip(),
        "ssh_password": str(profile["ssh_password"]),
        "sudo_password": str(profile["sudo_password"]),
        "source": str(path),
        "profile": "M20",
        "network_marker": "CA9B",
    }


def load_cd1_connection_defaults(
    path: Path = DEFAULT_CONNECTION_SETTINGS_PATH,
    *,
    credential_profile_name: str = "M20",
) -> dict[str, Any]:
    """Load the CD1 endpoint while reusing the shared default credentials.

    The external settings file currently contains stale credentials under the
    CD1 profile.  The verified one-character default lives in the M20 profile,
    so credentials are borrowed without changing that external file.
    """
    try:
        payload = json.loads(path.read_text(encoding="utf-8"))
    except FileNotFoundError as exc:
        raise ConnectionDefaultsError(f"找不到 CD1 连接配置：{path}") from exc
    except (OSError, json.JSONDecodeError) as exc:
        raise ConnectionDefaultsError(f"无法读取 CD1 连接配置：{path}") from exc

    try:
        profiles = payload["model_profiles"]
        endpoint_profile = profiles["CD1"]
        credential_profile = profiles[credential_profile_name]
    except (KeyError, TypeError) as exc:
        raise ConnectionDefaultsError(
            f"连接配置中缺少 model_profiles.CD1 或 {credential_profile_name}"
        ) from exc

    endpoint_required = ("ssh_host", "ssh_username")
    credential_required = ("ssh_password", "sudo_password")
    missing = [key for key in endpoint_required if not str(endpoint_profile.get(key, "")).strip()]
    missing.extend(
        key for key in credential_required if not str(credential_profile.get(key, ""))
    )
    if missing:
        raise ConnectionDefaultsError("CD1 连接配置缺少：" + "、".join(missing))

    identity_host = str(endpoint_profile["ssh_host"]).strip()
    configured_control_host = str(
        endpoint_profile.get("control_ssh_host")
        or endpoint_profile.get("sdk_ssh_host")
        or ""
    ).strip()
    control_host = configured_control_host or derive_cd1_aos_control_host(identity_host)
    return {
        "host": control_host,
        "identity_host": identity_host,
        "port": 22,
        "username": str(endpoint_profile["ssh_username"]).strip(),
        "ssh_password": str(credential_profile["ssh_password"]),
        "sudo_password": str(credential_profile["sudo_password"]),
        "source": str(path),
        "profile": "CD1",
        "credential_profile": credential_profile_name,
        "topology": "aos-split" if control_host != identity_host else "single-host",
    }
