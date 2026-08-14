from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from controller.connection_defaults import (
    BUILTIN_CD1_CONNECTION_DEFAULTS,
    ConnectionDefaultsError,
    derive_cd1_aos_control_host,
    load_cd1_connection_defaults,
    load_m20_connection_defaults,
)


class ConnectionDefaultsTests(unittest.TestCase):
    def _settings_file(self, payload: dict) -> tuple[tempfile.TemporaryDirectory, Path]:
        temp_dir = tempfile.TemporaryDirectory()
        path = Path(temp_dir.name) / "runtime_settings.json"
        path.write_text(json.dumps(payload), encoding="utf-8")
        return temp_dir, path

    def test_bundled_cd1_defaults_are_complete_for_a_fresh_exe(self) -> None:
        self.assertEqual(
            BUILTIN_CD1_CONNECTION_DEFAULTS,
            {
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
            },
        )

    def test_always_selects_m20_profile(self) -> None:
        temp_dir, path = self._settings_file(
            {
                "product_model": "CD1",
                "model_profiles": {
                    "M20": {
                        "ssh_host": "192.0.2.20",
                        "ssh_username": "tester",
                        "ssh_password": "ssh-secret",
                        "sudo_password": "sudo-secret",
                    }
                },
            }
        )
        self.addCleanup(temp_dir.cleanup)
        result = load_m20_connection_defaults(path)
        self.assertEqual(result["profile"], "M20")
        self.assertEqual(result["network_marker"], "CA9B")
        self.assertEqual(result["port"], 22)

    def test_missing_password_is_rejected(self) -> None:
        temp_dir, path = self._settings_file(
            {
                "model_profiles": {
                    "M20": {
                        "ssh_host": "192.0.2.20",
                        "ssh_username": "tester",
                        "ssh_password": "",
                        "sudo_password": "secret",
                    }
                }
            }
        )
        self.addCleanup(temp_dir.cleanup)
        with self.assertRaises(ConnectionDefaultsError):
            load_m20_connection_defaults(path)

    def test_cd1_endpoint_uses_shared_verified_credentials(self) -> None:
        temp_dir, path = self._settings_file(
            {
                "model_profiles": {
                    "CD1": {
                        "ssh_host": "192.0.2.31",
                        "ssh_username": "cd1-user",
                        "ssh_password": "stale",
                        "sudo_password": "stale",
                    },
                    "M20": {
                        "ssh_host": "192.0.2.20",
                        "ssh_username": "m20-user",
                        "ssh_password": "shared-ssh",
                        "sudo_password": "shared-sudo",
                    },
                }
            }
        )
        self.addCleanup(temp_dir.cleanup)
        result = load_cd1_connection_defaults(path)
        self.assertEqual(result["profile"], "CD1")
        self.assertEqual(result["host"], "192.0.2.31")
        self.assertEqual(result["identity_host"], "192.0.2.31")
        self.assertEqual(result["topology"], "single-host")
        self.assertEqual(result["username"], "cd1-user")
        self.assertEqual(result["ssh_password"], "shared-ssh")
        self.assertEqual(result["sudo_password"], "shared-sudo")
        self.assertEqual(result["credential_profile"], "M20")

    def test_cd1_aos_identity_host_selects_sdk_companion(self) -> None:
        temp_dir, path = self._settings_file(
            {
                "model_profiles": {
                    "CD1": {
                        "ssh_host": "10.21.33.103",
                        "ssh_username": "user",
                    },
                    "M20": {
                        "ssh_password": "shared-ssh",
                        "sudo_password": "shared-sudo",
                    },
                }
            }
        )
        self.addCleanup(temp_dir.cleanup)
        result = load_cd1_connection_defaults(path)
        self.assertEqual(result["identity_host"], "10.21.33.103")
        self.assertEqual(result["host"], "10.21.33.106")
        self.assertEqual(result["topology"], "aos-split")

    def test_explicit_control_host_overrides_aos_convention(self) -> None:
        temp_dir, path = self._settings_file(
            {
                "model_profiles": {
                    "CD1": {
                        "ssh_host": "10.21.33.103",
                        "control_ssh_host": "10.21.33.206",
                        "ssh_username": "user",
                    },
                    "M20": {
                        "ssh_password": "shared-ssh",
                        "sudo_password": "shared-sudo",
                    },
                }
            }
        )
        self.addCleanup(temp_dir.cleanup)
        result = load_cd1_connection_defaults(path)
        self.assertEqual(result["host"], "10.21.33.206")
        self.assertEqual(result["topology"], "aos-split")

    def test_only_known_cd1_aos_identity_address_is_rewritten(self) -> None:
        self.assertEqual(derive_cd1_aos_control_host("10.21.33.103"), "10.21.33.106")
        self.assertEqual(derive_cd1_aos_control_host("10.21.33.104"), "10.21.33.104")
        self.assertEqual(derive_cd1_aos_control_host("robot.local"), "robot.local")


if __name__ == "__main__":
    unittest.main()
