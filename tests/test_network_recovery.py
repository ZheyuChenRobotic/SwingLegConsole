from __future__ import annotations

import unittest
from subprocess import CompletedProcess
from unittest.mock import patch

from controller.network_recovery import recover_cd1_29_if_unreachable


class NetworkRecoveryTests(unittest.TestCase):
    @patch("controller.network_recovery._run_netsh")
    @patch("controller.network_recovery._tcp_reachable", return_value=True)
    def test_keeps_current_wifi_when_either_endpoint_is_reachable(
        self,
        _reachable: object,
        netsh: object,
    ) -> None:
        result = recover_cd1_29_if_unreachable(
            ("10.21.33.106", "10.21.33.103")
        )
        self.assertEqual(result.action, "unchanged")
        netsh.assert_not_called()  # type: ignore[attr-defined]

    @patch("controller.network_recovery._run_netsh")
    @patch("controller.network_recovery._tcp_reachable", return_value=False)
    def test_does_not_switch_when_cd1_29_is_not_visible(
        self,
        _reachable: object,
        netsh: object,
    ) -> None:
        netsh.side_effect = [  # type: ignore[attr-defined]
            CompletedProcess([], 0, "CD1_AOS-29-5G", ""),
            CompletedProcess([], 0, "SSID 1 : another-network", ""),
        ]
        result = recover_cd1_29_if_unreachable(("10.21.33.106",))
        self.assertEqual(result.action, "unavailable")
        self.assertEqual(netsh.call_count, 2)  # type: ignore[attr-defined]

    @patch("controller.network_recovery._run_netsh")
    @patch(
        "controller.network_recovery._tcp_reachable",
        side_effect=[False, True],
    )
    def test_switches_saved_visible_profile_and_waits_for_ssh(
        self,
        _reachable: object,
        netsh: object,
    ) -> None:
        netsh.side_effect = [  # type: ignore[attr-defined]
            CompletedProcess([], 0, "CD1_AOS-29-5G", ""),
            CompletedProcess([], 0, "SSID 1 : CD1_AOS-29-5G", ""),
            CompletedProcess([], 0, "Connection request completed.", ""),
        ]
        result = recover_cd1_29_if_unreachable(("10.21.33.106",))
        self.assertEqual(result.action, "switched")
        self.assertEqual(result.connected_host, "10.21.33.106")
        connect_args = netsh.call_args_list[2].args[0]  # type: ignore[attr-defined]
        self.assertEqual(connect_args[0], "connect")


if __name__ == "__main__":
    unittest.main()
