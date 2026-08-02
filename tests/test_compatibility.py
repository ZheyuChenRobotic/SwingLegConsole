from __future__ import annotations

import json
import tempfile
import unittest
from datetime import datetime, timezone
from pathlib import Path
from unittest.mock import Mock

from controller.compatibility import (
    BLOCKED,
    CD1_EXISTING_FACTORY_HASHES,
    FACTORY_ECAN_ROUTE,
    FACTORY_SNIFFER_HANDOFF_ROUTE,
    FAILED_FEEDBACK_LOST_BEFORE_MOTION,
    FAILED_NO_EFFECTIVE_MOTION,
    GLOBAL_SDK_ROUTE,
    NO_MOTION_ROUTE,
    REQUIRED_ISOLATOR_CAPABILITIES,
    PHYSICAL_LINK_CONFIRMED_BELOW_ACCEPTANCE,
    SUPPORTED,
    STREAMED_WRITER_BYPASS_GAIN_ROUTE,
    STREAMED_WRITER_SHARED_LISTENER_ROUTE,
    UNSUPPORTED_ISOLATED,
    VENDOR_CART_STATE16_ROUTE,
    VENDOR_NAVCMD_ROUTE,
    VENDOR_STEER_STATE0_ROUTE,
    NodeEvidence,
    PcNetworkProfile,
    build_compatibility_profile,
    choose_identity_endpoint,
    companion_probe_script,
    identity_probe_script,
    parse_node_probe,
    parse_pc_network_json,
    parse_windows_network_text,
    write_profile_bundle,
)
from controller.robot import RobotConnection, RobotError


ROOT = Path(__file__).resolve().parents[1]


class PcNetworkDetectionTests(unittest.TestCase):
    def test_detects_029_wifi_entry_and_split_nodes(self) -> None:
        profile = parse_pc_network_json(
            json.dumps(
                [
                    {
                        "InterfaceAlias": "WLAN 2",
                        "InterfaceDescription": "Wireless",
                        "IPv4Address": ["10.21.41.20"],
                        "IPv4DefaultGateway": ["10.21.41.1"],
                    },
                    {
                        "InterfaceAlias": "Ethernet",
                        "IPv4Address": ["192.168.1.10"],
                        "IPv4DefaultGateway": ["192.168.1.1"],
                    },
                ]
            )
        )
        self.assertEqual(profile.state, "detected")
        self.assertEqual(profile.selected_interface, "WLAN 2")
        self.assertEqual(profile.local_ipv4, "10.21.41.20")
        self.assertEqual(profile.wifi_entry_host, "10.21.41.1")
        self.assertEqual(
            profile.identity_candidates,
            ("10.21.41.1", "10.21.33.103"),
        )
        self.assertEqual(profile.companion_candidates, ("10.21.33.106",))

    def test_prefers_reachable_wifi_entry_without_switching_network(self) -> None:
        pc = PcNetworkProfile(
            state="detected",
            selected_interface="WLAN 2",
            local_ipv4="10.21.41.20",
            wifi_entry_host="10.21.41.1",
            identity_candidates=("10.21.41.1", "10.21.33.103"),
            companion_candidates=("10.21.33.106",),
        )
        calls: list[str] = []

        def reachable(host: str, _port: int) -> bool:
            calls.append(host)
            return host == "10.21.41.1"

        selected, candidates = choose_identity_endpoint(
            "10.21.33.103",
            pc,
            reachable=reachable,
        )
        self.assertEqual(selected, "10.21.41.1")
        self.assertEqual(candidates[0], "10.21.41.1")
        self.assertEqual(calls, ["10.21.41.1"])

    def test_fast_windows_route_parser_avoids_cim_queries(self) -> None:
        ipconfig = """
Wireless LAN adapter WLAN 2:
   IPv4 Address. . . . . . . . . . . : 10.21.41.20
   Default Gateway . . . . . . . . . : 10.21.41.1
"""
        routes = """
          0.0.0.0          0.0.0.0       10.21.41.1      10.21.41.20     35
       10.21.33.0    255.255.255.0       10.21.41.1      10.21.41.20     36
"""
        wlan = """
    Name                   : WLAN 2
    State                  : connected
    SSID                   : S10 PRO-029-5G
"""
        profile = parse_windows_network_text(ipconfig, routes, wlan)
        self.assertEqual(profile.state, "detected")
        self.assertEqual(profile.selected_interface, "WLAN 2")
        self.assertEqual(profile.selected_ssid, "S10 PRO-029-5G")
        self.assertEqual(profile.local_ipv4, "10.21.41.20")
        self.assertEqual(profile.wifi_entry_host, "10.21.41.1")


class ReadOnlyProbeTests(unittest.TestCase):
    def test_identity_probe_only_reads_persistent_robot_state(self) -> None:
        script = identity_probe_script("/home/user/swing-leg-test")
        self.assertIn("sha256sum", script)
        self.assertIn("strings libcd1_factory_joint_isolator.so", script)
        self.assertIn("rx_packets", script)
        for forbidden in (
            "mkdir",
            "touch ",
            "rm -",
            "mv ",
            "sed -i",
            "systemctl start",
            "systemctl stop",
            "/run/lock/cd1-motion.lock",
        ):
            self.assertNotIn(forbidden, script)

    def test_companion_probe_subscribes_but_never_publishes_or_calls_sdk(self) -> None:
        script = companion_probe_script()
        self.assertIn("ros2 service list -t", script)
        self.assertIn("ros2 topic list -t", script)
        self.assertIn("ros2 topic echo", script)
        self.assertIn("stdbuf -oL -eL ros2 topic hz", script)
        self.assertIn("ROS2CLI_DISABLE_DAEMON=1", script)
        self.assertNotIn("ros2 service call", script)
        self.assertNotIn("ros2 topic pub", script)
        self.assertNotIn("/JOINTS/POWER", script)
        self.assertNotIn("cd1-motion.lock", script)

    def test_probe_parser_collects_hashes_capabilities_and_feedback(self) -> None:
        output = "\n".join(
            (
                "HOSTNAME\tcd1-sdk",
                "ADDRESSES\t10.21.33.106 ",
                "CPU_IDLE_PERCENT\t94",
                "MEMORY_AVAILABLE_MB\t13516",
                "ROS2_AVAILABLE\t1",
                "SDK_MODE_SERVICE\t1",
                "JOINTS_COMMAND_TOPIC\t1",
                "FEEDBACK_TOPIC\t1",
                "FEEDBACK_TOPIC_NAME\t/JOINTS_DATA_10HZ",
                "FEEDBACK_COUNT\t16",
                "FEEDBACK_STATUS_OK\t16",
                "FEEDBACK_RATE_HZ\t10.000",
                "FEEDBACK_INTERVAL_SECONDS\t0.100000",
                "HASH\tswing_leg_run\tabc",
                "CAPABILITY\tTORQUE_LIMIT_CONTACT",
            )
        )
        node = parse_node_probe("10.21.33.106", "companion", output)
        self.assertEqual(node.hostname, "cd1-sdk")
        self.assertEqual(node.addresses, ("10.21.33.106",))
        self.assertEqual(node.cpu_idle_percent, 94.0)
        self.assertEqual(node.memory_available_mb, 13516)
        self.assertTrue(node.sdk_mode_service)
        self.assertEqual(node.feedback_topic_name, "/JOINTS_DATA_10HZ")
        self.assertEqual(node.feedback_joint_count, 16)
        self.assertEqual(node.feedback_status_ok_count, 16)
        self.assertEqual(node.feedback_rate_hz, 10.0)
        self.assertEqual(node.feedback_interval_seconds, 0.1)
        self.assertEqual(node.file_hashes["swing_leg_run"], "abc")
        self.assertIn("TORQUE_LIMIT_CONTACT", node.capabilities)


class CompatibilityMatrixTests(unittest.TestCase):
    @staticmethod
    def _pc(ssid: str = "S10 PRO-026-5G") -> PcNetworkProfile:
        return PcNetworkProfile(
            state="detected",
            selected_interface="WLAN 2",
            selected_ssid=ssid,
            local_ipv4="10.21.41.20",
            wifi_entry_host="10.21.41.1",
            identity_candidates=("10.21.41.1", "10.21.33.103"),
            companion_candidates=("10.21.33.106",),
            detail="WLAN 2: 10.21.41.20 -> 10.21.41.1",
        )

    @staticmethod
    def _identity(*, hashes: bool = True) -> NodeEvidence:
        return NodeEvidence(
            host="10.21.41.1",
            role="identity_ecan",
            reachable=True,
            authenticated=True,
            services={
                "motion_master.service": "active",
                "robot_server.service": "active",
            },
            ecan_link="lower_up",
            ecan_rx_delta=246,
            file_hashes=dict(CD1_EXISTING_FACTORY_HASHES) if hashes else {},
            capabilities=REQUIRED_ISOLATOR_CAPABILITIES if hashes else (),
        )

    @staticmethod
    def _companion(*, feedback_count: int = 16) -> NodeEvidence:
        return NodeEvidence(
            host="10.21.33.106",
            role="ros_sdk_companion",
            reachable=True,
            authenticated=True,
            ros2_available=True,
            sdk_mode_service=True,
            joints_command_topic=True,
            feedback_topic=True,
            feedback_joint_count=feedback_count,
            feedback_status_ok_count=feedback_count,
        )

    def test_s10_26_factory_chain_is_selected_when_every_gate_passes(self) -> None:
        profile = build_compatibility_profile(
            self._pc(),
            self._identity(),
            self._companion(),
            now=datetime(2026, 7, 31, tzinfo=timezone.utc),
        )
        self.assertEqual(profile.device_class, "s10_26_legacy_factory_compatible")
        self.assertEqual(profile.feedback_state, "healthy_16_of_16")
        self.assertEqual(profile.selected_motion_route, FACTORY_ECAN_ROUTE)
        self.assertTrue(profile.motion_allowed)
        self.assertEqual(profile.route(FACTORY_ECAN_ROUTE).status, SUPPORTED)
        sdk = profile.route(GLOBAL_SDK_ROUTE)
        self.assertEqual(sdk.status, UNSUPPORTED_ISOLATED)
        self.assertIn("16槽", sdk.reason)
        self.assertIn("command=0返回-1", sdk.reason)
        self.assertIn("zero-hold", sdk.reason)
        self.assertIn("/MOTION_SDK_MODE", sdk.reason)

    def test_s10_pro_029_sdk_only_shape_is_fail_closed(self) -> None:
        profile = build_compatibility_profile(
            self._pc("S10 PRO-029-5G"),
            self._identity(hashes=False),
            self._companion(),
        )
        self.assertEqual(profile.device_class, "s10_pro_029_split_sdk_like")
        self.assertEqual(profile.selected_motion_route, NO_MOTION_ROUTE)
        self.assertFalse(profile.motion_allowed)
        self.assertEqual(profile.route(FACTORY_ECAN_ROUTE).status, BLOCKED)
        self.assertIn("哈希不匹配", profile.block_reason)
        self.assertIn("S10 PRO-029", profile.block_reason)
        self.assertEqual(
            profile.route(GLOBAL_SDK_ROUTE).status,
            UNSUPPORTED_ISOLATED,
        )
        navcmd = profile.route(VENDOR_NAVCMD_ROUTE)
        self.assertEqual(navcmd.status, FAILED_NO_EFFECTIVE_MOTION)
        self.assertIn("各实际发布58次", navcmd.reason)
        self.assertIn("PSEUDO_MOTION失败", navcmd.reason)
        self.assertIn("停止确认未通过", navcmd.reason)
        steer = profile.route(VENDOR_STEER_STATE0_ROUTE)
        self.assertEqual(steer.status, FAILED_NO_EFFECTIVE_MOTION)
        self.assertIn("HandlerSteer", steer.reason)
        self.assertIn("UpdateVelocity(..., true)", steer.reason)
        self.assertIn("没有把/NAV_CMD绑定", steer.reason)
        self.assertIn("GAIT/STEER各发布60次", steer.reason)
        self.assertIn("停止确认通过", steer.reason)
        self.assertIn("motion_state/gait全程为0", steer.reason)
        cart = profile.route(VENDOR_CART_STATE16_ROUTE)
        self.assertEqual(cart.status, "unverified")
        self.assertIn("data.state:int32", cart.reason)
        self.assertIn("0x10=小车移动", cart.reason)
        self.assertIn("UpdateTargetMode", cart.reason)
        self.assertIn("0x1001名为“基础-平地”", cart.reason)
        self.assertIn("CD1CargoPolicy", cart.reason)
        self.assertIn("/MOTION_STATE 0x10 -> /STEER", cart.reason)
        self.assertIn("GAIT发布必须为0", cart.reason)
        self.assertIn("entry 1.5秒", cart.reason)
        self.assertIn("停止>=0.6秒", cart.reason)
        schedule = next(
            item
            for item in profile.conclusions
            if item.subject == "vendor_cart_motion_state16_schedule"
        )
        self.assertEqual(schedule.status, "not_scheduled_yet")
        self.assertIn("LIVE_CART_PROBE=False", schedule.detail)
        self.assertIn("不是route failure", schedule.detail)
        zero_hold = next(
            item
            for item in profile.conclusions
            if item.subject == "wheel_zero_hold_sdk_hazard"
        )
        self.assertEqual(zero_hold.status, "failed")
        self.assertIn("LIVE_ZERO_HOLD_ENABLED=False", zero_hold.detail)
        self.assertIn("no_verified_motion_route", zero_hold.detail)
        high_level = next(
            item
            for item in profile.conclusions
            if item.subject == "wheel_high_level_only_audit"
        )
        self.assertEqual(high_level.status, "success")
        self.assertIn("MOTION_LAYER_HIGH_LEVEL_ONLY", high_level.detail)
        self.assertIn("StdSrvInt32", high_level.detail)
        self.assertIn("计数固定为0", high_level.detail)
        handoff = profile.route(FACTORY_SNIFFER_HANDOFF_ROUTE)
        self.assertEqual(handoff.status, FAILED_FEEDBACK_LOST_BEFORE_MOTION)
        self.assertIn("TORQUE_GUARD_FEEDBACK_LOST", handoff.reason)
        self.assertIn("age=5.150s", handoff.reason)
        self.assertIn("raw sniffer只取得27帧后停更", handoff.reason)
        self.assertIn("运动命令开始前", handoff.reason)
        shared_listener = profile.route(STREAMED_WRITER_SHARED_LISTENER_ROUTE)
        self.assertEqual(
            shared_listener.status,
            FAILED_FEEDBACK_LOST_BEFORE_MOTION,
        )
        self.assertIn("age=1.322s", shared_listener.reason)
        self.assertIn("超过0.75s门限", shared_listener.reason)
        self.assertIn("未进入BEGIN", shared_listener.reason)
        bypass = profile.route(STREAMED_WRITER_BYPASS_GAIN_ROUTE)
        self.assertEqual(bypass.status, "unverified")
        self.assertIn("CD1_BYPASS_VENDOR_GAIN_GATE", bypass.reason)
        self.assertIn("direct-writer + smoke + J1-only", bypass.reason)
        self.assertIn("电脑端24项测试", bypass.reason)
        memfd_policy = next(
            item
            for item in profile.conclusions
            if item.subject == "robot_side_memfd_compile_policy"
        )
        self.assertIn("明确禁止机器狗内编译", memfd_policy.detail)
        self.assertIn("未经新的明确授权", memfd_policy.detail)

    def test_029_stays_blocked_even_if_legacy_files_were_copied_to_it(self) -> None:
        profile = build_compatibility_profile(
            self._pc("S10 PRO-029-5G"),
            self._identity(hashes=True),
            self._companion(),
        )
        self.assertTrue(profile.factory_hashes_match)
        self.assertTrue(profile.factory_capabilities_match)
        self.assertFalse(profile.factory_model_verified)
        self.assertFalse(profile.motion_allowed)
        self.assertIn("不能因文件存在", profile.block_reason)
        recovery = next(
            item
            for item in profile.conclusions
            if item.subject == "029_feedback_recovery_history"
        )
        self.assertEqual(recovery.status, "success")
        self.assertIn("/JOINTS/POWER command=1 result=0", recovery.detail)
        self.assertIn("不因此解锁", recovery.detail)

    def test_029_j2_reverse_pause_is_physical_evidence_not_isolated_success(self) -> None:
        profile = build_compatibility_profile(
            self._pc("S10 PRO-029-5G"),
            self._identity(hashes=True),
            self._companion(),
        )
        evidence = next(
            item
            for item in profile.conclusions
            if item.subject == "029_factory_leg1_j2_reverse_pause"
        )
        self.assertEqual(evidence.status, PHYSICAL_LINK_CONFIRMED_BELOW_ACCEPTANCE)
        self.assertIn("mask=0x2", evidence.detail)
        self.assertIn("18.172Nm", evidence.detail)
        self.assertIn("0.09~0.26rad", evidence.detail)
        self.assertFalse(profile.motion_allowed)
        self.assertEqual(profile.selected_motion_route, NO_MOTION_ROUTE)

    def test_unresolved_critical_and_feedback_timeouts_are_hard_blocks(self) -> None:
        identity = NodeEvidence(
            **{
                **self._identity().__dict__,
                "health_alerts": (
                    "core_critical_unresolved",
                    "joint_feedback_timeout_count=37",
                ),
            }
        )
        profile = build_compatibility_profile(
            self._pc("S10 PRO-029-5G"),
            identity,
            self._companion(),
        )
        self.assertEqual(profile.feedback_state, "healthy_16_of_16")
        self.assertFalse(profile.motion_allowed)
        self.assertIn("core_critical_unresolved", profile.block_reason)
        alert = next(
            item
            for item in profile.conclusions
            if item.subject == "identity_health_alerts"
        )
        self.assertEqual(alert.status, "failed")

    def test_sleeping_or_silent_feedback_blocks_even_exact_legacy_files(self) -> None:
        profile = build_compatibility_profile(
            self._pc(),
            self._identity(),
            self._companion(feedback_count=0),
        )
        self.assertEqual(profile.feedback_state, "silent_no_frames")
        self.assertEqual(profile.sleep_state, "sleeping_or_feedback_silent")
        self.assertFalse(profile.motion_allowed)
        self.assertIn("未取得16/16", profile.block_reason)

    def test_conflicting_sender_blocks_factory_route(self) -> None:
        companion = NodeEvidence(
            **{
                **self._companion().__dict__,
                "conflicts": ("python3 live_sdk_motion",),
            }
        )
        profile = build_compatibility_profile(
            self._pc(),
            self._identity(),
            companion,
        )
        self.assertFalse(profile.motion_allowed)
        self.assertIn("冲突程序", profile.block_reason)

    def test_low_companion_cpu_blocks_factory_route(self) -> None:
        companion = NodeEvidence(
            **{
                **self._companion().__dict__,
                "cpu_idle_percent": 12.0,
                "memory_available_mb": 4096,
            }
        )
        profile = build_compatibility_profile(
            self._pc(),
            self._identity(),
            companion,
        )
        self.assertFalse(profile.motion_allowed)
        self.assertIn("companion节点CPU idle仅12%", profile.block_reason)

    def test_profile_bundle_is_pc_side_and_shared_to_all_pages(self) -> None:
        profile = build_compatibility_profile(
            self._pc(),
            self._identity(),
            self._companion(),
        )
        with tempfile.TemporaryDirectory() as temp_dir:
            paths = write_profile_bundle(profile, Path(temp_dir))
            payload = json.loads(paths["json"].read_text(encoding="utf-8"))
            text = paths["txt"].read_text(encoding="utf-8")
            events = paths["events"].read_text(encoding="utf-8").splitlines()
        self.assertTrue(payload["motion_allowed"])
        self.assertIn("发送路线能力矩阵", text)
        self.assertIn("不发布/JOINTS_CMD", text)
        self.assertEqual(len(events), len(profile.conclusions))
        for line in events:
            event = json.loads(line)
            self.assertEqual(event["audiences"], ["root", "wheel", "multi_joint"])

    def test_robot_refuses_existing_controller_when_profile_has_no_route(self) -> None:
        profile = build_compatibility_profile(
            self._pc("S10 PRO-029-5G"),
            self._identity(),
            self._companion(),
        )
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._compatibility_profile = profile
        robot._run = Mock(return_value=(0, "EXISTING_FACTORY_READY"))  # type: ignore[method-assign]
        with self.assertRaisesRegex(RobotError, "失败闭锁"):
            robot.select_existing_factory_controller("/home/user/swing-leg-test")
        robot._run.assert_not_called()  # type: ignore[union-attr]

    def test_main_program_rechecks_profile_before_start_and_never_deploys(self) -> None:
        source = (ROOT / "ui" / "main_window.py").read_text(encoding="utf-8")
        deploy = source[source.index("    def _deploy("):source.index("    def _start_test(")]
        start = source[source.index("    def _start_test("):source.index("    def _stop_test(")]
        self.assertIn("detect_compatibility(", deploy)
        self.assertIn("select_existing_factory_controller(", deploy)
        self.assertNotIn("self.robot.deploy(", deploy)
        self.assertIn("detect_compatibility(", start)
        self.assertIn("if not profile.motion_allowed:", start)
        self.assertLess(
            start.index("detect_compatibility("),
            start.index("start_factory_motion("),
        )

    def test_connected_bottom_layer_cannot_bypass_blocked_profile(self) -> None:
        profile = build_compatibility_profile(
            self._pc("S10 PRO-029-5G"),
            self._identity(),
            self._companion(),
        )
        transport = Mock()
        transport.is_active.return_value = True
        client = Mock()
        client.get_transport.return_value = transport
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._client = client
        robot._compatibility_profile = profile
        robot._deployed_dir = "/home/user/swing-leg-test"
        with self.assertRaisesRegex(RobotError, "任何页面均不得绕过"):
            robot.start_factory_motion(
                "/home/user/swing-leg-test",
                [1],
                [1],
                {"motion_seconds": 4.0},
                "",
            )
        with self.assertRaisesRegex(RobotError, "unsupported_for_isolated_joint"):
            robot.start_sdk_motion(
                "/home/user/swing-leg-test",
                [1],
                [1],
                {"motion_seconds": 4.0},
            )


if __name__ == "__main__":
    unittest.main()
