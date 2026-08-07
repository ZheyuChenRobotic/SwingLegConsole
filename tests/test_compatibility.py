from __future__ import annotations

import json
import tempfile
import threading
import time
import unittest
from dataclasses import replace
from datetime import datetime, timezone
from pathlib import Path
from unittest.mock import Mock

from controller.compatibility import (
    BLOCKED,
    CD1_EXISTING_FACTORY_HASHES,
    S10_26_LEGACY_DRY_RUN_UNSAFE_HASHES,
    S10_26_NOARG_VENDOR_DEFAULT_CONFIG_UNSAFE_HASHES,
    FACTORY_ECAN_ROUTE,
    FACTORY_SINGLE_RUN_OPERATION,
    FATIGUE_RUNTIME_OPERATION,
    LIMIT_EXPLORATION_OPERATION,
    WHEEL_LOW_SPEED_OPERATION,
    FACTORY_SNIFFER_HANDOFF_ROUTE,
    FAILED_FEEDBACK_LOST_AFTER_MOTION,
    FAILED_FEEDBACK_LOST_BEFORE_MOTION,
    FAILED_NO_EFFECTIVE_MOTION,
    GLOBAL_SDK_ROUTE,
    NO_MOTION_ROUTE,
    REFERENCE_RUNTIME_ISOLATOR_CAPABILITIES,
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
from controller.reference_runtime import DebugTraceRecorder, create_fatigue_plan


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

        for capability in REFERENCE_RUNTIME_ISOLATOR_CAPABILITIES:
            self.assertIn(capability, script)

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
                "RUNTIME_SERVICE_CONTROL\tsudo systemctl stop ecan_master.service",
                "RUNTIME_DYNAMIC_LIBRARY\tlibecanmaster.so",
                "RUNTIME_ECAN_API\tSetJointsCMD",
                "RUNTIME_CONFIG_FIELD\tkp",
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
        self.assertEqual(
            node.runtime_service_controls,
            ("systemctl stop ecan_master.service",),
        )
        self.assertIn("library:libecanmaster.so", node.runtime_dynamic_libraries)
        self.assertEqual(node.runtime_config_fields, ("kp",))
        self.assertEqual(node.runtime_audit_risk, "process_side_effect_hazard")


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
        self.assertEqual(
            profile.route(FACTORY_ECAN_ROUTE).verified_operations,
            (FACTORY_SINGLE_RUN_OPERATION,),
        )
        sdk = profile.route(GLOBAL_SDK_ROUTE)
        self.assertEqual(sdk.status, UNSUPPORTED_ISOLATED)
        self.assertIn("16槽", sdk.reason)
        self.assertIn("command=0返回-1", sdk.reason)
        self.assertIn("zero-hold", sdk.reason)
        self.assertIn("/MOTION_SDK_MODE", sdk.reason)

    def test_legacy_dry_run_failure_fingerprint_never_unlocks_factory_route(self) -> None:
        identity = replace(
            self._identity(hashes=False),
            file_hashes=dict(S10_26_LEGACY_DRY_RUN_UNSAFE_HASHES),
            capabilities=("CD1_REQUIRE_EXCLUSIVE_GATE",),
        )
        profile = build_compatibility_profile(
            self._pc(), identity, self._companion()
        )
        self.assertFalse(profile.motion_allowed)
        self.assertEqual(profile.selected_motion_route, NO_MOTION_ROUTE)
        self.assertEqual(profile.route(FACTORY_ECAN_ROUTE).status, BLOCKED)
        self.assertIn("output-blocked diagnostic failure", profile.block_reason)

    def test_noarg_vendor_runtime_failure_is_not_reopened_by_recovery(self) -> None:
        identity = replace(
            self._identity(hashes=False),
            file_hashes=dict(S10_26_NOARG_VENDOR_DEFAULT_CONFIG_UNSAFE_HASHES),
            capabilities=("CD1_REQUIRE_EXCLUSIVE_GATE",),
        )
        profile = build_compatibility_profile(
            self._pc(), identity, self._companion()
        )
        self.assertFalse(profile.motion_allowed)
        self.assertIn("no-argument default-INI vendor run", profile.block_reason)
        conclusion = next(
            item
            for item in profile.conclusions
            if item.subject == "s10_26_noarg_vendor_default_config"
        )
        self.assertEqual(conclusion.status, "failed")
        self.assertIn("failed_runtime_side_effect", conclusion.detail)

    def test_new_026_runtime_hazard_blocks_only_its_runner_route(self) -> None:
        identity = replace(
            self._identity(hashes=False),
            runtime_service_controls=("systemctl stop ecan_master.service",),
            runtime_ecan_api_markers=("library:libecanmaster.so",),
            runtime_dynamic_libraries=("library:libecanmaster.so",),
            runtime_config_fields=("kp", "kd", "enable_legs_mask"),
            runtime_audit_risk="process_side_effect_hazard",
        )
        profile = build_compatibility_profile(
            self._pc(), identity, self._companion()
        )
        self.assertEqual(
            profile.device_class,
            "s10_26_variant_runtime_audit_required",
        )
        self.assertFalse(profile.motion_allowed)
        self.assertEqual(profile.selected_motion_route, NO_MOTION_ROUTE)
        self.assertEqual(profile.route(FACTORY_ECAN_ROUTE).status, BLOCKED)
        self.assertIn("仅禁用该运行器启动路线", profile.block_reason)
        evidence = next(
            item
            for item in profile.conclusions
            if item.subject == "vendor_runtime_static_audit"
        )
        self.assertEqual(evidence.status, "failed")
        self.assertIn("safe_for_motion", evidence.detail)

    def test_advanced_marker_presence_alone_never_authorizes_fatigue_motion(self) -> None:
        identity = replace(
            self._identity(),
            capabilities=(
                REQUIRED_ISOLATOR_CAPABILITIES
                + REFERENCE_RUNTIME_ISOLATOR_CAPABILITIES
            ),
        )
        profile = build_compatibility_profile(
            self._pc(), identity, self._companion()
        )
        route = profile.route(FACTORY_ECAN_ROUTE)
        self.assertTrue(profile.motion_allowed)
        self.assertEqual(route.verified_operations, (FACTORY_SINGLE_RUN_OPERATION,))
        self.assertNotIn(FATIGUE_RUNTIME_OPERATION, route.verified_operations)
        self.assertNotIn(LIMIT_EXPLORATION_OPERATION, route.verified_operations)
        self.assertNotIn(WHEEL_LOW_SPEED_OPERATION, route.verified_operations)
        conclusion = next(
            item
            for item in profile.conclusions
            if item.subject == "reference_fatigue_runtime_capabilities"
        )
        self.assertEqual(conclusion.status, "success")
        self.assertIn("capability_presence_alone_never_unlocks_motion", conclusion.detail)

    def test_operator_parameters_cannot_self_authorize_new_runtime_operations(self) -> None:
        profile = build_compatibility_profile(
            self._pc(), self._identity(), self._companion()
        )
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._compatibility_profile = profile
        fatigue = robot.build_reference_fatigue_plan(
            ROOT / "resources" / "swing-leg-test-260603.zip",
            [1], [1],
            {"cycle_count": 1, "motion_seconds": 8, "fatigue_route_verified": True},
        )
        limit = robot.build_reference_limit_probe_plan(
            [1], [1], {"limit_route_verified": True}
        )
        wheel = robot.build_reference_wheel_low_speed_plan(
            [1], {"wheel_route_verified": True}
        )
        self.assertFalse(fatigue.execution_allowed)
        self.assertFalse(limit.execution_allowed)
        self.assertFalse(wheel.execution_allowed)

    def test_wheel_fatigue_cycle_includes_two_ramps_and_proven_stops(self) -> None:
        profile = build_compatibility_profile(
            self._pc(), self._identity(), self._companion()
        )
        operations = (
            FACTORY_SINGLE_RUN_OPERATION,
            FATIGUE_RUNTIME_OPERATION,
            WHEEL_LOW_SPEED_OPERATION,
        )
        profile = replace(
            profile,
            routes=tuple(
                replace(item, verified_operations=operations)
                if item.route == FACTORY_ECAN_ROUTE
                else item
                for item in profile.routes
            ),
        )
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._compatibility_profile = profile
        plan = robot.build_reference_fatigue_plan(
            ROOT / "resources" / "swing-leg-test-260603.zip",
            [1],
            [4],
            {
                "cycle_count": 1,
                "motion_seconds": 2.0,
                "wheel_speed": 0.05,
                "wheel_acceleration": 0.03,
                "wheel_stop_confirmation_seconds": 0.60,
                "test_environment_mode": "wheel_fixture",
                "test_environment_acknowledged": True,
            },
        )
        expected = 4.0 * 0.05 / 0.03 + 2.0 * 0.60
        self.assertAlmostEqual(plan.cycle_seconds, expected)
        self.assertIn("two_wheel_ramps", plan.cycle_seconds_adjustment_reason)

    def test_code_installed_adapter_receives_all_profile_authorized_plans(self) -> None:
        profile = build_compatibility_profile(
            self._pc(), self._identity(), self._companion()
        )
        operations = (
            FACTORY_SINGLE_RUN_OPERATION,
            FATIGUE_RUNTIME_OPERATION,
            LIMIT_EXPLORATION_OPERATION,
            WHEEL_LOW_SPEED_OPERATION,
        )
        routes = tuple(
            replace(item, verified_operations=operations)
            if item.route == FACTORY_ECAN_ROUTE
            else item
            for item in profile.routes
        )
        profile = replace(profile, routes=routes)
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._compatibility_profile = profile
        fatigue = robot.build_reference_fatigue_plan(
            ROOT / "resources" / "swing-leg-test-260603.zip",
            [1], [1, 4], {
                "cycle_count": 1,
                "motion_seconds": 8,
                "test_environment_mode": "full_clearance_fixture",
                "test_environment_acknowledged": True,
            },
        )
        limit = robot.build_reference_limit_probe_plan([1], [1], {"cycle_count": 1})
        wheel = robot.build_reference_wheel_low_speed_plan([1], {"wheel_speed": 0.05})
        adapter = Mock()
        adapter.route_name = FACTORY_ECAN_ROUTE
        adapter.verified_operations = frozenset(operations)
        robot.install_reference_runtime_adapter(adapter)
        with tempfile.TemporaryDirectory() as folder:
            trace = DebugTraceRecorder(Path(folder), fatigue.run_id)
            robot.start_reference_runtime(
                remote_dir="/home/user/swing-leg-test",
                fatigue_plan=fatigue,
                limit_plan=limit,
                wheel_plan=wheel,
                parameters={},
                sudo_password="",
                trace=trace,
            )
            self.assertTrue(robot.wait_reference_runtime(2.0))
        adapter.start.assert_called_once()
        self.assertEqual(adapter.start.call_args.kwargs["parameters"], {})
        self.assertFalse(robot.running)
        self.assertEqual(robot.reference_runtime_error, "")

    def test_supervisor_trace_open_failure_rolls_back_before_thread_start(self) -> None:
        profile = build_compatibility_profile(
            self._pc(), self._identity(), self._companion()
        )
        operations = (
            FACTORY_SINGLE_RUN_OPERATION,
            FATIGUE_RUNTIME_OPERATION,
            LIMIT_EXPLORATION_OPERATION,
        )
        profile = replace(
            profile,
            routes=tuple(
                replace(item, verified_operations=operations)
                if item.route == FACTORY_ECAN_ROUTE
                else item
                for item in profile.routes
            ),
        )
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._compatibility_profile = profile
        fatigue = robot.build_reference_fatigue_plan(
            ROOT / "resources" / "swing-leg-test-260603.zip",
            [1],
            [1],
            {
                "cycle_count": 1,
                "motion_seconds": 8,
                "test_environment_mode": "body_joint_fixture",
                "test_environment_acknowledged": True,
            },
        )
        limit = robot.build_reference_limit_probe_plan(
            [1], [1], {"cycle_count": 1}
        )
        adapter = Mock(route_name=FACTORY_ECAN_ROUTE)
        adapter.verified_operations = frozenset(operations)
        robot.install_reference_runtime_adapter(adapter)
        trace = Mock()
        trace.run_id = fatigue.run_id
        trace.record.side_effect = OSError("debug disk full")

        with self.assertRaisesRegex(OSError, "debug disk full"):
            robot.start_reference_runtime(
                remote_dir="/home/user/swing-leg-test",
                fatigue_plan=fatigue,
                limit_plan=limit,
                wheel_plan=None,
                parameters={},
                sudo_password="",
                trace=trace,
            )

        adapter.start.assert_not_called()
        self.assertFalse(robot.running)
        self.assertTrue(robot._reference_runtime_done.is_set())
        self.assertIsNone(robot._reference_runtime_thread)

    def test_reference_runtime_rejects_caller_owned_private_parameters(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        with self.assertRaisesRegex(RobotError, "adapter-owned"):
            robot.start_reference_runtime(
                remote_dir="/home/user/swing-leg-test",
                fatigue_plan=Mock(),
                limit_plan=None,
                wheel_plan=None,
                parameters={"_reference_runtime": True},
                sudo_password="",
                trace=Mock(),
            )
        self.assertFalse(robot.running)

    def test_reference_runtime_supervisor_remains_stoppable_for_long_runs(self) -> None:
        profile = build_compatibility_profile(
            self._pc(), self._identity(), self._companion()
        )
        operations = (
            FACTORY_SINGLE_RUN_OPERATION,
            FATIGUE_RUNTIME_OPERATION,
            LIMIT_EXPLORATION_OPERATION,
        )
        profile = replace(
            profile,
            routes=tuple(
                replace(item, verified_operations=operations)
                if item.route == FACTORY_ECAN_ROUTE
                else item
                for item in profile.routes
            ),
        )
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._compatibility_profile = profile
        fatigue = robot.build_reference_fatigue_plan(
            ROOT / "resources" / "swing-leg-test-260603.zip",
            [1], [1], {
                "cycle_count": 1,
                "motion_seconds": 8,
                "test_environment_mode": "body_joint_fixture",
                "test_environment_acknowledged": True,
            },
        )
        limit = robot.build_reference_limit_probe_plan(
            [1], [1], {"cycle_count": 1}
        )

        class BlockingAdapter:
            route_name = FACTORY_ECAN_ROUTE
            verified_operations = frozenset(operations)

            def __init__(self) -> None:
                self.started = threading.Event()
                self.cancel_seen = threading.Event()

            def start(self, _connection: RobotConnection, **kwargs: object) -> None:
                cancel_requested = kwargs["cancel_requested"]
                self.started.set()
                deadline = time.monotonic() + 2.0
                while time.monotonic() < deadline:
                    if callable(cancel_requested) and cancel_requested():
                        self.cancel_seen.set()
                        return
                    time.sleep(0.005)
                raise AssertionError("supervisor cancellation was not delivered")

        adapter = BlockingAdapter()
        robot.install_reference_runtime_adapter(adapter)
        with tempfile.TemporaryDirectory() as folder:
            robot.start_reference_runtime(
                remote_dir="/home/user/swing-leg-test",
                fatigue_plan=fatigue,
                limit_plan=limit,
                wheel_plan=None,
                parameters={},
                sudo_password="",
                trace=DebugTraceRecorder(Path(folder), fatigue.run_id),
            )
            self.assertTrue(adapter.started.wait(1.0))
            self.assertTrue(robot.running)
            self.assertTrue(robot.request_reference_runtime_cancel())
            self.assertTrue(robot.wait_reference_runtime(2.0))
        self.assertTrue(adapter.cancel_seen.is_set())
        self.assertFalse(robot.running)
        self.assertFalse(robot.request_reference_runtime_cancel())

    def test_start_rechecks_operations_from_the_latest_profile(self) -> None:
        profile = build_compatibility_profile(
            self._pc(), self._identity(), self._companion()
        )
        all_operations = (
            FACTORY_SINGLE_RUN_OPERATION,
            FATIGUE_RUNTIME_OPERATION,
            LIMIT_EXPLORATION_OPERATION,
        )
        authorized_routes = tuple(
            replace(item, verified_operations=all_operations)
            if item.route == FACTORY_ECAN_ROUTE
            else item
            for item in profile.routes
        )
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._compatibility_profile = replace(profile, routes=authorized_routes)
        fatigue = robot.build_reference_fatigue_plan(
            ROOT / "resources" / "swing-leg-test-260603.zip",
            [1], [1], {
                "cycle_count": 1,
                "motion_seconds": 8,
                "test_environment_mode": "body_joint_fixture",
                "test_environment_acknowledged": True,
            },
        )
        limit = robot.build_reference_limit_probe_plan([1], [1], {"cycle_count": 1})
        adapter = Mock(route_name=FACTORY_ECAN_ROUTE)
        adapter.verified_operations = frozenset(all_operations)
        robot.install_reference_runtime_adapter(adapter)
        # Simulate a fresh read-only probe revoking the operation after plans
        # were created but before the sender was entered.
        robot._compatibility_profile = profile
        with tempfile.TemporaryDirectory() as folder:
            with self.assertRaisesRegex(RobotError, "lacks verified operations"):
                robot.start_reference_runtime(
                    remote_dir="/home/user/swing-leg-test",
                    fatigue_plan=fatigue,
                    limit_plan=limit,
                    wheel_plan=None,
                    parameters={},
                    sudo_password="",
                    trace=DebugTraceRecorder(Path(folder), fatigue.run_id),
                )
        adapter.start.assert_not_called()

    def test_start_rejects_a_stale_compatibility_profile(self) -> None:
        profile = build_compatibility_profile(
            self._pc(), self._identity(), self._companion()
        )
        operations = (FACTORY_SINGLE_RUN_OPERATION, FATIGUE_RUNTIME_OPERATION)
        profile = replace(
            profile,
            generated_at="2020-01-01T00:00:00+00:00",
            routes=tuple(
                replace(item, verified_operations=operations)
                if item.route == FACTORY_ECAN_ROUTE
                else item
                for item in profile.routes
            ),
        )
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._compatibility_profile = profile
        # Build directly because the stale profile is still allowed to create
        # a local plan; only an execution start must require freshness.
        fatigue = create_fatigue_plan(
            ROOT / "resources" / "swing-leg-test-260603.zip",
            legs=[1], joints=[1], cycle_count=1, cycle_seconds=8,
            route_motion_allowed=True, route_name=FACTORY_ECAN_ROUTE,
            fatigue_route_verified=True,
            test_environment_mode="body_joint_fixture",
            test_environment_acknowledged=True,
        )
        adapter = Mock(route_name=FACTORY_ECAN_ROUTE)
        adapter.verified_operations = frozenset(operations)
        robot.install_reference_runtime_adapter(adapter)
        with tempfile.TemporaryDirectory() as folder:
            with self.assertRaisesRegex(RobotError, "stale"):
                robot.start_reference_runtime(
                    remote_dir="/home/user/swing-leg-test",
                    fatigue_plan=fatigue,
                    limit_plan=None,
                    wheel_plan=None,
                    parameters={},
                    sudo_password="",
                    trace=DebugTraceRecorder(Path(folder), fatigue.run_id),
                )

    def test_start_rejects_a_debug_trace_from_another_plan(self) -> None:
        profile = build_compatibility_profile(
            self._pc(), self._identity(), self._companion()
        )
        operations = (FACTORY_SINGLE_RUN_OPERATION, FATIGUE_RUNTIME_OPERATION)
        profile = replace(
            profile,
            routes=tuple(
                replace(item, verified_operations=operations)
                if item.route == FACTORY_ECAN_ROUTE
                else item
                for item in profile.routes
            ),
        )
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._compatibility_profile = profile
        fatigue = robot.build_reference_fatigue_plan(
            ROOT / "resources" / "swing-leg-test-260603.zip",
            [1], [4], {
                "cycle_count": 1,
                "motion_seconds": 8,
                "test_environment_mode": "wheel_fixture",
                "test_environment_acknowledged": True,
            },
        )
        wheel = robot.build_reference_wheel_low_speed_plan(
            [1], {"wheel_speed": 0.05}
        )
        with tempfile.TemporaryDirectory() as folder:
            with self.assertRaisesRegex(RobotError, "run_id"):
                robot.start_reference_runtime(
                    remote_dir="/home/user/swing-leg-test",
                    fatigue_plan=fatigue,
                    limit_plan=None,
                    wheel_plan=wheel,
                    parameters={},
                    sudo_password="",
                    trace=DebugTraceRecorder(Path(folder), "different-plan"),
                )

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
        cart = profile.route("vendor_cart_motion_state16")
        self.assertIsNotNone(cart)
        self.assertEqual(cart.status, "failed_unsafe_nonisolated_motion")
        self.assertIn("51.897812", cart.reason)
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
        self.assertEqual(cart.status, "failed_unsafe_nonisolated_motion")
        self.assertIn("data.state:int32", cart.reason)
        self.assertIn("0x10=小车移动", cart.reason)
        self.assertIn("UpdateTargetMode", cart.reason)
        self.assertIn("0x1001名为“基础-平地”", cart.reason)
        self.assertIn("CD1CargoPolicy", cart.reason)
        self.assertIn("failed_unsafe_nonisolated_motion", cart.reason)
        self.assertIn("release_ok=0", cart.reason)
        self.assertIn("双锁释放", cart.reason)
        schedule = next(
            item
            for item in profile.conclusions
            if item.subject == "vendor_cart_motion_state16_schedule"
        )
        self.assertEqual(schedule.status, "failed")
        self.assertIn("全身非隔离运动", schedule.detail)
        self.assertIn("恢复健康不撤销危险结论", schedule.detail)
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
        self.assertEqual(bypass.status, FAILED_FEEDBACK_LOST_AFTER_MOTION)
        self.assertIn("5.107", bypass.reason)
        self.assertIn("0.880", bypass.reason)
        self.assertIn("burst3", bypass.reason)
        self.assertIn("failed_feedback_lost_after_motion", bypass.reason)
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
            history = paths["history"].read_text(encoding="utf-8")
        self.assertTrue(payload["motion_allowed"])
        self.assertIn("CompatibilityProfile history entry", history)
        self.assertIn("factory_hashes=", history)
        self.assertIn("selected_motion_route=", history)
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

    def test_main_program_hash_syncs_runtime_and_rechecks_profile_before_start(self) -> None:
        source = (ROOT / "ui" / "main_window.py").read_text(encoding="utf-8")
        deploy = source[source.index("    def _deploy("):source.index("    def _start_test(")]
        start = source[source.index("    def _start_test("):source.index("    def _stop_test(")]
        self.assertIn("ensure_ecan_runtime(", deploy)
        self.assertIn("ensure_runtime_directory_uploaded(", deploy)
        self.assertIn("ensure_temperature_feedback_tap(", deploy)
        self.assertNotIn("self.robot.deploy(", deploy)
        self.assertIn("detect_compatibility(", start)
        self.assertIn("if not profile.motion_allowed:", start)
        self.assertLess(
            start.index("detect_compatibility("),
            start.index("start_reference_runtime("),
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
