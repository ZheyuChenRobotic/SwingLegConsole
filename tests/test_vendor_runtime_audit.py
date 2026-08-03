from __future__ import annotations

import unittest

from controller.vendor_runtime_audit import (
    PROCESS_SIDE_EFFECT_HAZARD,
    SAFE_TO_AUDIT,
    UNKNOWN,
    audit_vendor_runtime,
)


class VendorRuntimeAuditTests(unittest.TestCase):
    def test_service_stop_is_a_process_side_effect_hazard(self) -> None:
        report = audit_vendor_runtime(
            "sudo systemctl stop ecan_master.service\n"
            "sudo systemctl stop rl_deploy.service\n"
            "sendto recvfrom socket libecanmaster.so\n"
            "kp= kd= swing_freq=",
            "Dynamic section: NEEDED Shared library: [libecanmaster.so]",
        )

        self.assertEqual(report.risk_classification, PROCESS_SIDE_EFFECT_HAZARD)
        self.assertEqual(
            report.service_control_markers,
            ("systemctl stop ecan_master.service", "systemctl stop rl_deploy.service"),
        )
        self.assertIn("library:libecanmaster.so", report.ecan_api_markers)
        self.assertIn("api:sendto", report.ecan_api_markers)
        self.assertEqual(report.config_fields, ("kp", "kd", "swing_freq"))
        self.assertFalse(report.safe_for_motion)

    def test_nul_separated_command_is_still_detected(self) -> None:
        report = audit_vendor_runtime(b"sudo\x00systemctl\x00restart\x00ecan_master.service")

        self.assertEqual(report.risk_classification, PROCESS_SIDE_EFFECT_HAZARD)
        self.assertEqual(report.service_control_markers, ("systemctl restart ecan_master.service",))

    def test_ecan_runtime_without_service_control_is_safe_to_audit_only(self) -> None:
        report = audit_vendor_runtime(
            "libecanmaster.so PF_CAN CAN_RAW sendto recvfrom",
            "NEEDED Shared library: [libecanmaster.so]",
            "kp=80\nkd=4\nenable_legs_mask=0x1\n",
        )

        self.assertEqual(report.risk_classification, SAFE_TO_AUDIT)
        self.assertEqual(report.service_control_markers, ())
        self.assertIn("token:PF_CAN", report.ecan_api_markers)
        self.assertEqual(report.config_fields, ("kp", "kd", "enable_legs_mask"))
        self.assertFalse(report.safe_for_motion)
        self.assertIn("does not authorise motion", report.reason)

    def test_generic_socket_symbols_are_insufficient(self) -> None:
        report = audit_vendor_runtime("socket sendto recvfrom")

        self.assertEqual(report.risk_classification, UNKNOWN)
        self.assertEqual(
            report.ecan_api_markers,
            ("api:socket", "api:sendto", "api:recvfrom"),
        )

    def test_empty_evidence_is_unknown(self) -> None:
        report = audit_vendor_runtime(None, None, None)

        self.assertEqual(report.risk_classification, UNKNOWN)
        self.assertEqual(report.config_fields, ())
        self.assertEqual(report.dynamic_library_markers, ())

    def test_dynamic_library_markers_are_normalised_and_unique(self) -> None:
        report = audit_vendor_runtime(
            "",
            "libecanmaster.so libfoo.so.1 libecanmaster.so",
        )

        self.assertEqual(report.risk_classification, SAFE_TO_AUDIT)
        self.assertEqual(
            report.dynamic_library_markers,
            ("library:libecanmaster.so", "library:libfoo.so.1"),
        )

    def test_config_values_are_not_returned(self) -> None:
        report = audit_vendor_runtime(
            "libecanmaster.so",
            config_text="kp=100\nhipx_pos_list=0.1,0.2\nkp=90\n",
        )

        self.assertEqual(report.config_fields, ("kp", "hipx_pos_list"))
        self.assertNotIn("100", repr(report.config_fields))

    def test_as_dict_is_profile_serialisable(self) -> None:
        report = audit_vendor_runtime("libecanmaster.so", config_text="kd=4")
        payload = report.as_dict()

        self.assertEqual(payload["risk_classification"], SAFE_TO_AUDIT)
        self.assertEqual(payload["config_fields"], ["kd"])
        self.assertEqual(payload["safe_for_motion"], False)


if __name__ == "__main__":
    unittest.main()
