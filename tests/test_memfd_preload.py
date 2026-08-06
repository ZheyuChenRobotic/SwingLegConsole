from __future__ import annotations

import unittest
from pathlib import Path

from tools.memfd_preload import (
    COMPAT_SOURCE,
    ISOLATOR_SOURCE,
    MEMFD_LAUNCHER,
    MEMFD_ISOLATOR_LAUNCHER,
    build_memfd_factory_command,
    build_memfd_isolator_factory_command,
    build_memfd_isolator_factory_stream,
    build_memfd_isolator_program,
)


class MemfdPreloadTests(unittest.TestCase):
    def test_compat_only_removes_the_unsupported_vendor_flag(self) -> None:
        source = COMPAT_SOURCE.read_text(encoding="utf-8")
        self.assertIn("0x80000000U", source)
        self.assertIn("original & ~kUnsupportedVendorFlag", source)
        self.assertIn("dlsym(RTLD_NEXT, \"recvfrom\")", source)
        self.assertIn("CD1_RECVFROM_COMPAT_ACTIVE", source)

    def test_launcher_builds_only_to_anonymous_memory(self) -> None:
        self.assertIn("os.memfd_create", MEMFD_LAUNCHER)
        self.assertIn('f"/proc/self/fd/{descriptor}"', MEMFD_LAUNCHER)
        self.assertIn('"-pipe"', MEMFD_LAUNCHER)
        self.assertIn("os.execve(factory", MEMFD_LAUNCHER)
        for forbidden in (
            "tempfile",
            "NamedTemporaryFile",
            "/tmp/",
            "/dev/shm/",
            "open(",
            "unlink(",
        ):
            with self.subTest(forbidden=forbidden):
                self.assertNotIn(forbidden, MEMFD_LAUNCHER)

    def test_existing_isolator_precedes_the_compat_shim(self) -> None:
        self.assertIn(
            'environment["LD_PRELOAD"] = f"{isolator}:{memory_path}"',
            MEMFD_LAUNCHER,
        )
        command = build_memfd_factory_command(
            "/home/user/swing-leg-test/swing_leg_run",
            "/home/user/swing-leg-test/libcd1_factory_joint_isolator.so",
        )
        self.assertIn("python3 -c", command)
        self.assertIn("swing_leg_run", command)
        self.assertIn("libcd1_factory_joint_isolator.so", command)
        self.assertNotIn(".upload", command)

    def test_payloads_remain_pc_files(self) -> None:
        root = Path(__file__).resolve().parents[1]
        self.assertTrue(COMPAT_SOURCE.is_file())
        self.assertEqual(COMPAT_SOURCE.parent, root / "payload")

    def test_full_isolator_is_compiled_only_to_anonymous_memory(self) -> None:
        self.assertTrue(ISOLATOR_SOURCE.is_file())
        self.assertIn("os.memfd_create", MEMFD_ISOLATOR_LAUNCHER)
        self.assertIn('"persistent_robot_write=0 cleanup=exec_exit"', MEMFD_ISOLATOR_LAUNCHER)
        self.assertIn('environment["LD_PRELOAD"] = memory_path', MEMFD_ISOLATOR_LAUNCHER)
        self.assertIn('"-pthread"', MEMFD_ISOLATOR_LAUNCHER)
        for forbidden in (
            "tempfile",
            "NamedTemporaryFile",
            "/tmp/",
            "/dev/shm/",
            "unlink(",
        ):
            with self.subTest(forbidden=forbidden):
                self.assertNotIn(forbidden, MEMFD_ISOLATOR_LAUNCHER)

    def test_full_isolator_command_contains_no_named_robot_payload(self) -> None:
        command = build_memfd_isolator_factory_command(
            "/home/user/swing-leg-test/swing_leg_run"
        )
        self.assertIn("python3 -c", command)
        self.assertIn("swing_leg_run", command)
        self.assertNotIn(".upload", command)
        self.assertNotIn("cd1_factory_joint_isolator.cpp", command)

    def test_full_isolator_can_be_streamed_without_large_argv(self) -> None:
        program = build_memfd_isolator_program("/bin/true")
        self.assertIn("factory = '/bin/true'", program)
        self.assertNotIn("sys.argv[1:3]", program)
        stream = build_memfd_isolator_factory_stream("/bin/true")
        self.assertTrue(stream.startswith("python3 -u - <<'CD1_MEMFD_PY'"))
        self.assertTrue(stream.endswith("\nCD1_MEMFD_PY"))


if __name__ == "__main__":
    unittest.main()
