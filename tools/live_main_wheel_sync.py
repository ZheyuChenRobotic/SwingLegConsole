from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path


PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from controller.connection_defaults import load_cd1_connection_defaults
from controller.robot import RobotConnection


REMOTE_DIR = "/home/user/swing-leg-test"
FACTORY_ARCHIVE = PROJECT_ROOT / "resources" / "swing-leg-test-260603.zip"
FACTORY_BINARY = PROJECT_ROOT.parent / "swing-leg-test-260603" / "swing_leg_run"
FACTORY_CONFIG = PROJECT_ROOT.parent / "swing-leg-test-260603" / "swing_leg_run.ini"
ISOLATOR = PROJECT_ROOT / "payload" / "cd1_factory_joint_isolator.cpp"
SNIFFER = PROJECT_ROOT / "payload" / "cd1_direct_controller.cpp"
KNOWN_HOSTS = (
    Path.home()
    / "AppData"
    / "Local"
    / "SwingLegRobotTools"
    / "SwingLegConsole"
    / "known_hosts"
)


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Run the main-program four-J4 same-speed profile."
    )
    parser.add_argument("--speed", type=float, default=0.30)
    parser.add_argument("--seconds", type=float, default=8.0)
    parser.add_argument("--frequency", type=float, default=0.10)
    parser.add_argument("--kd-leg1", type=int, default=300)
    parser.add_argument("--kd-leg2", type=int, default=300)
    parser.add_argument("--kd-leg3", type=int, default=60)
    parser.add_argument("--kd-leg4", type=int, default=60)
    parser.add_argument("--kd-ramp-start", type=int)
    parser.add_argument("--kd-ramp-end", type=int)
    parser.add_argument("--speed-ramp-start", type=float)
    parser.add_argument("--speed-ramp-end", type=float)
    parser.add_argument("--pulse-duty", type=float)
    parser.add_argument("--pulse-period", type=float, default=0.50)
    parser.add_argument("--position-servo", action="store_true")
    parser.add_argument("--position-kp-leg1", type=int, default=40)
    parser.add_argument("--position-kp-leg2", type=int, default=40)
    parser.add_argument("--position-kp-leg3", type=int, default=10)
    parser.add_argument("--position-kp-leg4", type=int, default=10)
    parser.add_argument("--position-kd", type=int, default=2)
    parser.add_argument("--position-max-error", type=float, default=0.010)
    parser.add_argument("--position-overspeed", type=float, default=0.75)
    parser.add_argument("--position-feedback-timeout", type=float, default=0.25)
    parser.add_argument(
        "--skip-deploy",
        action="store_true",
        help="reuse the already deployed controller for repeated live tuning",
    )
    parser.add_argument("--no-alternate", action="store_true")
    args = parser.parse_args()
    if not 0.05 <= args.speed <= 3.0:
        parser.error("--speed must be between 0.05 and 3.0 rad/s")
    if not 2.0 <= args.seconds <= 15.0:
        parser.error("--seconds must be between 2 and 15")
    if not 0.05 <= args.frequency <= 0.50:
        parser.error("--frequency must be between 0.05 and 0.50 Hz")
    for name in ("kd_leg1", "kd_leg2", "kd_leg3", "kd_leg4"):
        if not 0 <= getattr(args, name) <= 1000:
            parser.error(f"--{name.replace('_', '-')} must be between 0 and 1000")
    if (args.kd_ramp_start is None) != (args.kd_ramp_end is None):
        parser.error("--kd-ramp-start and --kd-ramp-end must be used together")
    for name in ("kd_ramp_start", "kd_ramp_end"):
        value = getattr(args, name)
        if value is not None and not 0 <= value <= 1000:
            parser.error(f"--{name.replace('_', '-')} must be between 0 and 1000")
    if (args.speed_ramp_start is None) != (args.speed_ramp_end is None):
        parser.error("--speed-ramp-start and --speed-ramp-end must be used together")
    for name in ("speed_ramp_start", "speed_ramp_end"):
        value = getattr(args, name)
        if value is not None and not 0.05 <= value <= 3.0:
            parser.error(f"--{name.replace('_', '-')} must be between 0.05 and 3.0")
    if args.pulse_duty is not None and not 0.02 <= args.pulse_duty <= 1.0:
        parser.error("--pulse-duty must be between 0.02 and 1.0")
    if not 0.10 <= args.pulse_period <= 2.0:
        parser.error("--pulse-period must be between 0.10 and 2.0 seconds")
    for name in (
        "position_kp_leg1",
        "position_kp_leg2",
        "position_kp_leg3",
        "position_kp_leg4",
    ):
        if not 0 <= getattr(args, name) <= 1000:
            parser.error(f"--{name.replace('_', '-')} must be between 0 and 1000")
    if not 0 <= args.position_kd <= 100:
        parser.error("--position-kd must be between 0 and 100")
    if not 0.002 <= args.position_max_error <= 0.100:
        parser.error("--position-max-error must be between 0.002 and 0.100")
    if not 0.10 <= args.position_overspeed <= 10.0:
        parser.error("--position-overspeed must be between 0.10 and 10.0")
    if not 0.05 <= args.position_feedback_timeout <= 2.0:
        parser.error("--position-feedback-timeout must be between 0.05 and 2.0")

    defaults = load_cd1_connection_defaults()
    robot = RobotConnection(KNOWN_HOSTS)
    sequence = 0
    rows: list[str] = []
    try:
        robot.connect(
            defaults["identity_host"],
            int(defaults["port"]),
            defaults["username"],
            "password",
            password=defaults["ssh_password"],
            accept_host_key=False,
        )
        print(f"WHEEL_SYNC_CONNECTED={robot.host_label}", flush=True)
        if args.skip_deploy:
            code, output = robot._run(
                "test -x /home/user/swing-leg-test/swing_leg_run "
                "&& test -s /home/user/swing-leg-test/"
                "libcd1_factory_joint_isolator.so "
                "&& test -x /home/user/swing-leg-test/cd1_feedback_sniffer",
                timeout=10,
            )
            if code != 0:
                raise RuntimeError(
                    "deployed wheel controller is unavailable: " + output
                )
            robot._deployed_dir = REMOTE_DIR
            print("WHEEL_SYNC_REUSE_DEPLOYED", flush=True)
        else:
            robot.prepare_factory_isolator_controller(
                FACTORY_ARCHIVE,
                ISOLATOR,
                SNIFFER,
                REMOTE_DIR,
                factory_binary_path=FACTORY_BINARY,
                factory_config_path=FACTORY_CONFIG,
            )
            sequence, prepared = robot.logs_after(sequence)
            rows.extend(prepared)
            print("WHEEL_SYNC_DEPLOYED", flush=True)

        robot.start_factory_motion(
            REMOTE_DIR,
            [1, 2, 3, 4],
            [4],
            {
                "motion_seconds": args.seconds,
                "wheel_speed": args.speed,
                "swing_freq": args.frequency,
                "cycle_count": 1,
                "wheel_kd_leg1": args.kd_leg1,
                "wheel_kd_leg2": args.kd_leg2,
                "wheel_kd_leg3": args.kd_leg3,
                "wheel_kd_leg4": args.kd_leg4,
                "wheel_kd_ramp_enabled": args.kd_ramp_start is not None,
                "wheel_kd_ramp_start": args.kd_ramp_start or 300,
                "wheel_kd_ramp_end": args.kd_ramp_end or 60,
                "wheel_speed_ramp_enabled": args.speed_ramp_start is not None,
                "wheel_speed_ramp_start": args.speed_ramp_start or 0.30,
                "wheel_speed_ramp_end": args.speed_ramp_end or 0.06,
                "wheel_pulse_enabled": args.pulse_duty is not None,
                "wheel_pulse_period": args.pulse_period,
                "wheel_pulse_duty": args.pulse_duty or 0.10,
                "wheel_position_servo_enabled": args.position_servo,
                "wheel_position_kp_leg1": args.position_kp_leg1,
                "wheel_position_kp_leg2": args.position_kp_leg2,
                "wheel_position_kp_leg3": args.position_kp_leg3,
                "wheel_position_kp_leg4": args.position_kp_leg4,
                "wheel_position_kd": args.position_kd,
                "wheel_position_max_error": args.position_max_error,
                "wheel_position_overspeed": args.position_overspeed,
                "wheel_position_feedback_timeout": args.position_feedback_timeout,
                "wheel_alternate": not args.no_alternate,
            },
            str(defaults["sudo_password"]),
        )
        deadline = time.monotonic() + 45.0
        while time.monotonic() < deadline:
            sequence, new_rows = robot.logs_after(sequence)
            rows.extend(new_rows)
            for row in new_rows:
                if any(
                    token in row
                    for token in (
                        "WHEEL_SYNC_PROFILE",
                        "WHEEL_KD_RAMP",
                        "WHEEL_SPEED_RAMP",
                        "WHEEL_PULSE_PROFILE",
                        "WHEEL_POSITION_PROFILE",
                        "WHEEL_POSITION_SAMPLE",
                        "WHEEL_POSITION_GUARD_TRIP",
                        "ISOLATED_MOTION_BEGIN",
                        "ISOLATED_MOTION_END",
                        "SNIFF_RESULT",
                        "FACTORY_EXIT",
                        "RUN_FINISHED",
                    )
                ):
                    print(row, flush=True)
            if not robot.running:
                break
            time.sleep(0.05)
        if robot.running:
            print("WHEEL_SYNC_TIMEOUT", flush=True)
            robot.stop(REMOTE_DIR, str(defaults["sudo_password"]))
            return 4

        combined = "\n".join(rows)
        expected_kd = (
            f"kd_leg1={args.kd_leg1} kd_leg2={args.kd_leg2} "
            f"kd_leg3={args.kd_leg3} kd_leg4={args.kd_leg4}"
        )
        profile_ok = (
            f"WHEEL_SYNC_PROFILE target_speed={args.speed:.3f}" in combined
            and expected_kd in combined
        )
        if args.kd_ramp_start is not None:
            profile_ok = profile_ok and (
                f"WHEEL_KD_RAMP_BEGIN start={args.kd_ramp_start} "
                f"end={args.kd_ramp_end}" in combined
            )
        if args.speed_ramp_start is not None:
            profile_ok = profile_ok and (
                f"WHEEL_SPEED_RAMP_BEGIN start={args.speed_ramp_start:.3f} "
                f"end={args.speed_ramp_end:.3f}" in combined
            )
        if args.pulse_duty is not None:
            profile_ok = profile_ok and (
                f"WHEEL_PULSE_PROFILE period={args.pulse_period:.3f} "
                f"duty={args.pulse_duty:.3f}" in combined
            )
        if args.position_servo:
            profile_ok = profile_ok and (
                f"WHEEL_POSITION_PROFILE target_speed={args.speed:.3f}" in combined
            )
        ended = "ISOLATED_MOTION_END" in combined
        if not (profile_ok and ended):
            print("WHEEL_SYNC_FAILURE_LOG_BEGIN", flush=True)
            for row in rows:
                print(row, flush=True)
            print("WHEEL_SYNC_FAILURE_LOG_END", flush=True)
        print(
            "WHEEL_SYNC_SOFTWARE_RESULT="
            + ("PASS" if profile_ok and ended else "FAIL"),
            flush=True,
        )
        return 0 if profile_ok and ended else 3
    finally:
        if robot.running:
            try:
                robot.stop(REMOTE_DIR, str(defaults["sudo_password"]))
            except Exception as exc:
                print(f"WHEEL_SYNC_STOP_ERROR={exc}", flush=True)
        robot.disconnect()


if __name__ == "__main__":
    raise SystemExit(main())
