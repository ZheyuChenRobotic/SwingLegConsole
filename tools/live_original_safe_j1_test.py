from __future__ import annotations

import hashlib
import shlex
import sys
from pathlib import Path


sys.stdout.reconfigure(encoding="utf-8", errors="replace")
sys.stderr.reconfigure(encoding="utf-8", errors="replace")

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.live_cd1_cycle_acceptance_v090 import (
    connect,
    restore_services,
    run_command,
    sudo_command,
)
from tools.live_factory_isolated_joint_v090 import (
    LOCAL_FACTORY,
    REMOTE_SNIFFER,
    stage_and_build,
)


LOCAL_CONFIG = ROOT / "payload" / "cd1_safe_single_j1.ini"
REMOTE_DIR = "/home/user/swing-leg-original-safe-j1"
REMOTE_BINARY = REMOTE_DIR + "/swing_leg_run"
REMOTE_CONFIG = REMOTE_DIR + "/swing_leg_run.ini"


def deploy(client) -> None:
    code, output = run_command(
        client,
        f"umask 077 && mkdir -p -- {shlex.quote(REMOTE_DIR)}",
        timeout=15,
    )
    if code != 0:
        raise RuntimeError(output or "safe original directory creation failed")
    sftp = client.open_sftp()
    try:
        sftp.put(str(LOCAL_FACTORY), REMOTE_BINARY)
        sftp.put(str(LOCAL_CONFIG), REMOTE_CONFIG)
        sftp.chmod(REMOTE_BINARY, 0o700)
        sftp.chmod(REMOTE_CONFIG, 0o600)
    finally:
        sftp.close()
    expected_hash = hashlib.sha256(LOCAL_FACTORY.read_bytes()).hexdigest()
    script = (
        f"cd -- {shlex.quote(REMOTE_DIR)}; "
        "sha256sum swing_leg_run; "
        "cat swing_leg_run.ini; "
        f"test \"$(sha256sum swing_leg_run | awk '{{print $1}}')\" = "
        f"{shlex.quote(expected_hash)}"
    )
    code, output = run_command(client, script, timeout=15)
    print(f"SAFE_ORIGINAL_DEPLOY_EXIT={code}\n{output}", flush=True)
    if code != 0:
        raise RuntimeError("safe original upload verification failed")


def run_safe_original(client, profile: dict[str, object]) -> str:
    script = (
        f"cd -- {shlex.quote(REMOTE_DIR)}; "
        "test \"$(systemctl is-active motion_master.service)\" = active; "
        "test \"$(systemctl is-active robot_server.service)\" = active; "
        "test -z \"$(pgrep -x swing_leg_run 2>/dev/null)\"; "
        "sudo -n rm -f safe_factory.log safe_sniff.log; "
        f"sudo -n timeout --signal=INT --kill-after=3s 24s "
        f"{shlex.quote(REMOTE_SNIFFER)} --sniff 23 "
        ">safe_sniff.log 2>&1 & sniff_pid=$!; "
        "sleep 0.5; "
        "sudo -n stdbuf -oL -eL ./swing_leg_run "
        ">safe_factory.log 2>&1 & factory_pid=$!; "
        "deadline=$(( $(date +%s) + 9 )); "
        "while ! grep -q '测试开始' safe_factory.log 2>/dev/null "
        "&& kill -0 \"$factory_pid\" 2>/dev/null "
        "&& test $(date +%s) -lt $deadline; do sleep 0.02; done; "
        "if ! grep -q '测试开始' safe_factory.log 2>/dev/null; then "
        "echo SAFE_ORIGINAL_FAILED stage=motion_marker; "
        "sudo -n kill -INT \"$factory_pid\" 2>/dev/null || true; "
        "wait \"$factory_pid\" 2>/dev/null || true; "
        "wait \"$sniff_pid\" 2>/dev/null || true; "
        "cat safe_factory.log safe_sniff.log; exit 31; fi; "
        "echo SAFE_ORIGINAL_MARKER_REACHED; "
        "sudo -n systemctl stop motion_master.service; "
        "test \"$(systemctl is-active motion_master.service)\" != active; "
        "echo SAFE_ORIGINAL_EXCLUSIVE motion_master=inactive "
        "robot_server=$(systemctl is-active robot_server.service); "
        "sleep 8; "
        "sudo -n kill -INT \"$factory_pid\" 2>/dev/null || true; "
        "wait \"$factory_pid\" 2>/dev/null || factory_rc=$?; "
        "wait \"$sniff_pid\" 2>/dev/null || sniff_rc=$?; "
        "echo SAFE_ORIGINAL_FACTORY_EXIT=${factory_rc:-0}; "
        "echo SAFE_ORIGINAL_SNIFFER_EXIT=${sniff_rc:-0}; "
        "echo SAFE_ORIGINAL_FACTORY_LOG; cat safe_factory.log; "
        "echo SAFE_ORIGINAL_SNIFF_LOG; cat safe_sniff.log"
    )
    try:
        code, output = sudo_command(client, profile, script, timeout=38)
        print(f"SAFE_ORIGINAL_RUN_EXIT={code}\n{output}", flush=True)
        if code != 0:
            raise RuntimeError(f"safe original run failed exit={code}")
        return output
    finally:
        cleanup = (
            "pids=$(pgrep -x swing_leg_run 2>/dev/null || true); "
            "for pid in $pids; do sudo -n kill -INT \"$pid\" "
            "2>/dev/null || true; done; "
            "sleep 0.2; "
            "pids=$(pgrep -x swing_leg_run 2>/dev/null || true); "
            "for pid in $pids; do sudo -n kill -TERM \"$pid\" "
            "2>/dev/null || true; done; "
            "echo SAFE_ORIGINAL_PROCESSES_CLEAN"
        )
        clean_code, clean_output = sudo_command(
            client,
            profile,
            cleanup,
            timeout=10,
        )
        print(
            f"SAFE_ORIGINAL_CLEAN_EXIT={clean_code}\n{clean_output}",
            flush=True,
        )
        restore_services(client, profile)


def main() -> int:
    client, profile = connect(True)
    try:
        print(
            f"SAFE_ORIGINAL_HOST={profile['selected_host']} "
            "leg=1 joint=1 frequency=0.1 position_span=0.020",
            flush=True,
        )
        stage_and_build(client)
        deploy(client)
        output = run_safe_original(client, profile)
        required = (
            "SAFE_ORIGINAL_MARKER_REACHED",
            "SAFE_ORIGINAL_EXCLUSIVE",
            "SNIFF_RESULT leg=1 joint=1",
        )
        missing = [marker for marker in required if marker not in output]
        if missing:
            raise RuntimeError(
                "safe original result missing " + ",".join(missing)
            )
        print("SAFE_ORIGINAL_SINGLE_J1_TEST_COMPLETE", flush=True)
        return 0
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
