from __future__ import annotations

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.live_cd1_cycle_acceptance_v090 import connect, run_command


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--leg", type=int, choices=range(1, 5), required=True)
    args = parser.parse_args()
    pid_path = f"/tmp/cd1_leg{args.leg}_observer.pid"
    log_path = f"/tmp/cd1_leg{args.leg}_observer.log"
    command = (
        f"if test -r {pid_path} && kill -0 $(cat {pid_path}) 2>/dev/null; "
        "then echo OBSERVER_STATUS=running; else echo OBSERVER_STATUS=finished; fi; "
        f"echo OBSERVER_LOG={log_path}; "
        f"grep -E 'FACTORY_OBSERVE|AUTOSETHOME_DRY_EXIT|设置完成' {log_path} "
        "2>/dev/null | tail -40 || true"
    )
    client, _ = connect(True)
    try:
        code, output = run_command(client, command, timeout=15)
        print(output, flush=True)
        return code
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
