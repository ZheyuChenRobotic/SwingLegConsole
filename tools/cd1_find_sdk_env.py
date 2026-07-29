from __future__ import annotations

import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.remote_cd1_motion_probe import connect, run_command


def main() -> int:
    client, _profile = connect()
    try:
        command = r"""
echo SETUPS
find /opt /usr/local /home/user -type f \( -name setup.bash -o -name local_setup.bash \) 2>/dev/null
echo DRDDS_PYTHON
find /opt /usr/local /home/user -type f \( -path '*/drdds/__init__.py' -o -name '*drdds*python*.so' -o -name '_joints_data*.so' \) 2>/dev/null
echo DRDDS_DIRS
find /opt /usr/local /home/user -type d -name drdds 2>/dev/null
echo PYTHON_PATHS
python3 -c 'import sys; print("\n".join(sys.path))'
echo ROS_PREFIX
bash -lc 'source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; echo "$AMENT_PREFIX_PATH"; echo "$PYTHONPATH"; python3 -c "import sys; print(sys.version)"'
echo HOME_BINARY
file /home/user/swing_leg_run 2>&1
sha256sum /home/user/swing_leg_run 2>&1
ldd /home/user/swing_leg_run 2>&1
"""
        code, output = run_command(client, command, timeout=30)
        print(output, flush=True)
        return code
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
