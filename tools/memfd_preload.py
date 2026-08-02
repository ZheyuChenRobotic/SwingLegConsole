from __future__ import annotations

"""Build a tiny preload shim in RAM and exec the existing factory binary.

Both source files remain on the PC.  The returned command embeds their text in
the SSH command, compiles to an anonymous memfd, and executes the existing
robot binary with no persistent or named temporary robot-side code file.
"""

import base64
import shlex
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
COMPAT_SOURCE = ROOT / "payload" / "cd1_recvfrom_flag_compat.cpp"
ISOLATOR_SOURCE = ROOT / "payload" / "cd1_factory_joint_isolator.cpp"

MEMFD_LAUNCHER = r"""
import base64
import hashlib
import os
import platform
import shutil
import subprocess
import sys

factory, isolator, encoded_source = sys.argv[1:4]
if platform.machine() != "aarch64":
    raise SystemExit("MEMFD_PRELOAD_REFUSED reason=unexpected_arch")
compiler = shutil.which("g++")
if not compiler:
    raise SystemExit("MEMFD_PRELOAD_REFUSED reason=missing_compiler")
if not os.path.isfile(factory) or not os.access(factory, os.X_OK):
    raise SystemExit("MEMFD_PRELOAD_REFUSED reason=factory_unavailable")
if not os.path.isfile(isolator) or not os.access(isolator, os.R_OK):
    raise SystemExit("MEMFD_PRELOAD_REFUSED reason=isolator_unavailable")
source = base64.b64decode(encoded_source, validate=True)
descriptor = os.memfd_create("cd1_recvfrom_compat", flags=0)
os.set_inheritable(descriptor, True)
memory_path = f"/proc/self/fd/{descriptor}"
compile_result = subprocess.run(
    [
        compiler,
        "-shared",
        "-fPIC",
        "-O2",
        "-pipe",
        "-Wl,-z,now",
        "-x",
        "c++",
        "-",
        "-o",
        memory_path,
        "-ldl",
    ],
    input=source,
    stdout=subprocess.PIPE,
    stderr=subprocess.STDOUT,
    pass_fds=(descriptor,),
    check=False,
)
if compile_result.returncode != 0:
    sys.stderr.buffer.write(compile_result.stdout)
    raise SystemExit("MEMFD_PRELOAD_REFUSED reason=compile_failed")
size = os.fstat(descriptor).st_size
os.lseek(descriptor, 0, os.SEEK_SET)
image = os.read(descriptor, size)
if size < 1024 or not image.startswith(b"\x7fELF"):
    raise SystemExit("MEMFD_PRELOAD_REFUSED reason=invalid_elf")
print(
    "MEMFD_PRELOAD_READY "
    f"bytes={size} sha256={hashlib.sha256(image).hexdigest()} "
    "persistent_robot_write=0",
    flush=True,
)
environment = os.environ.copy()
environment["LD_PRELOAD"] = f"{isolator}:{memory_path}"
os.execve(factory, [factory], environment)
"""


MEMFD_ISOLATOR_LAUNCHER = r"""
import base64
import hashlib
import os
import platform
import shutil
import subprocess
import sys

factory, encoded_source = sys.argv[1:3]
if platform.machine() != "aarch64":
    raise SystemExit("MEMFD_ISOLATOR_REFUSED reason=unexpected_arch")
compiler = shutil.which("g++")
if not compiler:
    raise SystemExit("MEMFD_ISOLATOR_REFUSED reason=missing_compiler")
if not os.path.isfile(factory) or not os.access(factory, os.X_OK):
    raise SystemExit("MEMFD_ISOLATOR_REFUSED reason=factory_unavailable")
source = base64.b64decode(encoded_source, validate=True)
descriptor = os.memfd_create("cd1_factory_joint_isolator", flags=0)
os.set_inheritable(descriptor, True)
memory_path = f"/proc/self/fd/{descriptor}"
compile_result = subprocess.run(
    [
        compiler,
        "-std=c++17",
        "-shared",
        "-fPIC",
        "-O2",
        "-pipe",
        "-Wall",
        "-Wextra",
        "-pedantic",
        "-x",
        "c++",
        "-",
        "-o",
        memory_path,
        "-ldl",
        "-pthread",
    ],
    input=source,
    stdout=subprocess.PIPE,
    stderr=subprocess.STDOUT,
    pass_fds=(descriptor,),
    check=False,
)
if compile_result.returncode != 0:
    sys.stderr.buffer.write(compile_result.stdout)
    raise SystemExit("MEMFD_ISOLATOR_REFUSED reason=compile_failed")
size = os.fstat(descriptor).st_size
os.lseek(descriptor, 0, os.SEEK_SET)
image = os.read(descriptor, size)
if size < 4096 or not image.startswith(b"\x7fELF"):
    raise SystemExit("MEMFD_ISOLATOR_REFUSED reason=invalid_elf")
print(
    "MEMFD_ISOLATOR_READY "
    f"bytes={size} sha256={hashlib.sha256(image).hexdigest()} "
    "persistent_robot_write=0 cleanup=exec_exit",
    flush=True,
)
environment = os.environ.copy()
environment["LD_PRELOAD"] = memory_path
os.execve(factory, [factory], environment)
"""


def build_memfd_factory_command(factory: str, isolator: str) -> str:
    encoded_source = base64.b64encode(COMPAT_SOURCE.read_bytes()).decode("ascii")
    return " ".join(
        (
            "python3",
            "-c",
            shlex.quote(MEMFD_LAUNCHER),
            shlex.quote(factory),
            shlex.quote(isolator),
            shlex.quote(encoded_source),
        )
    )


def build_memfd_isolator_factory_command(factory: str) -> str:
    """Compile the PC-owned isolator source to anonymous robot RAM and exec."""

    encoded_source = base64.b64encode(ISOLATOR_SOURCE.read_bytes()).decode("ascii")
    return " ".join(
        (
            "python3",
            "-c",
            shlex.quote(MEMFD_ISOLATOR_LAUNCHER),
            shlex.quote(factory),
            shlex.quote(encoded_source),
        )
    )


def build_memfd_isolator_program(factory: str) -> str:
    """Return a stdin-fed launcher, avoiding the remote ARG_MAX limit."""

    encoded_source = base64.b64encode(ISOLATOR_SOURCE.read_bytes()).decode("ascii")
    assignment = (
        f"factory = {factory!r}\n"
        f"encoded_source = {encoded_source!r}"
    )
    return MEMFD_ISOLATOR_LAUNCHER.replace(
        "factory, encoded_source = sys.argv[1:3]",
        assignment,
        1,
    )


def build_memfd_isolator_factory_stream(factory: str) -> str:
    program = build_memfd_isolator_program(factory)
    return "python3 -u - <<'CD1_MEMFD_PY'\n" + program + "\nCD1_MEMFD_PY"
