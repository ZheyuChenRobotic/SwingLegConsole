from __future__ import annotations

"""Resolve and verify the operator-owned CD1 temperature log directory."""

import os
import hashlib
import shutil
import sys
import uuid
from pathlib import Path


TEMPERATURE_LOG_DIRECTORY_SETTING = "temperature/log_directory"
TEMPERATURE_LOG_DIRECTORY_USER_SELECTED_SETTING = (
    "temperature/log_directory_user_selected"
)
LOG_CONTAINER_DIRECTORY_NAME = "CD1_SwingLegConsole_20260807_log"
TEMPERATURE_LOG_SUBDIRECTORY_NAME = "temperature_angle"
DEFAULT_TEMPERATURE_LOG_DIRECTORY = (
    Path("D:/")
    / LOG_CONTAINER_DIRECTORY_NAME
    / TEMPERATURE_LOG_SUBDIRECTORY_NAME
)
LEGACY_DEFAULT_TEMPERATURE_LOG_DIRECTORY = Path(
    "D:/CD1关节测试日志/temperature_angle"
)


def temperature_log_directory_for_root(root: str | Path) -> Path:
    """Return the managed temperature-log directory below an operator root."""

    directory = Path(str(root).strip().strip('"'))
    if (
        directory.name == TEMPERATURE_LOG_SUBDIRECTORY_NAME
        and directory.parent.name == LOG_CONTAINER_DIRECTORY_NAME
    ):
        return directory
    if directory == LEGACY_DEFAULT_TEMPERATURE_LOG_DIRECTORY:
        return DEFAULT_TEMPERATURE_LOG_DIRECTORY
    return (
        directory
        / LOG_CONTAINER_DIRECTORY_NAME
        / TEMPERATURE_LOG_SUBDIRECTORY_NAME
    )


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def migrate_temperature_logs(
    source_directory: str | Path,
    target_directory: str | Path,
) -> list[Path]:
    """Move saved session logs without overwriting or risking source loss.

    Every file is copied to a temporary target and SHA-256 verified before any
    source is removed.  Name collisions receive a ``-migrated-N`` suffix.
    """

    source = Path(source_directory).resolve()
    target = ensure_writable_log_directory(target_directory)
    if source == target or not source.is_dir():
        return []

    staged: list[tuple[Path, Path, Path]] = []
    committed: list[tuple[Path, Path]] = []
    try:
        for source_path in sorted(source.glob("temperature-angle-*.txt")):
            if not source_path.is_file():
                continue
            destination = target / source_path.name
            suffix = 2
            while destination.exists() or any(
                planned == destination for _, _, planned in staged
            ):
                destination = target / (
                    f"{source_path.stem}-migrated-{suffix}{source_path.suffix}"
                )
                suffix += 1
            temporary = target / f".{destination.name}.{uuid.uuid4().hex}.tmp"
            shutil.copy2(source_path, temporary)
            if _sha256(source_path) != _sha256(temporary):
                raise OSError(f"日志迁移校验失败：{source_path.name}")
            staged.append((source_path, temporary, destination))

        for source_path, temporary, destination in staged:
            temporary.replace(destination)
            committed.append((source_path, destination))

        # Deletion happens last.  A failure here can only leave a duplicate;
        # the verified destination remains complete and nothing is lost.
        for source_path, _destination in committed:
            try:
                source_path.unlink()
            except OSError:
                pass
        return [destination for _source, destination in committed]
    finally:
        for _source, temporary, _destination in staged:
            try:
                temporary.unlink()
            except FileNotFoundError:
                pass


def ensure_writable_log_directory(path: str | Path) -> Path:
    """Create ``path`` and prove that a complete session can be written there."""

    directory = Path(str(path).strip().strip('"'))
    if not str(directory):
        raise OSError("日志目录为空")
    directory.mkdir(parents=True, exist_ok=True)
    probe = directory / (
        f".cd1-log-write-test-{os.getpid()}-{uuid.uuid4().hex}.tmp"
    )
    try:
        with probe.open("x", encoding="utf-8", newline="\n") as stream:
            stream.write("CD1_LOG_DIRECTORY_WRITE_TEST\n")
            stream.flush()
    finally:
        try:
            probe.unlink()
        except FileNotFoundError:
            pass
    return directory.resolve()


def initial_temperature_log_directory(
    stored_path: str | Path | None,
    application_directory: str | Path | None = None,
    safety_directory: str | Path | None = None,
) -> tuple[Path, bool, str]:
    """Return a verified persisted/default directory for session logs.

    Once a directory has been stored it is authoritative: if it becomes
    unavailable, the UI asks the operator to change it instead of silently
    selecting and remembering a different location.  With no stored value the
    first writable location is detected from the normal D-drive directory,
    then the directory containing the running EXE.
    """

    stored_text = str(stored_path or "").strip().strip('"')
    if application_directory is None:
        if getattr(sys, "frozen", False):
            application_directory = Path(sys.executable).resolve().parent
        else:
            application_directory = Path(sys.argv[0]).resolve().parent

    if stored_text:
        stored_directory = temperature_log_directory_for_root(stored_text)
        try:
            return ensure_writable_log_directory(stored_directory), True, ""
        except OSError as exc:
            return (
                stored_directory,
                False,
                f"{stored_directory}: {str(exc) or exc.__class__.__name__}",
            )

    candidates: list[Path] = []
    if DEFAULT_TEMPERATURE_LOG_DIRECTORY not in candidates:
        candidates.append(DEFAULT_TEMPERATURE_LOG_DIRECTORY)
    fallback = temperature_log_directory_for_root(application_directory)
    if fallback not in candidates:
        candidates.append(fallback)
    if safety_directory is not None:
        safety = temperature_log_directory_for_root(safety_directory)
        if safety not in candidates:
            candidates.append(safety)

    failures: list[str] = []
    for candidate in candidates:
        try:
            return ensure_writable_log_directory(candidate), True, ""
        except OSError as exc:
            failures.append(
                f"{candidate}: {str(exc) or exc.__class__.__name__}"
            )
    final_candidate = candidates[-1]
    return final_candidate, False, "; ".join(failures)
