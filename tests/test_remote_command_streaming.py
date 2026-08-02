from __future__ import annotations

import unittest

from tools.remote_cd1_motion_probe import run_command


class _FakeChannel:
    def __init__(self) -> None:
        self.stdout = [b"first\n", b"second\n"]
        self.stderr = [b"warning\n"]
        self.closed = False
        self.status_calls = 0

    def settimeout(self, _timeout: float) -> None:
        pass

    def shutdown_write(self) -> None:
        pass

    def recv_ready(self) -> bool:
        return bool(self.stdout)

    def recv(self, _size: int) -> bytes:
        return self.stdout.pop(0)

    def recv_stderr_ready(self) -> bool:
        return bool(self.stderr)

    def recv_stderr(self, _size: int) -> bytes:
        return self.stderr.pop(0)

    def exit_status_ready(self) -> bool:
        return not self.stdout and not self.stderr

    def recv_exit_status(self) -> int:
        self.status_calls += 1
        if self.stdout or self.stderr:
            raise AssertionError("exit status read before output was drained")
        return 7

    def close(self) -> None:
        self.closed = True


class _FakeStdin:
    def __init__(self, channel: _FakeChannel) -> None:
        self.channel = channel
        self.data = ""

    def write(self, text: str) -> None:
        self.data += text

    def flush(self) -> None:
        pass


class _FakeStream:
    def __init__(self, channel: _FakeChannel) -> None:
        self.channel = channel


class _FakeClient:
    def __init__(self) -> None:
        self.channel = _FakeChannel()
        self.stdin = _FakeStdin(self.channel)

    def exec_command(self, _command: str, timeout: float):
        del timeout
        stream = _FakeStream(self.channel)
        return self.stdin, stream, stream


class RemoteCommandStreamingTests(unittest.TestCase):
    def test_output_is_drained_before_exit_status(self) -> None:
        client = _FakeClient()
        code, output = run_command(
            client,  # type: ignore[arg-type]
            "ignored",
            timeout=1.0,
            stdin_text="password\n",
        )
        self.assertEqual(code, 7)
        self.assertEqual(output, "first\nsecond\nwarning")
        self.assertEqual(client.stdin.data, "password\n")
        self.assertEqual(client.channel.status_calls, 1)
        self.assertTrue(client.channel.closed)


if __name__ == "__main__":
    unittest.main()
