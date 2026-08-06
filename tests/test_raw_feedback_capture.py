from __future__ import annotations

import math
import struct
import unittest

from payload.cd1_raw_feedback_capture import (
    FEEDBACK_DATA_OFFSET,
    FEEDBACK_PREFIX_SIZE,
    JOINT_COUNT,
    JOINT_UNIT,
    parse_feedback_frame,
)


class RawFeedbackCaptureTests(unittest.TestCase):
    def test_valid_frame_decodes_all_slots(self) -> None:
        data = bytearray(FEEDBACK_PREFIX_SIZE + JOINT_COUNT * JOINT_UNIT.size)
        for index in range(JOINT_COUNT):
            JOINT_UNIT.pack_into(
                data,
                FEEDBACK_PREFIX_SIZE + index * JOINT_UNIT.size,
                0x79,
                index // 4,
                index % 4,
                0,
                float(index),
                float(index) / 10.0,
                float(index) / 20.0,
                3000,
                4000,
                0,
                0,
            )
        frame = bytearray(FEEDBACK_DATA_OFFSET + len(data))
        frame[12:16] = b"DRDR"
        frame[18:20] = (0x8921).to_bytes(2, "little")
        frame[20:22] = len(data).to_bytes(2, "little")
        frame[FEEDBACK_DATA_OFFSET:] = data
        frame[22:24] = (sum(data) & 0xFFFF).to_bytes(2, "little")

        decoded = parse_feedback_frame(bytes(frame))

        self.assertIsNotNone(decoded)
        assert decoded is not None
        self.assertEqual(len(decoded), JOINT_COUNT)
        self.assertEqual(decoded[6][:2], (1, 2))
        self.assertTrue(math.isclose(decoded[6][2], 6.0))

    def test_bad_checksum_is_rejected(self) -> None:
        frame = bytearray(FEEDBACK_DATA_OFFSET + FEEDBACK_PREFIX_SIZE + 16 * 24)
        frame[12:16] = b"DRDR"
        frame[18:20] = (0x8921).to_bytes(2, "little")
        frame[20:22] = (len(frame) - FEEDBACK_DATA_OFFSET).to_bytes(2, "little")
        self.assertIsNone(parse_feedback_frame(bytes(frame)))


if __name__ == "__main__":
    unittest.main()
