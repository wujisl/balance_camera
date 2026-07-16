import binascii
import json
import sys
import unittest
from pathlib import Path

TOOLS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLS))

from camera_host.protocol import (  # noqa: E402
    FrameAssembler, HEADER, HEADER_LEGACY, MAGIC, VERSION)


class CameraProtocolTest(unittest.TestCase):
    def test_preserved_calibration_values(self):
        root = TOOLS.parent
        intrinsic = json.loads((root / "tools/calibration/output/intrinsic_calibration.json")
                               .read_text(encoding="utf-8"))
        alignment = json.loads((root / "tools/calibration/output/track_alignment.json")
                               .read_text(encoding="utf-8"))
        self.assertAlmostEqual(intrinsic["reprojection_error_px"], 0.1580309434, places=8)
        self.assertAlmostEqual(alignment["x_zero"], 145.425, places=6)
        self.assertAlmostEqual(alignment["theta_zero_deg"], 0.716159945, places=8)

    def test_header_size_matches_firmware(self):
        self.assertEqual(HEADER.size, 38)

    def test_out_of_order_frame_reassembly(self):
        jpeg = b"\xff\xd8" + bytes(range(256)) * 10 + b"\xff\xd9"
        checksum = binascii.crc32(jpeg) & 0xFFFFFFFF
        chunks = [jpeg[index:index + 400] for index in range(0, len(jpeg), 400)]
        packets = []
        for index, chunk in enumerate(chunks):
            header = HEADER.pack(MAGIC, VERSION, 2, HEADER.size, 17, 1234,
                                 len(jpeg), index, len(chunks), len(chunk),
                                 320, 240, checksum, 1, 1, 87)
            packets.append(header + chunk)
        assembler = FrameAssembler()
        completed = None
        order = list(range(len(packets)))
        order[0], order[-1] = order[-1], order[0]
        for index in order:
            value = assembler.push(packets[index])
            if value:
                completed = value
        self.assertIsNotNone(completed)
        self.assertEqual(completed[0], jpeg)
        self.assertEqual(completed[1].frame_id, 17)
        self.assertTrue(completed[1].valid)
        self.assertEqual(completed[1].final_delta_mmps, 87)

    def test_crc_failure_is_rejected(self):
        payload = b"bad-jpeg"
        packet = HEADER.pack(MAGIC, VERSION, 0, HEADER.size, 1, 0,
                             len(payload), 0, 1, len(payload), 320, 240, 0,
                             0, 3, 0) + payload
        assembler = FrameAssembler()
        self.assertIsNone(assembler.push(packet))
        self.assertEqual(assembler.crc_errors, 1)

    def test_legacy_header_still_displays_image(self):
        jpeg = b"old-header-frame"
        checksum = binascii.crc32(jpeg) & 0xFFFFFFFF
        packet = HEADER_LEGACY.pack(
            MAGIC, VERSION, 0, HEADER_LEGACY.size, 5, 88,
            len(jpeg), 0, 1, len(jpeg), 320, 240, checksum) + jpeg
        completed = FrameAssembler().push(packet)
        self.assertIsNotNone(completed)
        self.assertEqual(completed[0], jpeg)
        self.assertFalse(completed[1].valid)
        self.assertEqual(completed[1].final_delta_mmps, 0)


if __name__ == "__main__":
    unittest.main()
