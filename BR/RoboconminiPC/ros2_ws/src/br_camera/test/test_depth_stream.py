import io
import struct
import unittest

from br_camera.depth_stream import read_depth_frame


class DepthStreamTest(unittest.TestCase):
    def test_reads_complete_mm_frame(self):
        stream = io.BytesIO(struct.pack("<II4H", 2, 2, 100, 200, 0, 65535))
        width, height, data = read_depth_frame(stream)
        self.assertEqual((width, height), (2, 2))
        self.assertEqual(struct.unpack("<4H", data), (100, 200, 0, 65535))

    def test_rejects_truncated_payload(self):
        with self.assertRaises(EOFError):
            read_depth_frame(io.BytesIO(struct.pack("<IIH", 2, 2, 100)))

    def test_rejects_unreasonable_dimensions(self):
        with self.assertRaises(ValueError):
            read_depth_frame(io.BytesIO(struct.pack("<II", 5000, 5000)))


if __name__ == "__main__":
    unittest.main()
