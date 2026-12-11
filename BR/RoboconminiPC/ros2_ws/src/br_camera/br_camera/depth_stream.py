"""Parser for depth_dump's little-endian width/height + uint16-mm frames."""
import struct

HEADER = struct.Struct("<II")
MAX_PIXELS = 4096 * 2160


def read_exact(stream, count):
    chunks = bytearray()
    while len(chunks) < count:
        part = stream.read(count - len(chunks))
        if not part:
            return None
        chunks.extend(part)
    return bytes(chunks)


def read_depth_frame(stream):
    header = read_exact(stream, HEADER.size)
    if header is None:
        return None
    width, height = HEADER.unpack(header)
    if width == 0 or height == 0 or width * height > MAX_PIXELS:
        raise ValueError("depth frame dimensions out of range: %dx%d" % (width, height))
    payload = read_exact(stream, width * height * 2)
    if payload is None:
        raise EOFError("truncated depth frame payload")
    return width, height, payload
