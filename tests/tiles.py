"""Synthetic Terrarium DEM for offline flight tests."""
import math
import struct
import zlib


def chunk(tag, data):
    return struct.pack('>I', len(data)) + tag + data + struct.pack('>I', zlib.crc32(tag+data))


def fill_cache(root, cliff=False, zoom=20, latitude=0., longitude=0.):
    scale = 1 << zoom
    center_x = int((longitude + 180) / 360 * scale)
    center_y = int((1 - math.asinh(math.tan(math.radians(latitude))) / math.pi) * scale / 2)
    for y in range(-7, 4):
        pixels = bytearray()
        for row in range(256):
            sample = y*256 + row
            # 1 metre per XYZ tile, or a sudden 10 m cliff 2 m ahead.
            delta = (2560 if sample < -14 else 0) if cliff else -sample
            pixels += b'\x00' + ((32768+60)*256 + delta).to_bytes(3, 'big')*256
        image = (b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>2I5B', 256, 256, 8, 2, 0, 0, 0))
                 + chunk(b'IDAT', zlib.compress(pixels)) + chunk(b'IEND', b''))
        for x in range(-4, 5):
            out = root/'cache'/'elevation'/'terrarium'/str(zoom)/str(center_x+x)/f'{center_y+y}.png'
            out.parent.mkdir(parents=True, exist_ok=True)
            out.write_bytes(image)
