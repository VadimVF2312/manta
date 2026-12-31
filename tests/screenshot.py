#!/usr/bin/env python3
"""Convert a binary PPM (P6) frame from the diagnostic harness into PNG.

Usage: python tests/screenshot.py [in.ppm] [out.png] [scale]
Defaults: tests/shot.ppm -> tests/shot.png, scale 1.
Pure standard library (zlib only), so it works without Pillow.
"""
import struct
import sys
import zlib


def read_ppm(path):
    with open(path, "rb") as f:
        data = f.read()
    pos = 0

    def token():
        nonlocal pos
        while pos < len(data) and data[pos] in b" \t\r\n":
            pos += 1
        if data[pos:pos + 1] == b"#":
            while pos < len(data) and data[pos] not in b"\r\n":
                pos += 1
            return token()
        start = pos
        while pos < len(data) and data[pos] not in b" \t\r\n":
            pos += 1
        return data[start:pos]

    magic = token()
    if magic != b"P6":
        raise ValueError("not a binary PPM (P6): %r" % magic)
    w = int(token())
    h = int(token())
    maxv = int(token())
    pos += 1  # single whitespace byte after maxval
    if maxv != 255:
        raise ValueError("unsupported maxval %d" % maxv)
    pixels = data[pos:pos + w * h * 3]
    if len(pixels) != w * h * 3:
        raise ValueError("truncated pixel data")
    return w, h, pixels


def write_png(path, w, h, rgb):
    def chunk(tag, payload):
        return (struct.pack(">I", len(payload)) + tag + payload +
                struct.pack(">I", zlib.crc32(tag + payload) & 0xFFFFFFFF))

    raw = bytearray()
    stride = w * 3
    for y in range(h):
        raw.append(0)
        raw += rgb[y * stride:(y + 1) * stride]
    png = b"\x89PNG\r\n\x1a\n"
    png += chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
    png += chunk(b"IDAT", zlib.compress(bytes(raw), 6))
    png += chunk(b"IEND", b"")
    with open(path, "wb") as f:
        f.write(png)


def main():
    args = sys.argv[1:]
    src = args[0] if len(args) > 0 else "tests/shot.ppm"
    dst = args[1] if len(args) > 1 else (src.rsplit(".", 1)[0] + ".png")
    scale = int(args[2]) if len(args) > 2 else 1
    w, h, rgb = read_ppm(src)
    nz = sum(1 for i in range(0, len(rgb), 3) if rgb[i] or rgb[i + 1] or rgb[i + 2])
    colors = len(set(rgb[i:i + 3] for i in range(0, len(rgb), 3)))
    if scale > 1:
        sw, sh = w * scale, h * scale
        out = bytearray(sw * sh * 3)
        for y in range(h):
            row = rgb[y * w * 3:(y + 1) * w * 3]
            expanded = bytearray()
            for x in range(w):
                expanded += row[x * 3:x * 3 + 3] * scale
            for dy in range(scale):
                out[(y * scale + dy) * sw * 3:(y * scale + dy + 1) * sw * 3] = expanded
        write_png(dst, sw, sh, bytes(out))
    else:
        write_png(dst, w, h, rgb)
    print("%s: %dx%d nonzero=%d colors=%d -> %s" % (src, w, h, nz, colors, dst))


if __name__ == "__main__":
    main()
