"""Low-beam fill for the matrix beam DLL: what a shaded part of the high-beam mask falls back to.

lowfill = min(high, norm), both stock masks resampled to 640x320 exactly like make_probe_mask.py,
so it lines up pixel for pixel with the probe mask. Writes 640*320 gray bytes plus a preview.
usage: python -I make_lowfill.py <stock_dir> <out.bin> <preview.png>
"""
import os, struct, sys, zlib

SW, SH, W, H, HDR = 512, 256, 640, 320, 148

def load(path):
    b = open(path, "rb").read()
    assert b[:4] == b"DDS " and len(b) == HDR + SW * SH * 4, path
    return b[HDR:]

def resample(px):  # same bilinear as make_probe_mask.py, gray from the G byte
    g = lambda x, y: px[(y * SW + x) * 4 + 1]
    out = bytearray(W * H)
    for y in range(H):
        fy = (y + 0.5) * SH / H - 0.5
        y0 = min(max(int(fy // 1), 0), SH - 1); y1 = min(y0 + 1, SH - 1); ty = min(max(fy - y0, 0.0), 1.0)
        for x in range(W):
            fx = (x + 0.5) * SW / W - 0.5
            x0 = min(max(int(fx // 1), 0), SW - 1); x1 = min(x0 + 1, SW - 1); tx = min(max(fx - x0, 0.0), 1.0)
            v = (g(x0, y0) * (1 - tx) + g(x1, y0) * tx) * (1 - ty) + (g(x0, y1) * (1 - tx) + g(x1, y1) * tx) * ty
            out[y * W + x] = int(round(v))
    return out

def png(path, w, h, gray):
    raw = b"".join(b"\0" + bytes(gray[y * w:(y + 1) * w]) for y in range(h))
    chunk = lambda t, d: struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d) & 0xffffffff)
    open(path, "wb").write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 0, 0, 0, 0))
                           + chunk(b"IDAT", zlib.compress(raw, 9)) + chunk(b"IEND", b""))

def main(stock, out_bin, preview):
    hi = resample(load(os.path.join(stock, "trucklight_mask_high.tobj.dds")))
    lo = resample(load(os.path.join(stock, "trucklight_mask_norm.tobj.dds")))
    fill = bytes(min(a, b) for a, b in zip(hi, lo))
    open(out_bin, "wb").write(fill)
    png(preview, W, H * 2, hi + fill)  # top: high beam, bottom: what a shaded area falls back to
    changed = sum(1 for a, b in zip(hi, fill) if a != b)
    print(f"{out_bin}: {len(fill)} bytes, {changed} pixels darker than the high beam")

if __name__ == "__main__":
    main(*sys.argv[1:4])
