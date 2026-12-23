"""Wide high-beam mask mod: the probe mask with the high beam's EXTRA light (what it adds over the low beam)
stretched sideways, so that it reaches +-ZONE degrees instead of about +-10 degrees. The low-beam picture,
the rows, the header and the hidden signature are untouched.

usage: python -I make_wide_mask.py <probe_mask.dds> <lowfill.bin> <zone_deg> <out_src_dir> <out.scs>

Model (640 x 320 mask, 65 degrees across, so f = 320 / tan(32.5 deg) = 502.3 px):
  extra(x, y) = high(x, y) - low(x, y)          where that is more than 1 (rounding), else 0
  new(x, y)   = low(x, y) + extra(xc + (x - xc) / k, y)      k = f * tan(ZONE) / today's half width of the lit zone,
                capped at the stock high beam's brightest value (the low beam is brighter on the right, so the sum could exceed it)
So the pixel at the middle of the zone is unchanged, the zone is k times as wide, and outside it new is the low beam
(within 4 of 255: the faint tail of the stock mask's edge is stretched too).
"""
import math, os, shutil, struct, sys, zipfile

W, H, HDR = 640, 320, 148
FOV_DEG = 65.0
THRESH = 12      # "clearly brighter than the low beam", as in the measurements in the README


def load(dds_path, low_path):
    b = open(dds_path, "rb").read()
    assert b[:4] == b"DDS " and len(b) == HDR + W * H * 4, "not the 640x320 probe mask"
    low = open(low_path, "rb").read()
    assert len(low) == W * H, "lowfill.bin is not 640x320"
    return b[:HDR], b[HDR:], low


def lit_zone(px, low):
    x0, x1 = W, -1
    for y in range(H):
        for x in range(W):
            if px[(y * W + x) * 4 + 1] > low[y * W + x] + THRESH:
                x0 = min(x0, x); x1 = max(x1, x)
    return x0, x1


def widen(px, low, zone_deg):
    x0, x1 = lit_zone(px, low)
    xc, half = (x0 + x1 + 1) / 2.0, (x1 + 1 - x0) / 2.0
    f = (W / 2.0) / math.tan(math.radians(FOV_DEG / 2.0))
    k = f * math.tan(math.radians(zone_deg)) / half
    extra = [[0] * W for _ in range(H)]
    for y in range(H):
        for x in range(W):
            d = px[(y * W + x) * 4 + 1] - low[y * W + x]
            extra[y][x] = d if d > 1 else 0
    peak = max(px[(y * W + x) * 4 + 1] for y in range(H) for x in range(W))   # never brighter than the stock high beam is anywhere
    out = bytearray(px)           # keeps the header's pixel layout, the X byte (signature) and the rows we do not touch
    for y in range(H):
        row = extra[y]
        for x in range(W):
            fx = xc + (x + 0.5 - xc) / k - 0.5
            i0 = math.floor(fx); t = fx - i0
            e0 = row[i0] if 0 <= i0 < W else 0
            e1 = row[i0 + 1] if 0 <= i0 + 1 < W else 0
            v = min(peak, max(low[y * W + x], int(round(low[y * W + x] + e0 * (1 - t) + e1 * t))))
            o = (y * W + x) * 4
            out[o] = out[o + 1] = out[o + 2] = v
    return bytes(out), (x0, x1, xc, half, k)


def main(src, lowp, zone, out_src, out_scs):
    zone = float(zone)
    hdr, px, low = load(src, lowp)
    new, info = widen(px, low, zone)
    print("today's lit zone: columns %d-%d (centre %.1f, half width %.1f px); stretch x%.3f for +-%g degrees" % (info[0], info[1], info[2], info[3], info[4], zone))
    dst = os.path.join(out_src, "material", "custom")
    os.makedirs(dst, exist_ok=True)
    open(os.path.join(dst, "trucklight_mask_high.dds"), "wb").write(hdr + new)
    here = os.path.dirname(os.path.abspath(__file__))
    srcdir = os.path.join(here, "mask_src")
    shutil.copyfile(os.path.join(srcdir, "material", "custom", "trucklight_mask_high.tobj"), os.path.join(dst, "trucklight_mask_high.tobj"))
    shutil.copyfile(os.path.join(srcdir, "manifest.sii"), os.path.join(out_src, "manifest.sii"))
    open(os.path.join(out_src, "description.txt"), "w", newline="\n").write(
        "TEST ONLY - matrix probe mask, wide high beam.\n\nThe stock high-beam shape resampled to 640x320 with a hidden\n"
        "signature (as the probe mask), but the extra light of the high beam\nreaches +-%g degrees sideways instead of about +-10.\n"
        "The low-beam picture is unchanged.\n" % zone)
    with zipfile.ZipFile(out_scs, "w", zipfile.ZIP_DEFLATED) as z:
        for name in ("description.txt", "manifest.sii", "material/custom/trucklight_mask_high.dds", "material/custom/trucklight_mask_high.tobj"):
            z.write(os.path.join(out_src, *name.split("/")), name)
    print(out_scs)


if __name__ == "__main__":
    main(*sys.argv[1:6])
