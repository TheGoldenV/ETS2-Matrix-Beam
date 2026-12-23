"""Probe mask mod: the stock high-beam mask resampled to a unique size, with a
signature in the unused X byte of the first 8 pixels so the DLL can find it.

usage: python -I make_probe_mask.py <stock_mask_dir> <out_src_dir> <out.scs>
"""
import os, shutil, struct, sys, zipfile

SW, SH = 512, 256          # stock size
W, H = 640, 320            # unique size (no stock mask uses it); same 2:1 aspect
SIG = b"MATRIXv1"          # in the X byte (ignored by B8G8R8X8 sampling) of pixels 0..7, row 0
HDR = 148

def main(stock, out_src, out_scs):
    b = open(os.path.join(stock, "trucklight_mask_high.tobj.dds"), "rb").read()
    assert b[:4] == b"DDS " and len(b) == HDR + SW * SH * 4
    hdr, px = bytearray(b[:HDR]), b[HDR:]
    g = lambda x, y: px[(y * SW + x) * 4 + 1]
    out = bytearray(W * H * 4)
    for y in range(H):
        fy = (y + 0.5) * SH / H - 0.5
        y0 = min(max(int(fy // 1), 0), SH - 1); y1 = min(y0 + 1, SH - 1); ty = min(max(fy - y0, 0.0), 1.0)
        for x in range(W):
            fx = (x + 0.5) * SW / W - 0.5
            x0 = min(max(int(fx // 1), 0), SW - 1); x1 = min(x0 + 1, SW - 1); tx = min(max(fx - x0, 0.0), 1.0)
            v = (g(x0, y0) * (1 - tx) + g(x1, y0) * tx) * (1 - ty) + (g(x0, y1) * (1 - tx) + g(x1, y1) * tx) * ty
            v = int(round(v)); o = (y * W + x) * 4
            out[o] = out[o + 1] = out[o + 2] = v; out[o + 3] = 255
    for i, c in enumerate(SIG):
        out[i * 4 + 3] = c
    struct.pack_into("<III", hdr, 12, H, W, W * 4)   # height, width, pitch
    dst = os.path.join(out_src, "material", "custom")
    os.makedirs(dst, exist_ok=True)
    open(os.path.join(dst, "trucklight_mask_high.dds"), "wb").write(bytes(hdr) + bytes(out))
    shutil.copyfile(os.path.join(stock, "trucklight_mask_high.tobj"), os.path.join(dst, "trucklight_mask_high.tobj"))
    open(os.path.join(out_src, "manifest.sii"), "w", newline="\n").write(
        'SiiNunit\n{\nmod_package : .package_name\n{\n\tpackage_version: "0.1"\n'
        '\tdisplay_name: "Matrix beam - probe mask"\n\tauthor: "ETS2LA dev-1.2"\n\tcategory[]: "truck"\n'
        '\tcompatible_versions[]: "1.62.*"\n\tdescription_file: "description.txt"\n}\n}\n')
    open(os.path.join(out_src, "description.txt"), "w", newline="\n").write(
        "TEST ONLY - matrix probe mask.\n\nStock high-beam shape, resampled to 640x320 with a hidden\n"
        "signature so the matrix_probe.dll game plugin can find it.\nOn its own it should look exactly like the stock high beam.\n")
    with zipfile.ZipFile(out_scs, "w", zipfile.ZIP_DEFLATED) as z:
        for dp, _, fs in os.walk(out_src):
            for f in sorted(fs):
                p = os.path.join(dp, f); z.write(p, os.path.relpath(p, out_src).replace(os.sep, "/"))
    print(out_scs)

if __name__ == "__main__":
    main(*sys.argv[1:4])
