"""Packs the two mods into .scs files (plain zips). usage: python -I build_mods.py [out dir]"""
import os, sys, zipfile

here = os.path.dirname(os.path.abspath(__file__))
out_dir = sys.argv[1] if len(sys.argv) > 1 else here
for folder, name in (("beam-mask", "matrix_beam_mask.scs"), ("lamp-aim", "matrix_beam_scania_s_lamps.scs")):
    src, out = os.path.join(here, folder, "src"), os.path.join(out_dir, name)
    with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED) as z:
        for dp, ds, fs in os.walk(src):
            ds.sort()
            for f in sorted(fs):
                p = os.path.join(dp, f)
                info = zipfile.ZipInfo(os.path.relpath(p, src).replace(os.sep, "/"), (2026, 12, 23, 0, 0, 0))
                info.compress_type = zipfile.ZIP_DEFLATED
                z.writestr(info, open(p, "rb").read())
    print(out)
