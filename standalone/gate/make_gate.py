"""make_gate.py - builds the distance-gated headlight shaders for the matrix beam ("depth gate").

ETS2 lights the scene in a deferred pass (effect def.apply.light.list). For a projector light (the headlights) its pixel
shader computes, per lit pixel, z = the distance in metres along the lamp's axis (checked on 9 captured frames: the
row it is taken from is a unit vector, and the two high-beam lamps are the only lights with the mask, texture 0, range
220 m), then samples the high-beam mask (texture set 0 = t1) and multiplies the light by it.

This script patches that shader so a box only darkens what is at or beyond the vehicle it is for. Right after every
sample of t1 it adds:

    sample_l  rN, uv, t16 (same sampler, same swizzle)   ; t16: rgb = the mask WITHOUT boxes, a = where boxes start (m)
    add       rN.a, z, -rN.a
    mad_sat   rN.a, rN.a, 1/band, 1                       ; 0 nearer than start - band, 1 from start on
    add       dest, dest, -rN                             ; boxed - unboxed
    mad       dest, rN.aaaa, dest, rN                     ; unboxed + gate * (boxed - unboxed)

With nothing bound at t16 the sample reads 0, the gate is 1 and the result is exactly the boxed mask: the patched
shader then draws like the game's. Nothing else in the shader changes (the script checks the disassembly).

None of the game's bytecode goes into gate_data.h or the DLL. gate_data.h only gets the hashes of the game's two shaders and, for each,
a list of "copy this stretch of the original" and "insert these words" steps. The DLL reads the originals from the player's own effect.scs
when it starts (effect_reader.h), checks them, applies the steps in memory and checks the result.

The files this script writes next to gate_data.h (light_*.orig.dxbc, light_*.gated.dxbc, light_*.gated.asm, test_effect.scs) DO come from
your own game files. They are for the tests on your machine: do not share them.

usage: python -I make_gate.py <the game's effect.scs> <out dir>
"""
import ctypes, difflib, re, struct, sys, os, zlib

BAND_M = 2.0          # the gate goes from 0 to 1 over this many metres before the start distance
GATE_REG = 16         # t16: free in both variants (they use t0-t9, t12, t13, t15)

# ---- DXBC checksum (MD5 with DXBC's own padding; vkd3d_compute_dxbc_checksum) ------------------------------------
def _md5_transform(state, block):
    import math
    K = [int(abs(math.sin(i + 1)) * 2 ** 32) & 0xffffffff for i in range(64)]
    S = [7, 12, 17, 22] * 4 + [5, 9, 14, 20] * 4 + [4, 11, 16, 23] * 4 + [6, 10, 15, 21] * 4
    X = struct.unpack('<16I', block)
    a, b, c, d = state
    for i in range(64):
        if i < 16: f = (b & c) | (~b & d); g = i
        elif i < 32: f = (d & b) | (~d & c); g = (5 * i + 1) % 16
        elif i < 48: f = b ^ c ^ d; g = (3 * i + 5) % 16
        else: f = c ^ (b | ~d); g = (7 * i) % 16
        f = (f + a + K[i] + X[g]) & 0xffffffff
        a, d, c = d, c, b
        b = (b + (((f << S[i]) | (f >> (32 - S[i]))) & 0xffffffff)) & 0xffffffff
    return [(x + y) & 0xffffffff for x, y in zip(state, [a, b, c, d])]


def dxbc_checksum(blob):
    data = blob[20:]
    st = [0x67452301, 0xefcdab89, 0x98badcfe, 0x10325476]
    full = len(data) // 64 * 64
    for i in range(0, full, 64):
        st = _md5_transform(st, data[i:i + 64])
    rest = bytearray(data[full:]) + b'\x80'
    bits = (len(data) * 8) & 0xffffffff
    if len(rest) > 56:  # no room: this block padded out, then a block with only the two numbers
        st = _md5_transform(st, bytes(rest + b'\0' * (64 - len(rest))))
        last = bytearray(64)
    else:  # the numbers wrap the remaining bytes: bit count first, the rest moved 4 bytes on
        last = bytearray(4) + rest + bytearray(60 - len(rest))
    struct.pack_into('<I', last, 0, bits)
    struct.pack_into('<I', last, 60, (bits >> 2) | 1)
    st = _md5_transform(st, bytes(last))
    return struct.pack('<4I', *st)


# ---- container ------------------------------------------------------------------------------------------------
# The two shader files in effect.scs, by the hash of their path (HashFS names its files by hash only).
FILES = {'aoc': 0x356571ec182495fe, 'base': 0x1e0ac41055afec83}


def read_scs(path, want):
    """{path hash: bytes} of the wanted plain files in a HashFS version 2 archive."""
    out = {}
    with open(path, 'rb') as f:
        h = f.read(0x34)
        assert h[:4] == b'SCS#' and struct.unpack_from('<H', h, 4)[0] == 2, 'not a HashFS version 2 archive'
        n, en, _, mn, ea, ma = struct.unpack_from('<4I2Q', h, 12)
        f.seek(ea); entries = zlib.decompress(f.read(en))
        f.seek(ma); meta = zlib.decompress(f.read(mn))
        for i in range(n):
            hh, first, count, _ = struct.unpack_from('<QIHH', entries, 16 * i)
            if hh not in want: continue
            for c in range(count):
                w = struct.unpack_from('<I', meta, (first + c) * 4)[0]
                if w >> 24 != 128: continue
                a, b, _, d = struct.unpack_from('<4I', meta, (w & 0xffffff) * 4)
                f.seek(d * 16); z = f.read(a & 0x0fffffff)
                out[hh] = zlib.decompress(z) if a >> 28 else z
    return out


def test_archive(path, files):
    """A tiny archive of the same kind with only the given files, for the DLL's tests."""
    body, entries, meta = bytearray(b'\0' * 0x40), b'', []
    for k, (hh, data) in enumerate(sorted(files.items())):
        z = zlib.compress(data, 9)
        body += b'\0' * (-len(body) % 16)
        entries += struct.pack('<QIHH', hh, 5 * k, 1, 0)
        meta += [128 << 24 | (5 * k + 1), 1 << 28 | len(z), len(data), 0, len(body) // 16]
        body += z
    e, m = zlib.compress(entries), zlib.compress(struct.pack('<%dI' % len(meta), *meta))
    ea = len(body); ma = ea + len(e)
    struct.pack_into('<4sHH4s4I2Q', body, 0, b'SCS#', 2, 0, b'CITY', len(files), len(e), len(meta), len(m), ea, ma)
    open(path, 'wb').write(bytes(body) + e + m)


def dxbc_of(b):
    i = b.find(b'DXBC')
    size = struct.unpack_from('<I', b, i + 24)[0]
    return b[i:i + size]


def delta_of(old, new):
    """[(copy from, words, [inserted words])]: new, as stretches of old plus what is ours. In 4-byte words."""
    a, b = (struct.unpack('<%dI' % (len(x) // 4), x) for x in (old, new))
    steps, i, j = [], 0, 0
    while j < len(b):
        n = 0
        while i + n < len(a) and j + n < len(b) and a[i + n] == b[j + n]: n += 1
        at, i, j, ins = i, i + n, j + n, []
        while j < len(b):  # until both run together again for 8 words (or to the end)
            hit = next((k for k in range(0, 65) if i + k < len(a) and a[i + k:i + k + 8] == b[j:j + 8]), None)
            if hit is not None: i += hit; break
            ins.append(b[j]); j += 1
        steps.append((at, n, ins))
    back = []
    for at, n, ins in steps: back += list(a[at:at + n]) + ins
    assert tuple(back) == b, 'the steps do not give the patched shader'
    # ours: 5 instructions for each of 8 samples and one declaration, plus the changed header words. More would mean the game's code got in.
    assert sum(len(x[2]) for x in steps) * 4 <= len(new) - len(old) + 400, 'the steps hold more than our own instructions'
    return steps


def chunks_of(blob):
    assert blob[:4] == b'DXBC'
    ver, size, n = struct.unpack_from('<3I', blob, 20)
    assert ver == 1 and size == len(blob)
    offs = struct.unpack_from('<%dI' % n, blob, 32)
    out = []
    for o in offs:
        cc = blob[o:o + 4].decode('ascii')
        sz = struct.unpack_from('<I', blob, o + 4)[0]
        out.append((cc, blob[o + 8:o + 8 + sz]))
    return out


def build(chunks):
    n = len(chunks)
    head = 32 + 4 * n
    offs, body = [], b''
    for cc, data in chunks:
        offs.append(head + len(body))
        body += cc.encode('ascii') + struct.pack('<I', len(data)) + data
    total = head + len(body)
    blob = bytearray(b'DXBC' + b'\0' * 16 + struct.pack('<3I', 1, total, n) + struct.pack('<%dI' % n, *offs) + body)
    blob[4:20] = dxbc_checksum(bytes(blob))
    return bytes(blob)


# ---- SM5 tokens -------------------------------------------------------------------------------------------------
OP_ADD, OP_MAD, OP_SAMPLE_L, OP_DCL_RESOURCE, OP_DCL_TEMPS, OP_CUSTOMDATA = 0, 50, 72, 88, 104, 53
SAT = 1 << 13
T_TEMP, T_IMM32, T_RESOURCE = 0, 4, 7


def ins_len(tok, p):
    op = tok[p] & 0x7ff
    return tok[p + 1] if op == OP_CUSTOMDATA else (tok[p] >> 24) & 0x7f


def instructions(tok):
    p = 2
    while p < len(tok):
        n = ins_len(tok, p)
        assert n > 0, 'zero-length instruction at %d' % p
        yield p, tok[p] & 0x7ff, n
        p += n
    assert p == len(tok)


def operand_len(tok, p):
    t, p0 = tok[p], p
    p += 1
    ext = t >> 31
    while ext:
        ext = tok[p] >> 31
        p += 1
    ncomp, otype, idim = t & 3, (t >> 12) & 0xff, (t >> 20) & 3
    if otype == T_IMM32: p += 1 if ncomp == 1 else 4
    elif otype == 5: p += 2 if ncomp == 1 else 8
    for k in range(idim):
        rep = (t >> (22 + 3 * k)) & 7
        if rep == 0: p += 1
        elif rep == 1: p += 2
        elif rep == 2: p += operand_len(tok, p)
        elif rep == 3: p += 1; p += operand_len(tok, p)
        elif rep == 4: p += 2; p += operand_len(tok, p)
        else: raise ValueError('index representation %d' % rep)
    return p - p0


def operands(tok, p):
    """[(position, length)] of the operands of the instruction at p."""
    q = p + 1
    if tok[p] >> 31:
        while True:
            e = tok[q]; q += 1
            if not e >> 31: break
    end, out = p + ins_len(tok, p), []
    while q < end:
        n = operand_len(tok, q)
        out.append((q, n))
        q += n
    assert q == end
    return out


def opcode(op, n, sat=False):
    return op | (SAT if sat else 0) | (n << 24)


def dst(reg, mask):
    return [0x00100002 | (mask << 4), reg]


def src(reg, swz, neg=False):
    t = 0x00100002 | (1 << 2) | ((swz[0] | swz[1] << 2 | swz[2] << 4 | swz[3] << 6) << 4)
    return [t | 0x80000000, 0x41, reg] if neg else [t, reg]


def sel(reg, comp, neg=False):  # one component, as fxc writes scalar sources (select_1)
    t = 0x00100002 | (2 << 2) | (comp << 4)
    return [t | 0x80000000, 0x41, reg] if neg else [t, reg]


def imm(f):
    return [0x00004001, struct.unpack('<I', struct.pack('<f', f))[0]]


def insn(op, *ops, sat=False):
    body = [w for o in ops for w in o]
    return [opcode(op, 1 + len(body), sat)] + body


IDENT = (0, 1, 2, 3)


def patch_shex(tok, zregs, label):
    """tok: SHEX tokens. zregs: per t1 site, in order, (register, component) of the distance. Returns new tokens, report."""
    sites, temps_at, t1_dcl, last_res = [], None, None, None
    for p, op, n in instructions(tok):
        if op == OP_DCL_TEMPS: temps_at = p
        if op == OP_DCL_RESOURCE:
            last_res = p
            q = p + 1  # a declaration: the register operand, then the return type token (not an operand)
            assert not tok[p] >> 31 and operand_len(tok, q) == 2
            if (tok[q] >> 12) & 0xff == T_RESOURCE and tok[q + 1] == 1: t1_dcl = p
        if op == OP_SAMPLE_L:
            ops = operands(tok, p)
            rq = ops[2][0]
            if (tok[rq] >> 12) & 0xff == T_RESOURCE and tok[rq + 1] == GATE_REG:
                raise ValueError('t16 is already used')
            if (tok[rq] >> 12) & 0xff == T_RESOURCE and tok[rq + 1] == 1: sites.append((p, n, ops))
    assert temps_at is not None and t1_dcl is not None and last_res is not None
    assert len(sites) == len(zregs), '%s: %d t1 samples, %d distances' % (label, len(sites), len(zregs))
    new_reg = tok[temps_at + 1]
    report = ['%s: %d temps -> %d (new r%d), %d sites, t%d declared like t1' % (label, new_reg, new_reg + 1, new_reg, len(sites), GATE_REG)]
    inserts = {}
    # declaration: a copy of t1's with the register changed
    n1 = ins_len(tok, t1_dcl)
    d = tok[t1_dcl:t1_dcl + n1]
    assert d[2] == 1
    d[2] = GATE_REG
    inserts[last_res + ins_len(tok, last_res)] = d
    for (p, n, ops), (zr, zc) in zip(sites, zregs):
        (dq, dn), (aq, an), (rq, rn), (sq, sn), (lq, ln) = ops
        dt = tok[dq]
        assert (dt >> 12) & 0xff == T_TEMP and (dt >> 2) & 3 == 0 and dn == 2, 'dest not a plain temp'
        dreg, dmask = tok[dq + 1], (dt >> 4) & 0xf
        rt = tok[rq]
        assert (rt >> 2) & 3 == 1 and rn == 2
        rswz = [(rt >> (4 + 2 * i)) & 3 for i in range(4)]
        a = rswz.index(3)  # where the texture's alpha (the start distance) lands
        assert sorted(rswz) == [0, 1, 2, 3] and not (dmask >> a) & 1 and bin(dmask).count('1') == 3, (rswz, dmask)
        # 1. the same sample from t16 into the new temp, all four components
        s = tok[p:p + n]
        s[dq - p] = (dt & ~0xf0) | (0xf << 4)
        s[dq - p + 1] = new_reg
        s[rq - p + 1] = GATE_REG
        A = (a, a, a, a)
        code = s
        code += insn(OP_ADD, dst(new_reg, 1 << a), sel(zr, zc), sel(new_reg, a, neg=True))
        code += insn(OP_MAD, dst(new_reg, 1 << a), sel(new_reg, a), imm(1.0 / BAND_M), imm(1.0), sat=True)
        code += insn(OP_ADD, dst(dreg, dmask), src(dreg, IDENT), src(new_reg, IDENT, neg=True))
        code += insn(OP_MAD, dst(dreg, dmask), src(new_reg, A), src(dreg, IDENT), src(new_reg, IDENT))
        inserts[p + n] = code
        report.append('  site at token %d: dest r%d mask %s, texture swizzle %s, start distance in .%s, distance r%d.%s' % (
            p, dreg, ''.join('xyzw'[i] for i in range(4) if dmask >> i & 1), ''.join('xyzw'[c] for c in rswz), 'xyzw'[a], zr, 'xyzw'[zc]))
    out = []
    for i, w in enumerate(tok):
        if i in inserts: out += inserts[i]
        out.append(w)
    at = temps_at + sum(len(v) for k, v in inserts.items() if k <= temps_at)  # where dcl_temps is now (the new dcl comes before it)
    assert out[at] & 0x7ff == OP_DCL_TEMPS and out[at + 1] == new_reg
    out[at + 1] = new_reg + 1
    out[1] = len(out)
    return out, report


# ---- disassembly ------------------------------------------------------------------------------------------------
d3dc = ctypes.WinDLL('d3dcompiler_47.dll')


def disasm(dxbc):
    blob = ctypes.c_void_p()
    hr = d3dc.D3DDisassemble(ctypes.c_char_p(dxbc), ctypes.c_size_t(len(dxbc)), ctypes.c_uint(0), None, ctypes.byref(blob))
    if hr & 0x80000000: raise RuntimeError('D3DDisassemble failed %08x' % (hr & 0xffffffff))
    vt = ctypes.cast(blob, ctypes.POINTER(ctypes.POINTER(ctypes.c_void_p))).contents
    ptr = ctypes.WINFUNCTYPE(ctypes.c_void_p, ctypes.c_void_p)(vt[3])(blob)
    size = ctypes.WINFUNCTYPE(ctypes.c_size_t, ctypes.c_void_p)(vt[4])(blob)
    return ctypes.string_at(ptr, size).decode('ascii', 'replace')


def zregs_from_asm(lines):
    """For each t1 sample: the register.component tested >= 0 just before (the distance), checked unchanged up to the sample."""
    out = []
    for i, l in enumerate(lines):
        if not re.search(r'sample_l_indexable\(texture2d\)\S* r\d+\.\w+, r\d+\.\w+, t1\.', l): continue
        ge = None
        for j in range(i - 1, max(0, i - 40), -1):
            m = re.search(r'\bge (r\d+)\.(\w), (r\d+)\.(\w), l\(0\.000000\)', lines[j])
            if m: ge = j; zr, zc = int(m.group(3)[1:]), 'xyzw'.index(m.group(4)); break
        assert ge is not None, 'no distance test before line %d' % (i + 1)
        for k in range(ge + 1, i):
            m = re.match(r'\s*[a-z_0-9]+(?:\([^)]*\))*\s+(r\d+)\.(\w+),', lines[k])
            if m and int(m.group(1)[1:]) == zr and 'xyzw'[zc] in m.group(2):
                raise ValueError('distance r%d.%s written at line %d before the sample at %d' % (zr, 'xyzw'[zc], k + 1, i + 1))
        out.append((zr, zc))
    return out


def check_diff(old, new, nsites, label):
    a, b = old.splitlines(), new.splitlines()
    added, removed = [], []
    for op in difflib.SequenceMatcher(None, a, b, autojunk=False).get_opcodes():
        tag, i1, i2, j1, j2 = op
        if tag in ('replace', 'delete'): removed += a[i1:i2]
        if tag in ('replace', 'insert'): added += b[j1:j2]
    removed = [l for l in removed if l.strip()]
    added = [l for l in added if l.strip()]
    # the header comments (e.g. "// Approximately N instruction slots used") may differ; nothing else
    removed_code = [l for l in removed if not l.strip().startswith('//')]
    added_code = [l for l in added if not l.strip().startswith('//')]
    assert [l.strip() for l in removed_code] == [l for l in (x.strip() for x in removed_code) if l.startswith('dcl_temps')], \
        '%s: lines removed: %s' % (label, removed_code[:5])
    pats = [r'dcl_temps \d+', r'dcl_resource_texture2d \(float,float,float,float\) t%d' % GATE_REG,
            r'sample_l_indexable\(texture2d\)\(float,float,float,float\) r\d+\.xyzw, r\d+\.\w+, t%d\.\w+, s\d, l\(0\.000000\)' % GATE_REG,
            r'add r\d+\.[xyzw], r\d+\.[xyzw], -r\d+\.[xyzw]',
            r'mad_sat r\d+\.[xyzw], r\d+\.[xyzw], l\(0\.500000\), l\(1\.000000\)',
            r'add r\d+\.[xyzw]{3}, r\d+\.[xyzw]{4}, -r\d+\.[xyzw]{4}',
            r'mad r\d+\.[xyzw]{3}, r\d+\.[xyzw]{4}, r\d+\.[xyzw]{4}, r\d+\.[xyzw]{4}']
    for l in added_code:
        assert any(re.fullmatch(p, l.strip()) for p in pats), '%s: unexpected line %r' % (label, l)
    n = len(added_code)
    assert n == 2 + 5 * nsites, '%s: %d lines added, expected %d' % (label, n, 2 + 5 * nsites)
    return added_code


def main():
    effect, out_dir = sys.argv[1:3]
    files = read_scs(effect, set(FILES.values()))
    assert len(files) == 2, 'the two headlight shader files are not in this archive: %s' % [hex(h) for h in files]
    os.makedirs(out_dir, exist_ok=True)
    header = ['// gate_data.h - written by make_gate.py: the hashes of the game\'s two headlight shaders and the steps that turn each into its gated',
              '// copy. Holds none of the game\'s bytecode: the DLL reads the originals from the player\'s own effect.scs (effect_reader.h).',
              '#pragma once', '#include <cstdint>',
              'static const float GATE_BAND_M = %.1ff;' % BAND_M, 'static const int GATE_SLOT = %d;' % GATE_REG]
    rows = []
    log = []
    for label in ('aoc', 'base'):
        orig = dxbc_of(files[FILES[label]])
        # self-tests: the checksum of the game's own blob, and rebuilding it unchanged gives the same bytes
        assert dxbc_checksum(orig) == orig[4:20], '%s: checksum code does not reproduce the stored checksum' % label
        ch = chunks_of(orig)
        assert build(ch) == orig, '%s: rebuilding the unchanged blob differs' % label
        names = [c for c, _ in ch]
        si = names.index('SHEX')
        shex = ch[si][1]
        tok = list(struct.unpack('<%dI' % (len(shex) // 4), shex))
        assert tok[1] == len(tok)
        old_asm = disasm(orig)
        zregs = zregs_from_asm(old_asm.splitlines())
        new_tok, rep = patch_shex(tok, zregs, label)
        ch[si] = ('SHEX', struct.pack('<%dI' % len(new_tok), *new_tok))
        gated = build(ch)
        assert dxbc_checksum(gated) == gated[4:20]
        new_asm = disasm(gated)
        added = check_diff(old_asm, new_asm, len(zregs), label)
        open(os.path.join(out_dir, 'light_%s.gated.dxbc' % label), 'wb').write(gated)
        open(os.path.join(out_dir, 'light_%s.orig.dxbc' % label), 'wb').write(orig)  # for the tests (standalone_harness gate)
        open(os.path.join(out_dir, 'light_%s.gated.asm' % label), 'w').write(new_asm)
        fnv = lambda b: __import__('functools').reduce(lambda h, c: ((h ^ c) * 0x100000001b3) & 0xffffffffffffffff, b, 0xcbf29ce484222325)
        steps = delta_of(orig, gated)
        words = [len(steps)]
        for at, n, ins in steps: words += [at, n, len(ins)] + ins
        header.append('static const uint32_t GATE_STEPS_%s[] = {  // count, then for each step: copy from, words to copy, words to insert, those words' % label)
        header += ['    ' + ' '.join('0x%xu,' % w for w in words[k:k + 14]) for k in range(0, len(words), 14)] + ['};']
        rows.append('    {"%s", 0x%016xull, 0x%016xull, %du, 0x%016xull, %du, GATE_STEPS_%s, %d, %d},' % (
            label, FILES[label], fnv(orig), len(orig), fnv(gated), len(gated), label, len(words), len(zregs)))
        log.append('  %s: %d steps, %d of %d words inserted' % (label, len(steps), sum(len(x[2]) for x in steps), len(gated) // 4))
        log += rep + ['  %s: %d -> %d bytes, chunks %s, checksum ok, disassembly differs only by %d added lines (and dcl_temps)' % (
            label, len(orig), len(gated), names, len(added) - 1)] + ['    + ' + l.strip() for l in added[:8]]
    header += ['struct GateVariant { const char *name; uint64_t file_hash; uint64_t orig_fnv; uint32_t orig_size; uint64_t gated_fnv; uint32_t gated_size; const uint32_t *steps; int nsteps; int sites; };',
               'static const GateVariant GATE_VARIANTS[] = {'] + rows + ['};']
    test_archive(os.path.join(out_dir, 'test_effect.scs'), files)
    header += ['']
    open(os.path.join(out_dir, 'gate_data.h'), 'w').write('\n'.join(header))
    print('\n'.join(log))


if __name__ == '__main__':
    main()
