// effect_reader.h - reads one file out of the game's own effect.scs (SCS HashFS version 2), so that this DLL does not have to carry any
// of the game's shaders: the headlight shaders are read from the player's own game, checked by hash and changed in memory (gate_data.h).
// Only the header, the two tables and the wanted entries are read. Everything from the file is bounds-checked; any surprise is "not found".
#pragma once
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace fx {

// ---- inflate (RFC 1951) in a zlib wrapper (RFC 1950) --------------------------------------------------------------
struct Inflate {
    const uint8_t *p, *end;
    std::vector<uint8_t> &out;
    size_t limit;
    uint32_t bits = 0;
    int have = 0;
    bool bad = false;
    Inflate(const uint8_t *b, size_t n, std::vector<uint8_t> &o, size_t lim) : p(b), end(b + n), out(o), limit(lim) {}

    int bit() {
        if (!have) {
            if (p >= end) { bad = true; return 0; }
            bits = *p++;
            have = 8;
        }
        const int b = bits & 1;
        bits >>= 1;
        have--;
        return b;
    }
    int get(int n) {
        int v = 0;
        for (int i = 0; i < n; i++) v |= bit() << i;
        return v;
    }
    struct Code { uint16_t count[16]; uint16_t sym[288]; };
    static bool make(Code &c, const uint8_t *len, int n) {  // false: more codes than fit
        memset(c.count, 0, sizeof c.count);
        for (int i = 0; i < n; i++) c.count[len[i]]++;
        c.count[0] = 0;
        int left = 1;
        for (int l = 1; l < 16; l++) { left = left * 2 - c.count[l]; if (left < 0) return false; }
        uint16_t off[16] = {};
        for (int l = 1; l < 15; l++) off[l + 1] = off[l] + c.count[l];
        for (int i = 0; i < n; i++) if (len[i]) c.sym[off[len[i]]++] = (uint16_t)i;
        return true;
    }
    int symbol(const Code &c) {
        int code = 0, first = 0, index = 0;
        for (int l = 1; l < 16; l++) {
            code |= bit();
            const int n = c.count[l];
            if (code - n < first) return c.sym[index + (code - first)];
            index += n;
            first = (first + n) << 1;
            code <<= 1;
            if (bad) return -1;
        }
        bad = true;
        return -1;
    }
    void block(const Code &ll, const Code &dd) {
        static const uint16_t lb[29] = {3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258};
        static const uint8_t le[29] = {0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0};
        static const uint16_t db[30] = {1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193, 257, 385, 513, 769, 1025, 1537, 2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577};
        static const uint8_t de[30] = {0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13};
        while (!bad) {
            int s = symbol(ll);
            if (bad || s == 256) return;
            if (s < 256) {
                if (out.size() >= limit) { bad = true; return; }
                out.push_back((uint8_t)s);
                continue;
            }
            s -= 257;
            if (s >= 29) { bad = true; return; }
            const int len = lb[s] + get(le[s]);
            const int d = symbol(dd);
            if (bad || d < 0 || d >= 30) { bad = true; return; }
            const size_t dist = (size_t)db[d] + get(de[d]);
            if (bad || dist > out.size() || out.size() + len > limit) { bad = true; return; }
            for (int i = 0; i < len; i++) out.push_back(out[out.size() - dist]);
        }
    }
    bool run() {
        if (end - p < 2 || (p[0] & 15) != 8 || ((p[0] << 8) | p[1]) % 31 || (p[1] & 32)) return false;
        p += 2;
        int last;
        do {
            last = bit();
            const int type = get(2);
            if (type == 0) {
                have = 0;
                if (end - p < 4) return false;
                const unsigned n = p[0] | p[1] << 8, inv = p[2] | p[3] << 8;
                p += 4;
                if ((n ^ inv) != 0xffff || (size_t)(end - p) < n || out.size() + n > limit) return false;
                out.insert(out.end(), p, p + n);
                p += n;
            } else if (type == 1 || type == 2) {
                uint8_t len[320] = {};
                Code ll, dd;
                int nl = 288, nd = 30;
                if (type == 1) {
                    for (int i = 0; i < 288; i++) len[i] = i < 144 ? 8 : i < 256 ? 9 : i < 280 ? 7 : 8;
                    for (int i = 0; i < 30; i++) len[288 + i] = 5;
                } else {
                    nl = get(5) + 257; nd = get(5) + 1;
                    const int nc = get(4) + 4;
                    if (bad || nl > 286 || nd > 30) return false;
                    static const uint8_t order[19] = {16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15};
                    uint8_t cl[19] = {};
                    for (int i = 0; i < nc; i++) cl[order[i]] = (uint8_t)get(3);
                    Code cc;
                    if (!make(cc, cl, 19)) return false;
                    for (int i = 0; i < nl + nd;) {
                        const int s = symbol(cc);
                        if (bad || s < 0) return false;
                        if (s < 16) { len[i++] = (uint8_t)s; continue; }
                        uint8_t v = 0;
                        int rep;
                        if (s == 16) { if (!i) return false; v = len[i - 1]; rep = 3 + get(2); }
                        else rep = s == 17 ? 3 + get(3) : 11 + get(7);
                        if (bad || i + rep > nl + nd) return false;
                        while (rep--) len[i++] = v;
                    }
                }
                if (!make(ll, len, nl) || !make(dd, len + nl, nd)) return false;
                block(ll, dd);
            } else return false;
        } while (!last && !bad);
        return !bad;  // the checksum at the end is not needed: what is used is checked by its own hash
    }
};

inline bool unzip(const std::vector<uint8_t> &in, std::vector<uint8_t> &out, size_t limit) {
    out.clear();
    return Inflate(in.data(), in.size(), out, limit).run();
}

// ---- the archive --------------------------------------------------------------------------------------------------
class Archive {
    FILE *f = nullptr;
    uint64_t size = 0;
    std::vector<uint8_t> entries, meta;

    bool read(uint64_t at, uint64_t n, std::vector<uint8_t> &b) {
        if (at > size || n > size - at) return false;
        b.resize((size_t)n);
        return !_fseeki64(f, (long long)at, SEEK_SET) && (n == 0 || fread(b.data(), 1, (size_t)n, f) == n);
    }
    static uint32_t u32(const std::vector<uint8_t> &b, size_t at) { uint32_t v; memcpy(&v, &b[at], 4); return v; }
    static uint64_t u64(const std::vector<uint8_t> &b, size_t at) { uint64_t v; memcpy(&v, &b[at], 8); return v; }

public:
    std::string error;
    ~Archive() { if (f) fclose(f); }
    bool open(const char *path) {
        f = fopen(path, "rb");
        if (!f) { error = "cannot be opened"; return false; }
        if (_fseeki64(f, 0, SEEK_END)) { error = "cannot be read"; return false; }
        size = (uint64_t)_ftelli64(f);
        std::vector<uint8_t> h, z;
        if (!read(0, 0x34, h) || memcmp(h.data(), "SCS#", 4) || h[4] != 2 || h[5] != 0) { error = "is not a HashFS version 2 archive"; return false; }
        const uint32_t n = u32(h, 12), en = u32(h, 16), mn = u32(h, 24);
        if (en > (1u << 26) || mn > (1u << 26) || !read(u64(h, 28), en, z) || !unzip(z, entries, 1u << 27) || entries.size() < (uint64_t)n * 16 ||
            !read(u64(h, 36), mn, z) || !unzip(z, meta, 1u << 27)) { error = "has tables that cannot be read"; return false; }
        entries.resize((size_t)n * 16);
        return true;
    }
    // The file whose path hashes to `hash`. limit: the largest size taken.
    bool file(uint64_t hash, std::vector<uint8_t> &out, size_t limit) {
        out.clear();
        for (size_t e = 0; e + 16 <= entries.size(); e += 16) {
            if (u64(entries, e) != hash) continue;
            const size_t first = u32(entries, e + 8), count = entries[e + 12] | entries[e + 13] << 8;
            for (size_t i = 0; i < count; i++) {
                if ((first + i + 1) * 4 > meta.size()) return false;
                const uint32_t w = u32(meta, (first + i) * 4);
                if (w >> 24 != 128) continue;  // 128: a plain file
                const size_t m = (size_t)(w & 0xffffff) * 4;
                if (m + 16 > meta.size()) return false;
                const uint32_t packed = u32(meta, m) & 0x0fffffff, how = u32(meta, m) >> 28, plain = u32(meta, m + 4) & 0x0fffffff;
                if (packed > limit || plain > limit || how > 1) return false;
                std::vector<uint8_t> z;
                if (!read((uint64_t)u32(meta, m + 12) * 16, packed, z)) return false;
                if (!how) { out.swap(z); return true; }
                return unzip(z, out, plain) && out.size() == plain;
            }
            return false;
        }
        return false;
    }
};

}  // namespace fx
