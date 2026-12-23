// test_effect.cpp - the reader for the game's effect.scs (effect_reader.h) and the steps in gate_data.h.
// usage: test_effect.exe <gate\test_effect.scs> [the game's effect.scs]
// Good archives must give exactly the gated shaders; thousands of damaged ones must never crash or give anything else.
#include <chrono>
#include <cstdio>
#include <random>
#include "effect_reader.h"
#include "gate/gate_data.h"
static int fails = 0;
static void check(bool ok, const char *what) { printf("%s %s\n", ok ? "ok   " : "FAIL ", what); fails += !ok; }
static uint64_t fnv(const uint8_t *b, size_t n) { uint64_t h = 0xcbf29ce484222325ull; for (size_t i = 0; i < n; i++) h = (h ^ b[i]) * 0x100000001b3ull; return h; }
// 0 not read, 1 read but not the known shader, 2 the known shader
static int look(const char *path, int v) {
    fx::Archive a;
    std::vector<uint8_t> f;
    const GateVariant &g = GATE_VARIANTS[v];
    if (!a.open(path) || !a.file(g.file_hash, f, 1u << 22)) return 0;
    for (size_t i = 0; i + g.orig_size <= f.size(); i++)
        if (!memcmp(&f[i], "DXBC", 4)) return fnv(&f[i], g.orig_size) == g.orig_fnv ? 2 : 1;
    return 1;
}
int main(int argc, char **argv) {
    if (argc < 2) return 2;
    for (int i = 1; i < argc && i < 3; i++) {
        const auto t = std::chrono::steady_clock::now();
        const bool ok = look(argv[i], 0) == 2 && look(argv[i], 1) == 2;
        printf("      %s: %.1f ms for both\n", argv[i], std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t).count());
        check(ok, i == 1 ? "test archive: both headlight shaders read, hashes as known" : "the game's own effect.scs: both headlight shaders read, hashes as known");
    }
    size_t ours = 0;
    for (auto &g : GATE_VARIANTS) { const uint32_t *w = g.steps; for (uint32_t n = *w++; n; n--) { ours += w[2]; w += 3 + w[2]; } }
    check(ours * 4 < 4000, "the steps hold under 4 kB of inserted words for both shaders together (none of the game's code)");
    fx::Archive none;
    check(!none.open("no_such_file.scs") && !none.error.empty(), "a missing file is refused with a reason");
    std::vector<uint8_t> good;
    if (FILE *f = fopen(argv[1], "rb")) { int c; while ((c = fgetc(f)) != EOF) good.push_back((uint8_t)c); fclose(f); }
    std::mt19937 r(7);
    int known = 0, other = 0, refused = 0;
    const char *tmp = "test_effect_damaged.tmp";
    for (int k = 0; k < 3000; k++) {
        std::vector<uint8_t> b = good;
        if (k % 5 == 0) b.resize(r() % b.size());
        else for (int n = 1 + r() % 4; n--;) {
            const size_t zone = k % 5 == 1 ? 0x34 : k % 5 == 2 ? 300 : b.size();  // the header, the tables at the end, anywhere
            const size_t at = k % 5 == 2 ? b.size() - 1 - r() % zone : r() % zone;
            b[at] = (uint8_t)r();
        }
        FILE *f = fopen(tmp, "wb"); if (!f) return 2;
        fwrite(b.data(), 1, b.size(), f); fclose(f);
        const int got = look(tmp, k & 1);
        (got == 2 ? known : got == 1 ? other : refused)++;
    }
    remove(tmp);
    printf("      3000 damaged archives: %d refused, %d read as something else (its hash is refused), %d untouched where it matters\n", refused, other, known);
    check(refused > 500, "damaged archives: no crash, and they are refused");
    printf("%s\n", fails ? "FAILED" : "PASSED");
    return fails != 0;
}
