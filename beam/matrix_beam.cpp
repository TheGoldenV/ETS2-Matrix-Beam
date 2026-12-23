// matrix_beam.cpp - ETS2 matrix high beam: the in-game half.
//
// Loaded by the game as a telemetry SDK plugin (bin\win_x64\plugins). It finds the
// high-beam mask texture (640x320 from the matrix mask mod, signature "MATRIXv1"
// in the X bytes of row 0, or a 24-point pixel fingerprint) exactly as the probe
// did, then draws dark boxes into it that the ETS2LA "Matrix Beam" plugin puts in
// shared memory (Local\ETS2LA_MatrixBeam_v1). The DLL does no geometry: boxes come
// in mask pixels, each filled black or with the low-beam picture (embedded).
//
//  * Only rows that change are uploaded (UpdateSubresource with a box).
//  * No writer, a writer silent for 1 s, or mode 0: the normal beam is restored.
//  * Off switch: %APPDATA%\ETS2LA\matrix-beam.txt starting with "off".
//  * Lamp test: the same file starting with "lamptest" (optionally "lamptest <ms>"):
//    logs how the game draws with the mask each frame, then cycles phases that hand
//    a second mask (marked with 1-5 black bars) to only the k-th draw that uses the
//    mask, or to every bind. Shows whether each headlight could get its own mask.
//  * Log: %APPDATA%\ETS2LA\matrix-beam.log. Remove: delete matrix_beam.dll.
//  * Depth gate (the standalone only, see "depth gate" below): the main view's headlight draw runs a copy of the game's shader that
//    darkens a box only at or beyond its vehicle's distance.

#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <d3d11.h>
#include <d3d11_1.h>
#include <dxgi1_2.h>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <unordered_set>
#include <vector>

#pragma comment(lib, "d3d11.lib")
#pragma comment(lib, "dxgi.lib")
#pragma comment(lib, "user32.lib")

// ---- minimal SCS telemetry SDK declarations (SDK 1.x, x64) -----------------
typedef unsigned int scs_u32_t;
typedef int scs_result_t;
typedef int scs_log_type_t;
typedef const char *scs_string_t;
typedef void (*scs_log_t)(scs_log_type_t type, scs_string_t message);
struct scs_sdk_init_params_v100_t {
    scs_string_t game_name;
    scs_string_t game_id;
    scs_u32_t game_version;
    scs_u32_t padding;  // x64 only
    scs_log_t log;
};
static const scs_result_t SCS_RESULT_ok = 0;
static const scs_result_t SCS_RESULT_unsupported = -1;

// ---- mask constants ----------------------------------------------------------
static const UINT MASK_W = 640, MASK_H = 320;
static const char SIG[8] = {'M', 'A', 'T', 'R', 'I', 'X', 'v', '1'};
// Gray values of the probe mask at 24 points away from the dome's left half (18 lit, 6 black),
// generated from mask_src. Used when the upload loses the signature bytes.
struct FpPoint { uint16_t x, y; uint8_t v; };
static const FpPoint FINGERPRINT[] = {
    {36, 156, 8}, {84, 220, 10}, {372, 276, 11}, {500, 92, 13}, {100, 220, 16}, {460, 244, 18}, {180, 236, 21}, {84, 188, 25}, {308, 244, 28}, {492, 212, 32}, {132, 180, 39}, {372, 228, 48}, {380, 220, 63}, {300, 204, 84}, {404, 196, 107}, {460, 148, 136}, {308, 172, 184}, {332, 140, 240}, {4, 4, 0}, {348, 20, 0}, {68, 44, 0}, {636, 196, 0}, {84, 300, 0}, {636, 316, 0}};
static const int FP_N = sizeof FINGERPRINT / sizeof FINGERPRINT[0], FP_TOL = 4;
static const int IDR_LOWFILL = 101;  // RCDATA: 640x320 gray, min(high, low beam), from make_lowfill.py

// ---- shared memory with the ETS2LA plugin ---------------------------------------
// Writer (ETS2LA): magic, version, mode, count, boxes, writer_ms; seq is odd while it writes.
// Reader (this DLL): only the reader_* fields. Either side may create the mapping.
static const char SHM_NAME[] = "Local\\ETS2LA_MatrixBeam_v1";
static const uint32_t SHM_MAGIC = 0x3142584D;  // "MXB1"
static const int SHM_MAX_BOXES = 64;
// pixels, [x0,x1) x [y0,y1); fill 0 black, 1 low beam. strength 1-255 (0 = full: writers from before soft edges
// left these three bytes 0), edge / edge_bottom: px over which the box fades out towards its sides and top / its
// bottom, inside the box, so the box never grows.
struct ShmBox { uint16_t x0, y0, x1, y1; uint8_t fill, strength, edge, edge_bottom; };
struct Shm {
    uint32_t magic, version;
    volatile LONG seq;
    uint32_t mode;           // 0 normal beam, 1 draw the boxes
    uint64_t writer_ms;      // GetTickCount64 / Environment.TickCount64 of the last write
    uint32_t count;
    uint32_t reader_state;   // 0 no mask yet, 1 mask found, 2 boxes on the mask
    uint64_t reader_ms;
    uint32_t reader_updates, reader_boxes;
    ShmBox boxes[SHM_MAX_BOXES];
};
static_assert(sizeof(ShmBox) == 12 && offsetof(Shm, writer_ms) == 16 && offsetof(Shm, reader_ms) == 32 &&
              offsetof(Shm, boxes) == 48 && sizeof(Shm) == 816, "shared layout is fixed: the C# side mirrors it");
// After it, at byte 1024 of the 4096-byte block: where each box starts for the depth gate (metres along the lamps), written by the
// standalone with the boxes, under the same seq. A writer that does not know it (the ETS2LA plugin) leaves magic 0: then every box
// darkens at every distance, as before.
static const uint32_t SHM_DIST_MAGIC = 0x3144584D;  // "MXD1"
static const size_t SHM_DIST_OFFSET = 1024, SHM_MAP_BYTES = 4096;
struct ShmDist { uint32_t magic, count; float d[SHM_MAX_BOXES]; };
static_assert(SHM_DIST_OFFSET >= sizeof(Shm) && SHM_DIST_OFFSET + sizeof(ShmDist) <= SHM_MAP_BYTES, "the distances fit in the block after Shm");
static inline ShmDist *shm_dist(Shm *s) { return reinterpret_cast<ShmDist *>(reinterpret_cast<uint8_t *>(s) + SHM_DIST_OFFSET); }
struct Box {
    uint16_t x0, y0, x1, y1;
    uint8_t fill, strength, edge, edge_bottom;  // strength 1-255 here (0 from the writer means 255)
    uint16_t dist_dm;                           // depth gate: where the box starts, decimetres along the lamps (0: at every distance)
    bool operator==(const Box &o) const {
        return x0 == o.x0 && y0 == o.y0 && x1 == o.x1 && y1 == o.y1 && fill == o.fill && strength == o.strength &&
               edge == o.edge && edge_bottom == o.edge_bottom && dist_dm == o.dist_dm;
    }
};

// How much of the box's darkening a pixel gets, 0-1: full inside, easing to 0 across the edge band (smoothstep).
static float edge_ramp(float d, float band) {
    if (band <= 0.f) return 1.f;
    float t = d / band;
    if (t >= 1.f) return 1.f;
    if (t <= 0.f) return 0.f;
    return t * t * (3.f - 2.f * t);
}

// ---- logging -----------------------------------------------------------------
static FILE *g_log = nullptr;
static scs_log_t g_game_log = nullptr;  // only used inside scs_telemetry_init (game thread)
static bool g_in_init = false;
static std::mutex g_log_mx;

static void logf(bool to_game, const char *fmt, ...) {
    char buf[1024];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    std::lock_guard<std::mutex> lk(g_log_mx);
    if (g_log) {
        SYSTEMTIME t;
        GetLocalTime(&t);
        fprintf(g_log, "%02d:%02d:%02d.%03d %s\n", t.wHour, t.wMinute, t.wSecond, t.wMilliseconds, buf);
        fflush(g_log);
    }
    if (to_game && g_in_init && g_game_log) {
        char gb[1100];
        snprintf(gb, sizeof gb, "[matrix_beam] %s", buf);
        g_game_log(0, gb);
    }
}

static bool appdata_path(const char *name, char *out, size_t n) {
    char base[MAX_PATH];
    DWORD len = GetEnvironmentVariableA("APPDATA", base, MAX_PATH);
    if (!len || len >= MAX_PATH) return false;
    snprintf(out, n, "%s\\ETS2LA\\%s", base, name);
    return true;
}

static void read_switch(char *b, size_t n) {  // first bytes of matrix-beam.txt, "" if none
    b[0] = 0;
    char p[MAX_PATH];
    if (!appdata_path("matrix-beam.txt", p, sizeof p)) return;
    FILE *f = fopen(p, "rb");
    if (!f) return;
    size_t got = fread(b, 1, n - 1, f);
    fclose(f);
    b[got] = 0;
}
static bool switched_off() {
    char b[32];
    read_switch(b, sizeof b);
    return _strnicmp(b, "off", 3) == 0;
}

// ---- state -------------------------------------------------------------------
static std::mutex g_mx;                  // guards the fields below
static ID3D11Texture2D *g_tex = nullptr; // the probe mask (AddRef'd)
static ID3D11Device *g_dev = nullptr;
static std::vector<uint8_t> g_orig;      // tight BGRX copy of the original pixels
static std::vector<uint8_t> g_work;      // orig with the current boxes drawn in
static const uint8_t *g_low = nullptr;   // embedded low-beam fill, 640x320 gray (null: black instead)
static std::vector<Box> g_applied;       // boxes now in the texture
static HANDLE g_shm_handle = nullptr;
static Shm *g_shm = nullptr;
static bool g_shm_dist_ok = false;       // the view reaches the distances (a block of 4096 bytes)
static bool g_writer_alive = false;
static uint32_t g_last_seq = 0;
static ULONGLONG g_last_shm_try = 0, g_last_heartbeat = 0;
static ID3D11ShaderResourceView *g_srv[16] = {};  // views on g_tex or g_cand (not AddRef'd)
static D3D11_SHADER_RESOURCE_VIEW_DESC g_srv_desc[16];  // as the game asked for it
static bool g_srv_desc_default[16] = {};          // the game passed no desc
static int g_srv_n = 0;
static ID3D11Texture2D *g_cand = nullptr;       // created empty, waiting for the game's upload (AddRef'd)
static ID3D11Device *g_cand_dev = nullptr;
static ID3D11Texture2D *g_stage = nullptr;      // CPU-readable copy of g_cand
static bool g_stage_pending = false;
static ULONGLONG g_last_check = 0;
static long long n_checks = 0;
// depth gate (below, before the draw hooks): set from adopt(), so declared here
static ID3D11Device *g_gate_dev = nullptr;          // the device the gate's objects belong to (a pointer only)
static bool g_gate_all = true;                      // fill and upload its texture afresh (a new mask)
static std::atomic<bool> g_gate_reset{false};       // the mask came back on another device: drop the gate's objects first
// cornering light (corner.h): the standalone sets how far the beam reaches into a bend; the mask code warps the picture under the boxes
#include "../standalone/corner.h"
static mxc::CornerMask g_cm;                         // the extra light of the mask found (g_mx)
static std::vector<uint8_t> g_base;                  // the mask under the boxes: g_orig with the cornering light applied (g_mx)
static std::atomic<int> g_corner_cdeg{0};            // hundredths of a degree, + right; 0 = straight (the game's mask)
static std::atomic<int> g_corner_style{0};           // 0 widen, 1 swivel
static std::atomic<int> g_corner_fov_cdeg{6500};     // the mask's width in hundredths of a degree (Settings lamp.fov_deg)
static int g_corner_applied = 0, g_corner_style_applied = 0, g_corner_fov_applied = 6500;  // what g_base holds (g_mx)
static long long n_corner_updates = 0;
static int g_corner_max_seen = 0;                    // the largest |corner| drawn since the last stats line, hundredths of a degree
static bool g_shm_live = false;                      // the writer is alive and wants the matrix beam (read_wanted)

static std::atomic<long long> n_present{0}, n_ps_bind{0}, n_cs_bind{0}, n_updates{0}, n_seen{0};
static std::atomic<long long> n_create_all{0}, n_create_stock{0}, n_sig_fail{0};
// Set at shutdown (or by the off switch): every hook passes straight through. The
// DLL is pinned, so hooks stay valid code while the game's threads wind down.
static std::atomic<bool> g_disabled{true};
static ULONGLONG g_last_stats = 0;

// ---- lamp test state -----------------------------------------------------------
static bool g_lt = false;                     // test mode, decided at init from matrix-beam.txt
static ULONGLONG g_lt_ms = 6000;              // phase length
static const int LT_PHASES = 6;               // 0 normal, 1-4 swap mask draw #k, 5 swap every bind
static ID3D11Texture2D *g_alt = nullptr;      // the second mask; never released while running (hooks may hold views)
static ID3D11ShaderResourceView *g_alt_srv[16] = {};  // g_alt_srv[i] matches g_srv[i]
static std::vector<uint8_t> g_alt_px;
static int g_alt_phase = -1;
static long long g_alt_ver = -1, g_work_ver = 0;
static ULONGLONG g_lt_t0 = 0, g_lt_last_log = 0, g_lt_last_cap = 0;
static int g_lt_logged_phase = -1;
static bool g_lt_failed = false;
// Render thread only (the hooks and Present run on the game's render thread).
static int g_phase = -1;                      // phase for the frame being drawn
static int g_bound_slot = -1, g_bound_idx = -1;  // where the mask sits in the pixel shader slots
static ID3D11PixelShader *g_cur_ps = nullptr;
static int f_binds = 0, f_mdraws = 0, f_draws = 0, f_nps = 0;
static ID3D11PixelShader *f_ps[16];
static long long s_frames = 0, s_binds = 0, s_mdraws = 0, s_draws = 0, s_swaps = 0, s_repatch = 0;
static int s_bmin = 0, s_bmax = 0, s_mmin = 0, s_mmax = 0, s_psmax = 0;
static bool f_cap = false;                    // this frame's events are written down
static char cap_buf[3000];
static size_t cap_len = 0;
static ID3D11PixelShader *cap_ps[16], *cap_run_ps = nullptr;
static int cap_nps = 0, cap_run = 0;
static float cap_vw = 0, cap_vh = 0;
static bool cap_trunc = false;
static float f_main_area = 0, g_main_area = 0;  // largest viewport drawing with the mask: this frame, last frame
static int f_main_draws = 0;
static long long s_main = 0;

// ---- depth probe state (matrix-beam.txt = "depthprobe"; the code is below, before the draw hooks) ----
static bool g_dp = false;                     // decided at init
static std::atomic<bool> g_dp_req{false};     // a capture is wanted (set by the standalone, after it made g_dp_dir)
static char g_dp_dir[MAX_PATH] = "";
static int g_dp_done = 0;
// After the capture at the mask draw, the same depth texture is read again at later points of the next frames ("series"):
// stages 1-6 at a fraction of that frame's draws, stage 7 at Present. This finds where in the frame the depth holds
// the whole scene (the depth at the mask draw only holds the nearest ~13 m).
static char g_dp_cap_dir[MAX_PATH] = "";      // the folder of the capture being worked on (g_dp_dir may already point at the next one)
static ID3D11Texture2D *g_dp_tex = nullptr;   // the depth texture bound at the mask draw
static int g_dp_tex_kind = 0;
static int g_dp_stage = 0;                    // 0 idle, 1-6 draw-fraction reads, 7 read at Present
static int g_dp_draws = 0, g_dp_target = 0;   // draws so far this frame, and the draw number the next read is taken at
static const float DP_FRAC[6] = {0.15f, 0.35f, 0.55f, 0.75f, 0.90f, 0.995f};
static const char *const DP_LABEL[8] = {"", "f15", "f35", "f55", "f75", "f90", "f99", "present"};

// ---- hidden-vehicle check: depth reads (the standalone sets it up and does the maths, vis_core.h; the code is below, before the draw hooks) ----
static const int VIS_SPECS = 6;  // triggers: 0 = the headlight draw itself, 1.. = a draw number (a fraction of the previous frame's draws)
static const float VIS_FRAC[VIS_SPECS - 1] = {0.90f, 0.94f, 0.86f, 0.97f, 0.82f};
struct VisImage { const uint8_t *base; size_t pitch; int w, h, px_bytes; };  // a mapped depth copy: float depth first in each pixel
typedef void (*VisSnapshotFn)();                       // render thread, when a copy is issued: remember the vehicles and the camera of this moment
typedef int (*VisConsumeFn)(const VisImage &, int);    // render thread, when the copy is readable: 1 a finished scene (judged), 0 not a finished scene, -1 nothing to judge it with
static bool g_vis_hook = false;                        // the standalone sets it before the hooks go in: draw hooks are installed
static std::atomic<bool> g_vis_want{false};            // the standalone wants reads (hidden check on, high beam lit, vehicles ahead)
static VisSnapshotFn g_vis_snapshot = nullptr;
static VisConsumeFn g_vis_consume = nullptr;
static std::mutex g_vis_mx;                            // the depth/staging textures and the pending read (render thread; shutdown)
static bool g_vis_dead = false;                        // crashed once: off for the rest of the run
static ID3D11Texture2D *g_vis_depth = nullptr, *g_vis_stage = nullptr;  // the scene's depth texture (learnt at the headlight draw) and a CPU-readable copy of it
static D3D11_TEXTURE2D_DESC g_vis_desc = {};
static bool g_vis_pending = false, g_vis_armed = false;
static int g_vis_pend_trig = 0, g_vis_trig = 0, g_vis_draws = 0, g_vis_prev_draws = 0, g_vis_target = 0;
static ULONGLONG g_vis_issued = 0, g_vis_last_issue = 0;
static float g_vis_score[VIS_SPECS] = {0.6f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f};  // moving average of "this trigger gave a finished scene"
static unsigned g_vis_valid[VIS_SPECS] = {}, g_vis_invalid[VIS_SPECS] = {}, g_vis_unfired[VIS_SPECS] = {}, g_vis_noverdict = 0, g_vis_timeouts = 0, g_vis_errors = 0, g_vis_attempts = 0, g_vis_explore = 0;
static double g_vis_poll_ms_sum = 0, g_vis_poll_ms_max = 0;
static unsigned g_vis_polls = 0;
static bool g_vis_bound_ours = false;                  // the depth view bound at the last headlight draw IS g_vis_depth: only then is a copy of it taken
static ID3D11Texture2D *g_vis_cand = nullptr;          // another depth texture seen at the headlight draw (a pointer only, not a reference) ...
static int g_vis_cand_n = 0;                           // ... and in how many headlight draws in a row
static ULONGLONG g_vis_learn_last = 0;                 // when the depth texture was last (re)learnt
static unsigned g_vis_relearned = 0;                   // times the game made a new depth texture
static bool g_vis_frame_copy = false;                  // a depth copy was issued in the frame now running
static LONGLONG g_vis_last_present = 0;                // QPC at the previous Present
static double g_vis_ft_sum[2] = {}, g_vis_ft_max[2] = {};  // frame time (Present to Present) while reads are wanted: [0] frames without a copy, [1] frames with one; since the last 10 s line
static unsigned g_vis_ft_n[2] = {};
static inline bool draw_hooks() { return g_lt || g_dp || g_vis_hook; }  // the draw/PSSetShader/Unmap hooks are wanted

// ---- vtable patching ---------------------------------------------------------
// orig points at the o_* variable; unpatching only restores slots still holding our hook.
struct Patch { void **slot; void **orig; void *hook; bool ctx; bool repatch; bool direct; };  // direct: slot memory already writable
static std::vector<Patch> g_patches;  // reserved once, never reallocated
static void **g_srv_origs[2] = {};    // &o_PSSetSRVs, &o_CSSetSRVs (declared below): their re-hooks are counted for the stats line
static std::atomic<long long> n_srv_rehooked{0}, n_srv_reentered{0};
// Set (release) once hook_context has added all its entries; the render-thread re-hooking
// walks g_patches without the lock, so it waits for this.
static std::atomic<bool> g_ctx_hooked{false};

static void write_slot(void **slot, void *value) {
    DWORD old;
    if (VirtualProtect(slot, sizeof(void *), PAGE_EXECUTE_READWRITE, &old)) {
        *slot = value;
        VirtualProtect(slot, sizeof(void *), old, &old);
    }
}

template <typename T>
static bool patch(void **vtbl, int idx, T hook, T *orig, bool ctx = false, bool repatch = false) {
    if (vtbl[idx] == reinterpret_cast<void *>(hook)) return true;  // already ours: keep *orig
    DWORD old;
    if (!VirtualProtect(&vtbl[idx], sizeof(void *), PAGE_EXECUTE_READWRITE, &old)) return false;
    *orig = reinterpret_cast<T>(vtbl[idx]);
    MEMORY_BASIC_INFORMATION mbi = {};
    const bool direct = VirtualQuery(&vtbl[idx], &mbi, sizeof mbi) && (old == PAGE_READWRITE || old == PAGE_EXECUTE_READWRITE);
    g_patches.push_back({&vtbl[idx], reinterpret_cast<void **>(orig), reinterpret_cast<void *>(hook), ctx, repatch, direct});
    vtbl[idx] = reinterpret_cast<void *>(hook);
    VirtualProtect(&vtbl[idx], sizeof(void *), old, &old);
    return true;
}

static void unpatch_all() {
    for (auto it = g_patches.rbegin(); it != g_patches.rend(); ++it)
        if (*it->slot == it->hook) write_slot(it->slot, *it->orig);
    g_patches.clear();
}

// how many context hooks are still in their slots (the runtime may rewrite some)
static int ctx_hooks_live() {
    int n = 0;
    for (auto &p : g_patches) if (p.ctx && *p.slot == p.hook) n++;
    return n;
}
static int ctx_hooks_total() {
    int n = 0;
    for (auto &p : g_patches) if (p.ctx) n++;
    return n;
}
// Lamp-test hooks the runtime has put back are hooked again, keeping what it put there as
// the original. d3d11 swaps the draw slots on a stalling Map and during Present. Called on
// the thread that draws: after Present, on a mask bind, after PSSetShader and Unmap. Cheap
// when nothing changed (pointer compares; the context vtable is ordinary writable heap).
static void repatch_ctx() {
    if (!g_ctx_hooked.load(std::memory_order_acquire)) return;
    for (auto &p : g_patches)
        if (p.repatch && *p.slot != p.hook) {
            if (p.orig == g_srv_origs[0] || p.orig == g_srv_origs[1]) ++n_srv_rehooked;
            *p.orig = *p.slot;
            if (p.direct) *p.slot = p.hook;
            else write_slot(p.slot, p.hook);
            ++s_repatch;
        }
}

// vtable indices (d3d11.h / dxgi.h declaration order)
enum {
    DEV_CreateTexture2D = 5, DEV_CreateShaderResourceView = 7, DEV_CreatePixelShader = 15,
    CTX_PSSetShaderResources = 8, CTX_PSSetShader = 9, CTX_DrawIndexed = 12, CTX_Draw = 13, CTX_Unmap = 15,
    CTX_DrawIndexedInstanced = 20, CTX_DrawInstanced = 21, CTX_DrawAuto = 38,
    CTX_DrawIndexedInstancedIndirect = 39, CTX_DrawInstancedIndirect = 40,
    CTX_CSSetShaderResources = 67,
    SC_Present = 8, SC1_Present1 = 22,
};

typedef HRESULT(STDMETHODCALLTYPE *CreateTexture2D_t)(ID3D11Device *, const D3D11_TEXTURE2D_DESC *, const D3D11_SUBRESOURCE_DATA *, ID3D11Texture2D **);
typedef HRESULT(STDMETHODCALLTYPE *CreateSRV_t)(ID3D11Device *, ID3D11Resource *, const D3D11_SHADER_RESOURCE_VIEW_DESC *, ID3D11ShaderResourceView **);
typedef void(STDMETHODCALLTYPE *SetSRVs_t)(ID3D11DeviceContext *, UINT, UINT, ID3D11ShaderResourceView *const *);
typedef HRESULT(STDMETHODCALLTYPE *Present_t)(IDXGISwapChain *, UINT, UINT);
typedef HRESULT(STDMETHODCALLTYPE *Present1_t)(IDXGISwapChain1 *, UINT, UINT, const DXGI_PRESENT_PARAMETERS *);
typedef void(STDMETHODCALLTYPE *PSSetShader_t)(ID3D11DeviceContext *, ID3D11PixelShader *, ID3D11ClassInstance *const *, UINT);
typedef void(STDMETHODCALLTYPE *DrawIndexed_t)(ID3D11DeviceContext *, UINT, UINT, INT);
typedef void(STDMETHODCALLTYPE *Draw_t)(ID3D11DeviceContext *, UINT, UINT);
typedef void(STDMETHODCALLTYPE *DrawIndexedInstanced_t)(ID3D11DeviceContext *, UINT, UINT, UINT, INT, UINT);
typedef void(STDMETHODCALLTYPE *DrawInstanced_t)(ID3D11DeviceContext *, UINT, UINT, UINT, UINT);
typedef void(STDMETHODCALLTYPE *DrawAuto_t)(ID3D11DeviceContext *);
typedef void(STDMETHODCALLTYPE *Unmap_t)(ID3D11DeviceContext *, ID3D11Resource *, UINT);
typedef void(STDMETHODCALLTYPE *DrawIndirect_t)(ID3D11DeviceContext *, ID3D11Buffer *, UINT);

static void hook_context(ID3D11Device *dev);  // defined after the context hooks

static CreateTexture2D_t o_CreateTexture2D;
static CreateSRV_t o_CreateSRV;
static SetSRVs_t o_PSSetSRVs, o_CSSetSRVs;
// The texture-binding hooks are put back like the draw hooks when something rewrites their slot (2026-12-20: at 23:43 on the 12-19 drive
// both were lost, likely to the map screen or an overlay, and the depth gate never saw the mask bound again). If what took the slot is
// another program's hook that calls ours, ours would call it back for ever: a second entry on the same thread goes straight to d3d11's own
// function, kept here from the first hooking.
static SetSRVs_t o_PSSetSRVs_first, o_CSSetSRVs_first;
static thread_local int t_in_ps_srvs = 0, t_in_cs_srvs = 0;
static Present_t o_Present;
static Present1_t o_Present1;
static PSSetShader_t o_PSSetShader;
static DrawIndexed_t o_DrawIndexed;
static Draw_t o_Draw;
static DrawIndexedInstanced_t o_DrawIndexedInstanced;
static DrawInstanced_t o_DrawInstanced;
static DrawAuto_t o_DrawAuto;
static Unmap_t o_Unmap;
static DrawIndirect_t o_DrawIndexedInstancedIndirect, o_DrawInstancedIndirect;

// ---- hooks -------------------------------------------------------------------
static bool sig_in_row0(const uint8_t *row0) {
    for (int i = 0; i < 8; i++)
        if (row0[i * 4 + 3] != (uint8_t)SIG[i]) return false;
    return true;
}

static int fingerprint_hits(const std::vector<uint8_t> &px) {  // tight 640x320x4
    int hits = 0;
    for (const FpPoint &f : FINGERPRINT) {
        int v = px[((size_t)f.y * MASK_W + f.x) * 4 + 1];
        if (v >= f.v - FP_TOL && v <= f.v + FP_TOL) hits++;
    }
    return hits;
}

static bool four_byte_format(DXGI_FORMAT f) {  // the pixel buffers assume 4 bytes per pixel
    return f == DXGI_FORMAT_B8G8R8X8_UNORM_SRGB || f == DXGI_FORMAT_B8G8R8X8_UNORM ||
           f == DXGI_FORMAT_B8G8R8A8_UNORM_SRGB || f == DXGI_FORMAT_B8G8R8A8_UNORM ||
           f == DXGI_FORMAT_R8G8B8A8_UNORM_SRGB || f == DXGI_FORMAT_R8G8B8A8_UNORM;
}

static void hex32(const uint8_t *b, char *out) {  // out: 97 bytes
    for (int i = 0; i < 32; i++) snprintf(out + i * 3, 4, "%02x ", b[i]);
}

// Make tex the target. Called with g_mx held; takes its own references. The texture
// holds the original pixels at this point, so no boxes are applied yet.
static void adopt(ID3D11Texture2D *tex, ID3D11Device *dev, std::vector<uint8_t> &orig, const char *how) {
    tex->AddRef();
    dev->AddRef();
    if (g_tex) g_tex->Release();
    if (g_dev) g_dev->Release();
    g_tex = tex;
    g_dev = dev;
    g_orig.swap(orig);
    g_work = g_orig;
    g_base = g_orig;
    g_cm.init(g_orig.data(), g_low, (int)MASK_W, (int)MASK_H);
    g_corner_applied = 0;
    logf(false, "cornering light: %s", g_cm.why);
    g_applied.clear();
    g_gate_all = true;                                   // the depth gate's copy of the mask is filled again from this one
    if (g_gate_dev && g_gate_dev != dev) g_gate_reset = true;  // and its objects belong to the old device: dropped on the render thread
    if (g_alt) {  // a new mask: the lamp test makes a new second mask for it (the old one is left alive)
        for (auto &a : g_alt_srv) a = nullptr;
        g_alt = nullptr;
        g_alt_phase = -1;
    }
    logf(true, "  mask FOUND tex=%p by %s; boxes from ETS2LA will be drawn into it", (void *)tex, how);
    hook_context(dev);
}

static void drop_candidate() {  // called with g_mx held
    if (g_cand) { g_cand->Release(); g_cand = nullptr; }
    if (g_cand_dev) { g_cand_dev->Release(); g_cand_dev = nullptr; }
    if (g_stage) { g_stage->Release(); g_stage = nullptr; }
    g_stage_pending = false;
}

static HRESULT STDMETHODCALLTYPE hk_CreateTexture2D(ID3D11Device *self, const D3D11_TEXTURE2D_DESC *desc,
                                                    const D3D11_SUBRESOURCE_DATA *init, ID3D11Texture2D **out) {
    if (g_disabled.load(std::memory_order_relaxed) || !desc) return o_CreateTexture2D(self, desc, init, out);
    ++n_create_all;
    if (desc->Width == 512 && desc->Height == 256 && ++n_create_stock <= 6)
        logf(false, "CreateTexture2D 512x256 (stock mask size) fmt=%u mips=%u usage=%u bind=0x%x init=%s",
             desc->Format, desc->MipLevels, desc->Usage, desc->BindFlags, (init && init->pSysMem) ? "yes" : "no");
    if (desc->Width != MASK_W || desc->Height != MASK_H)
        return o_CreateTexture2D(self, desc, init, out);

    const bool has_init = init && init->pSysMem;
    const bool sig = has_init && sig_in_row0(static_cast<const uint8_t *>(init->pSysMem));
    if (has_init && !sig && ++n_sig_fail <= 3) {
        char hex[97];
        hex32(static_cast<const uint8_t *>(init->pSysMem), hex);
        logf(false, "  640x320 without signature, fmt=%u pitch=%u, row 0 starts: %s", desc->Format, init->SysMemPitch, hex);
    }
    long long seen = ++n_seen;
    if (seen <= 20)
        logf(true, "CreateTexture2D 640x320 fmt=%u mips=%u array=%u usage=%u bind=0x%x cpu=0x%x misc=0x%x init=%s sig=%s",
             desc->Format, desc->MipLevels, desc->ArraySize, desc->Usage, desc->BindFlags, desc->CPUAccessFlags,
             desc->MiscFlags, has_init ? "yes" : "no", sig ? "YES" : "no");
    const bool shape_ok = four_byte_format(desc->Format) && desc->MipLevels == 1 && desc->ArraySize == 1 &&
                          desc->SampleDesc.Count == 1 && desc->BindFlags == D3D11_BIND_SHADER_RESOURCE;

    // ETS2's way: created empty with DEFAULT usage, pixels uploaded later -> candidate
    if (!has_init) {
        HRESULT hr = o_CreateTexture2D(self, desc, init, out);
        if (shape_ok && desc->Usage == D3D11_USAGE_DEFAULT && SUCCEEDED(hr) && out && *out) {
            std::lock_guard<std::mutex> lk(g_mx);
            drop_candidate();
            g_cand = *out;
            g_cand->AddRef();
            g_cand_dev = self;
            g_cand_dev->AddRef();
            g_last_check = 0;
            n_checks = 0;
            logf(false, "  candidate tex=%p (created empty), checking its pixels after the upload", (void *)g_cand);
            hook_context(self);
        }
        return hr;
    }

    if (!sig || !shape_ok || init->SysMemPitch < MASK_W * 4) {
        if (sig) logf(false, "  signature found but not usable (fmt=%u pitch=%u mips=%u array=%u bind=0x%x), left alone",
                      desc->Format, init->SysMemPitch, desc->MipLevels, desc->ArraySize, desc->BindFlags);
        return o_CreateTexture2D(self, desc, init, out);
    }

    D3D11_TEXTURE2D_DESC d = *desc;
    if (d.Usage == D3D11_USAGE_IMMUTABLE) d.Usage = D3D11_USAGE_DEFAULT;  // so we can UpdateSubresource
    if (d.Usage != D3D11_USAGE_DEFAULT) return o_CreateTexture2D(self, desc, init, out);
    HRESULT hr = o_CreateTexture2D(self, &d, init, out);
    if (FAILED(hr) || !out || !*out) {
        logf(true, "  probe mask create failed hr=0x%08x", (unsigned)hr);
        return hr;
    }
    std::vector<uint8_t> orig(MASK_W * MASK_H * 4);
    const uint8_t *src = static_cast<const uint8_t *>(init->pSysMem);
    for (UINT y = 0; y < MASK_H; y++) memcpy(&orig[y * MASK_W * 4], src + (size_t)y * init->SysMemPitch, MASK_W * 4);
    std::lock_guard<std::mutex> lk(g_mx);
    logf(false, "  initial data had the signature (usage %u -> %u)", desc->Usage, d.Usage);
    adopt(*out, self, orig, "signature in initial data");
    return hr;
}

// Twice a second until it matches: copy the candidate to staging, read it a frame
// later without waiting. Called from Present with g_mx held.
static void check_candidate(ULONGLONG now) {
    if (!g_cand || !g_cand_dev || now - g_last_check < 500) return;
    g_last_check = now;
    ID3D11DeviceContext *ctx = nullptr;
    g_cand_dev->GetImmediateContext(&ctx);
    if (!ctx) return;
    if (!g_stage) {
        D3D11_TEXTURE2D_DESC d;
        g_cand->GetDesc(&d);
        d.Usage = D3D11_USAGE_STAGING;
        d.BindFlags = 0;
        d.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
        d.MiscFlags = 0;
        HRESULT hr = o_CreateTexture2D(g_cand_dev, &d, nullptr, &g_stage);  // original: skips our hook
        if (FAILED(hr)) {
            logf(false, "  staging texture failed hr=0x%08x, candidate dropped", (unsigned)hr);
            ctx->Release();
            drop_candidate();
            return;
        }
    }
    if (!g_stage_pending) {
        ctx->CopyResource(g_stage, g_cand);
        g_stage_pending = true;
        ctx->Release();
        return;
    }
    D3D11_MAPPED_SUBRESOURCE ms;
    HRESULT hr = ctx->Map(g_stage, 0, D3D11_MAP_READ, D3D11_MAP_FLAG_DO_NOT_WAIT, &ms);
    if (hr == DXGI_ERROR_WAS_STILL_DRAWING) { ctx->Release(); return; }
    g_stage_pending = false;
    if (FAILED(hr)) {
        logf(false, "  staging read failed hr=0x%08x", (unsigned)hr);
        ctx->Release();
        return;
    }
    std::vector<uint8_t> px(MASK_W * MASK_H * 4);
    for (UINT y = 0; y < MASK_H; y++)
        memcpy(&px[y * MASK_W * 4], static_cast<const uint8_t *>(ms.pData) + (size_t)y * ms.RowPitch, MASK_W * 4);
    ctx->Unmap(g_stage, 0);
    ctx->Release();
    const bool sig = sig_in_row0(px.data());
    const int hits = fingerprint_hits(px);
    ++n_checks;
    if (n_checks <= 4 || sig || hits == FP_N || n_checks % 60 == 0) {
        char hex[97];
        hex32(px.data(), hex);
        logf(false, "  check #%lld of candidate: signature=%s fingerprint=%d/%d, row 0 starts: %s",
             n_checks, sig ? "YES" : "no", hits, FP_N, hex);
    }
    if (sig || hits == FP_N) {
        ID3D11Texture2D *tex = g_cand;
        ID3D11Device *dev = g_cand_dev;
        tex->AddRef();
        dev->AddRef();
        drop_candidate();
        adopt(tex, dev, px, sig ? "signature after upload" : "fingerprint after upload");
        tex->Release();
        dev->Release();
    }
}

static HRESULT STDMETHODCALLTYPE hk_CreateSRV(ID3D11Device *self, ID3D11Resource *res,
                                              const D3D11_SHADER_RESOURCE_VIEW_DESC *desc, ID3D11ShaderResourceView **out) {
    HRESULT hr = o_CreateSRV(self, res, desc, out);
    if (!g_disabled.load(std::memory_order_relaxed) && SUCCEEDED(hr) && out && *out && res) {
        std::lock_guard<std::mutex> lk(g_mx);
        if ((res == g_tex || res == g_cand) && g_srv_n < 16) {
            g_srv_desc_default[g_srv_n] = desc == nullptr;
            if (desc) g_srv_desc[g_srv_n] = *desc;
            g_srv[g_srv_n++] = *out;
            logf(false, "  SRV created on %s srv=%p fmt=%u", res == g_tex ? "probe mask" : "candidate", (void *)*out,
                 desc ? desc->Format : 0);
        }
    }
    return hr;
}

static inline int our_srv_index(ID3D11ShaderResourceView *v) {
    if (!v) return -1;
    for (int i = 0; i < g_srv_n; i++)  // read without lock: pointer compare only
        if (g_srv[i] == v) return i;
    return -1;
}
static inline bool is_our_srv(ID3D11ShaderResourceView *v) { return our_srv_index(v) >= 0; }

static void cap_add(const char *fmt, ...) {  // render thread, capture frames only
    if (cap_len > sizeof cap_buf - 80) {
        if (!cap_trunc) { cap_trunc = true; memcpy(cap_buf + cap_len, " ...TRUNCATED", 14); cap_len += 13; }
        return;
    }
    va_list ap;
    va_start(ap, fmt);
    int k = vsnprintf(cap_buf + cap_len, sizeof cap_buf - cap_len, fmt, ap);
    va_end(ap);
    if (k > 0) cap_len += (size_t)k;
}
static int cap_ps_index(ID3D11PixelShader *p) {
    for (int i = 0; i < cap_nps; i++) if (cap_ps[i] == p) return i;
    if (cap_nps < 16) { cap_ps[cap_nps] = p; return cap_nps++; }
    return 99;
}
static void cap_flush_run() {
    if (cap_run) cap_add(" D%dxP%d", cap_run, cap_ps_index(cap_run_ps));
    cap_run = 0;
}
static void cap_viewport(ID3D11DeviceContext *ctx, bool force) {
    D3D11_VIEWPORT vp;
    UINT nvp = 1;
    ctx->RSGetViewports(&nvp, &vp);
    if (!nvp) { vp.Width = 0; vp.Height = 0; }
    if (force || vp.Width != cap_vw || vp.Height != cap_vh) {
        cap_vw = vp.Width;
        cap_vh = vp.Height;
        cap_add(" @%.0fx%.0f", vp.Width, vp.Height);
    }
}

static void hk_PSSetSRVs_body(ID3D11DeviceContext *ctx, UINT start, UINT n, ID3D11ShaderResourceView *const *v);
static void STDMETHODCALLTYPE hk_PSSetSRVs(ID3D11DeviceContext *ctx, UINT start, UINT n, ID3D11ShaderResourceView *const *v) {
    if (t_in_ps_srvs) { ++n_srv_reentered; o_PSSetSRVs_first(ctx, start, n, v); return; }  // called back by a hook that wraps ours
    ++t_in_ps_srvs;
    hk_PSSetSRVs_body(ctx, start, n, v);
    --t_in_ps_srvs;
}
static void hk_PSSetSRVs_body(ID3D11DeviceContext *ctx, UINT start, UINT n, ID3D11ShaderResourceView *const *v) {
    if (g_disabled.load(std::memory_order_relaxed) || !g_srv_n || !v) { o_PSSetSRVs(ctx, start, n, v); return; }
    int hit = -1;
    for (UINT i = 0; i < n; i++) {
        int k = our_srv_index(v[i]);
        if (k >= 0) {
            if (hit < 0 && ++n_ps_bind == 1) logf(true, "  probe mask/candidate bound to PIXEL shader slot %u (ctx type %u)", start + i, ctx->GetType());
            if (draw_hooks()) {
                g_bound_slot = (int)(start + i);
                g_bound_idx = k;
                ++f_binds;
                if (f_cap) { cap_flush_run(); cap_add(" B%u", start + i); cap_viewport(ctx, true); }
            }
            hit = (int)i;
        } else if (draw_hooks() && (int)(start + i) == g_bound_slot) {
            g_bound_slot = g_bound_idx = -1;  // something else took the mask's slot
            if (f_cap) { cap_flush_run(); cap_add(" U%u", start + i); }
        }
    }
    if (draw_hooks() && hit >= 0) repatch_ctx();  // the draws that use the mask come next: make sure they are hooked
    if (g_lt && hit >= 0 && g_phase == 5 && n <= D3D11_COMMONSHADER_INPUT_RESOURCE_SLOT_COUNT) {
        ID3D11ShaderResourceView *copy[D3D11_COMMONSHADER_INPUT_RESOURCE_SLOT_COUNT];
        bool swapped = false;
        for (UINT i = 0; i < n; i++) {
            copy[i] = v[i];
            int k = our_srv_index(v[i]);
            if (k >= 0 && g_alt_srv[k]) { copy[i] = g_alt_srv[k]; swapped = true; }
        }
        if (swapped) { ++s_swaps; o_PSSetSRVs(ctx, start, n, copy); return; }
    }
    o_PSSetSRVs(ctx, start, n, v);
}

// ---- depth gate (the standalone) ------------------------------------------------------------------------------
// The fix for boxes on trees and walls in front of a car the driver cannot see. The game lights the scene in a deferred pass; its
// headlight shader (effect def.apply.light.list) knows for every lit pixel how far along the lamp it is (z, metres). make_gate.py
// (standalone\gate) made a copy of that shader that also reads t16, the texture kept here: rgb the mask without boxes, a the distance
// where the boxes start at that spot. A box then darkens only what is at or beyond that distance (blended over 2 m); anything nearer gets
// the mask without boxes. The copy is used for the main view's headlight draw only, bound for that one draw, and the game's shader and
// t16 are put back right after it. With t16 empty the copy draws exactly like the game's shader.
// None of the game's shader is in this DLL: gate_load reads the two headlight shaders from the player's own effect.scs when the DLL starts,
// checks them by hash, applies our inserted instructions (the steps in gate_data.h) in memory and checks the result by hash too.
// Which shader to replace: the game's headlight shaders are known by hash when they are made after this DLL loaded (the CreatePixelShader
// hook). One made earlier (the usual case) is taken as the ambient-occlusion variant when t0 holds a texture the size of the view, else as
// the plain one; but only if both shaders were found in effect.scs just as known: after a game update that changes them the guess could put
// an old shader into a new game, so then such a shader is left alone (and the log says to run make_gate.py).
// The file is <exe>\..\..\effect.scs; tests point MATRIX_GATE_EFFECT_SCS at another.
#include "../standalone/effect_reader.h"
#include "../standalone/gate/gate_data.h"
static const int GATE_NV = (int)(sizeof GATE_VARIANTS / sizeof GATE_VARIANTS[0]);
static std::atomic<bool> g_gate_want{false};        // set by the standalone: setting DepthGate (and its hotkey)
static std::atomic<ULONGLONG> g_gate_live_ms{0};    // GetTickCount64 of the last gated headlight draw
static ID3D11Texture2D *g_gate_tex = nullptr;       // 640x320 R16G16B16A16_FLOAT on g_gate_dev (render thread, g_mx)
static ID3D11ShaderResourceView *g_gate_srv = nullptr;
static std::vector<uint16_t> g_gate_px;             // the texture's pixels, as halfs
static bool g_gate_tex_failed = false;
static std::mutex g_gps_mx;                         // the CreatePixelShader hook runs on the game's loading threads
static std::vector<std::pair<ID3D11PixelShader *, int>> g_gps_known;  // headlight shaders made after the hooks, by variant (pinned: AddRef)
static std::unordered_set<ID3D11PixelShader *> g_gps_all;             // every pixel shader made after the hooks (pointers only)
static std::atomic<long long> n_ps_made{0};
struct GateDecision { ID3D11PixelShader *game, *ours; int variant; };
static GateDecision g_gate_dec[8];                  // render thread
static int g_gate_ndec = 0;
static ID3D11PixelShader *g_gate_ps[GATE_NV] = {};  // our gated shaders, on g_gate_dev (render thread)
static bool g_gate_ps_failed[GATE_NV] = {};
static std::vector<uint8_t> g_gate_code[GATE_NV];  // the gated shaders, made by gate_load before the hooks go in
static char g_gate_why[MAX_PATH + 200] = "not looked for";
static ID3D11ShaderResourceView *g_gate_prev = nullptr;  // what sat at t16 before a gated draw (render thread)
static long long n_gate_draws = 0, n_gate_refused = 0;
static bool g_gate_slot_logged = false;
static char g_gate_state[200] = "no headlight draw seen yet";

typedef HRESULT(STDMETHODCALLTYPE *CreatePS_t)(ID3D11Device *, const void *, SIZE_T, ID3D11ClassLinkage *, ID3D11PixelShader **);
static CreatePS_t o_CreatePS = nullptr;

static uint64_t fnv64(const void *p, size_t n) {
    const uint8_t *b = static_cast<const uint8_t *>(p);
    uint64_t h = 0xcbf29ce484222325ull;
    for (size_t i = 0; i < n; i++) h = (h ^ b[i]) * 0x100000001b3ull;
    return h;
}
static int gate_variant_named(const char *name) {
    for (int i = 0; i < GATE_NV; i++) if (!strcmp(GATE_VARIANTS[i].name, name)) return i;
    return -1;
}

static HRESULT STDMETHODCALLTYPE hk_CreatePS(ID3D11Device *self, const void *code, SIZE_T n, ID3D11ClassLinkage *cl, ID3D11PixelShader **out) {
    HRESULT hr = o_CreatePS(self, code, n, cl, out);
    if (g_disabled.load(std::memory_order_relaxed) || FAILED(hr) || !out || !*out) return hr;
    ++n_ps_made;
    int v = -1;
    if (code)
        for (int i = 0; i < GATE_NV; i++)
            if (n == GATE_VARIANTS[i].orig_size && fnv64(code, n) == GATE_VARIANTS[i].orig_fnv) { v = i; break; }
    std::lock_guard<std::mutex> lk(g_gps_mx);
    if (g_gps_all.size() < 200000) g_gps_all.insert(*out);
    if (v >= 0) {
        (*out)->AddRef();  // pinned, so its address is never handed to another shader
        g_gps_known.push_back({*out, v});
        logf(false, "depth gate: the game made its headlight shader, variant %s (ps %p, %u bytes): known by hash", GATE_VARIANTS[v].name, (void *)*out, (unsigned)n);
    }
    return hr;
}

// The gated copy of one shader from the game's own bytes. False (and empty): not the bytes we know, or not the result we expect.
static bool gate_build(int v, const std::vector<uint8_t> &file, std::vector<uint8_t> &out) {
    const GateVariant &g = GATE_VARIANTS[v];
    out.clear();
    size_t at = 0;
    while (at + 4 <= file.size() && memcmp(&file[at], "DXBC", 4)) at++;
    if (at + g.orig_size > file.size() || fnv64(&file[at], g.orig_size) != g.orig_fnv) return false;
    const uint8_t *orig = &file[at];
    const uint32_t *w = g.steps, *end = g.steps + g.nsteps;
    out.reserve(g.gated_size);
    for (uint32_t n = *w++; n && end - w >= 3; n--) {
        const uint32_t from = w[0], copy = w[1], ins = w[2];
        w += 3;
        if ((uint64_t)from * 4 + (uint64_t)copy * 4 > g.orig_size || ins > (size_t)(end - w)) break;
        out.insert(out.end(), orig + from * 4, orig + (from + copy) * 4);
        out.insert(out.end(), reinterpret_cast<const uint8_t *>(w), reinterpret_cast<const uint8_t *>(w + ins));
        w += ins;
    }
    if (out.size() == g.gated_size && fnv64(out.data(), out.size()) == g.gated_fnv) return true;
    out.clear();
    return false;
}
static bool gate_loaded() {
    for (auto &c : g_gate_code) if (c.empty()) return false;
    return true;
}
static void gate_load() {  // at start, before the hooks: a few ms
    if (gate_loaded()) return;
    char p[MAX_PATH * 2] = "";
    DWORD k = GetEnvironmentVariableA("MATRIX_GATE_EFFECT_SCS", p, MAX_PATH);
    if (!k || k >= MAX_PATH) {
        k = GetModuleFileNameA(nullptr, p, MAX_PATH);
        if (!k || k >= MAX_PATH) { snprintf(g_gate_why, sizeof g_gate_why, "the game's folder not found"); return; }
        for (int up = 0; up < 3; up++) { char *s = strrchr(p, '\\'); if (s) *s = 0; }  // ...\bin\win_x64\eurotrucks2.exe -> the game folder
        strcat(p, "\\effect.scs");
    }
    const ULONGLONG t0 = GetTickCount64();
    int good = 0;
    try {
        fx::Archive a;
        if (!a.open(p)) { snprintf(g_gate_why, sizeof g_gate_why, "%s %s", p, a.error.c_str()); }
        else {
            std::vector<uint8_t> file;
            for (int v = 0; v < GATE_NV; v++) good += a.file(GATE_VARIANTS[v].file_hash, file, 1u << 22) && gate_build(v, file, g_gate_code[v]);
            snprintf(g_gate_why, sizeof g_gate_why, "%s: %d of %d headlight shaders are the ones known%s", p, good, GATE_NV,
                     good == GATE_NV ? "" : ": game updated? run make_gate.py again");
        }
    } catch (const std::exception &e) { snprintf(g_gate_why, sizeof g_gate_why, "%s: %s", p, e.what()); }
    if (good != GATE_NV) for (auto &c : g_gate_code) c.clear();
    logf(true, "depth gate: %s (%llu ms)", g_gate_why, GetTickCount64() - t0);
}

static ID3D11PixelShader *gate_shader(int v) {  // render thread
    if (g_gate_ps[v] || g_gate_ps_failed[v] || !g_gate_dev) return g_gate_ps[v];
    const std::vector<uint8_t> &code = g_gate_code[v];
    HRESULT hr = E_FAIL;
    if (!code.empty()) hr = o_CreatePS ? o_CreatePS(g_gate_dev, code.data(), code.size(), nullptr, &g_gate_ps[v])
                                       : g_gate_dev->CreatePixelShader(code.data(), code.size(), nullptr, &g_gate_ps[v]);
    if (FAILED(hr)) { g_gate_ps[v] = nullptr; g_gate_ps_failed[v] = true; }
    logf(false, "depth gate: gated shader %s %s (%zu bytes, hr=0x%08x)", GATE_VARIANTS[v].name, g_gate_ps[v] ? "made" : "NOT made", code.size(), (unsigned)hr);
    return g_gate_ps[v];
}

// The gated copy for the game's shader at the main view's headlight draw, or null to leave it alone. Decided once per shader. Render thread.
static ID3D11PixelShader *gate_choose(ID3D11DeviceContext *ctx, ID3D11PixelShader *game, const D3D11_VIEWPORT &vp) {
    for (int i = 0; i < g_gate_ndec; i++) if (g_gate_dec[i].game == game) return g_gate_dec[i].ours;
    int v = -1;
    bool seen = false;
    {
        std::lock_guard<std::mutex> lk(g_gps_mx);
        for (auto &k : g_gps_known) if (k.first == game) { v = k.second; break; }
        seen = g_gps_all.count(game) != 0;
    }
    char how[160];
    if (v >= 0) snprintf(how, sizeof how, "variant %s, known by hash", GATE_VARIANTS[v].name);
    else if (seen) snprintf(how, sizeof how, "made after this DLL started but not a headlight shader it knows: left alone");
    else if (!gate_loaded()) {
        logf(false, "depth gate: %s", g_gate_why);
        snprintf(how, sizeof how, "made before this DLL started, and the game's effect.scs does not hold the shaders known: left alone");
    } else {
        ID3D11ShaderResourceView *t0 = nullptr;
        ctx->PSGetShaderResources(0, 1, &t0);
        bool ao = false;
        UINT w = 0, h = 0;
        if (t0) {
            ID3D11Resource *res = nullptr;
            t0->GetResource(&res);
            ID3D11Texture2D *t = nullptr;
            if (res && SUCCEEDED(res->QueryInterface(__uuidof(ID3D11Texture2D), reinterpret_cast<void **>(&t))) && t) {
                D3D11_TEXTURE2D_DESC d;
                t->GetDesc(&d);
                w = d.Width; h = d.Height;
                ao = d.Width == (UINT)(vp.Width + 0.5f) && d.Height == (UINT)(vp.Height + 0.5f);
                t->Release();
            }
            if (res) res->Release();
            t0->Release();
        }
        v = gate_variant_named(ao ? "aoc" : "base");
        snprintf(how, sizeof how, "made before this DLL started; t0 %s %ux%u: taken as variant %s", t0 ? "holds" : "empty", w, h, v >= 0 ? GATE_VARIANTS[v].name : "?");
    }
    ID3D11PixelShader *ours = v >= 0 ? gate_shader(v) : nullptr;
    if (game) game->AddRef();  // pinned, so the decision never meets another shader at this address
    const GateDecision d = {game, ours, v};
    if (g_gate_ndec < 8) g_gate_dec[g_gate_ndec++] = d;
    else g_gate_dec[7] = d;
    snprintf(g_gate_state, sizeof g_gate_state, "headlight shader %p: %s%s", (void *)game, how, ours ? "" : v >= 0 ? " (its gated copy could not be made)" : "");
    logf(false, "depth gate: %s", g_gate_state);
    return ours;
}

static uint16_t f2h(float f) {  // a float >= 0 to a half, rounded to nearest
    if (!(f > 0.f)) return 0;
    if (f >= 65504.f) return 0x7BFF;
    uint32_t x;
    memcpy(&x, &f, 4);
    const int e = (int)((x >> 23) & 0xff) - 127 + 15;
    uint32_t m = x & 0x7fffff;
    if (e <= 0) {
        if (e < -10) return 0;
        m |= 0x800000;
        const int sh = 14 - e;
        uint32_t hm = m >> sh;
        if ((m >> (sh - 1)) & 1) hm++;
        return (uint16_t)hm;
    }
    uint32_t hv = ((uint32_t)e << 10) | (m >> 13);
    if (m & 0x1000) hv++;
    return (uint16_t)std::min<uint32_t>(hv, 0x7BFF);
}
static float srgb_to_linear(int v) {
    const float c = v / 255.f;
    return c <= 0.04045f ? c / 12.92f : powf((c + 0.055f) / 1.055f, 2.4f);
}
static const uint16_t GATE_FAR = 0x7BFF;  // no box here: the box start is as far as a half goes, so the gate stays shut

// The start distances for rows [r0, r1): the nearest box's start where boxes overlap, GATE_FAR outside them.
static void gate_alpha_rows(UINT r0, UINT r1, const std::vector<Box> &boxes) {  // g_mx held
    for (UINT y = r0; y < r1; y++)
        for (UINT x = 0; x < MASK_W; x++) g_gate_px[((size_t)y * MASK_W + x) * 4 + 3] = GATE_FAR;
    for (const Box &b : boxes) {
        const uint16_t h = f2h(b.dist_dm / 10.f);  // halfs >= 0 sort like their bits
        const UINT y0 = std::max<UINT>(b.y0, r0), y1 = std::min<UINT>(b.y1, r1);
        for (UINT y = y0; y < y1; y++)
            for (UINT x = b.x0; x < b.x1; x++) {
                uint16_t &a = g_gate_px[((size_t)y * MASK_W + x) * 4 + 3];
                if (h < a) a = h;
            }
    }
}
// The mask without boxes (g_base: the game's mask, or its cornering-light picture) in linear light, for rows [r0, r1). g_mx held.
static void gate_rgb_rows(UINT r0, UINT r1) {
    static uint16_t lut[256];
    static bool lut_ok = false;
    if (!lut_ok) { for (int v = 0; v < 256; v++) lut[v] = f2h(srgb_to_linear(v)); lut_ok = true; }
    if (g_base.size() < (size_t)MASK_W * MASK_H * 4 || g_gate_px.size() < (size_t)MASK_W * MASK_H * 4) return;
    for (size_t i = (size_t)r0 * MASK_W; i < (size_t)r1 * MASK_W; i++) {
        const uint8_t *o = &g_base[i * 4];  // B G R X
        g_gate_px[i * 4 + 0] = lut[o[2]];
        g_gate_px[i * 4 + 1] = lut[o[1]];
        g_gate_px[i * 4 + 2] = lut[o[0]];
    }
}
static void gate_upload(ID3D11DeviceContext *ctx, UINT r0, UINT r1) {
    D3D11_BOX region = {0, r0, 0, MASK_W, r1, 1};
    ctx->UpdateSubresource(g_gate_tex, 0, &region, &g_gate_px[(size_t)r0 * MASK_W * 4], MASK_W * 8, 0);
}
static void gate_drop() {  // render thread, g_mx held: the objects belong to a device that is no longer the mask's
    if (g_gate_srv) { g_gate_srv->Release(); g_gate_srv = nullptr; }
    if (g_gate_tex) { g_gate_tex->Release(); g_gate_tex = nullptr; }
    for (int i = 0; i < GATE_NV; i++) { if (g_gate_ps[i]) g_gate_ps[i]->Release(); g_gate_ps[i] = nullptr; g_gate_ps_failed[i] = false; }
    for (int i = 0; i < g_gate_ndec; i++) if (g_gate_dec[i].game) g_gate_dec[i].game->Release();
    g_gate_ndec = 0;
    g_gate_tex_failed = false;
    g_gate_dev = nullptr;
    g_gate_all = true;
}
// Makes the texture once the gate is wanted, and after a new mask fills it afresh. Render thread, g_mx held, from apply_boxes.
static void gate_ensure() {
    if (g_gate_reset.exchange(false)) { logf(false, "depth gate: the mask is on another device now: the gate starts afresh there"); gate_drop(); }
    if (!g_tex || !g_dev || g_gate_tex_failed) return;
    if (!g_gate_tex) {
        if (!g_gate_want.load(std::memory_order_relaxed)) return;  // never made unless wanted (matrix_beam.dll with the ETS2LA plugin never wants it)
        D3D11_TEXTURE2D_DESC d = {};
        d.Width = MASK_W; d.Height = MASK_H; d.MipLevels = 1; d.ArraySize = 1;
        d.Format = DXGI_FORMAT_R16G16B16A16_FLOAT; d.SampleDesc.Count = 1; d.Usage = D3D11_USAGE_DEFAULT; d.BindFlags = D3D11_BIND_SHADER_RESOURCE;
        HRESULT hr = o_CreateTexture2D(g_dev, &d, nullptr, &g_gate_tex);  // the originals: our hooks need not see these
        if (SUCCEEDED(hr)) hr = o_CreateSRV(g_dev, g_gate_tex, nullptr, &g_gate_srv);
        if (FAILED(hr)) {
            logf(false, "depth gate: its texture could not be made (hr=0x%08x): no gate this run", (unsigned)hr);
            if (g_gate_tex) { g_gate_tex->Release(); g_gate_tex = nullptr; }
            g_gate_tex_failed = true;
            return;
        }
        g_gate_dev = g_dev;
        g_gate_px.assign((size_t)MASK_W * MASK_H * 4, 0);
        g_gate_all = true;
        logf(false, "depth gate: texture made (640x320, the mask without boxes and where the boxes start), view %p", (void *)g_gate_srv);
    }
    if (g_gate_all) {
        gate_rgb_rows(0, MASK_H);
        gate_alpha_rows(0, MASK_H, g_applied);
        ID3D11DeviceContext *ctx = nullptr;
        g_dev->GetImmediateContext(&ctx);
        if (!ctx) return;
        gate_upload(ctx, 0, MASK_H);
        ctx->Release();
        g_gate_all = false;
    }
}

// ---- lamp test: draw hooks ---------------------------------------------------------
static void STDMETHODCALLTYPE hk_PSSetShader(ID3D11DeviceContext *ctx, ID3D11PixelShader *ps, ID3D11ClassInstance *const *ci, UINT n) {
    g_cur_ps = ps;
    o_PSSetShader(ctx, ps, ci, n);
    if (!g_disabled.load(std::memory_order_relaxed)) repatch_ctx();
}
static void STDMETHODCALLTYPE hk_Unmap(ID3D11DeviceContext *ctx, ID3D11Resource *r, UINT sub) {
    o_Unmap(ctx, r, sub);
    if (!g_disabled.load(std::memory_order_relaxed)) repatch_ctx();
}
// ---- depth probe ------------------------------------------------------------------------------------
// A diagnostic: nothing is drawn differently. When a capture is asked for (g_dp_req, set by the standalone after
// it made the folder g_dp_dir and put the scene there), the first draw with the mask bound in a view of about
// 2 Mpixel or more (the main view; the mirrors are smaller) is the one that lights the road. At that moment this
// writes down what the game gives it: the viewport, the render targets and depth view, every pixel-shader texture,
// the contents of the pixel- and vertex-shader constant buffers, and a quarter-size copy (floats, and a picture)
// of every depth-like texture. The vehicle -> pixel -> depth maths can then be worked out offline.
static const char *dp_fmt(DXGI_FORMAT f) {
    switch (f) {
    case DXGI_FORMAT_R32G8X24_TYPELESS: return "R32G8X24_TYPELESS";
    case DXGI_FORMAT_D32_FLOAT_S8X24_UINT: return "D32_FLOAT_S8X24_UINT";
    case DXGI_FORMAT_R32_FLOAT_X8X24_TYPELESS: return "R32_FLOAT_X8X24_TYPELESS";
    case DXGI_FORMAT_R32_TYPELESS: return "R32_TYPELESS";
    case DXGI_FORMAT_D32_FLOAT: return "D32_FLOAT";
    case DXGI_FORMAT_R32_FLOAT: return "R32_FLOAT";
    case DXGI_FORMAT_R24G8_TYPELESS: return "R24G8_TYPELESS";
    case DXGI_FORMAT_D24_UNORM_S8_UINT: return "D24_UNORM_S8_UINT";
    case DXGI_FORMAT_R24_UNORM_X8_TYPELESS: return "R24_UNORM_X8_TYPELESS";
    case DXGI_FORMAT_X24_TYPELESS_G8_UINT: return "X24_TYPELESS_G8_UINT";
    case DXGI_FORMAT_R16_TYPELESS: return "R16_TYPELESS";
    case DXGI_FORMAT_D16_UNORM: return "D16_UNORM";
    case DXGI_FORMAT_R16_UNORM: return "R16_UNORM";
    case DXGI_FORMAT_R16_FLOAT: return "R16_FLOAT";
    case DXGI_FORMAT_R8_UNORM: return "R8_UNORM";
    case DXGI_FORMAT_R8G8_UNORM: return "R8G8_UNORM";
    case DXGI_FORMAT_R8G8B8A8_UNORM: return "R8G8B8A8_UNORM";
    case DXGI_FORMAT_R8G8B8A8_UNORM_SRGB: return "R8G8B8A8_UNORM_SRGB";
    case DXGI_FORMAT_B8G8R8A8_UNORM: return "B8G8R8A8_UNORM";
    case DXGI_FORMAT_B8G8R8X8_UNORM_SRGB: return "B8G8R8X8_UNORM_SRGB";
    case DXGI_FORMAT_R10G10B10A2_UNORM: return "R10G10B10A2_UNORM";
    case DXGI_FORMAT_R11G11B10_FLOAT: return "R11G11B10_FLOAT";
    case DXGI_FORMAT_R16G16_FLOAT: return "R16G16_FLOAT";
    case DXGI_FORMAT_R16G16B16A16_FLOAT: return "R16G16B16A16_FLOAT";
    case DXGI_FORMAT_R32G32_FLOAT: return "R32G32_FLOAT";
    case DXGI_FORMAT_R32G32B32A32_FLOAT: return "R32G32B32A32_FLOAT";
    case DXGI_FORMAT_BC1_UNORM: return "BC1_UNORM";
    case DXGI_FORMAT_BC3_UNORM: return "BC3_UNORM";
    default: return nullptr;
    }
}
static void dp_fmt_text(char *out, size_t n, DXGI_FORMAT f) {
    const char *s = dp_fmt(f);
    if (s) snprintf(out, n, "%s", s);
    else snprintf(out, n, "format%d", (int)f);
}
// how a depth-like format stores its depth (channel 0 is read): 1 float32, 2 low 24 bits of a uint, 3 float32 in an 8-byte texel,
// 4 uint16, 5 half float, 6 half float in a 4-byte texel, 7 float32 in an 8-byte texel, 8 float32 in a 16-byte texel, 9 half float in
// an 8-byte texel, 10 four 8-bit unorm channels, 11 four 16-bit integer channels; 0 not read. Kinds 1-4 are hardware depth formats; 5-11 are colour
// formats that some engines keep linear depth in (or pack it into).
static int dp_kind(DXGI_FORMAT f) {
    switch (f) {
    case DXGI_FORMAT_R32_FLOAT: case DXGI_FORMAT_D32_FLOAT: return 1;
    case DXGI_FORMAT_R24_UNORM_X8_TYPELESS: case DXGI_FORMAT_D24_UNORM_S8_UINT: return 2;
    case DXGI_FORMAT_R32_FLOAT_X8X24_TYPELESS: case DXGI_FORMAT_D32_FLOAT_S8X24_UINT: return 3;
    case DXGI_FORMAT_R16_UNORM: case DXGI_FORMAT_D16_UNORM: return 4;
    case DXGI_FORMAT_R16_FLOAT: return 5;
    case DXGI_FORMAT_R16G16_FLOAT: return 6;
    case DXGI_FORMAT_R32G32_FLOAT: return 7;
    case DXGI_FORMAT_R32G32B32A32_FLOAT: return 8;
    case DXGI_FORMAT_R16G16B16A16_FLOAT: return 9;
    case DXGI_FORMAT_R8G8B8A8_UNORM: case DXGI_FORMAT_R8G8B8A8_UNORM_SRGB: case DXGI_FORMAT_B8G8R8A8_UNORM: return 10;
    case DXGI_FORMAT_R16G16B16A16_UINT: case DXGI_FORMAT_R16G16B16A16_UNORM: return 11;
    default: return 0;
    }
}
// kinds 10 and 11 are 4-channel integer colour textures: all four channels are written as pictures (depth may be packed in them)
static const UINT dp_stride[12] = {0, 4, 4, 8, 2, 2, 4, 8, 16, 8, 4, 8};
static float dp_half(uint16_t h) {
    const uint32_t sign = (uint32_t)(h & 0x8000u) << 16;
    uint32_t e = (h >> 10) & 0x1Fu, m = h & 0x3FFu, bits;
    if (e == 0) {
        if (m == 0) bits = sign;
        else { e = 127 - 14; while (!(m & 0x400u)) { m <<= 1; --e; } m &= 0x3FFu; bits = sign | (e << 23) | (m << 13); }
    } else if (e == 31) bits = sign | 0x7F800000u | (m << 13);
    else bits = sign | ((e + 112) << 23) | (m << 13);
    float f;
    memcpy(&f, &bits, 4);
    return f;
}
static void dp_describe(FILE *info, ID3D11Resource *r) {
    D3D11_RESOURCE_DIMENSION dim;
    r->GetType(&dim);
    if (dim == D3D11_RESOURCE_DIMENSION_TEXTURE2D) {
        D3D11_TEXTURE2D_DESC d;
        static_cast<ID3D11Texture2D *>(r)->GetDesc(&d);
        char f[40];
        dp_fmt_text(f, sizeof f, d.Format);
        fprintf(info, " texture %ux%u %s mips=%u array=%u samples=%u usage=%d bind=0x%x", d.Width, d.Height, f, d.MipLevels, d.ArraySize, d.SampleDesc.Count, (int)d.Usage, d.BindFlags);
    } else if (dim == D3D11_RESOURCE_DIMENSION_BUFFER) {
        D3D11_BUFFER_DESC d;
        static_cast<ID3D11Buffer *>(r)->GetDesc(&d);
        fprintf(info, " buffer %u bytes usage=%d bind=0x%x", d.ByteWidth, (int)d.Usage, d.BindFlags);
    } else {
        fprintf(info, " resource type %d", (int)dim);
    }
}
static void dp_file(const char *name, const void *data, size_t n) {
    char p[MAX_PATH];
    snprintf(p, sizeof p, "%s\\%s", g_dp_cap_dir, name);
    FILE *f = fopen(p, "wb");
    if (!f) return;
    fwrite(data, 1, n, f);
    fclose(f);
}
// Reads a depth-like texture back at a quarter of its size: floats in depth_<label>.f32, a grey picture in depth_<label>.pgm,
// the quantiles in info.txt. Waits for the GPU, which is fine once.
static void dp_readback(ID3D11Device *dev, ID3D11DeviceContext *ctx, ID3D11Resource *res, int kind, const char *label, FILE *info) {
    D3D11_RESOURCE_DIMENSION dim;
    res->GetType(&dim);
    if (dim != D3D11_RESOURCE_DIMENSION_TEXTURE2D) { fprintf(info, "  %s: not a 2D texture, not read\n", label); return; }
    ID3D11Texture2D *tex = static_cast<ID3D11Texture2D *>(res);
    D3D11_TEXTURE2D_DESC td;
    tex->GetDesc(&td);
    if (td.SampleDesc.Count != 1 || td.ArraySize != 1 || (unsigned long long)td.Width * td.Height > 16ull * 1024 * 1024) {
        fprintf(info, "  %s: multisampled, an array or huge: not read\n", label);
        return;
    }
    D3D11_TEXTURE2D_DESC sd = td;
    sd.Usage = D3D11_USAGE_STAGING;
    sd.BindFlags = 0;
    sd.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
    sd.MiscFlags = 0;
    ID3D11Texture2D *st = nullptr;
    HRESULT hr = dev->CreateTexture2D(&sd, nullptr, &st);
    if (FAILED(hr) || !st) { fprintf(info, "  %s: cannot make a staging copy (hr 0x%08x)\n", label, (unsigned)hr); return; }
    ctx->CopyResource(st, tex);
    D3D11_MAPPED_SUBRESOURCE ms;
    hr = ctx->Map(st, 0, D3D11_MAP_READ, 0, &ms);
    if (FAILED(hr)) { fprintf(info, "  %s: cannot map the copy (hr 0x%08x)\n", label, (unsigned)hr); st->Release(); return; }
    const UINT S = 4;
    const UINT w = td.Width / S, h = td.Height / S;
    std::vector<float> v((size_t)w * h);
    std::vector<uint8_t> sten;                 // the stencil plane of a depth-stencil texture (kinds 2 and 3)
    std::vector<float> chan[3];                // channels 1-3 of the 4-channel kinds
    if (kind == 2 || kind == 3) sten.resize((size_t)w * h);
    if (kind >= 10) for (auto &c : chan) c.resize((size_t)w * h);
    for (UINT y = 0; y < h; y++) {
        const uint8_t *row = static_cast<const uint8_t *>(ms.pData) + (size_t)(y * S) * ms.RowPitch;
        for (UINT x = 0; x < w; x++) {
            float f = 0.f;
            const uint8_t *t = row + (size_t)(x * S) * dp_stride[kind];
            switch (kind) {
            case 1: case 3: case 7: case 8: memcpy(&f, t, 4); break;
            case 2: { uint32_t u; memcpy(&u, t, 4); f = (float)(u & 0xFFFFFFu) / 16777215.f; sten[(size_t)y * w + x] = (uint8_t)(u >> 24); break; }
            case 4: { uint16_t u; memcpy(&u, t, 2); f = (float)u / 65535.f; break; }
            case 5: case 6: case 9: { uint16_t u; memcpy(&u, t, 2); f = dp_half(u); break; }
            case 10: f = (float)t[0] / 255.f; for (int c = 0; c < 3; c++) chan[c][(size_t)y * w + x] = (float)t[1 + c] / 255.f; break;
            case 11: {
                uint16_t u[4];
                memcpy(u, t, 8);
                f = (float)u[0];
                for (int c = 0; c < 3; c++) chan[c][(size_t)y * w + x] = (float)u[1 + c];
                break;
            }
            }
            if (kind == 3) sten[(size_t)y * w + x] = t[4];
            v[(size_t)y * w + x] = std::isfinite(f) ? f : 0.f;
        }
    }
    ctx->Unmap(st, 0);
    st->Release();
    auto write_pgm = [&](const char *prefix, const std::vector<float> &vals) {
        std::vector<float> srt(vals);
        std::sort(srt.begin(), srt.end());
        auto qq = [&](double p) { return srt.empty() ? 0.f : srt[(size_t)std::min<double>(p * (double)(srt.size() - 1), (double)(srt.size() - 1))]; };
        const float lo2 = qq(0.02), hi2 = std::max(qq(0.98), lo2 + 1e-12f);
        std::vector<uint8_t> g2(vals.size());
        for (size_t i = 0; i < vals.size(); i++) g2[i] = (uint8_t)std::min(255.f, std::max(0.f, (vals[i] - lo2) / (hi2 - lo2) * 255.f));
        char hd[48];
        int hn2 = snprintf(hd, sizeof hd, "P5\n%u %u\n255\n", w, h);
        std::vector<uint8_t> pg(hd, hd + hn2);
        pg.insert(pg.end(), g2.begin(), g2.end());
        char nm[80];
        snprintf(nm, sizeof nm, "%s_%s.pgm", prefix, label);
        dp_file(nm, pg.data(), pg.size());
        fprintf(info, "    %s_%s: q02 %.7g q50 %.7g q98 %.7g\n", prefix, label, lo2, qq(0.5), hi2);
    };
    for (int c = 0; c < 3 && kind >= 10; c++) {
        char pre[24];
        snprintf(pre, sizeof pre, "chan%d", c + 1);
        write_pgm(pre, chan[c]);
    }
    if (!sten.empty()) {
        // the stencil as it is (0-255, not stretched), and which values occur
        char hd[48];
        int hn2 = snprintf(hd, sizeof hd, "P5\n%u %u\n255\n", w, h);
        std::vector<uint8_t> pg(hd, hd + hn2);
        pg.insert(pg.end(), sten.begin(), sten.end());
        char nm[80];
        snprintf(nm, sizeof nm, "stencil_%s.pgm", label);
        dp_file(nm, pg.data(), pg.size());
        unsigned cnt[256] = {};
        for (uint8_t b : sten) cnt[b]++;
        fprintf(info, "    stencil %s:", label);
        int shown = 0;
        for (int i = 0; i < 256 && shown < 12; i++)
            if (cnt[i]) { fprintf(info, " %d=%u", i, cnt[i]); ++shown; }
        fprintf(info, "\n");
    }
    std::vector<float> sorted(v);
    std::sort(sorted.begin(), sorted.end());
    auto q = [&](double p) { return sorted.empty() ? 0.f : sorted[(size_t)std::min<double>(p * (double)(sorted.size() - 1), (double)(sorted.size() - 1))]; };
    fprintf(info, "  %s: read back at 1/%u: %ux%u floats, kind %d; min %.7g q01 %.7g q10 %.7g q50 %.7g q90 %.7g q99 %.7g max %.7g\n", label, S, w, h, kind, q(0), q(0.01), q(0.10), q(0.50),
            q(0.90), q(0.99), q(1.0));
    char name[64];
    snprintf(name, sizeof name, "depth_%s_%ux%u.f32", label, w, h);
    dp_file(name, v.data(), v.size() * sizeof(float));
    const float lo = q(0.02), hi = std::max(q(0.98), lo + 1e-12f);
    std::vector<uint8_t> grey(v.size());
    for (size_t i = 0; i < v.size(); i++) grey[i] = (uint8_t)std::min(255.f, std::max(0.f, (v[i] - lo) / (hi - lo) * 255.f));
    char hdr[48];
    int hn = snprintf(hdr, sizeof hdr, "P5\n%u %u\n255\n", w, h);
    std::vector<uint8_t> pgm(hdr, hdr + hn);
    pgm.insert(pgm.end(), grey.begin(), grey.end());
    snprintf(name, sizeof name, "depth_%s.pgm", label);
    dp_file(name, pgm.data(), pgm.size());
}
static void dp_dump_cbs(ID3D11Device *dev, ID3D11DeviceContext *ctx, bool vertex, FILE *info) {
    const char *stage = vertex ? "VS" : "PS";
    ID3D11Buffer *cb[14] = {};
    UINT first[14] = {}, cnt[14] = {};
    ID3D11DeviceContext1 *c1 = nullptr;
    ctx->QueryInterface(__uuidof(ID3D11DeviceContext1), reinterpret_cast<void **>(&c1));
    if (c1) {
        if (vertex) c1->VSGetConstantBuffers1(0, 14, cb, first, cnt);
        else c1->PSGetConstantBuffers1(0, 14, cb, first, cnt);
        c1->Release();
    } else if (vertex) ctx->VSGetConstantBuffers(0, 14, cb);
    else ctx->PSGetConstantBuffers(0, 14, cb);
    for (UINT i = 0; i < 14; i++) {
        if (!cb[i]) continue;
        D3D11_BUFFER_DESC bd;
        cb[i]->GetDesc(&bd);
        UINT off = first[i] * 16, len = cnt[i] ? cnt[i] * 16 : bd.ByteWidth;
        if (off >= bd.ByteWidth) { off = 0; len = bd.ByteWidth; }
        len = std::min(len, bd.ByteWidth - off);
        len = std::min(len, 65536u);
        fprintf(info, "%s cb%u: buffer of %u bytes (usage %d), window bytes %u..%u\n", stage, i, bd.ByteWidth, (int)bd.Usage, off, off + len);
        D3D11_BUFFER_DESC sd = {};
        sd.ByteWidth = len;
        sd.Usage = D3D11_USAGE_STAGING;
        sd.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
        ID3D11Buffer *st = nullptr;
        if (len && SUCCEEDED(dev->CreateBuffer(&sd, nullptr, &st)) && st) {
            D3D11_BOX box = {off, 0, 0, off + len, 1, 1};
            ctx->CopySubresourceRegion(st, 0, 0, 0, 0, cb[i], 0, &box);
            D3D11_MAPPED_SUBRESOURCE ms;
            if (SUCCEEDED(ctx->Map(st, 0, D3D11_MAP_READ, 0, &ms))) {
                char name[32];
                snprintf(name, sizeof name, "cb_%s%u.bin", vertex ? "vs" : "ps", i);
                dp_file(name, ms.pData, len);
                ctx->Unmap(st, 0);
            }
            st->Release();
        }
        cb[i]->Release();
    }
}
static void dp_capture_impl(ID3D11DeviceContext *ctx, const D3D11_VIEWPORT &vp) {
    char path[MAX_PATH];
    strcpy(g_dp_cap_dir, g_dp_dir);
    snprintf(path, sizeof path, "%s\\info.txt", g_dp_cap_dir);
    FILE *info = fopen(path, "w");
    if (!info) { logf(false, "depth probe: cannot write %s", path); return; }
    ID3D11Device *dev = nullptr;
    ctx->GetDevice(&dev);
    fprintf(info, "draw with the mask bound at pixel-shader slot %d, pixel shader %p, context type %u\n", g_bound_slot, (void *)g_cur_ps, ctx->GetType());
    fprintf(info, "viewport %.1f x %.1f at (%.1f, %.1f), depth range %.4f..%.4f\n", vp.Width, vp.Height, vp.TopLeftX, vp.TopLeftY, vp.MinDepth, vp.MaxDepth);
    ID3D11RenderTargetView *rtv[8] = {};
    ID3D11DepthStencilView *dsv = nullptr;
    ctx->OMGetRenderTargets(8, rtv, &dsv);
    for (int i = 0; i < 8; i++) {
        if (!rtv[i]) continue;
        D3D11_RENDER_TARGET_VIEW_DESC d;
        rtv[i]->GetDesc(&d);
        char f[40];
        dp_fmt_text(f, sizeof f, d.Format);
        fprintf(info, "RT%d: view %s dim %d;", i, f, (int)d.ViewDimension);
        ID3D11Resource *r = nullptr;
        rtv[i]->GetResource(&r);
        if (r) { dp_describe(info, r); r->Release(); }
        fprintf(info, "\n");
        rtv[i]->Release();
    }
    if (dsv) {
        D3D11_DEPTH_STENCIL_VIEW_DESC d;
        dsv->GetDesc(&d);
        char f[40];
        dp_fmt_text(f, sizeof f, d.Format);
        fprintf(info, "DSV: view %s dim %d flags 0x%x;", f, (int)d.ViewDimension, d.Flags);
        ID3D11Resource *r = nullptr;
        dsv->GetResource(&r);
        if (r) {
            dp_describe(info, r);
            fprintf(info, "\n");
            if (dp_kind(d.Format)) {
                dp_readback(dev, ctx, r, dp_kind(d.Format), "dsv", info);
                if (g_dp_tex) { g_dp_tex->Release(); g_dp_tex = nullptr; }
                D3D11_RESOURCE_DIMENSION rd;
                r->GetType(&rd);
                if (rd == D3D11_RESOURCE_DIMENSION_TEXTURE2D) {  // keep it: the series reads it again later in this and the next frames
                    g_dp_tex = static_cast<ID3D11Texture2D *>(r);
                    g_dp_tex->AddRef();
                    g_dp_tex_kind = dp_kind(d.Format);
                    g_dp_stage = 1;
                    g_dp_draws = 0;
                    g_dp_target = 0;
                }
            }
            r->Release();
        } else fprintf(info, "\n");
        dsv->Release();
    } else fprintf(info, "DSV: none bound\n");
    ID3D11ShaderResourceView *srv[32] = {};
    ctx->PSGetShaderResources(0, 32, srv);
    int reads = 0, reads_colour = 0;
    for (UINT i = 0; i < 32; i++) {
        if (!srv[i]) continue;
        D3D11_SHADER_RESOURCE_VIEW_DESC d;
        srv[i]->GetDesc(&d);
        char f[40];
        dp_fmt_text(f, sizeof f, d.Format);
        fprintf(info, "PS srv%u: view %s dim %d;", i, f, (int)d.ViewDimension);
        ID3D11Resource *r = nullptr;
        srv[i]->GetResource(&r);
        if (r) {
            dp_describe(info, r);
            fprintf(info, "\n");
            D3D11_RESOURCE_DIMENSION dim;
            r->GetType(&dim);
            const int kind = dp_kind(d.Format);
            if (dim == D3D11_RESOURCE_DIMENSION_TEXTURE2D && d.ViewDimension == D3D11_SRV_DIMENSION_TEXTURE2D && kind) {
                D3D11_TEXTURE2D_DESC td;
                static_cast<ID3D11Texture2D *>(r)->GetDesc(&td);
                // hardware depth: any texture of 480x270 or more (4 at most); float colour formats (linear depth is sometimes kept
                // there): only ones at least half the viewport in both directions (4 more at most)
                const bool hw = kind <= 4;
                const bool big = hw ? (td.Width >= 480 && td.Height >= 270) : ((float)td.Width * 2.f >= vp.Width && (float)td.Height * 2.f >= vp.Height);
                int &count = hw ? reads : reads_colour;
                if (big && count < (hw ? 4 : 6)) {
                    char label[16];
                    snprintf(label, sizeof label, "ps%u", i);
                    dp_readback(dev, ctx, r, kind, label, info);
                    ++count;
                }
            }
            r->Release();
        } else fprintf(info, "\n");
        srv[i]->Release();
    }
    dp_dump_cbs(dev, ctx, false, info);
    dp_dump_cbs(dev, ctx, true, info);
    fclose(info);
    dev->Release();
    ++g_dp_done;
    logf(false, "depth probe: capture %d written to %s%s", g_dp_done, g_dp_cap_dir, g_dp_stage ? " (the later-in-frame reads follow over the next frames)" : "");
}

// One read of the kept depth texture at a later point (stage 1-6: inside a frame, at a draw; stage 7: at Present).
static void dp_series_read(ID3D11DeviceContext *ctx, int stage, int draw_no, int draws_prev) {
    if (!g_dp_tex || stage < 1 || stage > 7) return;
    char path[MAX_PATH];
    snprintf(path, sizeof path, "%s\\series.txt", g_dp_cap_dir);
    FILE *info = fopen(path, "a");
    if (!info) return;
    ID3D11Device *dev = nullptr;
    ctx->GetDevice(&dev);
    D3D11_VIEWPORT vp = {};
    UINT nvp = 1;
    ctx->RSGetViewports(&nvp, &vp);
    ID3D11RenderTargetView *rtv = nullptr;
    ID3D11DepthStencilView *dsv = nullptr;
    ctx->OMGetRenderTargets(1, &rtv, &dsv);
    bool same = false;
    if (dsv) {
        ID3D11Resource *r = nullptr;
        dsv->GetResource(&r);
        same = r == g_dp_tex;
        if (r) r->Release();
        dsv->Release();
    }
    if (rtv) rtv->Release();
    fprintf(info, "%s: draw %d of about %d, viewport %.0fx%.0f, the depth view bound now %s this texture, pixel shader %p\n", DP_LABEL[stage], draw_no, draws_prev, vp.Width, vp.Height,
            same ? "IS" : "is NOT", (void *)g_cur_ps);
    dp_readback(dev, ctx, g_dp_tex, g_dp_tex_kind, DP_LABEL[stage], info);
    fclose(info);
    dev->Release();
}
static void dp_series_guarded(ID3D11DeviceContext *ctx, int stage, int draw_no, int draws_prev) {
    __try {
        dp_series_read(ctx, stage, draw_no, draws_prev);
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        g_dp = false;
        logf(false, "depth probe: a later-in-frame read crashed (exception %08lx): the probe is switched off", GetExceptionCode());
    }
}
// At Present, before the real one: finish the series, or work out where the next frame's read goes.
static int g_dp_prev_draws = 0;
static void dp_on_present() {
    const int total = g_dp_draws;
    if (g_dp_stage == 7 && g_dp_tex && g_dev) {
        ID3D11DeviceContext *ctx = nullptr;
        g_dev->GetImmediateContext(&ctx);
        if (ctx) {
            dp_series_guarded(ctx, 7, total, g_dp_prev_draws);
            ctx->Release();
        }
        logf(false, "depth probe: all reads of capture %d are written to %s", g_dp_done, g_dp_cap_dir);
        g_dp_stage = 0;
        g_dp_tex->Release();
        g_dp_tex = nullptr;
    } else if (g_dp_stage >= 1 && g_dp_stage <= 6) {
        g_dp_target = std::max(1, (int)(DP_FRAC[g_dp_stage - 1] * (float)total));
    }
    g_dp_prev_draws = total;
    g_dp_draws = 0;
}
static void dp_capture(ID3D11DeviceContext *ctx, const D3D11_VIEWPORT &vp) {
    g_dp_req.store(false, std::memory_order_relaxed);
    __try {
        dp_capture_impl(ctx, vp);
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        g_dp = false;
        logf(false, "depth probe: the capture crashed (exception %08lx): the probe is switched off", GetExceptionCode());
    }
}

// ---- hidden-vehicle check: depth reads ---------------------------------------------------------------------------------
// The standalone works out which vehicles stand behind a wall, a fence or trees from the game's depth buffer; this part gets it a
// CPU-readable copy of that buffer at a moment when it holds the finished scene. It draws nothing.
//  * The depth texture is learnt at the headlight draw (the first draw with the mask bound in a main-size view): the depth view bound
//    there is the scene's (D32_FLOAT_S8X24, the render size).
//  * While the standalone wants reads and none is outstanding, one is planned about every 100 ms. The moment it is taken at is a
//    "trigger": 0 the headlight draw itself, 1.. the draw number VIS_FRAC[n-1] of the previous frame's draw count. Measured in the real
//    game: the depth holds the finished scene from about 90 % of a frame's draws until the game discards it, and at the headlight draw
//    in some game sessions; reads at other moments are half-drawn or memory the game reused. So every picture is CHECKED (by the
//    standalone, vis_core.h check_scene) and each trigger keeps a moving score of how often it gave a finished one: the best scorer is
//    used, and every 8th read tries another, to notice when the game changes.
//  * A GPU copy (CopyResource, about 0.3 ms of GPU) into one staging texture, mapped without waiting at Present of a later frame.
// A bad read is harmless (the standalone then keeps every box, as without this); a crash here switches the check off for the run.
static bool vis_depth_ok(const D3D11_TEXTURE2D_DESC &td) {
    const bool fmt = td.Format == DXGI_FORMAT_D32_FLOAT_S8X24_UINT || td.Format == DXGI_FORMAT_R32G8X24_TYPELESS || td.Format == DXGI_FORMAT_D32_FLOAT || td.Format == DXGI_FORMAT_R32_TYPELESS;
    return fmt && (td.BindFlags & D3D11_BIND_DEPTH_STENCIL) && td.SampleDesc.Count == 1 && td.ArraySize == 1 && td.MipLevels == 1 && td.Width >= 480 && td.Height >= 270 &&
           (unsigned long long)td.Width * td.Height <= 16ull * 1024 * 1024;
}
static void vis_drop_textures() {  // g_vis_mx held
    if (g_vis_stage) { g_vis_stage->Release(); g_vis_stage = nullptr; }
    if (g_vis_depth) { g_vis_depth->Release(); g_vis_depth = nullptr; }
    g_vis_pending = false;
}
static ID3D11Texture2D *vis_bound_depth(ID3D11DeviceContext *ctx) {  // the depth texture bound now (a reference to release), or null
    ID3D11DepthStencilView *dsv = nullptr;
    ctx->OMGetRenderTargets(0, nullptr, &dsv);
    ID3D11Resource *r = nullptr;
    if (dsv) { dsv->GetResource(&r); dsv->Release(); }
    ID3D11Texture2D *tex = nullptr;
    if (r) { r->QueryInterface(__uuidof(ID3D11Texture2D), reinterpret_cast<void **>(&tex)); r->Release(); }
    return tex;
}
// At every headlight draw while reads are wanted: the depth view bound there is the scene's. If the game made a new depth texture
// (another resolution, a settings change, alt-tab) the old one we hold is frozen at its last picture, which would pass for a finished
// scene, so: learn the new one, and copy only from a texture the last headlight draw really had bound. A different texture must be
// seen at 8 headlight draws in a row before it is taken over: in the real game a 512x1024 depth texture is bound at the "headlight draw"
// of one frame now and then, and taking that over (and back) re-made the 66 MB copy each time, a hitch of up to 340 ms. A new texture of
// the same size and format keeps the copy.
static void vis_learn_impl(ID3D11DeviceContext *ctx, ULONGLONG now) {
    std::lock_guard<std::mutex> lk(g_vis_mx);
    ID3D11Texture2D *tex = vis_bound_depth(ctx);
    if (!tex) { g_vis_bound_ours = false; return; }
    D3D11_TEXTURE2D_DESC td;
    tex->GetDesc(&td);
    if (!vis_depth_ok(td)) { tex->Release(); g_vis_bound_ours = false; return; }
    if (tex == g_vis_depth) { tex->Release(); g_vis_bound_ours = true; g_vis_cand = nullptr; g_vis_cand_n = 0; return; }
    if (g_vis_depth) {
        g_vis_bound_ours = false;
        if (tex == g_vis_cand) ++g_vis_cand_n; else { g_vis_cand = tex; g_vis_cand_n = 1; }
        if (g_vis_cand_n < 8 || now - g_vis_learn_last < 1000) { tex->Release(); return; }
    }
    const bool changed = g_vis_depth != nullptr;
    const bool same_shape = changed && g_vis_desc.Width == td.Width && g_vis_desc.Height == td.Height && g_vis_desc.Format == td.Format;
    if (same_shape) { g_vis_depth->Release(); g_vis_depth = nullptr; g_vis_pending = false; }  // the staging copy fits the new texture too
    else vis_drop_textures();
    g_vis_depth = tex;  // keeps the reference
    g_vis_desc = td;
    g_vis_learn_last = now;
    g_vis_cand = nullptr;
    g_vis_cand_n = 0;
    g_vis_bound_ours = true;
    if (changed) ++g_vis_relearned;
    logf(false, "hidden check: depth texture %ux%u, format %d, taken from the headlight draw%s", td.Width, td.Height, (int)td.Format, changed ? " (the game made a new one)" : "");
}
static void vis_learn(ID3D11DeviceContext *ctx) {
    __try {
        vis_learn_impl(ctx, GetTickCount64());
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        g_vis_dead = true;
        g_vis_want = false;
        logf(false, "hidden check: finding the depth texture crashed (exception %08lx): the check is switched off for this run, all boxes stay", GetExceptionCode());
    }
}
static void vis_issue_impl(ID3D11DeviceContext *ctx, int trig) {
    std::lock_guard<std::mutex> lk(g_vis_mx);
    if (g_vis_pending || !g_vis_depth || !g_vis_bound_ours) return;
    ID3D11Device *dev = nullptr;
    ctx->GetDevice(&dev);
    if (!dev) return;
    if (g_vis_depth && !g_vis_stage) {
        D3D11_TEXTURE2D_DESC sd = g_vis_desc;
        sd.Usage = D3D11_USAGE_STAGING;
        sd.BindFlags = 0;
        sd.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
        sd.MiscFlags = 0;
        HRESULT hr = dev->CreateTexture2D(&sd, nullptr, &g_vis_stage);
        if (FAILED(hr)) { g_vis_stage = nullptr; ++g_vis_errors; logf(false, "hidden check: cannot make the staging copy (hr 0x%08x)", (unsigned)hr); }
    }
    if (g_vis_depth && g_vis_stage) {
        ctx->CopyResource(g_vis_stage, g_vis_depth);
        if (g_vis_snapshot) g_vis_snapshot();
        g_vis_pending = true;
        g_vis_pend_trig = trig;
        g_vis_frame_copy = true;
        g_vis_issued = g_vis_last_issue = GetTickCount64();
    }
    dev->Release();
}
static void vis_issue(ID3D11DeviceContext *ctx, int trig) {
    g_vis_armed = false;
    __try {
        vis_issue_impl(ctx, trig);
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        g_vis_dead = true;
        g_vis_want = false;
        logf(false, "hidden check: the depth copy crashed (exception %08lx): the check is switched off for this run, all boxes stay", GetExceptionCode());
    }
}
static void vis_poll_impl(ULONGLONG now) {
    std::lock_guard<std::mutex> lk(g_vis_mx);
    if (!g_vis_pending || !g_vis_stage) return;
    ID3D11Device *dev = nullptr;
    g_vis_stage->GetDevice(&dev);
    ID3D11DeviceContext *ctx = nullptr;
    if (dev) dev->GetImmediateContext(&ctx);
    if (dev) dev->Release();
    if (!ctx) return;
    D3D11_MAPPED_SUBRESOURCE ms;
    HRESULT hr = ctx->Map(g_vis_stage, 0, D3D11_MAP_READ, D3D11_MAP_FLAG_DO_NOT_WAIT, &ms);
    if (hr == DXGI_ERROR_WAS_STILL_DRAWING) {
        if (now - g_vis_issued > 500) { g_vis_pending = false; ++g_vis_timeouts; }
    } else if (FAILED(hr)) {
        g_vis_pending = false;
        if (++g_vis_errors <= 3) logf(false, "hidden check: cannot map the depth copy (hr 0x%08x)", (unsigned)hr);
    } else {
        LARGE_INTEGER t0, t1, f;
        QueryPerformanceFrequency(&f);
        QueryPerformanceCounter(&t0);
        const int px = (g_vis_desc.Format == DXGI_FORMAT_D32_FLOAT || g_vis_desc.Format == DXGI_FORMAT_R32_TYPELESS) ? 4 : 8;
        VisImage im = {static_cast<const uint8_t *>(ms.pData), ms.RowPitch, (int)g_vis_desc.Width, (int)g_vis_desc.Height, px};
        int res = g_vis_consume ? g_vis_consume(im, g_vis_pend_trig) : -1;
        ctx->Unmap(g_vis_stage, 0);
        QueryPerformanceCounter(&t1);
        double ms_taken = (double)(t1.QuadPart - t0.QuadPart) * 1000.0 / (double)f.QuadPart;
        g_vis_poll_ms_sum += ms_taken;
        g_vis_poll_ms_max = std::max(g_vis_poll_ms_max, ms_taken);
        ++g_vis_polls;
        const int s = g_vis_pend_trig;
        if (res >= 0) {
            g_vis_score[s] = 0.75f * g_vis_score[s] + 0.25f * (res ? 1.f : 0.f);
            if (res) ++g_vis_valid[s]; else ++g_vis_invalid[s];
        } else ++g_vis_noverdict;
        g_vis_pending = false;
    }
    ctx->Release();
}
static void vis_plan(ULONGLONG now) {
    if (g_vis_dead || !g_vis_consume || !g_vis_want.load(std::memory_order_relaxed) || g_vis_pending || g_vis_armed) return;
    if (now - g_vis_last_issue < 100) return;
    int best = 0;
    for (int i = 1; i < VIS_SPECS; i++) if (g_vis_score[i] > g_vis_score[best] + 0.05f) best = i;
    int spec = best;
    if ((++g_vis_attempts & 7) == 0) {  // every 8th read: another trigger, so a change in the game is noticed
        spec = (int)(g_vis_explore++ % (VIS_SPECS - 1));
        if (spec >= best) ++spec;
    }
    g_vis_trig = spec;
    if (spec > 0) {
        if (g_vis_prev_draws < 100) return;
        g_vis_target = std::max(1, (int)(VIS_FRAC[spec - 1] * (float)g_vis_prev_draws));
    }
    g_vis_armed = true;
}
static void vis_release_idle() {  // idle for a while: give the 66 MB copy back
    std::lock_guard<std::mutex> lk(g_vis_mx);
    if (g_vis_stage && !g_vis_pending) { g_vis_stage->Release(); g_vis_stage = nullptr; }
}
static void vis_on_present(ULONGLONG now) {  // render thread, from on_present
    if (!g_lt) {  // the frame counters the lamp test keeps; the hidden check needs the main view's size
        g_main_area = f_main_area;
        f_binds = f_mdraws = f_draws = f_nps = f_main_draws = 0;
        f_main_area = 0;
    }
    if (g_vis_dead || !g_vis_consume) { g_vis_draws = 0; return; }
    {   // frame time, with and without a depth copy in the frame, while reads are wanted (the 10 s line)
        LARGE_INTEGER q, f;
        QueryPerformanceCounter(&q);
        QueryPerformanceFrequency(&f);
        if (g_vis_last_present && g_vis_want.load(std::memory_order_relaxed)) {
            const double ms = (double)(q.QuadPart - g_vis_last_present) * 1000.0 / (double)f.QuadPart;
            const int c = g_vis_frame_copy ? 1 : 0;
            if (ms < 1000.0) { g_vis_ft_sum[c] += ms; g_vis_ft_max[c] = std::max(g_vis_ft_max[c], ms); ++g_vis_ft_n[c]; }
        }
        g_vis_last_present = q.QuadPart;
        g_vis_frame_copy = false;
        if (!g_vis_want.load(std::memory_order_relaxed)) g_vis_bound_ours = false;  // not checked at the headlight draws any more: the next copy needs a fresh look
    }
    if (g_vis_armed) {  // the trigger did not come in this frame (the mask was not drawn, or the frame had fewer draws)
        g_vis_score[g_vis_trig] *= 0.92f;
        ++g_vis_unfired[g_vis_trig];
        g_vis_armed = false;
    }
    __try {
        vis_poll_impl(now);
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        g_vis_dead = true;
        g_vis_want = false;
        logf(false, "hidden check: reading the depth copy crashed (exception %08lx): the check is switched off for this run, all boxes stay", GetExceptionCode());
    }
    g_vis_prev_draws = g_vis_draws;
    g_vis_draws = 0;
    vis_plan(now);
    if (!g_vis_want.load(std::memory_order_relaxed) && !g_vis_pending && g_vis_stage && now - g_vis_last_issue > 120000) vis_release_idle();
}
static void vis_summary(char *b, size_t n) {
    char sc[120], vl[80], iv[80];
    snprintf(sc, sizeof sc, "%.2f/%.2f/%.2f/%.2f/%.2f/%.2f", g_vis_score[0], g_vis_score[1], g_vis_score[2], g_vis_score[3], g_vis_score[4], g_vis_score[5]);
    snprintf(vl, sizeof vl, "%u/%u/%u/%u/%u/%u", g_vis_valid[0], g_vis_valid[1], g_vis_valid[2], g_vis_valid[3], g_vis_valid[4], g_vis_valid[5]);
    snprintf(iv, sizeof iv, "%u/%u/%u/%u/%u/%u", g_vis_invalid[0], g_vis_invalid[1], g_vis_invalid[2], g_vis_invalid[3], g_vis_invalid[4], g_vis_invalid[5]);
    snprintf(b, n, "depth %s want=%d valid[%s] invalid[%s] score[%s] noverdict=%u timeouts=%u errors=%u relearned=%u read(cpu)=%.2f/%.2fms frame[no copy %.2f/%.1fms n=%u | copy %.2f/%.1fms n=%u]%s",
             g_vis_depth ? "known" : "unknown", g_vis_want.load() ? 1 : 0, vl, iv, sc, g_vis_noverdict, g_vis_timeouts, g_vis_errors, g_vis_relearned,
             g_vis_polls ? g_vis_poll_ms_sum / g_vis_polls : 0.0, g_vis_poll_ms_max, g_vis_ft_n[0] ? g_vis_ft_sum[0] / g_vis_ft_n[0] : 0.0, g_vis_ft_max[0], g_vis_ft_n[0],
             g_vis_ft_n[1] ? g_vis_ft_sum[1] / g_vis_ft_n[1] : 0.0, g_vis_ft_max[1], g_vis_ft_n[1], g_vis_dead ? " DEAD" : "");
    g_vis_ft_sum[0] = g_vis_ft_sum[1] = g_vis_ft_max[0] = g_vis_ft_max[1] = 0;  // the frame times are since the last line
    g_vis_ft_n[0] = g_vis_ft_n[1] = 0;
}

// Before a draw: count it; in phases 1-4 the k-th draw in the main view with the mask bound
// gets the second mask. The main view is the largest viewport that drew with the mask in the
// last frame (mirror passes are smaller; render scaling may differ from the backbuffer).
// Returns what lt_post must put back: 1 the lamp test's mask swap, 2 the depth gate's shader and t16.
static inline int lt_pre(ID3D11DeviceContext *ctx) {
    if (g_disabled.load(std::memory_order_relaxed)) return 0;
    ++f_draws;
    ++g_vis_draws;
    if (g_vis_armed && g_vis_trig > 0 && g_vis_draws == g_vis_target) vis_issue(ctx, g_vis_trig);
    if (g_dp) {
        ++g_dp_draws;
        if (g_dp_stage >= 1 && g_dp_stage <= 6 && g_dp_target > 0 && g_dp_draws == g_dp_target) {
            dp_series_guarded(ctx, g_dp_stage, g_dp_draws, g_dp_prev_draws);
            ++g_dp_stage;
        }
    }
    if (g_bound_slot < 0) return 0;
    ++f_mdraws;
    if (!g_lt && !g_dp && !f_cap && g_main_area > 0 && f_main_draws >= 1) return 0;  // the hidden check alone: the main view's headlight draw is behind us this frame, the rest need no viewport look
    D3D11_VIEWPORT vp;
    UINT nvp = 1;
    ctx->RSGetViewports(&nvp, &vp);
    const float area = nvp ? vp.Width * vp.Height : 0.f;
    if (area > f_main_area) f_main_area = area;
    // the first main-view-sized draw with the mask bound (the lamp test found exactly one per frame; the mirrors are smaller)
    if (g_dp && g_dp_stage == 0 && area >= 2.0e6f && g_dp_req.load(std::memory_order_relaxed)) dp_capture(ctx, vp);
    int k = 0;
    if (area > 0 && area == g_main_area) k = ++f_main_draws;
    if (k == 1 && g_vis_consume && !g_vis_dead && g_vis_want.load(std::memory_order_relaxed)) vis_learn(ctx);  // the headlight draw: is the depth texture the one we hold?
    if (g_vis_armed && g_vis_trig == 0 && k == 1) vis_issue(ctx, 0);
    int flags = 0;
    // depth gate: the main view's headlight draw runs the gated copy of the game's shader, with the gate's texture at t16
    if (k == 1 && g_gate_srv && g_cur_ps && g_gate_dev == g_dev && !g_gate_reset.load(std::memory_order_relaxed) && g_gate_want.load(std::memory_order_relaxed)) {
        if (g_bound_slot != 1) {
            if (!g_gate_slot_logged) {
                g_gate_slot_logged = true;
                logf(false, "depth gate: the mask sits at pixel-shader slot %d, not 1: the gated shader only knows slot 1, so it is not used", g_bound_slot);
            }
        } else if (ID3D11PixelShader *ours = gate_choose(ctx, g_cur_ps, vp)) {
            ctx->PSGetShaderResources(GATE_SLOT, 1, &g_gate_prev);
            o_PSSetShader(ctx, ours, nullptr, 0);
            o_PSSetSRVs(ctx, GATE_SLOT, 1, &g_gate_srv);
            ++n_gate_draws;
            g_gate_live_ms.store(GetTickCount64(), std::memory_order_relaxed);
            flags |= 2;
        } else ++n_gate_refused;
    }
    bool seen = false;
    for (int i = 0; i < f_nps; i++) if (f_ps[i] == g_cur_ps) { seen = true; break; }
    if (!seen && f_nps < 16) f_ps[f_nps++] = g_cur_ps;
    if (f_cap) {
        if (!cap_run || cap_run_ps != g_cur_ps) { cap_flush_run(); cap_viewport(ctx, false); cap_run_ps = g_cur_ps; }
        cap_run++;
    }
    if (g_phase >= 1 && g_phase <= 4 && k && k == g_phase && g_bound_idx >= 0) {
        ID3D11ShaderResourceView *a = g_alt_srv[g_bound_idx];
        if (a) {
            o_PSSetSRVs(ctx, (UINT)g_bound_slot, 1, &a);
            ++s_swaps;
            return flags | 1;
        }
    }
    return flags;
}
static inline void lt_post(ID3D11DeviceContext *ctx, int flags) {
    if (flags & 1) {
        ID3D11ShaderResourceView *m = g_srv[g_bound_idx];
        o_PSSetSRVs(ctx, (UINT)g_bound_slot, 1, &m);
    }
    if (flags & 2) {  // the game's own shader and whatever sat at t16 go back
        o_PSSetShader(ctx, g_cur_ps, nullptr, 0);
        o_PSSetSRVs(ctx, GATE_SLOT, 1, &g_gate_prev);
        if (g_gate_prev) { g_gate_prev->Release(); g_gate_prev = nullptr; }
    }
}
static void STDMETHODCALLTYPE hk_DrawIndexed(ID3D11DeviceContext *c, UINT a, UINT b, INT d) {
    int s = lt_pre(c); o_DrawIndexed(c, a, b, d); lt_post(c, s);
}
static void STDMETHODCALLTYPE hk_Draw(ID3D11DeviceContext *c, UINT a, UINT b) {
    int s = lt_pre(c); o_Draw(c, a, b); lt_post(c, s);
}
static void STDMETHODCALLTYPE hk_DrawIndexedInstanced(ID3D11DeviceContext *c, UINT a, UINT b, UINT d, INT e, UINT f) {
    int s = lt_pre(c); o_DrawIndexedInstanced(c, a, b, d, e, f); lt_post(c, s);
}
static void STDMETHODCALLTYPE hk_DrawInstanced(ID3D11DeviceContext *c, UINT a, UINT b, UINT d, UINT e) {
    int s = lt_pre(c); o_DrawInstanced(c, a, b, d, e); lt_post(c, s);
}
static void STDMETHODCALLTYPE hk_DrawAuto(ID3D11DeviceContext *c) {
    int s = lt_pre(c); o_DrawAuto(c); lt_post(c, s);
}
static void STDMETHODCALLTYPE hk_DrawIndexedInstancedIndirect(ID3D11DeviceContext *c, ID3D11Buffer *b, UINT o) {
    int s = lt_pre(c); o_DrawIndexedInstancedIndirect(c, b, o); lt_post(c, s);
}
static void STDMETHODCALLTYPE hk_DrawInstancedIndirect(ID3D11DeviceContext *c, ID3D11Buffer *b, UINT o) {
    int s = lt_pre(c); o_DrawInstancedIndirect(c, b, o); lt_post(c, s);
}

static void STDMETHODCALLTYPE hk_CSSetSRVs(ID3D11DeviceContext *ctx, UINT start, UINT n, ID3D11ShaderResourceView *const *v) {
    if (t_in_cs_srvs) { ++n_srv_reentered; o_CSSetSRVs_first(ctx, start, n, v); return; }
    struct Guard { Guard() { ++t_in_cs_srvs; } ~Guard() { --t_in_cs_srvs; } } guard;
    if (!g_disabled.load(std::memory_order_relaxed) && g_srv_n && v)
        for (UINT i = 0; i < n; i++)
            if (is_our_srv(v[i])) {
                if (++n_cs_bind == 1) logf(true, "  probe mask/candidate bound to COMPUTE shader slot %u (ctx type %u)", start + i, ctx->GetType());
                break;
            }
    o_CSSetSRVs(ctx, start, n, v);
}

// The immediate context's vtable is per device (heap memory, not d3d11.dll), so
// it is patched on the game's own context once the mask texture shows up. The
// device stays AddRef'd until shutdown so that memory stays valid for unpatching.
static ID3D11Device *g_ctx_dev = nullptr;
static void hook_context(ID3D11Device *dev) {  // called with g_mx held
    if (g_ctx_dev) return;
    ID3D11DeviceContext *ctx = nullptr;
    dev->GetImmediateContext(&ctx);
    if (!ctx) return;
    void **cv = *reinterpret_cast<void ***>(ctx);
    // with the draw hooks (the standalone's depth gate) these two are put back too when something rewrites them
    bool ok = patch(cv, CTX_PSSetShaderResources, hk_PSSetSRVs, &o_PSSetSRVs, true, draw_hooks()) &&
              patch(cv, CTX_CSSetShaderResources, hk_CSSetSRVs, &o_CSSetSRVs, true, draw_hooks());
    o_PSSetSRVs_first = o_PSSetSRVs;
    o_CSSetSRVs_first = o_CSSetSRVs;
    g_srv_origs[0] = reinterpret_cast<void **>(&o_PSSetSRVs);
    g_srv_origs[1] = reinterpret_cast<void **>(&o_CSSetSRVs);
    if (ok && draw_hooks())
        ok = patch(cv, CTX_PSSetShader, hk_PSSetShader, &o_PSSetShader, true, true) &&
             patch(cv, CTX_Unmap, hk_Unmap, &o_Unmap, true, true) &&
             patch(cv, CTX_DrawIndexed, hk_DrawIndexed, &o_DrawIndexed, true, true) &&
             patch(cv, CTX_Draw, hk_Draw, &o_Draw, true, true) &&
             patch(cv, CTX_DrawIndexedInstanced, hk_DrawIndexedInstanced, &o_DrawIndexedInstanced, true, true) &&
             patch(cv, CTX_DrawInstanced, hk_DrawInstanced, &o_DrawInstanced, true, true) &&
             patch(cv, CTX_DrawAuto, hk_DrawAuto, &o_DrawAuto, true, true) &&
             patch(cv, CTX_DrawIndexedInstancedIndirect, hk_DrawIndexedInstancedIndirect, &o_DrawIndexedInstancedIndirect, true, true) &&
             patch(cv, CTX_DrawInstancedIndirect, hk_DrawInstancedIndirect, &o_DrawInstancedIndirect, true, true);
    ctx->Release();
    g_ctx_dev = dev;
    g_ctx_dev->AddRef();
    g_ctx_hooked.store(true, std::memory_order_release);
    logf(false, "  context hooks %s (context vtbl %p, %d hooks%s)", ok ? "installed" : "FAILED", (void *)cv,
         ctx_hooks_total(), g_lt ? ", lamp test" : g_dp ? ", depth probe" : g_vis_hook ? ", draw hooks for the hidden-vehicle check" : "");
}

static void open_shm(ULONGLONG now) {  // called with g_mx held
    if (g_shm || now - g_last_shm_try < 5000) return;
    g_last_shm_try = now;
    // Tests set MATRIX_BEAM_SHM to their own block, so they never fight a running ETS2LA; the game never sets it.
    char name[96];
    DWORD nn = GetEnvironmentVariableA("MATRIX_BEAM_SHM", name, sizeof name);
    if (nn == 0 || nn >= sizeof name) strcpy(name, SHM_NAME);
    HANDLE h = CreateFileMappingA(INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE, 0, 4096, name);  // create or open
    if (!h) { logf(false, "  shared memory %s failed (%lu)", name, GetLastError()); return; }
    void *v = MapViewOfFile(h, FILE_MAP_ALL_ACCESS, 0, 0, SHM_MAP_BYTES);
    g_shm_dist_ok = v != nullptr;
    if (!v) v = MapViewOfFile(h, FILE_MAP_ALL_ACCESS, 0, 0, sizeof(Shm));  // a smaller block made by someone else: no distances
    if (!v) { logf(false, "  shared memory view failed (%lu)", GetLastError()); CloseHandle(h); return; }
    g_shm_handle = h;
    g_shm = static_cast<Shm *>(v);
    logf(false, "  shared memory %s open", name);
}

// What the writer wants now; empty when there is no live writer or it says normal beam.
static bool read_wanted(ULONGLONG now, std::vector<Box> &want, uint32_t &seq) {
    want.clear();
    if (!g_shm) { g_shm_live = false; return true; }
    LONG s1 = g_shm->seq;
    if (s1 & 1) return false;  // being written: keep what we have, try next frame
    MemoryBarrier();
    const bool ok = g_shm->magic == SHM_MAGIC && g_shm->version == 1;
    const uint64_t wms = g_shm->writer_ms;
    const uint32_t mode = g_shm->mode;
    const uint32_t count = g_shm->count < (uint32_t)SHM_MAX_BOXES ? g_shm->count : (uint32_t)SHM_MAX_BOXES;
    ShmBox copy[SHM_MAX_BOXES];
    memcpy(copy, g_shm->boxes, count * sizeof(ShmBox));
    float dist[SHM_MAX_BOXES] = {};
    bool have_dist = false;
    if (g_shm_dist_ok) {
        const ShmDist *sd = shm_dist(g_shm);
        if (sd->magic == SHM_DIST_MAGIC && sd->count == count) { memcpy(dist, sd->d, count * sizeof(float)); have_dist = true; }
    }
    MemoryBarrier();
    if (g_shm->seq != s1) return false;
    seq = (uint32_t)s1;
    const bool alive = ok && wms <= now + 1000 && now - wms < 1000;
    if (alive != g_writer_alive) {
        g_writer_alive = alive;
        logf(false, alive ? "  ETS2LA Matrix Beam is writing (mode %u)" : "  ETS2LA Matrix Beam silent or gone: normal beam", mode);
    }
    g_shm_live = alive && mode == 1;
    if (!alive || mode != 1) return true;
    for (uint32_t i = 0; i < count; i++) {
        const float d = have_dist && dist[i] > 0.f ? std::min(dist[i] * 10.f + 0.5f, 65535.f) : 0.f;  // NaN counts as 0
        Box b{copy[i].x0, copy[i].y0, (uint16_t)(copy[i].x1 < MASK_W ? copy[i].x1 : MASK_W),
              (uint16_t)(copy[i].y1 < MASK_H ? copy[i].y1 : MASK_H), (uint8_t)(copy[i].fill ? 1 : 0),
              (uint8_t)(copy[i].strength ? copy[i].strength : 255), copy[i].edge, copy[i].edge_bottom, (uint16_t)d};
        if (b.x0 < b.x1 && b.y0 < b.y1) want.push_back(b);
    }
    return true;
}

// Redraws the rows touched by the old or the new boxes and uploads just those rows.
static void apply_boxes(ULONGLONG now) {  // called with g_mx held
    if (!g_tex || !g_dev) return;
    gate_ensure();
    std::vector<Box> want;
    uint32_t seq = g_last_seq;
    if (!read_wanted(now, want, seq)) return;
    g_last_seq = seq;
    // the cornering light: a new picture under the boxes when the standalone moved the beam (straight whenever nobody wants the matrix beam)
    const int cd = g_shm_live ? g_corner_cdeg.load(std::memory_order_relaxed) : 0;
    const int cst = g_corner_style.load(std::memory_order_relaxed), cfov = g_corner_fov_cdeg.load(std::memory_order_relaxed);
    const bool corner_moved = g_cm.ok && g_base.size() == g_orig.size() &&
                              (cd != g_corner_applied || (cd != 0 && (cst != g_corner_style_applied || cfov != g_corner_fov_applied)));
    if (want == g_applied && !corner_moved) return;
    UINT r0 = MASK_H, r1 = 0;
    for (const auto *list : {&g_applied, &want})
        for (const Box &b : *list) { r0 = b.y0 < r0 ? b.y0 : r0; r1 = b.y1 > r1 ? b.y1 : r1; }
    const size_t row = MASK_W * 4;
    if (corner_moved) {
        const size_t c0 = (size_t)g_cm.r0 * row, c1 = (size_t)g_cm.r1 * row;
        if (cd == 0) memcpy(&g_base[c0], &g_orig[c0], c1 - c0);
        else g_cm.build(g_orig.data(), cd / 100.f, cst, cfov / 100.f, g_base.data());
        g_corner_applied = cd; g_corner_style_applied = cst; g_corner_fov_applied = cfov;
        ++n_corner_updates;
        g_corner_max_seen = std::max(g_corner_max_seen, std::abs(cd));
        r0 = std::min<UINT>(r0, (UINT)g_cm.r0); r1 = std::max<UINT>(r1, (UINT)g_cm.r1);
    }
    if (r0 >= r1) { g_applied.swap(want); return; }
    memcpy(&g_work[r0 * row], &g_base[r0 * row], (r1 - r0) * row);
    // Each box pulls its pixels from the high beam towards black or the low-beam picture, by its strength and,
    // near its edges, less. Where boxes overlap the darker result wins. Strength 255 with no edges is the old hard box.
    for (const Box &b : want) {
        const float s = b.strength / 255.f;
        const float bw = (float)(b.x1 - b.x0), bh = (float)(b.y1 - b.y0);
        const float side = b.edge < bw / 2 ? b.edge : bw / 2, top = b.edge < bh / 2 ? b.edge : bh / 2,
                    bottom = b.edge_bottom < bh / 2 ? b.edge_bottom : bh / 2;
        for (UINT y = b.y0; y < b.y1; y++) {
            const float wy = std::min(edge_ramp(y - b.y0 + 0.5f, top), edge_ramp(b.y1 - y - 0.5f, bottom));
            for (UINT x = b.x0; x < b.x1; x++) {
                const float w = s * wy * std::min(edge_ramp(x - b.x0 + 0.5f, side), edge_ramp(b.x1 - x - 0.5f, side));
                uint8_t *p = &g_work[y * row + x * 4];  // B G R X; X (the signature in row 0) is kept
                const int o = g_base[y * row + x * 4 + 1];
                int t = 0;
                if (b.fill && g_low) { t = g_low[y * MASK_W + x]; if (o < t) t = o; }
                const int v = (int)(o - w * (o - t) + 0.5f);
                if (v < p[1]) p[0] = p[1] = p[2] = (uint8_t)v;
            }
        }
    }
    ID3D11DeviceContext *ctx = nullptr;
    g_dev->GetImmediateContext(&ctx);
    if (!ctx) return;
    D3D11_BOX region = {0, r0, 0, MASK_W, r1, 1};
    ctx->UpdateSubresource(g_tex, 0, &region, &g_work[r0 * row], (UINT)row, 0);
    if (g_gate_tex && !g_gate_all && g_gate_dev == g_dev) {  // the depth gate's start distances for the same rows
        if (corner_moved) gate_rgb_rows((UINT)g_cm.r0, (UINT)g_cm.r1);  // and its picture without boxes
        gate_alpha_rows(r0, r1, want);
        gate_upload(ctx, r0, r1);
    }
    ctx->Release();
    g_applied.swap(want);
    ++g_work_ver;
    long long n = ++n_updates;
    if (n <= 3) logf(false, "  mask updated: %zu boxes, rows %u-%u", g_applied.size(), r0, r1);
}

// Bars mark the second mask: phase k shows k black bars, 10 px wide, 24 px apart, from x 260.
static void draw_bars(std::vector<uint8_t> &px, int bars) {
    for (int j = 0; j < bars; j++)
        for (UINT y = 0; y < MASK_H; y++)
            for (UINT x = 260 + 24 * j; x < 270u + 24 * j; x++) {
                uint8_t *q = &px[(y * MASK_W + x) * 4];
                q[0] = q[1] = q[2] = 0;
            }
}

static const char *phase_text(int ph) {
    switch (ph) {
    case 0: return "normal: no swap";
    case 1: return "main-view draw #1 with the mask gets the second mask (1 bar)";
    case 2: return "main-view draw #2 with the mask gets the second mask (2 bars)";
    case 3: return "main-view draw #3 with the mask gets the second mask (3 bars)";
    case 4: return "main-view draw #4 with the mask gets the second mask (4 bars)";
    default: return "every bind of the mask gets the second mask (5 bars)";
    }
}

// Per frame, on the render thread, with g_mx held. Makes the second mask, picks the phase.
static void lamptest_present(ULONGLONG now) {
    if (!g_lt || g_lt_failed || !g_tex || !g_dev) { g_phase = -1; return; }
    if (!g_alt) {
        D3D11_TEXTURE2D_DESC d;
        g_tex->GetDesc(&d);
        HRESULT hr = o_CreateTexture2D(g_dev, &d, nullptr, &g_alt);  // original: skips our hook
        if (FAILED(hr) || !g_alt) {
            logf(false, "lamptest: second mask failed hr=0x%08x, test off", (unsigned)hr);
            g_alt = nullptr;
            g_lt_failed = true;
            g_phase = -1;
            return;
        }
        g_lt_t0 = now;
        g_lt_logged_phase = -1;
        logf(false, "lamptest: second mask made (%ux%u fmt %u); phases of %llu ms, %d phases", d.Width, d.Height,
             d.Format, g_lt_ms, LT_PHASES);
    }
    for (int i = 0; i < g_srv_n; i++)
        if (!g_alt_srv[i]) {
            HRESULT hr = o_CreateSRV(g_dev, g_alt, g_srv_desc_default[i] ? nullptr : &g_srv_desc[i], &g_alt_srv[i]);
            logf(false, "lamptest: view %d on the second mask %s (game view %p)", i, SUCCEEDED(hr) ? "made" : "FAILED",
                 (void *)g_srv[i]);
            if (FAILED(hr)) g_alt_srv[i] = nullptr;
        }
    const int phase = (int)(((now - g_lt_t0) / g_lt_ms) % LT_PHASES);
    if (phase != g_alt_phase || g_alt_ver != g_work_ver) {
        g_alt_px = g_work;
        draw_bars(g_alt_px, phase);
        ID3D11DeviceContext *ctx = nullptr;
        g_dev->GetImmediateContext(&ctx);
        if (ctx) {
            ctx->UpdateSubresource(g_alt, 0, nullptr, g_alt_px.data(), MASK_W * 4, 0);
            ctx->Release();
        }
        g_alt_phase = phase;
        g_alt_ver = g_work_ver;
    }
    if (phase != g_lt_logged_phase) {
        g_lt_logged_phase = phase;
        logf(false, "lamptest phase %d: %s", phase, phase_text(phase));
    }
    // The game may leave the mask bound across frames: entering or leaving phase 5, swap what sits in the slot now.
    if ((phase == 5) != (g_phase == 5) && g_bound_slot >= 0 && g_bound_idx >= 0) {
        ID3D11ShaderResourceView *v = phase == 5 ? g_alt_srv[g_bound_idx] : g_srv[g_bound_idx];
        ID3D11DeviceContext *ctx = nullptr;
        g_dev->GetImmediateContext(&ctx);
        if (ctx && v) o_PSSetSRVs(ctx, (UINT)g_bound_slot, 1, &v);
        if (ctx) ctx->Release();
    }
    g_phase = phase;
}

// Frame bookkeeping for the lamp test; render thread.
static int s_live_min = 99;
static void lamptest_frame_end(ULONGLONG now) {
    if (!g_lt) return;
    int live = ctx_hooks_live();
    if (live < s_live_min) s_live_min = live;
    repatch_ctx();
    if (s_frames == 0 || f_binds < s_bmin) s_bmin = f_binds;
    if (s_frames == 0 || f_binds > s_bmax) s_bmax = f_binds;
    if (s_frames == 0 || f_mdraws < s_mmin) s_mmin = f_mdraws;
    if (s_frames == 0 || f_mdraws > s_mmax) s_mmax = f_mdraws;
    if (f_nps > s_psmax) s_psmax = f_nps;
    s_frames++;
    s_binds += f_binds;
    s_mdraws += f_mdraws;
    s_draws += f_draws;
    s_main += f_main_draws;
    g_main_area = f_main_area;
    if (f_cap) {
        cap_flush_run();
        logf(false, "lamptest frame (phase %d, B=mask bound at slot, U=slot taken, @=viewport, DnxPk=n draws with the mask, "
                    "pixel shader k):%s", g_phase, cap_len ? cap_buf : " no binds or mask draws");
        f_cap = false;
    }
    if (now - g_lt_last_log >= 2000 && s_frames) {
        logf(false, "lamptest stats phase %d: frames=%lld mask binds/frame %d-%d avg %.2f, draws with mask/frame %d-%d avg %.1f "
                    "(main view %.0f px: avg %.1f), all draws/frame avg %.0f, shaders drawing with mask max %d, swaps=%lld, "
                    "re-hooked=%lld, hooks live at frame end min %d/%d",
             g_phase, s_frames, s_bmin, s_bmax, (double)s_binds / s_frames, s_mmin, s_mmax, (double)s_mdraws / s_frames,
             (double)g_main_area, (double)s_main / s_frames, (double)s_draws / s_frames, s_psmax, s_swaps, s_repatch,
             s_live_min, ctx_hooks_total());
        s_live_min = 99;
        g_lt_last_log = now;
        s_frames = s_binds = s_mdraws = s_draws = s_main = 0;
        s_psmax = 0;
    }
    f_binds = f_mdraws = f_draws = f_nps = f_main_draws = 0;
    f_main_area = 0;
    if (g_phase >= 0 && (g_lt_last_cap == 0 || now - g_lt_last_cap >= 10000)) {  // write down the next frame
        g_lt_last_cap = now;
        f_cap = true;
        cap_len = 0;
        cap_buf[0] = 0;
        cap_nps = 0;
        cap_run = 0;
        cap_vw = cap_vh = -1;
        cap_trunc = false;
    }
}

static void on_present() {
    ++n_present;
    ULONGLONG now = GetTickCount64();
    std::lock_guard<std::mutex> lk(g_mx);
    if (g_dp) dp_on_present();
    vis_on_present(now);
    check_candidate(now);
    open_shm(now);
    apply_boxes(now);
    lamptest_frame_end(now);
    lamptest_present(now);
    if (g_shm && now - g_last_heartbeat >= 100) {
        g_last_heartbeat = now;
        g_shm->reader_state = !g_tex ? 0 : g_applied.empty() ? 1 : 2;
        g_shm->reader_ms = now;
        g_shm->reader_updates = (uint32_t)n_updates.load();
        g_shm->reader_boxes = (uint32_t)g_applied.size();
    }
    if (now - g_last_stats >= 10000) {
        g_last_stats = now;
        logf(false, "stats: present=%lld textures=%lld candidate=%s checks=%lld found=%s writer=%s seq=%u boxes=%zu "
                    "updates=%lld ps_binds=%lld hooks_live=%d/%d binding hooks put back=%lld (called back=%lld)",
             n_present.load(), n_create_all.load(), g_cand ? "yes" : "no", n_checks, g_tex ? "yes" : "no",
             g_writer_alive ? "alive" : "none", g_last_seq, g_applied.size(), n_updates.load(), n_ps_bind.load(),
             g_ctx_dev ? ctx_hooks_live() : -1, ctx_hooks_total(), n_srv_rehooked.load(), n_srv_reentered.load());
        if (g_vis_consume) {
            char vb[400];
            vis_summary(vb, sizeof vb);
            logf(false, "hidden check: %s", vb);
        }
        if (g_vis_hook) {
            size_t known;
            { std::lock_guard<std::mutex> lk(g_gps_mx); known = g_gps_known.size(); }
            logf(false, "depth gate: wanted=%d texture=%s gated draws=%lld refused=%lld pixel shaders made since start=%lld (headlight ones %zu); %s",
                 g_gate_want.load() ? 1 : 0, g_gate_srv ? "yes" : g_gate_tex_failed ? "FAILED" : "no", n_gate_draws, n_gate_refused, n_ps_made.load(), known, g_gate_state);
        }
        if (g_cm.ok && (n_corner_updates || g_corner_applied)) {  // g_mx is held here (on_present)
            logf(false, "cornering light: now %+.1f deg (%s), largest since the last line %.1f deg, mask redrawn %lld times", g_corner_applied / 100.f,
                 g_corner_style_applied == 1 ? "swivel" : "widen", g_corner_max_seen / 100.f, n_corner_updates);
            g_corner_max_seen = std::abs(g_corner_applied);
        }
    }
}

// d3d11 puts some context slots back during Present (the draws among them), so the
// lamp test hooks them again right after it.
static HRESULT STDMETHODCALLTYPE hk_Present(IDXGISwapChain *sc, UINT sync, UINT flags) {
    if (!g_disabled.load(std::memory_order_relaxed) && !(flags & DXGI_PRESENT_TEST)) on_present();
    HRESULT hr = o_Present(sc, sync, flags);
    if (draw_hooks() && !g_disabled.load(std::memory_order_relaxed)) repatch_ctx();
    return hr;
}

static HRESULT STDMETHODCALLTYPE hk_Present1(IDXGISwapChain1 *sc, UINT sync, UINT flags, const DXGI_PRESENT_PARAMETERS *pp) {
    if (!g_disabled.load(std::memory_order_relaxed) && !(flags & DXGI_PRESENT_TEST)) on_present();
    HRESULT hr = o_Present1(sc, sync, flags, pp);
    if (draw_hooks() && !g_disabled.load(std::memory_order_relaxed)) repatch_ctx();
    return hr;
}

// ---- install: dummy device + swapchain to reach the shared vtables -----------
static bool install_hooks() {
    g_patches.reserve(64);  // 3 device/swapchain + up to 11 context entries: no reallocation while hooks read it
    WNDCLASSEXA wc = {sizeof wc};
    wc.lpfnWndProc = DefWindowProcA;
    wc.hInstance = GetModuleHandleA(nullptr);
    wc.lpszClassName = "matrix_beam_dummy";
    RegisterClassExA(&wc);
    HWND hwnd = CreateWindowExA(0, wc.lpszClassName, "", WS_OVERLAPPEDWINDOW, 0, 0, 64, 64, nullptr, nullptr, wc.hInstance, nullptr);
    if (!hwnd) { logf(true, "dummy window failed (%lu)", GetLastError()); return false; }

    DXGI_SWAP_CHAIN_DESC scd = {};
    scd.BufferCount = 1;
    scd.BufferDesc.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
    scd.BufferUsage = DXGI_USAGE_RENDER_TARGET_OUTPUT;
    scd.OutputWindow = hwnd;
    scd.SampleDesc.Count = 1;
    scd.Windowed = TRUE;
    scd.SwapEffect = DXGI_SWAP_EFFECT_DISCARD;
    ID3D11Device *dev = nullptr;
    ID3D11DeviceContext *ctx = nullptr;
    IDXGISwapChain *sc = nullptr;
    HRESULT hr = D3D11CreateDeviceAndSwapChain(nullptr, D3D_DRIVER_TYPE_HARDWARE, nullptr, 0, nullptr, 0, D3D11_SDK_VERSION,
                                               &scd, &sc, &dev, nullptr, &ctx);
    if (FAILED(hr)) {
        logf(true, "dummy device failed hr=0x%08x", (unsigned)hr);
        DestroyWindow(hwnd);
        UnregisterClassA(wc.lpszClassName, wc.hInstance);
        return false;
    }
    // Device and swapchain vtables live in d3d11.dll / dxgi.dll and are shared by
    // every device, so patching them through the dummy reaches the game's objects.
    void **dv = *reinterpret_cast<void ***>(dev);
    void **sv = *reinterpret_cast<void ***>(sc);
    bool ok = patch(dv, DEV_CreateTexture2D, hk_CreateTexture2D, &o_CreateTexture2D) &&
              patch(dv, DEV_CreateShaderResourceView, hk_CreateSRV, &o_CreateSRV) &&
              patch(sv, SC_Present, hk_Present, &o_Present);
    // the depth gate tells the game's headlight shaders by their bytes when they are made: only the standalone wants that
    if (ok && g_vis_hook && !patch(dv, DEV_CreatePixelShader, hk_CreatePS, &o_CreatePS)) logf(true, "CreatePixelShader not hooked: the depth gate can only guess the headlight shader");
    IDXGISwapChain1 *sc1 = nullptr;
    if (ok && SUCCEEDED(sc->QueryInterface(__uuidof(IDXGISwapChain1), reinterpret_cast<void **>(&sc1))) && sc1) {
        void **sv1 = *reinterpret_cast<void ***>(sc1);
        if (sv1 == sv) ok = patch(sv1, SC1_Present1, hk_Present1, &o_Present1);
        else logf(true, "IDXGISwapChain1 has its own vtable; Present1 not hooked");
        sc1->Release();
    }
    logf(true, "hooks %s (device vtbl %p, swapchain vtbl %p)", ok ? "installed" : "FAILED", (void *)dv, (void *)sv);
    sc->Release();
    ctx->Release();
    dev->Release();
    DestroyWindow(hwnd);
    UnregisterClassA(wc.lpszClassName, wc.hInstance);
    if (!ok) unpatch_all();
    return ok;
}

// ---- SDK entry points ----------------------------------------------------------
static void load_lowfill() {
    if (g_low) return;
    HMODULE self = nullptr;
    GetModuleHandleExA(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                       reinterpret_cast<LPCSTR>(&load_lowfill), &self);
    HRSRC r = FindResourceA(self, MAKEINTRESOURCEA(IDR_LOWFILL), MAKEINTRESOURCEA(10) /* RT_RCDATA */);
    HGLOBAL g = r ? LoadResource(self, r) : nullptr;
    if (g && SizeofResource(self, r) == MASK_W * MASK_H) g_low = static_cast<const uint8_t *>(LockResource(g));
    logf(false, g_low ? "low-beam fill loaded" : "low-beam fill MISSING: low-beam boxes will be black");
}

static void pin_self() {  // never unload: the game's threads may still be inside a hook
    HMODULE h = nullptr;
    GetModuleHandleExA(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_PIN,
                       reinterpret_cast<LPCSTR>(&pin_self), &h);
}

extern "C" __declspec(dllexport) scs_result_t scs_telemetry_init(const scs_u32_t version, const void *const params) {
    char base[MAX_PATH], p[MAX_PATH];
    DWORD len = GetEnvironmentVariableA("APPDATA", base, MAX_PATH);
    if (len && len < MAX_PATH) {
        snprintf(p, sizeof p, "%s\\ETS2LA", base);
        CreateDirectoryA(p, nullptr);  // fine if it already exists
    }
    {
        std::lock_guard<std::mutex> lk(g_log_mx);
        if (!g_log && appdata_path("matrix-beam.log", p, sizeof p)) {
            WIN32_FILE_ATTRIBUTE_DATA fa;  // over 5 MB: start a new one and keep the one before as .old
            if (GetFileAttributesExA(p, GetFileExInfoStandard, &fa) && (fa.nFileSizeHigh || fa.nFileSizeLow > 5u << 20)) MoveFileExA(p, (std::string(p) + ".old").c_str(), MOVEFILE_REPLACE_EXISTING);
            g_log = fopen(p, "a");
        }
    }
    if ((version >> 16) == 1 && params) g_game_log = static_cast<const scs_sdk_init_params_v100_t *>(params)->log;
    g_in_init = true;
    logf(true, "matrix_beam start, SDK telemetry version 0x%08x", version);
    load_lowfill();
    {
        char sw[32];
        read_switch(sw, sizeof sw);
        if (_strnicmp(sw, "lamptest", 8) == 0) {
            g_lt = true;
            long ms = atol(sw + 8);
            if (ms >= 200) g_lt_ms = (ULONGLONG)ms;
            logf(true, "LAMP TEST on (matrix-beam.txt), phases of %llu ms", g_lt_ms);
        }
    }
    {
        char sw[32];
        read_switch(sw, sizeof sw);
        if (_strnicmp(sw, "depthprobe", 10) == 0) {
            g_dp = true;
            logf(true, "DEPTH PROBE on (matrix-beam.txt): captures on request, nothing is drawn differently");
        }
    }
    if (switched_off()) {
        g_disabled = true;
        logf(true, "switched off by matrix-beam.txt, doing nothing");
    } else if (!g_patches.empty()) {
        g_disabled = false;  // started again in the same process: hooks are still in place
        logf(true, "hooks already in place from an earlier start, re-enabled");
    } else {
        pin_self();
        if (g_vis_hook) gate_load();
        if (install_hooks()) g_disabled = false;
        else logf(true, "not active");
    }
    g_in_init = false;
    return SCS_RESULT_ok;
}

extern "C" __declspec(dllexport) void scs_telemetry_shutdown(void) {
    // Hooks stay patched but pass straight through; the module is pinned, so no
    // render-thread call can land in unloaded code. Unpatching here could race it.
    g_disabled = true;
    {
        std::lock_guard<std::mutex> lk(g_mx);
        if (g_tex) { g_tex->Release(); g_tex = nullptr; }
        if (g_dev) { g_dev->Release(); g_dev = nullptr; }
        if (g_ctx_dev) { g_ctx_dev->Release(); g_ctx_dev = nullptr; }
        drop_candidate();
        g_srv_n = 0;
        g_applied.clear();
        {   // a crashed read (a structured exception under /EHsc runs no destructors) can leave this lock held: never wait for it long
            bool got = false;
            for (int i = 0; i < 40 && !(got = g_vis_mx.try_lock()); i++) Sleep(2);
            g_vis_armed = false;
            if (got) { vis_drop_textures(); g_vis_mx.unlock(); }
        }
        if (g_shm) { g_shm->reader_state = 0; UnmapViewOfFile(g_shm); g_shm = nullptr; }
        if (g_shm_handle) { CloseHandle(g_shm_handle); g_shm_handle = nullptr; }
        g_writer_alive = false;
    }
    logf(false, "shutdown: present=%lld textures=%lld updates=%lld ps_binds=%lld",
         n_present.load(), n_create_all.load(), n_updates.load(), n_ps_bind.load());
    g_game_log = nullptr;
    std::lock_guard<std::mutex> lk(g_log_mx);
    if (g_log) { fclose(g_log); g_log = nullptr; }
}

BOOL APIENTRY DllMain(HMODULE, DWORD, LPVOID) { return TRUE; }
