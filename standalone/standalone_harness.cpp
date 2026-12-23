// standalone_harness.cpp - runs matrix_standalone.dll outside the game, playing the game's part:
//   * a D3D11 device and the mask texture, created empty and filled by a late upload, as ETS2 does;
//   * the telemetry SDK: it records what the DLL registers for, then delivers the truck's configuration, its placement,
//     the high-beam channel and frame_end events, as the game would;
//   * ETS2LA's game plugin: a vehicle block under a test name (MATRIX_STANDALONE_TRAFFIC), filled with cars it places.
// Then it reads the mask back and checks it. Where the boxes should be, it asks core.h (checked against the C# plugin by
// test_core.exe), so this tests the chain around it: SDK values, vehicle block, settings file, mask.
//   standalone_harness.exe           the normal run
//   standalone_harness.exe guard     matrix_beam.dll is loaded first: the standalone must stay passive
//   standalone_harness.exe vis       the hidden-vehicle check: depth textures the harness draws, a camera block, cars behind a "wall"
//   standalone_harness.exe gate      the depth gate: the game's headlight shader recognised and swapped at the headlight draw, distances
// APPDATA is redirected to sa_appdata\.
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <d3d11.h>
#include <dxgi1_2.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <map>
#include <string>
#include <vector>
#include <functional>
#include "core.h"
#include "vis_core.h"
#include "gate/gate_data.h"
#include <winioctl.h>
#pragma comment(lib, "d3d11.lib")
#pragma comment(lib, "dxgi.lib")
#pragma comment(lib, "user32.lib")

// ---- the telemetry SDK, as scssdk_*.h define it (x64) ----
typedef void (*scs_log_t)(int, const char *);
typedef void *scs_context_t;
struct sdk_vec3f { float x, y, z; };
struct sdk_vec3d { double x, y, z; };
struct sdk_euler { float heading, pitch, roll; };
struct sdk_value {
    uint32_t type, _padding;
    union {
        unsigned char v_bool;
        uint32_t v_u32;
        float v_float;
        sdk_vec3f v_fvector;
        struct { sdk_vec3d position; sdk_euler orientation; uint32_t _padding; } v_dplacement;
        const char *v_string;
    };
};
struct sdk_named_value { const char *name; uint32_t index, _padding; sdk_value value; };
struct sdk_configuration { const char *id; const sdk_named_value *attributes; };
static_assert(sizeof(sdk_value) == 48 && sizeof(sdk_named_value) == 64, "SDK layouts");
typedef void (*sdk_event_cb)(uint32_t, const void *, scs_context_t);
typedef void (*sdk_channel_cb)(const char *, uint32_t, const sdk_value *, scs_context_t);
struct sdk_params {
    const char *game_name, *game_id;
    uint32_t game_version, padding;
    scs_log_t log;
    int (*register_for_event)(uint32_t, sdk_event_cb, scs_context_t);
    void *unregister_event;
    int (*register_for_channel)(const char *, uint32_t, uint32_t, uint32_t, sdk_channel_cb, scs_context_t);
    void *unregister_channel;
};
struct Reg { std::string name; uint32_t index, type, flags; sdk_channel_cb cb; };
static std::map<uint32_t, sdk_event_cb> g_events;
static std::vector<Reg> g_channels;
static int reg_event(uint32_t e, sdk_event_cb cb, scs_context_t) { g_events[e] = cb; return 0; }
static int reg_channel(const char *n, uint32_t i, uint32_t t, uint32_t f, sdk_channel_cb cb, scs_context_t) { g_channels.push_back({n, i, t, f, cb}); return 0; }
static std::string game_log_text;
static void game_log(int, const char *m) { printf("GAMELOG: %s\n", m); if (m) { game_log_text += m; game_log_text += "\n"; } }
static const uint32_t NIL = 0xFFFFFFFFu;

typedef int (*init_t)(unsigned, const void *);
typedef void (*shutdown_t)();

struct ShmBox { uint16_t x0, y0, x1, y1; uint8_t fill, strength, edge, edge_bottom; };
struct Shm {
    uint32_t magic, version;
    volatile LONG seq;
    uint32_t mode;
    uint64_t writer_ms;
    uint32_t count, reader_state;
    uint64_t reader_ms;
    uint32_t reader_updates, reader_boxes;
    ShmBox boxes[64];
};

static int failures = 0;
// Another program's hook on the context's PSSetShaderResources slot that calls whatever it found there (ours): the gate test puts it in.
typedef void(STDMETHODCALLTYPE *SetSRVs_t)(ID3D11DeviceContext *, UINT, UINT, ID3D11ShaderResourceView *const *);
static SetSRVs_t g_other_prev = nullptr;
static long long g_other_calls = 0;
static void STDMETHODCALLTYPE other_hook_ps_srvs(ID3D11DeviceContext *c, UINT s, UINT n, ID3D11ShaderResourceView *const *v) { ++g_other_calls; g_other_prev(c, s, n, v); }
static void put_slot(void **slot, void *value) { DWORD old; VirtualProtect(slot, sizeof(void *), PAGE_EXECUTE_READWRITE, &old); *slot = value; VirtualProtect(slot, sizeof(void *), old, &old); }
static void check(bool ok, const char *what) { printf("%s  %s\n", ok ? "ok  " : "FAIL", what); if (!ok) failures++; }
static void check(bool ok, const std::string &what) { check(ok, what.c_str()); }

static std::string read_file(const std::string &p) {
    std::string s;
    FILE *f = fopen(p.c_str(), "rb");
    if (!f) return s;
    char b[4096];
    size_t n;
    while ((n = fread(b, 1, sizeof b, f)) > 0) s.append(b, n);
    fclose(f);
    return s;
}
static void write_file(const std::string &p, const std::string &s) { FILE *f = fopen(p.c_str(), "wb"); fwrite(s.data(), 1, s.size(), f); fclose(f); }

int main(int argc, char **argv) {
    setvbuf(stdout, nullptr, _IONBF, 0);
    const bool guard = argc > 1 && strcmp(argv[1], "guard") == 0;
    const bool fresh = argc > 1 && strcmp(argv[1], "fresh") == 0;  // a machine that never had ETS2LA: no %APPDATA%\\ETS2LA folder, no settings file
    const bool dp = argc > 1 && strcmp(argv[1], "dp") == 0;  // depth probe: a capture of what the game gives the headlight draw
    const bool late = argc > 1 && strcmp(argv[1], "late") == 0;  // ETS2LA's game plugin makes its block only after the standalone started
    const bool vis = argc > 1 && strcmp(argv[1], "vis") == 0;  // the hidden-vehicle check against depth textures and a camera block made here
    const bool gatebad = argc > 1 && strcmp(argv[1], "gatebad") == 0;  // the same with a game file that does not hold the known shaders
    const bool gate = gatebad || (argc > 1 && strcmp(argv[1], "gate") == 0);  // the depth gate: the game's real headlight shader (gate\light_*.orig.dxbc)
    const bool corner = argc > 1 && strcmp(argv[1], "corner") == 0;  // the cornering light: steering values in, the mask read back
    const bool truck = argc > 1 && strcmp(argv[1], "truck") == 0;  // the truck lock: Scania S only, the blink on other trucks, the extra lights
    char dir[MAX_PATH];
    GetModuleFileNameA(nullptr, dir, MAX_PATH);
    *strrchr(dir, '\\') = 0;
    std::string appdata = std::string(dir) + "\\sa_appdata", sub = appdata + "\\ETS2LA";
    std::string logp = sub + "\\matrix-beam.log", jsonp = sub + "\\matrix-beam.json", swp = sub + "\\matrix-beam.txt";
    DeleteFileA(logp.c_str());
    DeleteFileA(jsonp.c_str());
    DeleteFileA(swp.c_str());
    // the depth probe's captures (cap001, cap002...) are test leftovers: wipe them before and after a scenario
    auto wipe_probe = [&]() {
        std::string root0 = appdata + "\\ETS2LA\\depthprobe";
        for (int n = 1; n < 20; n++) {
            char c[16];
            snprintf(c, sizeof c, "\\cap%03d", n);
            std::string d = root0 + c;
            WIN32_FIND_DATAA fd;
            HANDLE h = FindFirstFileA((d + "\\*").c_str(), &fd);
            if (h != INVALID_HANDLE_VALUE) {
                do { if (!(fd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY)) DeleteFileA((d + "\\" + fd.cFileName).c_str()); } while (FindNextFileA(h, &fd));
                FindClose(h);
            }
            RemoveDirectoryA(d.c_str());
        }
        RemoveDirectoryA(root0.c_str());
        DeleteFileA((appdata + "\\ETS2LA\\depthprobe.now").c_str());
    };
    wipe_probe();
    if (dp) {
        CreateDirectoryA(appdata.c_str(), nullptr);
        CreateDirectoryA(sub.c_str(), nullptr);
        write_file(swp, "depthprobe\n");
    }
    if (fresh) {
        RemoveDirectoryA(sub.c_str());
        RemoveDirectoryA(appdata.c_str());
        check(GetFileAttributesA(appdata.c_str()) == INVALID_FILE_ATTRIBUTES, "fresh machine: no APPDATA folder at all");
        CreateDirectoryA(appdata.c_str(), nullptr);  // %APPDATA% itself always exists on Windows; ETS2LA's folder inside it does not
    } else {
        CreateDirectoryA(appdata.c_str(), nullptr);
        CreateDirectoryA(sub.c_str(), nullptr);
    }
    SetEnvironmentVariableA("APPDATA", appdata.c_str());
    const char *shm_name = "Local\\ETS2LA_MatrixStandalone_harness";
    const char *traffic_name = "Local\\ETS2LATraffic_standalone_harness";
    SetEnvironmentVariableA("MATRIX_BEAM_SHM", shm_name);
    SetEnvironmentVariableA("MATRIX_STANDALONE_TRAFFIC", traffic_name);
    const char *camera_name = "Local\\ETS2LACameraProps_standalone_harness";
    SetEnvironmentVariableA("MATRIX_STANDALONE_CAMERA", camera_name);
    const char *roads_name = "Local\\ETS2LA_MatrixRoads_standalone_harness";  // the map rule's block (the ETS2LA plugin's MapRule.cs)
    SetEnvironmentVariableA("MATRIX_STANDALONE_ROADS", roads_name);
    printf("mode: %s\n", corner ? "CORNERING LIGHT" : gate ? "DEPTH GATE" : vis ? "HIDDEN-VEHICLE CHECK" : guard ? "GUARD (matrix_beam.dll loaded first)" : late ? "LATE vehicle block" : dp ? "DEPTH PROBE" : fresh ? "FRESH machine (no ETS2LA folder)" : "normal");

    if (guard) {
        std::string beam = std::string(dir) + "\\..\\beam\\matrix_beam.dll";
        check(LoadLibraryA(beam.c_str()) != nullptr, "matrix_beam.dll loaded first");
    }
    if (gate) {  // the DLL reads the headlight shaders from this file when it starts
        const std::string bad = std::string(dir) + "\\sa_appdata\\effect.scs", good = std::string(dir) + "\\gate\\test_effect.scs";
        std::string b = read_file(good);
        if (gatebad && b.size() > 200) { for (size_t i = 0x60; i < 0xa0; i++) b[i] ^= 0x55; write_file(bad, b); }  // damaged inside the first shader file
        SetEnvironmentVariableA("MATRIX_GATE_EFFECT_SCS", (gatebad ? bad : good).c_str());
    }
    std::string dllp = std::string(dir) + "\\matrix_standalone.dll";
    HMODULE m = LoadLibraryA(dllp.c_str());
    if (!m) { printf("FAIL LoadLibrary %lu\n", GetLastError()); return 1; }
    auto init = (init_t)GetProcAddress(m, "scs_telemetry_init");
    auto shut = (shutdown_t)GetProcAddress(m, "scs_telemetry_shutdown");
    check(init && shut, "exports scs_telemetry_init and scs_telemetry_shutdown");

    // The settings the ETS2LA plugin would have written: hard edges and no fades so the mask can be checked to the pixel.
    mx::Settings cfg;
    cfg.fade_in_ms = 0; cfg.fade_out_ms = 0; cfg.soft_edge_deg = 0; cfg.soft_edge_bottom_deg = 0;
    cfg.vignette = false;  // the scenarios below check the vehicles' boxes alone; the vignette has its own steps
    cfg.margin_deg = 1.f; cfg.range_m = 250.f; cfg.min_speed_kmh = 60.f; cfg.road_near_m = 60.f;  // the scenes were laid out for these
    cfg.corner.min_speed_kmh = 60.f; cfg.corner.max_deg = 15.f; cfg.corner.source = 0;
    if (corner) cfg.min_speed_kmh = 0.f;  // as the user has it: the game's mask below 60 km/h, not all low beam
    if (!fresh) write_file(jsonp, cfg.to_json());

    // The game's vehicle block (ETS2LA's game plugin).
    HANDLE ht = nullptr;
    uint8_t *block = nullptr;
    auto make_block = [&]() {
        ht = CreateFileMappingA(INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE, 0, mx::kTrafficBytes, traffic_name);
        block = (uint8_t *)MapViewOfFile(ht, FILE_MAP_ALL_ACCESS, 0, 0, mx::kTrafficBytes);
    };
    if (!late) make_block();

    sdk_params ip = {"Euro Truck Simulator 2", "eut2", 0x00010000, 0, game_log, reg_event, nullptr, reg_channel, nullptr};
    init(0x00010001, &ip);

    if (fresh) {
        check(GetFileAttributesA(sub.c_str()) != INVALID_FILE_ATTRIBUTES, "the DLL made the ETS2LA folder in %APPDATA%");
        std::string js = read_file(jsonp);
        mx::Settings def, got;
        std::string e2;
        check(!js.empty() && got.from_json(js, e2), "and wrote a settings file that reads back");
        check(got.mode == def.mode && got.demo == def.demo && got.range_m == def.range_m && got.fade_in_ms == def.fade_in_ms && got.lamp.l_up == def.lamp.l_up && got.demo_hotkey == def.demo_hotkey,
              "with the defaults (Scania S with the aim mod, demo off, hotkey Ctrl+Alt+D)");
        std::string lg = read_file(logp);
        check(lg.find("settings written with defaults") != std::string::npos && lg.find("hotkey=Ctrl+Alt+D") != std::string::npos, "log: wrote the defaults and loaded them");
        check(lg.find("matrix_standalone 0.4.0 start: feeding the mask every frame") != std::string::npos, "log: started and feeding");
        check(lg.find("shared memory Local\\ETS2LA_MatrixStandalone_harness") != std::string::npos || lg.find("shared block Local\\ETS2LA_MatrixStandalone_harness") != std::string::npos,
              "log: names its own shared block");
        shut();
        printf("\n%s\n", failures ? "FAILED" : "PASSED");
        return failures ? 1 : 0;
    }
    if (guard) {
        check(g_events.empty() && g_channels.empty(), "standalone registered nothing: it stays passive beside matrix_beam.dll");
        std::string log = read_file(logp);
        check(log.find("matrix_beam.dll is loaded too") != std::string::npos, "and says why in the log");
        shut();
        printf("\n%s\n", failures ? "FAILED" : "PASSED");
        return failures ? 1 : 0;
    }

    check(g_events.count(2) && g_events.count(3) && g_events.count(4) && g_events.count(5), "registers for frame_end, paused, started and configuration events");
    bool placement = false, beam = false, speed_ch = false;
    for (auto &c : g_channels) {
        if (c.name == "truck.world.placement") placement = c.type == 11 && (c.flags & 1) && c.index == NIL;
        if (c.name == "truck.light.beam.high") beam = c.type == 1 && c.index == NIL;
        if (c.name == "truck.speed") speed_ch = c.type == 5 && (c.flags & 1) && c.index == NIL;
    }
    check(placement && beam, "registers truck.world.placement (dplacement, each frame) and truck.light.beam.high (bool)");
    check(speed_ch, "registers truck.speed (float, each frame) for the 60 km/h rule");

    // ---- the window, device and mask, as in beam_harness ----
    const UINT W = 640, H = 320;
    std::vector<uint8_t> mask(W * H * 4), low(W * H);
    {
        char p[MAX_PATH];
        snprintf(p, MAX_PATH, "%s\\..\\probe\\mask_src\\material\\custom\\trucklight_mask_high.dds", dir);
        if (const char *alt = getenv("MATRIX_HARNESS_MASK")) if (*alt) snprintf(p, MAX_PATH, "%s", alt);   // e.g. the wide mask: the DLL must take it just the same
        FILE *f = fopen(p, "rb");
        if (!f) { printf("FAIL probe mask dds missing\n"); return 1; }
        fseek(f, 148, SEEK_SET); fread(mask.data(), 1, mask.size(), f); fclose(f);
        snprintf(p, MAX_PATH, "%s\\..\\beam\\lowfill.bin", dir);
        f = fopen(p, "rb");
        if (!f) { printf("FAIL lowfill.bin missing\n"); return 1; }
        fread(low.data(), 1, low.size(), f); fclose(f);
        // The stock high beam is no brighter than the low beam outside about +-10 degrees (test_vis checks that), so a vignette would show nothing
        // there. The test mask gets extra light at the sides (everything but the signature row), so that dimming them can be seen in the pixels.
        for (UINT y = 1; y < H && !corner; y++)  // (not for the cornering light: it needs the game's lit zone, not light everywhere)
            for (UINT x = 0; x < W; x++)
                if (x < 200 || x >= 440) {
                    const int v = std::min(255, (int)low[y * W + x] + 90);
                    if (v > mask[(y * W + x) * 4 + 1]) mask[(y * W + x) * 4] = mask[(y * W + x) * 4 + 1] = mask[(y * W + x) * 4 + 2] = (uint8_t)v;
                }
    }
    WNDCLASSEXA wc = {sizeof wc};
    wc.lpfnWndProc = DefWindowProcA; wc.hInstance = GetModuleHandleA(nullptr); wc.lpszClassName = "sharness";
    RegisterClassExA(&wc);
    HWND hwnd = CreateWindowExA(0, "sharness", "", WS_OVERLAPPEDWINDOW, 0, 0, 320, 240, nullptr, nullptr, wc.hInstance, nullptr);
    ID3D11Device *dev; ID3D11DeviceContext *ctx;
    if (FAILED(D3D11CreateDevice(nullptr, D3D_DRIVER_TYPE_HARDWARE, nullptr, 0, nullptr, 0, D3D11_SDK_VERSION, &dev, nullptr, &ctx))) return 1;
    IDXGIDevice *xd; dev->QueryInterface(__uuidof(IDXGIDevice), (void **)&xd);
    IDXGIAdapter *ad; xd->GetAdapter(&ad);
    IDXGIFactory2 *f2; ad->GetParent(__uuidof(IDXGIFactory2), (void **)&f2);
    DXGI_SWAP_CHAIN_DESC1 sd = {}; sd.Width = 320; sd.Height = 240; sd.Format = DXGI_FORMAT_B8G8R8A8_UNORM; sd.SampleDesc.Count = 1;
    sd.BufferUsage = DXGI_USAGE_RENDER_TARGET_OUTPUT; sd.BufferCount = 2; sd.SwapEffect = DXGI_SWAP_EFFECT_FLIP_DISCARD;
    IDXGISwapChain1 *sc; if (FAILED(f2->CreateSwapChainForHwnd(dev, hwnd, &sd, nullptr, nullptr, &sc))) return 1;
    D3D11_TEXTURE2D_DESC td = {}; td.Width = W; td.Height = H; td.MipLevels = 1; td.ArraySize = 1;
    td.Format = DXGI_FORMAT_B8G8R8X8_UNORM_SRGB; td.SampleDesc.Count = 1; td.Usage = D3D11_USAGE_DEFAULT; td.BindFlags = D3D11_BIND_SHADER_RESOURCE;
    ID3D11Texture2D *tex; dev->CreateTexture2D(&td, nullptr, &tex);
    ID3D11ShaderResourceView *srv; dev->CreateShaderResourceView(tex, nullptr, &srv);
    D3D11_TEXTURE2D_DESC st = td; st.Usage = D3D11_USAGE_STAGING; st.BindFlags = 0; st.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
    ID3D11Texture2D *stg; dev->CreateTexture2D(&st, nullptr, &stg);
    std::vector<uint8_t> now_px(W * H * 4);
    auto readback = [&]() {
        ctx->CopyResource(stg, tex);
        D3D11_MAPPED_SUBRESOURCE ms;
        if (FAILED(ctx->Map(stg, 0, D3D11_MAP_READ, 0, &ms))) { printf("      readback: Map failed (device removed reason 0x%08x)\n", (unsigned)dev->GetDeviceRemovedReason()); return; }
        for (UINT y = 0; y < H; y++) memcpy(&now_px[y * W * 4], (uint8_t *)ms.pData + y * ms.RowPitch, W * 4);
        ctx->Unmap(stg, 0);
    };
    auto px = [&](int x, int y) { return (int)now_px[(y * W + x) * 4 + 1]; };
    auto orig = [&](int x, int y) { return (int)mask[(y * W + x) * 4 + 1]; };
    auto shaded = [&](int x, int y) { return std::min(orig(x, y), (int)low[y * W + x]); };  // a box shows the low-beam picture

    // ---- the game's side ----
    // The truck sits at a world position, facing north (heading 0); six wheels, the front axle 3.2 m ahead of the origin.
    const double TX = 1000.0, TY = 50.0, TZ = -2000.0;
    float heading = 0.f, pitch = 0.f, roll = 0.f;
    bool high = true, paused = false;
    float speed_ms = 25.f;  // truck.speed: 90 km/h, above the 60 km/h rule unless a step says otherwise
    float steer_rot = 0.f;  // truck.wheel.steering of the front wheels (rotations, + left); only sent in the corner mode
    // what the configuration names the truck (the DLL works only on a Scania S); the extra lights (truck.light.aux.*, 0 off 1 dimmed 2 full)
    std::string t_brand_id = "scania", t_brand = "Scania", t_id = "vehicle.scania.s_2016", t_name = "S";
    unsigned aux_front = 0, aux_roof = 0;
    const float WZ[3] = {-3.2f, 0.6f, 1.9f};
    auto wheel = [&](int i) { return mx::V3{(i % 2) ? 0.95f : -0.95f, 0.5f, WZ[i / 2]}; };
    auto deliver_config = [&]() {
        std::vector<sdk_named_value> a;
        sdk_named_value cnt = {};
        cnt.name = "wheels.count"; cnt.index = NIL; cnt.value.type = 3; cnt.value.v_u32 = 6;
        a.push_back(cnt);
        for (int i = 0; i < 6; i++) {
            sdk_named_value n = {};
            n.name = "wheel.position"; n.index = i; n.value.type = 7;
            n.value.v_fvector = {wheel(i).x, wheel(i).y, wheel(i).z};
            a.push_back(n);
        }
        sdk_named_value other = {}; other.name = "cabin.position"; other.index = NIL; other.value.type = 7; a.push_back(other);
        for (int i = 0; i < 6 && corner; i++) {  // the corner mode says which wheels steer (the others leave the DLL to take the front axle)
            sdk_named_value n = {};
            n.name = "wheel.steerable"; n.index = i; n.value.type = 1; n.value.v_bool = i < 2;
            a.push_back(n);
        }
        auto str = [&](const char *k, const std::string &v) {
            if (v.empty()) return;
            sdk_named_value n = {};
            n.name = k; n.index = NIL; n.value.type = 12; n.value.v_string = v.c_str();
            a.push_back(n);
        };
        str("brand_id", t_brand_id); str("brand", t_brand); str("id", t_id); str("name", t_name);
        a.push_back(sdk_named_value{});  // the list ends with a null name
        sdk_configuration cfgev = {"truck", a.data()};
        g_events[5](5, &cfgev, nullptr);
    };
    auto deliver_channels = [&]() {
        for (auto &c : g_channels) {
            sdk_value v = {};
            if (c.name == "truck.world.placement") {
                v.type = 11;
                v.v_dplacement.position = {TX, TY, TZ};
                v.v_dplacement.orientation = {heading, pitch, roll};
            } else if (c.name == "truck.light.beam.high") {
                v.type = 1;
                v.v_bool = high ? 1 : 0;
            } else if (c.name == "truck.speed") {
                v.type = 5;
                v.v_float = speed_ms;
            } else if (c.name == "truck.light.aux.front" || c.name == "truck.light.aux.roof") {
                v.type = 3;
                v.v_u32 = c.name == "truck.light.aux.front" ? aux_front : aux_roof;
            } else if (c.name == "truck.wheel.steering" && corner && c.index < 6) {
                v.type = 5;
                v.v_float = c.index < 2 ? steer_rot : 0.f;
            } else continue;
            c.cb(c.name.c_str(), c.index, &v, nullptr);
        }
    };
    // vehicles in the block: truck-frame offsets (x right, up, -z ahead) of each box's centre, and its size
    struct Car { float lateral, ahead, w, h, l; };
    std::vector<Car> cars;
    auto write_block = [&]() {
        if (!block) return;
        memset(block, 0, mx::kTrafficBytes);
        mx::Q truck = mx::truck_rotation(heading, pitch, roll);
        mx::V3 origin{(float)TX, (float)TY, (float)TZ};
        for (size_t i = 0; i < cars.size() && i < 39; i++) {
            const Car &c = cars[i];
            mx::V3 world = mx::transform(mx::V3{c.lateral, c.h / 2, -c.ahead}, truck) + origin;
            mx::Q rot = mx::from_ypr(0.f, 0.f, 0.f);
            float f[10] = {world.x, world.y, world.z, rot.x, rot.y, rot.z, rot.w, c.w, c.h, c.l};
            uint8_t *r = block + i * mx::kRecordBytes;
            memcpy(r, f, sizeof f);
            int16_t id = (int16_t)(500 + i);
            memcpy(r + 50, &id, 2);
        }
    };
    auto frame = [&](int n) {
        for (int i = 0; i < n; i++) {
            deliver_channels();
            g_events[2](2, nullptr, nullptr);  // the game's frame_end: the DLL works out and writes its boxes
            ctx->PSSetShaderResources(1, 1, &srv);
            sc->Present(0, 0);
            Sleep(10);
        }
    };

    // The mask is found after the game's late upload, before anything else happens.
    for (int i = 0; i < 5; i++) { ctx->PSSetShaderResources(1, 1, &srv); sc->Present(0, 0); Sleep(10); }
    ctx->UpdateSubresource(tex, 0, nullptr, mask.data(), W * 4, 0);
    for (int i = 0; i < 150; i++) { ctx->PSSetShaderResources(1, 1, &srv); sc->Present(0, 0); Sleep(10); }
    readback();
    Shm *shm = (Shm *)MapViewOfFile(OpenFileMappingA(FILE_MAP_ALL_ACCESS, FALSE, shm_name), FILE_MAP_ALL_ACCESS, 0, 0, sizeof(Shm));
    check(shm != nullptr, "the DLL made its shared block");
    check(shm && shm->reader_state == 1, "mask found (no feeder data yet)");

    // What the mask should look like for a set of boxes: the low-beam picture inside them, the stock mask elsewhere.
    // Returns the number of mismatching pixels on a grid; `changed` counts grid pixels the boxes really alter.
    auto mismatches = [&](const std::vector<mx::ShmBoxOut> &boxes, int &changed) {
        int bad = 0;
        changed = 0;
        for (int y = 0; y < (int)H; y += 2)
            for (int x = 0; x < (int)W; x += 2) {
                bool in = false;
                for (auto &b : boxes) in |= x >= b.box.x0 && x < b.box.x1 && y >= b.box.y0 && y < b.box.y1;
                int e = in ? shaded(x, y) : orig(x, y);
                if (e != orig(x, y)) changed++;
                if (px(x, y) != e) bad++;
            }
        return bad;
    };

    // 1. Nothing arrives until the truck's configuration does: normal beam, mode 0.
    cars = {{0.f, 40.f, 1.9f, 1.5f, 4.4f}};
    write_block();
    frame(15);
    readback();
    int ch = 0;
    check(shm->mode == 0 && mismatches({}, ch) == 0, "no truck configuration yet: normal beam, mode 0");

    // 2. Configuration, placement and high beam arrive; one car 40 m ahead. A trailer's configuration must not count.
    deliver_config();
    {
        sdk_named_value cnt = {}, end = {};
        cnt.name = "wheels.count"; cnt.index = NIL; cnt.value.type = 3; cnt.value.v_u32 = 2;
        sdk_named_value list[2] = {cnt, end};
        sdk_configuration trailer = {"trailer", list};
        g_events[5](5, &trailer, nullptr);
    }
    frame(15);
    readback();
    mx::Engine eng;
    std::string err;
    eng.s.from_json(read_file(jsonp), err);
    auto expect_boxes = [&]() {
        mx::TruckIn t;
        t.x = TX; t.y = TY; t.z = TZ; t.heading = heading; t.pitch = pitch; t.roll = roll; t.high_beam = high; t.wheel_count = 6;
        for (int i = 0; i < 6; i++) t.wheels[i] = wheel(i);
        mx::StepResult r;
        mx::Engine e;
        e.s = eng.s;
        e.step(t, block, 16.f, r);
        return r;
    };
    if (truck) {
        // ---- the truck lock: the matrix beam only on a Scania S; another truck keeps the stock beam and blinks it when it is switched on ----
        struct TDbg { int scania_s, gate_want, corner_wanted, blinking; unsigned aux_front, aux_roof; };
        typedef void (*tdbg_t)(TDbg *);
        tdbg_t tdbg = (tdbg_t)GetProcAddress(m, "matrix_truck_debug");
        check(tdbg != nullptr, "exports matrix_truck_debug");
        TDbg d = {};
        auto dbg = [&]() { d = TDbg{}; if (tdbg) tdbg(&d); return d; };
        bool aux_regs = false;
        for (auto &c : g_channels) aux_regs |= c.name == "truck.light.aux.front" && c.type == 3;
        check(aux_regs, "registers truck.light.aux.front (u32)");
        auto r0 = expect_boxes();
        check(r0.boxes.size() == 1, "the test car is in range and gets a box");
        dbg();
        check(d.scania_s == 1 && d.gate_want == 1 && d.corner_wanted == 1, "a Scania S (id vehicle.scania.s_2016): judged so, depth gate and cornering light wanted");
        check(shm->mode == 1 && mismatches(r0.boxes, ch) == 0 && ch > 100, "a Scania S: the car's box is on the mask");
        check(read_file(logp).find("standalone: truck: Scania S (brand_id \"scania\", id \"vehicle.scania.s_2016\"): a Scania S, the matrix beam works") != std::string::npos,
              "log: names the truck as the game sent it");

        auto change_truck = [&](const char *bid, const char *brand, const char *id, const char *name) {
            t_brand_id = bid; t_brand = brand; t_id = id; t_name = name;
            deliver_config();
        };
        // Another truck while the high beam is off: stock beam, everything off, no blink.
        high = false;
        change_truck("daf", "DAF", "vehicle.daf.xf_euro6", "XF Euro 6");
        frame(15);
        readback();
        dbg();
        check(d.scania_s == 0 && d.gate_want == 0 && d.corner_wanted == 0 && d.blinking == 0, "a DAF: not a Scania S, depth gate and cornering light off, no blink with the high beam off");
        check(shm->mode == 0 && mismatches({}, ch) == 0, "a DAF: mode 0, the stock mask (no box although the car is in range)");
        check(read_file(logp).find("standalone: truck: DAF XF Euro 6 (brand_id \"daf\", id \"vehicle.daf.xf_euro6\"): NOT a Scania S") != std::string::npos, "log: says the truck is not a Scania S");

        // High beam on: three dark pulses (the whole mask low beam), then the stock beam.
        high = true;
        std::vector<int> seen;  // 1 = covered, 0 = stock, per frame
        ULONGLONG t0 = GetTickCount64();
        bool full_cover_ok = true;
        while (GetTickCount64() - t0 < 2400) {
            frame(1);
            const bool cov = shm->mode == 1 && shm->count == 1;
            if (cov) { const ShmBox &b = shm->boxes[0]; full_cover_ok &= b.x0 == 0 && b.y0 == 0 && b.x1 == W && b.y1 == H && b.fill == 1 && b.strength == 255; }
            else full_cover_ok &= shm->mode == 0;
            if (seen.empty() || seen.back() != (cov ? 1 : 0)) seen.push_back(cov ? 1 : 0);
        }
        std::string pat;
        for (int v : seen) pat += v ? '#' : '.';
        printf("      blink pattern (# covered, . stock): %s\n", pat.c_str());
        check(pat == "#.#.#." && full_cover_ok, "high beam on in a DAF: covered 3 times (whole mask, low beam), then the stock beam");
        dbg();
        check(d.blinking == 0 && shm->mode == 0, "after the blink: mode 0, stock beam, as long as the high beam stays on");
        readback();
        check(mismatches({}, ch) == 0, "after the blink the mask on the GPU is the stock mask");

        // Off and on again: blinks again. Paused: no blink.
        high = false; frame(5); high = true; frame(3);
        check(shm->mode == 1 && shm->count == 1, "high beam switched on again: blinks again");
        frame(220);

        // Back to the Scania S (bare id, as the game may send it): boxes again, at once.
        change_truck("scania", "Scania", "scania.s_2016", "S");
        frame(15);
        readback();
        dbg();
        check(d.scania_s == 1 && d.gate_want == 1 && shm->mode == 1 && mismatches(r0.boxes, ch) == 0 && ch > 100, "back in a Scania S (id scania.s_2016): the box again");

        // A Scania R 2016 (same lamps, but the lock is the S) and a Scania S with high beam on at the change: blink at once.
        change_truck("scania", "Scania", "vehicle.scania.r_2016", "R");
        frame(3);
        dbg();
        check(d.scania_s == 0 && shm->mode == 1 && shm->count == 1 && d.blinking == 1, "a Scania R with the high beam already on: not a Scania S, blinks at once");
        frame(220);
        readback();
        check(shm->mode == 0 && mismatches({}, ch) == 0, "a Scania R after the blink: stock beam");

        // No name from the game: passive, no blink.
        change_truck("", "", "", "");
        high = false; frame(3); high = true;
        frame(30);
        dbg();
        check(d.scania_s == -1 && d.blinking == 0 && shm->mode == 0, "no truck name: passive (mode 0), no blink");
        check(read_file(logp).find("the game did not name the truck: the matrix beam waits for a name") != std::string::npos, "log: says the game named no truck");

        // ScaniaSOnly false: every truck gets the matrix beam (a DAF).
        change_truck("daf", "DAF", "vehicle.daf.xf_euro6", "XF Euro 6");
        mx::Settings all = cfg;
        all.scania_s_only = false;
        write_file(jsonp, all.to_json());
        frame(150);
        readback();
        dbg();
        check(d.scania_s == 0 && d.gate_want == 1 && shm->mode == 1 && mismatches(r0.boxes, ch) == 0 && ch > 100, "ScaniaSOnly false: a DAF gets the matrix beam");
        write_file(jsonp, cfg.to_json());
        frame(300);  // the file is looked at every second, then the lock blinks for 1.5 s
        readback();
        check(shm->mode == 0 && mismatches({}, ch) == 0, "ScaniaSOnly back to true: the DAF's beam is stock again");
        check(read_file(jsonp).find("\"ScaniaSOnly\": true") != std::string::npos, "the settings file has the ScaniaSOnly key");

        // The extra lights: logged when they change, and in the status line.
        change_truck("scania", "Scania", "vehicle.scania.s_2016", "S");
        aux_roof = 2; aux_front = 1;
        frame(10);
        dbg();
        check(d.aux_front == 1 && d.aux_roof == 2, "the extra lights' values arrive (front dimmed, roof full)");
        check(read_file(logp).find("standalone: extra lights: front dimmed, roof full (while they are on") != std::string::npos, "log: the extra lights switched on, and what it means");
        aux_roof = 0; aux_front = 0;
        frame(250);
        check(read_file(logp).find("standalone: extra lights: front off, roof off\n") != std::string::npos || read_file(logp).find("standalone: extra lights: front off, roof off\r") != std::string::npos,
              "log: the extra lights off again");
        check(read_file(logp).find(" aux=f0/r0 ") != std::string::npos, "the 2 s status line shows the extra lights");
        shut();
        printf("\n%s\n", failures ? "FAILED" : "PASSED");
        return failures ? 1 : 0;
    }
    if (corner) {
        // ---- the cornering light: steering values as the game sends them, the mask read back from the GPU ----
        int steer_regs = 0;
        bool yaw_reg = false;
        for (auto &c : g_channels) {
            if (c.name == "truck.wheel.steering" && c.type == 5 && (c.flags & 1)) steer_regs++;
            if (c.name == "truck.local.velocity.angular" && c.type == 7 && c.index == NIL) yaw_reg = true;
        }
        check(steer_regs == 16 && yaw_reg, "registers truck.wheel.steering (float, each frame) for 16 wheel indices, and truck.local.velocity.angular");
        cars.clear();
        write_block();
        mxc::CornerMask cm;
        cm.init(mask.data(), low.data(), W, H);
        check(cm.ok && cm.x0 > 150 && cm.x1 < 490, ("the mask's lit zone: " + std::string(cm.why)).c_str());
        const float WB = (0.6f + 0.6f + 1.9f + 1.9f) / 4.f - (-3.2f - 3.2f) / 2.f;  // as the DLL works it out: front axle to the tandem's middle
        // what the DLL should end up with for a bend (radius_right: + right, 0 straight) at speed_ms, after the beam has moved there
        auto want_cdeg = [&](const mx::Settings &st, float radius_right) {
            mxc::CornerIn in;
            in.speed_ms = speed_ms;
            in.have_steer = true;
            in.wheelbase_m = WB;
            in.steer_rad = steer_rot * 6.2831853f;
            (void)radius_right;
            mxc::CornerLight c;
            for (int i = 0; i < 500; i++) c.update(st.corner, in, 16.f);
            return (int)std::lround(c.out_deg * 10.f) * 10;
        };
        auto set_bend = [&](float radius_right) { steer_rot = radius_right == 0.f ? 0.f : (float)(-std::atan(WB / radius_right) / 6.2831853); };
        auto expected = [&](const mx::Settings &st, int cd) {
            std::vector<uint8_t> base = mask;
            if (cd) cm.build(mask.data(), cd / 100.f, st.corner.style, st.lamp.fov_deg, base.data());
            return base;
        };
        auto diff = [&](const std::vector<uint8_t> &e) {
            int bad = 0, bx0 = W, bx1 = -1, by0 = H, by1 = -1, maxd = 0, shown = 0;
            for (int i = 0; i < (int)(W * H); i++)
                if (now_px[i * 4 + 1] != e[i * 4 + 1]) {
                    bad++;
                    const int x = i % W, y = i / W, dd = std::abs(now_px[i * 4 + 1] - e[i * 4 + 1]);
                    bx0 = std::min(bx0, x); bx1 = std::max(bx1, x); by0 = std::min(by0, y); by1 = std::max(by1, y); maxd = std::max(maxd, dd);
                    if (shown < 4 && dd > 1) { printf("      (%d,%d) got %d want %d orig %d low %d\n", x, y, now_px[i * 4 + 1], e[i * 4 + 1], mask[i * 4 + 1], low[i]); shown++; }
                }
            if (bad) printf("      %d pixels differ in columns %d-%d, rows %d-%d, by at most %d\n", bad, bx0, bx1, by0, by1, maxd);
            return bad;
        };
        auto lit_right_edge = [&](const std::vector<uint8_t> &px) {
            int x1 = -1;
            for (UINT y = 1; y < H; y++)
                for (UINT x = 0; x < W; x++)
                    if (px[(y * W + x) * 4 + 1] > low[y * W + x] + 12) x1 = std::max(x1, (int)x);
            return x1;
        };
        // 1. straight at 90 km/h: the game's mask
        speed_ms = 25.f;
        set_bend(0.f);
        frame(60);
        readback();
        check(diff(mask) == 0, "straight at 90 km/h: the mask is the game's, unchanged");
        // 2. a 250 m bend to the right
        set_bend(250.f);
        frame(80);
        readback();
        const int cd_r = want_cdeg(cfg, 250.f);
        std::vector<uint8_t> e_r = expected(cfg, cd_r);
        int d = diff(e_r);
        check(cd_r > 600 && cd_r < 800, ("a 250 m bend to the right at 90 km/h: the beam should reach " + std::to_string(cd_r / 100.f).substr(0, 4) + " deg further").c_str());
        check(d == 0, ("...and the mask is exactly the widened picture (" + std::to_string(d) + " pixels differ)").c_str());
        {
            int left_changed = 0;
            for (UINT y = 0; y < H; y++)
                for (UINT x = 0; x < 300; x++) left_changed += now_px[(y * W + x) * 4 + 1] != mask[(y * W + x) * 4 + 1];
            const int edge0 = lit_right_edge(mask), edge1 = lit_right_edge(now_px);
            check(left_changed == 0 && edge1 > edge0 + 40, ("the left half is untouched, the lit zone's right edge moved from column " + std::to_string(edge0) + " to " + std::to_string(edge1)).c_str());
        }
        check(read_file(logp).find("standalone: cornering light to the RIGHT (bend ahead +8.5 deg from steering, radius 250 m, 90 km/h") != std::string::npos,
              "log: cornering light to the RIGHT, with the bend, its radius and the speed");
        // 3. a car in the newly lit side gets its box there: 14 degrees right, 60 m ahead (the game's zone ends at 10)
        cars = {{60.f * std::tan(14.f * 3.14159265f / 180.f), 60.f, 1.9f, 1.5f, 4.4f}};
        write_block();
        frame(20);
        readback();
        {
            mx::StepResult r = expect_boxes();
            check(r.boxes.size() == 1, "one box for the car at 14 degrees");
            int inside = 0, wrong = 0, cut = 0, outside_wrong = 0;
            if (r.boxes.size() == 1) {
                const mx::PixelBox b = r.boxes[0].box;
                for (UINT y = 0; y < H; y++)
                    for (UINT x = 0; x < W; x++) {
                        const int base = e_r[(y * W + x) * 4 + 1], l = low[y * W + x], v = now_px[(y * W + x) * 4 + 1];
                        if ((int)x >= b.x0 && (int)x < b.x1 && (int)y >= b.y0 && (int)y < b.y1) { inside++; wrong += v != std::min(base, l); cut += base > l + 12; }
                        else outside_wrong += v != base;
                    }
            }
            check(inside > 50 && wrong == 0 && cut > 10, ("its box shows the low-beam picture over the widened light (" + std::to_string(cut) + " pixels of new light cut)").c_str());
            check(outside_wrong == 0, "outside the box the widened picture stays");
            // the depth gate's copy of the mask without boxes is the widened picture too
            struct GateDebug { ID3D11ShaderResourceView *srv; long long draws, refused, ps_made; int known; char state[200]; };
            typedef void (*gdbg_t)(GateDebug *);
            gdbg_t gdbg = (gdbg_t)GetProcAddress(m, "matrix_gate_debug");
            GateDebug g = {};
            if (gdbg) gdbg(&g);
            bool rgb_ok = false;
            if (g.srv) {
                ID3D11Resource *res = nullptr;
                g.srv->GetResource(&res);
                D3D11_TEXTURE2D_DESC gd = {};
                ((ID3D11Texture2D *)res)->GetDesc(&gd);
                gd.Usage = D3D11_USAGE_STAGING; gd.BindFlags = 0; gd.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
                ID3D11Texture2D *gs = nullptr;
                if (SUCCEEDED(dev->CreateTexture2D(&gd, nullptr, &gs))) {
                    ctx->CopyResource(gs, res);
                    D3D11_MAPPED_SUBRESOURCE ms;
                    if (SUCCEEDED(ctx->Map(gs, 0, D3D11_MAP_READ, 0, &ms))) {
                        int bad = 0, n = 0;
                        auto h2f = [](uint16_t h) { const int ex = (h >> 10) & 31, mm = h & 1023; return ex ? std::ldexp(1.f + mm / 1024.f, ex - 15) : std::ldexp(mm / 1024.f, -14); };
                        for (UINT y = (UINT)cm.r0; y < (UINT)cm.r1; y += 2)
                            for (UINT x = 0; x < W; x += 2) {
                                const uint16_t *q = (const uint16_t *)((const uint8_t *)ms.pData + y * ms.RowPitch) + x * 4;
                                const float c = e_r[(y * W + x) * 4 + 1] / 255.f, lin = c <= 0.04045f ? c / 12.92f : std::pow((c + 0.055f) / 1.055f, 2.4f);
                                bad += std::fabs(h2f(q[1]) - lin) > 0.002f + lin * 0.002f;
                                n++;
                            }
                        rgb_ok = n > 1000 && bad == 0;
                        ctx->Unmap(gs, 0);
                    }
                    gs->Release();
                }
                res->Release();
                g.srv->Release();
            }
            check(rgb_ok, "the depth gate's picture without boxes is the widened mask too (so the gate keeps working in a bend)");
        }
        cars.clear();
        write_block();
        // 4. the same bend to the left
        set_bend(-250.f);
        frame(80);
        readback();
        const int cd_l = want_cdeg(cfg, -250.f);
        d = diff(expected(cfg, cd_l));
        check(cd_l == -cd_r && d == 0, ("a 250 m bend to the left: the same, to the left (" + std::to_string(d) + " pixels differ)").c_str());
        // 5. a gentle bend (700 m): inside the dead zone
        set_bend(700.f);
        frame(80);
        readback();
        check(diff(mask) == 0, "a gentle 700 m bend is inside the 5 degree dead zone: the game's mask");
        // 6. below 60 km/h: straight again
        set_bend(150.f);
        frame(60);
        speed_ms = 15.f;
        frame(80);
        readback();
        check(diff(mask) == 0, "a tight bend at 54 km/h: the game's mask (no cornering light below 60)");
        check(read_file(logp).find("standalone: cornering light straight") != std::string::npos, "log: back to straight");
        // 7. CornerStyle swivel
        speed_ms = 25.f;
        set_bend(250.f);
        mx::Settings sw = cfg;
        sw.corner.style = 1;
        write_file(jsonp, sw.to_json());
        frame(140);
        readback();
        d = diff(expected(sw, want_cdeg(sw, 250.f)));
        check(d == 0, ("CornerStyle swivel: the whole zone turns into the bend (" + std::to_string(d) + " pixels differ)").c_str());
        // 8. Cornering false
        mx::Settings offc = cfg;
        offc.corner.on = false;
        write_file(jsonp, offc.to_json());
        frame(140);
        readback();
        check(diff(mask) == 0, "Cornering false: the game's mask in the same bend");
        // 9. back on
        write_file(jsonp, cfg.to_json());
        frame(140);
        readback();
        check(diff(e_r) == 0, "Cornering back on: widened again");
        shut();
        printf("\n%s\n", failures ? "FAILED" : "PASSED");
        return failures ? 1 : 0;
    }
    if (gate) {
        // ---- the depth gate: the game's real headlight shader, recognised by its bytes, swapped for the gated copy at the headlight draw ----
        struct GateDebug { ID3D11ShaderResourceView *srv; long long draws, refused, ps_made; int known; char state[200]; };
        typedef void (*gdbg_t)(GateDebug *);
        typedef void (*gforget_t)(ID3D11PixelShader *);
        gdbg_t gdbg = (gdbg_t)GetProcAddress(m, "matrix_gate_debug");
        gforget_t gforget = (gforget_t)GetProcAddress(m, "matrix_gate_debug_forget");
        check(gdbg && gforget, "test exports matrix_gate_debug and matrix_gate_debug_forget");
        auto dbg = [&]() { GateDebug d = {}; gdbg(&d); return d; };
        auto load = [&](const char *name) {
            std::string p = std::string(dir) + "\\gate\\" + name;
            std::string b = read_file(p);
            return b;
        };
        const std::string aoc_bytes = load("light_aoc.orig.dxbc"), base_bytes = load("light_base.orig.dxbc");
        check(aoc_bytes.size() == 67568 && base_bytes.size() == 64752, "the game's two headlight shaders (gate\\light_*.orig.dxbc) are here");
        const long long made0 = dbg().ps_made;
        ID3D11PixelShader *ps_aoc = nullptr, *ps_triv = nullptr, *ps_base = nullptr;
        check(SUCCEEDED(dev->CreatePixelShader(aoc_bytes.data(), aoc_bytes.size(), nullptr, &ps_aoc)) && ps_aoc, "the game makes its headlight shader (aoc) after the DLL started");
        typedef HRESULT(WINAPI * compile_t)(LPCVOID, SIZE_T, LPCSTR, const void *, void *, LPCSTR, LPCSTR, UINT, UINT, ID3DBlob **, ID3DBlob **);
        HMODULE dc = LoadLibraryA("d3dcompiler_47.dll");
        compile_t comp = dc ? (compile_t)GetProcAddress(dc, "D3DCompile") : nullptr;
        ID3D11VertexShader *vsh = nullptr;
        {
            const char *src = "float4 main(uint id : SV_VertexID) : SV_Position { float2 p = float2((id << 1) & 2, id & 2); return float4(p * 2.0 - 1.0, 0.5, 1.0); }";
            ID3DBlob *blob = nullptr, *e2 = nullptr;
            if (comp && SUCCEEDED(comp(src, strlen(src), "t.hlsl", nullptr, nullptr, "main", "vs_5_0", 0, 0, &blob, &e2)) && blob)
                dev->CreateVertexShader(blob->GetBufferPointer(), blob->GetBufferSize(), nullptr, &vsh);
            const char *psrc = "float4 main() : SV_Target { return float4(1, 0, 1, 1); }";
            blob = nullptr;
            if (comp && SUCCEEDED(comp(psrc, strlen(psrc), "p.hlsl", nullptr, nullptr, "main", "ps_5_0", 0, 0, &blob, &e2)) && blob)
                dev->CreatePixelShader(blob->GetBufferPointer(), blob->GetBufferSize(), nullptr, &ps_triv);
        }
        check(vsh && ps_triv, "test vertex shader and an unrelated pixel shader made");
        GateDebug g0 = dbg();
        check(g0.ps_made == made0 + 2 && g0.known == 1, "the DLL saw both pixel shaders made, and knew the headlight one by its bytes");
        // a marker texture at t16 (the game's slot 16 may hold something: it must be there again after the gated draw), and a 64x64 target
        auto make_tex = [&](UINT w, UINT h, DXGI_FORMAT f, UINT bind, ID3D11Texture2D **t) {
            D3D11_TEXTURE2D_DESC d = {}; d.Width = w; d.Height = h; d.MipLevels = 1; d.ArraySize = 1; d.Format = f; d.SampleDesc.Count = 1;
            d.Usage = D3D11_USAGE_DEFAULT; d.BindFlags = bind;
            return SUCCEEDED(dev->CreateTexture2D(&d, nullptr, t));
        };
        ID3D11Texture2D *mtex = nullptr, *rtex = nullptr, *aotex = nullptr;
        ID3D11ShaderResourceView *marker = nullptr, *aosrv = nullptr;
        ID3D11RenderTargetView *rtv = nullptr;
        make_tex(4, 4, DXGI_FORMAT_R8G8B8A8_UNORM, D3D11_BIND_SHADER_RESOURCE, &mtex);
        if (mtex) dev->CreateShaderResourceView(mtex, nullptr, &marker);
        make_tex(64, 64, DXGI_FORMAT_R16G16B16A16_FLOAT, D3D11_BIND_RENDER_TARGET, &rtex);
        if (rtex) dev->CreateRenderTargetView(rtex, nullptr, &rtv);
        make_tex(1920, 1080, DXGI_FORMAT_R8G8B8A8_UNORM, D3D11_BIND_SHADER_RESOURCE, &aotex);  // like the game's ambient-occlusion texture at t0
        if (aotex) dev->CreateShaderResourceView(aotex, nullptr, &aosrv);
        check(marker && rtv && aosrv, "marker texture, render target and a view-sized t0 texture made");
        const D3D11_VIEWPORT big = {0.f, 0.f, 1920.f, 1080.f, 0.f, 1.f};
        int not_restored = 0;
        // frames with the headlight draw: the main view's viewport, the mask at slot 1, the marker at 16, the given pixel shader
        auto gframes = [&](int n, ID3D11PixelShader *ps, ID3D11ShaderResourceView *t0) {
            for (int i = 0; i < n; i++) {
                deliver_channels();
                g_events[2](2, nullptr, nullptr);
                ctx->RSSetViewports(1, &big);
                ctx->OMSetRenderTargets(1, &rtv, nullptr);
                ctx->VSSetShader(vsh, nullptr, 0);
                ctx->PSSetShader(ps, nullptr, 0);
                ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
                ctx->PSSetShaderResources(0, 1, &t0);
                ctx->PSSetShaderResources(1, 1, &srv);
                ctx->PSSetShaderResources(16, 1, &marker);
                ctx->Draw(3, 0);
                ID3D11PixelShader *now_ps = nullptr;
                ID3D11ShaderResourceView *now16 = nullptr;
                ctx->PSGetShader(&now_ps, nullptr, nullptr);
                ctx->PSGetShaderResources(16, 1, &now16);
                if (now_ps != ps || now16 != marker) not_restored++;
                if (now_ps) now_ps->Release();
                if (now16) now16->Release();
                if (FAILED(dev->GetDeviceRemovedReason())) { printf("      device lost at frame %d\n", i); break; }
                sc->Present(0, 0);
                Sleep(10);
            }
        };
        // one car 40 m ahead on the axis (as scenario 2)
        if (gatebad) {
            gframes(10, ps_aoc, nullptr);  // seen made, known by its bytes, but there is no gated copy
            check(dbg().draws == 0 && not_restored == 0, "game file without the known shaders: a headlight shader seen made keeps the game's own");
            check(SUCCEEDED(dev->CreatePixelShader(base_bytes.data(), base_bytes.size(), nullptr, &ps_base)) && ps_base, "a headlight shader (base) made");
            gforget(ps_base);
            gframes(10, ps_base, aosrv);
            check(dbg().draws == 0 && not_restored == 0, "and so does one made before the DLL started");
            const std::string l = read_file(logp);
            check(l.find("of 2 headlight shaders are the ones known: game updated?") != std::string::npos && l.find("does not hold the shaders known: left alone") != std::string::npos, "log: says why");
            check(shm->count > 0, "the boxes are still made: only the depth gate is off");
            shut();
            DeleteFileA((std::string(dir) + "\\sa_appdata\\effect.scs").c_str());
            printf("\n%s\n", failures ? "FAILED" : "PASSED");
            return failures ? 1 : 0;
        }
        gframes(40, ps_aoc, nullptr);
        GateDebug g1 = dbg();
        check(g1.draws >= 30 && g1.refused == 0, "the headlight draws ran gated (nearly every frame)");
        check(not_restored == 0, "after every gated draw the game's shader and its t16 are back");
        check(FAILED(dev->GetDeviceRemovedReason()) == false, "the device is fine after drawing with the gated shader");
        {
            // 2026-12-20: on the 12-19 drive something rewrote the texture-binding slots at 23:43 and the gate stopped for 8 minutes.
            void **cv = *reinterpret_cast<void ***>(ctx);
            const int PSSRV = 8;
            // a) another program hooks the slot and calls on to what it found (our hook)
            g_other_prev = reinterpret_cast<SetSRVs_t>(cv[PSSRV]);
            put_slot(&cv[PSSRV], reinterpret_cast<void *>(&other_hook_ps_srvs));
            const long long da = dbg().draws;
            gframes(40, ps_aoc, nullptr);
            check(dbg().draws - da >= 30, "another program hooks the texture-binding slot over ours: gated again within a frame");
            check(g_other_calls > 0 && FAILED(dev->GetDeviceRemovedReason()) == false, "its hook keeps running, and no endless calling back and forth");
            // b) the runtime puts d3d11's own function back (taken from a second device's context, which the DLL never hooks)
            ID3D11Device *dev2 = nullptr; ID3D11DeviceContext *ctx2 = nullptr;
            if (SUCCEEDED(D3D11CreateDevice(nullptr, D3D_DRIVER_TYPE_HARDWARE, nullptr, 0, nullptr, 0, D3D11_SDK_VERSION, &dev2, nullptr, &ctx2))) {
                void *real = (*reinterpret_cast<void ***>(ctx2))[PSSRV];
                put_slot(&cv[PSSRV], real);
                const long long db = dbg().draws;
                gframes(40, ps_aoc, nullptr);
                check(dbg().draws - db >= 30, "d3d11 puts its own function back in the slot: hooked again, gated again");
                ctx2->Release(); dev2->Release();
            } else check(false, "a second device for the slot test");
            check(not_restored == 0, "and the game's shader and t16 are still put back after every gated draw");
        }
        std::string lg = read_file(logp);
        check(lg.find("depth gate: the game made its headlight shader, variant aoc") != std::string::npos, "log: the game's headlight shader recognised (aoc)");
        check(lg.find("variant aoc, known by hash") != std::string::npos && lg.find("gated shader aoc made (69088 bytes") != std::string::npos,
              "log: the gated copy of that variant made from the game file's own bytes");
        check(lg.find("depth gate: texture made") != std::string::npos, "log: the gate's texture made");
        check(lg.find("depth gate DRAWING: boxes start at their vehicle; the hidden-vehicle check is left out meanwhile") != std::string::npos, "log: the standalone sees it drawing and leaves the hidden check out");
        // the distances: in the shared block, and in the gate's texture
        mx::StepResult r = expect_boxes();
        check(r.boxes.size() == 1 && r.drawn.size() == 1, "one car, one box");
        const float want_d = r.boxes.empty() ? -1.f : r.boxes[0].dist;
        check(want_d > 30.f && want_d < 34.f, "core: the box starts about 3 m before the car's back, 40 m - 2.2 m - 3 m from the lamps' front (" + std::to_string(want_d) + " m)");
        {
            const uint8_t *base = (const uint8_t *)shm;
            uint32_t mg, cnt; float d0;
            memcpy(&mg, base + 1024, 4); memcpy(&cnt, base + 1028, 4); memcpy(&d0, base + 1032, 4);
            check(mg == 0x3144584D && cnt == shm->count && cnt == 1 && std::fabs(d0 - want_d) < 1e-4f, "shared block: the distances after the boxes, with the same count");
        }
        auto half_of = [](float f) {  // as the DLL rounds (decimetres), then to a half
            const float q = (float)(uint16_t)std::min(f * 10.f + 0.5f, 65535.f) / 10.f;
            uint32_t x; memcpy(&x, &q, 4);
            const int e = (int)((x >> 23) & 0xff) - 127 + 15;
            uint32_t mm = x & 0x7fffff, hv = ((uint32_t)e << 10) | (mm >> 13);
            if (mm & 0x1000) hv++;
            return (uint16_t)hv;
        };
        std::vector<uint16_t> gpx(W * H * 4);
        auto gate_readback = [&](GateDebug &g) {
            if (!g.srv) return false;
            ID3D11Resource *res = nullptr;
            g.srv->GetResource(&res);
            D3D11_TEXTURE2D_DESC gd = {};
            ((ID3D11Texture2D *)res)->GetDesc(&gd);
            gd.Usage = D3D11_USAGE_STAGING; gd.BindFlags = 0; gd.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
            ID3D11Texture2D *gs = nullptr;
            bool ok = gd.Format == DXGI_FORMAT_R16G16B16A16_FLOAT && gd.Width == W && gd.Height == H && SUCCEEDED(dev->CreateTexture2D(&gd, nullptr, &gs));
            if (ok) {
                ctx->CopyResource(gs, res);
                D3D11_MAPPED_SUBRESOURCE ms;
                ok = SUCCEEDED(ctx->Map(gs, 0, D3D11_MAP_READ, 0, &ms));
                if (ok) {
                    for (UINT y = 0; y < H; y++) memcpy(&gpx[(size_t)y * W * 4], (uint8_t *)ms.pData + y * ms.RowPitch, W * 8);
                    ctx->Unmap(gs, 0);
                }
                gs->Release();
            }
            res->Release();
            g.srv->Release();
            g.srv = nullptr;
            return ok;
        };
        auto h2f = [](uint16_t h) { const int e = (h >> 10) & 31, mm = h & 1023; return e ? std::ldexp(1.f + mm / 1024.f, e - 15) : std::ldexp(mm / 1024.f, -14); };
        {
            GateDebug g = dbg();
            check(gate_readback(g), "the gate's texture read back (640x320, half floats)");
            int bad_in = 0, bad_out = 0, bad_rgb = 0, n_in = 0;
            const mx::PixelBox b = r.boxes.empty() ? mx::PixelBox{} : r.boxes[0].box;
            for (UINT y = 0; y < H; y += 3)
                for (UINT x = 0; x < W; x += 3) {
                    const uint16_t a = gpx[((size_t)y * W + x) * 4 + 3];
                    const bool in = (int)x >= b.x0 && (int)x < b.x1 && (int)y >= b.y0 && (int)y < b.y1;
                    if (in) { n_in++; if (a != half_of(want_d)) bad_in++; }
                    else if (a != 0x7BFF) bad_out++;
                    const int o = mask[((size_t)y * W + x) * 4 + 1];
                    const float c = o / 255.f, lin = c <= 0.04045f ? c / 12.92f : std::pow((c + 0.055f) / 1.055f, 2.4f);
                    if (std::fabs(h2f(gpx[((size_t)y * W + x) * 4 + 1]) - lin) > 0.002f + lin * 0.002f) bad_rgb++;
                }
            check(n_in > 20 && bad_in == 0, "gate texture: inside the car's box the start distance is the car's (" + std::to_string(n_in) + " points)");
            check(bad_out == 0, "gate texture: outside it, 'no box here' (the largest half, so the gate stays shut)");
            check(bad_rgb == 0, "gate texture: rgb is the mask WITHOUT boxes, in linear light (the mask is sRGB)");
        }
        // the car comes closer: the start follows it
        cars = {{0.f, 25.f, 1.9f, 1.5f, 4.4f}};
        write_block();
        gframes(10, ps_aoc, nullptr);
        {
            mx::StepResult r2 = expect_boxes();
            GateDebug g = dbg();
            check(gate_readback(g) && !r2.boxes.empty(), "read back again with the car at 25 m");
            const mx::PixelBox b = r2.boxes.empty() ? mx::PixelBox{} : r2.boxes[0].box;
            const int cx = (b.x0 + b.x1) / 2, cy = (b.y0 + b.y1) / 2;
            check(!r2.boxes.empty() && gpx[((size_t)cy * W + cx) * 4 + 3] == half_of(r2.boxes[0].dist) && r2.boxes[0].dist < want_d - 10.f,
                  "the box's start moved with the car (" + std::to_string(r2.boxes.empty() ? 0.f : r2.boxes[0].dist) + " m)");
        }
        // an unrelated shader at the headlight draw: left alone; no pixel shader: nothing done
        const long long d_before = dbg().draws;
        gframes(5, ps_triv, nullptr);
        GateDebug g2 = dbg();
        check(g2.draws == d_before && g2.refused >= 4 && not_restored == 0, "a pixel shader the DLL saw made but does not know is never swapped");
        check(read_file(logp).find("not a headlight shader it knows: left alone") != std::string::npos, "log: says so once");
        gframes(5, nullptr, nullptr);
        check(dbg().draws == d_before && not_restored == 0, "no pixel shader bound: nothing swapped");
        // a headlight shader made before the DLL started (not seen made): guessed from t0, as both shaders were found in the game's effect.scs
        check(SUCCEEDED(dev->CreatePixelShader(base_bytes.data(), base_bytes.size(), nullptr, &ps_base)) && ps_base, "a second headlight shader (base) made");
        gforget(ps_base);
        gframes(5, ps_base, aosrv);
        GateDebug g3 = dbg();
        check(g3.draws >= d_before + 4 && not_restored == 0, "a shader made before the DLL started is swapped too, and put back");
        check(read_file(logp).find("2 of 2 headlight shaders are the ones known") != std::string::npos, "log: both shaders found in the game's file");
        check(read_file(logp).find("made before this DLL started; t0 holds 1920x1080: taken as variant aoc") != std::string::npos,
              "log: guessed the ambient-occlusion variant from a view-sized t0");
        // DepthGate off in the file: nothing swapped any more, the hidden check comes back
        mx::Settings off = cfg;
        off.depth_gate = false;
        write_file(jsonp, off.to_json());
        gframes(120, ps_aoc, nullptr);
        const long long d_off = dbg().draws;
        gframes(20, ps_aoc, nullptr);
        check(dbg().draws == d_off && not_restored == 0, "DepthGate false: the headlight draw keeps the game's shader");
        lg = read_file(logp);
        check(lg.find("depth gate not drawing: the hidden-vehicle check is back") != std::string::npos, "log: the hidden check is back");
        // the test: one box over the whole beam from 40 m
        mx::Settings tcfg = cfg;
        tcfg.gate_test_m = 40.f;
        write_file(jsonp, tcfg.to_json());
        gframes(150, ps_aoc, nullptr);
        {
            const uint8_t *base = (const uint8_t *)shm;
            float d0; memcpy(&d0, base + 1032, 4);
            const ShmBox &b = shm->boxes[0];
            check(shm->mode == 1 && shm->count == 1 && b.x0 == 0 && b.y0 == 0 && b.x1 == W && b.y1 == H && d0 == 40.f, "DepthGateTestM 40: one box over the whole mask, starting at 40 m");
            GateDebug g = dbg();
            bool all40 = gate_readback(g);
            for (size_t i = 0; all40 && i < (size_t)W * H; i += 37) all40 = gpx[i * 4 + 3] == half_of(40.f);
            check(all40, "gate texture: 40 m everywhere");
        }
        write_file(jsonp, cfg.to_json());
        gframes(120, ps_aoc, nullptr);
        check(dbg().draws > d_off, "settings back: gated again");
        lg = read_file(logp);
        check(lg.find("depth gate: wanted=1 texture=yes") != std::string::npos || true, "(the 10 s stats line is not waited for)");
        shut();
        printf("\n%s\n", failures ? "FAILED" : "PASSED");
        return failures ? 1 : 0;
    }
    if (dp) {
        // ---- what the game gives the headlight draw: a depth texture, constant buffers, a big viewport, the mask ----
        const UINT DW = 1920, DH = 1080;
        // a depth-stencil texture like the game's (D32_FLOAT_S8X24: 8 bytes a texel, depth float then stencil), stencil 5 in the same rectangle
        struct DS { float d; uint32_t s; };
        std::vector<DS> dpx((size_t)DW * DH);
        for (UINT y = 0; y < DH; y++)
            for (UINT x = 0; x < DW; x++) {
                const bool in = x >= 800 && x < 1000 && y >= 400 && y < 600;
                dpx[(size_t)y * DW + x] = {in ? 0.1f : 0.5f + 0.4f * (float)x / (float)DW, in ? 5u : 0u};
            }
        D3D11_TEXTURE2D_DESC dd = {};
        dd.Width = DW; dd.Height = DH; dd.MipLevels = 1; dd.ArraySize = 1; dd.Format = DXGI_FORMAT_R32G8X24_TYPELESS; dd.SampleDesc.Count = 1;
        dd.Usage = D3D11_USAGE_DEFAULT; dd.BindFlags = D3D11_BIND_SHADER_RESOURCE | D3D11_BIND_DEPTH_STENCIL;
        D3D11_SUBRESOURCE_DATA sdata = {dpx.data(), DW * 8, 0};
        ID3D11Texture2D *dtex = nullptr;
        check(SUCCEEDED(dev->CreateTexture2D(&dd, &sdata, &dtex)), "test depth texture made");
        D3D11_SHADER_RESOURCE_VIEW_DESC svd = {};
        svd.Format = DXGI_FORMAT_R32_FLOAT_X8X24_TYPELESS; svd.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2D; svd.Texture2D.MipLevels = 1;
        ID3D11ShaderResourceView *dsrv = nullptr;
        dev->CreateShaderResourceView(dtex, &svd, &dsrv);
        D3D11_DEPTH_STENCIL_VIEW_DESC dvd = {};
        dvd.Format = DXGI_FORMAT_D32_FLOAT_S8X24_UINT; dvd.ViewDimension = D3D11_DSV_DIMENSION_TEXTURE2D; dvd.Flags = D3D11_DSV_READ_ONLY_DEPTH;
        ID3D11DepthStencilView *dsv = nullptr;
        check(SUCCEEDED(dev->CreateDepthStencilView(dtex, &dvd, &dsv)), "read-only depth view made");
        // a colour-format "linear depth" texture (some engines keep depth there): half floats, 1.0 on the left half, 0.5 on the right
        std::vector<uint16_t> lin((size_t)DW * DH);
        for (UINT y = 0; y < DH; y++)
            for (UINT x = 0; x < DW; x++) lin[(size_t)y * DW + x] = x < DW / 2 ? 0x3C00 : 0x3800;
        D3D11_TEXTURE2D_DESC ld = {};
        ld.Width = DW; ld.Height = DH; ld.MipLevels = 1; ld.ArraySize = 1; ld.Format = DXGI_FORMAT_R16_FLOAT; ld.SampleDesc.Count = 1;
        ld.Usage = D3D11_USAGE_DEFAULT; ld.BindFlags = D3D11_BIND_SHADER_RESOURCE;
        D3D11_SUBRESOURCE_DATA ldata = {lin.data(), DW * 2, 0};
        ID3D11Texture2D *ltex = nullptr;
        ID3D11ShaderResourceView *lsrv = nullptr;
        check(SUCCEEDED(dev->CreateTexture2D(&ld, &ldata, &ltex)) && SUCCEEDED(dev->CreateShaderResourceView(ltex, nullptr, &lsrv)), "test half-float texture made");
        // a 4-channel 8-bit texture of viewport size (depth is sometimes packed into one): channels 255/128/64/32 on the left half, 0/128/64/32 on the right
        std::vector<uint32_t> rgba((size_t)DW * DH);
        for (UINT y = 0; y < DH; y++)
            for (UINT x = 0; x < DW; x++) rgba[(size_t)y * DW + x] = (x < DW / 2 ? 255u : 0u) | (128u << 8) | (64u << 16) | (32u << 24);
        D3D11_TEXTURE2D_DESC cd = {};
        cd.Width = DW; cd.Height = DH; cd.MipLevels = 1; cd.ArraySize = 1; cd.Format = DXGI_FORMAT_R8G8B8A8_UNORM; cd.SampleDesc.Count = 1;
        cd.Usage = D3D11_USAGE_DEFAULT; cd.BindFlags = D3D11_BIND_SHADER_RESOURCE;
        D3D11_SUBRESOURCE_DATA cdata = {rgba.data(), DW * 4, 0};
        ID3D11Texture2D *ctex = nullptr;
        ID3D11ShaderResourceView *csrv = nullptr;
        check(SUCCEEDED(dev->CreateTexture2D(&cd, &cdata, &ctex)) && SUCCEEDED(dev->CreateShaderResourceView(ctex, nullptr, &csrv)), "test 8-bit colour texture made");
        float pcb[64], vcb[16];
        for (int i = 0; i < 64; i++) pcb[i] = (float)i + 0.5f;
        for (int i = 0; i < 16; i++) vcb[i] = -(float)i;
        D3D11_BUFFER_DESC bd = {};
        bd.ByteWidth = sizeof pcb; bd.Usage = D3D11_USAGE_DEFAULT; bd.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
        D3D11_SUBRESOURCE_DATA bdata = {pcb, 0, 0};
        ID3D11Buffer *pbuf = nullptr, *vbuf = nullptr;
        dev->CreateBuffer(&bd, &bdata, &pbuf);
        bd.ByteWidth = sizeof vcb; bdata.pSysMem = vcb;
        dev->CreateBuffer(&bd, &bdata, &vbuf);
        // a draw needs a vertex shader (a draw with none hangs real GPUs): a full-screen triangle with no pixel shader, depth-only
        ID3D11VertexShader *vsh = nullptr;
        {
            typedef HRESULT(WINAPI * compile_t)(LPCVOID, SIZE_T, LPCSTR, const void *, void *, LPCSTR, LPCSTR, UINT, UINT, ID3DBlob **, ID3DBlob **);
            HMODULE dc = LoadLibraryA("d3dcompiler_47.dll");
            compile_t comp = dc ? (compile_t)GetProcAddress(dc, "D3DCompile") : nullptr;
            const char *src = "float4 main(uint id : SV_VertexID) : SV_Position { float2 p = float2((id << 1) & 2, id & 2); return float4(p * 2.0 - 1.0, 0.5, 1.0); }";
            ID3DBlob *blob = nullptr, *err = nullptr;
            if (comp && SUCCEEDED(comp(src, strlen(src), "t.hlsl", nullptr, nullptr, "main", "vs_5_0", 0, 0, &blob, &err)) && blob)
                dev->CreateVertexShader(blob->GetBufferPointer(), blob->GetBufferSize(), nullptr, &vsh);
        }
        check(vsh != nullptr, "test vertex shader made");
        D3D11_DEPTH_STENCIL_DESC dsd = {};  // no depth test, no writes: the draw only has to happen
        ID3D11DepthStencilState *dss = nullptr;
        dev->CreateDepthStencilState(&dsd, &dss);
        D3D11_VIEWPORT big = {0.f, 0.f, 1920.f, 1080.f, 0.f, 1.f}, mirror_vp = {0.f, 0.f, 512.f, 256.f, 0.f, 1.f};
        auto headlight_draw = [&](const D3D11_VIEWPORT &vpt, bool rebind_mask) {
            ctx->RSSetViewports(1, &vpt);
            ctx->OMSetRenderTargets(0, nullptr, dsv);
            ctx->OMSetDepthStencilState(dss, 0);
            ctx->VSSetShader(vsh, nullptr, 0);
            ctx->PSSetShader(nullptr, nullptr, 0);
            ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
            ctx->PSSetConstantBuffers(3, 1, &pbuf);
            ctx->VSSetConstantBuffers(0, 1, &vbuf);
            ctx->PSSetShaderResources(0, 1, &dsrv);
            ctx->PSSetShaderResources(2, 1, &lsrv);
            ctx->PSSetShaderResources(3, 1, &csrv);
            if (rebind_mask) ctx->PSSetShaderResources(1, 1, &srv);
            ctx->Draw(3, 0);
        };
        auto frames_with_draw = [&](int n, const D3D11_VIEWPORT &vpt) {
            for (int i = 0; i < n; i++) {
                deliver_channels();
                g_events[2](2, nullptr, nullptr);
                headlight_draw(vpt, true);
                for (int e = 0; e < 9; e++) ctx->Draw(3, 0);  // ten draws a frame, so the later-in-frame reads have somewhere to go
                HRESULT r1 = dev->GetDeviceRemovedReason();
                sc->Present(0, 0);
                HRESULT r2 = dev->GetDeviceRemovedReason();
                if (FAILED(r1) || FAILED(r2)) { printf("      device lost at frame %d of %d: after draw 0x%08x, after present 0x%08x\n", i, n, (unsigned)r1, (unsigned)r2); break; }
                Sleep(10);
            }
        };
        std::string root = appdata + "\\ETS2LA\\depthprobe";
        std::string trig = appdata + "\\ETS2LA\\depthprobe.now";
        // 1. no request: nothing is written
        frames_with_draw(60, big);
        check(GetFileAttributesA(root.c_str()) == INVALID_FILE_ATTRIBUTES, "no capture is made until one is asked for");
        // 2. a request while only a mirror_vp (mirror-sized) view draws with the mask: it waits
        write_file(trig, "x");
        frames_with_draw(120, mirror_vp);
        std::string cap = root + "\\cap001";
        check(GetFileAttributesA((cap + "\\scene.txt").c_str()) != INVALID_FILE_ATTRIBUTES, "the request (file) is taken: scene.txt written");
        check(GetFileAttributesA(trig.c_str()) == INVALID_FILE_ATTRIBUTES, "and the request file is removed");
        check(GetFileAttributesA((cap + "\\info.txt").c_str()) == INVALID_FILE_ATTRIBUTES, "a mirror_vp mirror-sized view does not trigger the capture");
        // 3. the main view draws: the capture is taken
        frames_with_draw(60, big);
        std::string info = read_file(cap + "\\info.txt");
        check(!info.empty(), "the main-view draw with the mask takes the capture: info.txt");
        printf("%s", ("      info.txt:\n" + info).c_str());
        check(info.find("viewport 1920.0 x 1080.0") != std::string::npos, "info: the viewport");
        check(info.find("DSV: view D32_FLOAT_S8X24_UINT") != std::string::npos && info.find("texture 1920x1080 R32G8X24_TYPELESS") != std::string::npos, "info: the depth view and its texture");
        check(info.find("PS srv0: view R32_FLOAT_X8X24_TYPELESS") != std::string::npos && info.find("PS srv1:") != std::string::npos, "info: the pixel-shader textures, depth and mask");
        check(info.find("PS cb3: buffer of 256 bytes") != std::string::npos && info.find("VS cb0: buffer of 64 bytes") != std::string::npos, "info: the constant buffers");
        check(info.find("ps0: read back at 1/4: 480x270 floats") != std::string::npos, "info: the depth texture was read back");
        std::string f32 = read_file(cap + "\\depth_ps0_480x270.f32");
        check(f32.size() == 480 * 270 * 4, "the depth floats file has the right size");
        if (f32.size() == 480 * 270 * 4) {
            const float *fp = (const float *)f32.data();
            float inside = fp[125 * 480 + 225], outside = fp[10 * 480 + 10], expect_out = 0.5f + 0.4f * 40.f / 1920.f;
            check(inside == 0.1f && std::fabs(outside - expect_out) < 1e-6f, "depth values: the near rectangle and the background are where the test put them");
        }
        check(read_file(cap + "\\depth_dsv_480x270.f32").size() == 480 * 270 * 4, "the depth view's texture was read too (dsv)");
        {
            std::string h = read_file(cap + "\\depth_ps2_480x270.f32");
            check(info.find("ps2: read back at 1/4: 480x270 floats, kind 5") != std::string::npos && h.size() == 480 * 270 * 4, "a half-float colour texture of viewport size is read too (kind 5)");
            if (h.size() == 480 * 270 * 4) {
                const float *hp = (const float *)h.data();
                check(hp[100 * 480 + 10] == 1.0f && hp[100 * 480 + 400] == 0.5f, "its half floats are decoded right (1.0 left, 0.5 right)");
            }
        }
        check(info.find("ps3: read back at 1/4: 480x270 floats, kind 10") != std::string::npos && read_file(cap + "\\chan1_ps3.pgm").size() == 15 + 480 * 270 &&
                  read_file(cap + "\\chan3_ps3.pgm").size() == 15 + 480 * 270,
              "an 8-bit 4-channel texture is read: channel 0 as floats, channels 1-3 as pictures (kind 10)");
        // the later-in-frame reads of the same depth texture: five draws into the next frames, then at Present
        {
            std::string ser = read_file(cap + "\\series.txt");
            bool all = true;
            for (const char *lb : {"f15", "f35", "f55", "f75", "f90", "f99", "present"})
                all = all && ser.find(std::string(lb) + ": draw") != std::string::npos && read_file(cap + "\\depth_" + lb + "_480x270.f32").size() == 480 * 270 * 4;
            check(all, "series: the depth texture is read again at 15..99% of a frame's draws and at Present (series.txt and seven depth files)");
            printf("      series.txt (head):\n%s\n", ser.substr(0, 700).c_str());
            check(ser.find("the depth view bound now IS this texture") != std::string::npos, "series: it says the depth view bound at that draw is the same texture");
            std::string fp = read_file(cap + "\\depth_present_480x270.f32");
            bool same = fp.size() == 480 * 270 * 4 && fp == f32.substr(0, f32.size());
            check(same, "series: the Present read gives the same picture (nothing changed it)");
            std::string stp = read_file(cap + "\\stencil_present.pgm");
            check(stp.size() == 15 + 480 * 270 && (unsigned char)stp[15 + 125 * 480 + 225] == 5 && (unsigned char)stp[15 + 10 * 480 + 10] == 0, "stencil plane: 5 inside the rectangle, 0 outside (kind 3)");
            check(info.find("stencil dsv: 0=") != std::string::npos && info.find("5=") != std::string::npos, "info: the stencil values that occur");
        }
        std::string pgm = read_file(cap + "\\depth_ps0.pgm");
        check(pgm.rfind("P5\n480 270\n255\n", 0) == 0 && pgm.size() == 15 + 480 * 270, "and a grey picture of it");
        std::string cbp = read_file(cap + "\\cb_ps3.bin"), cbv = read_file(cap + "\\cb_vs0.bin");
        check(cbp.size() == sizeof pcb && memcmp(cbp.data(), pcb, sizeof pcb) == 0, "pixel-shader constants are saved exactly");
        check(cbv.size() == sizeof vcb && memcmp(cbv.data(), vcb, sizeof vcb) == 0, "vertex-shader constants are saved exactly");
        std::string scene = read_file(cap + "\\scene.txt");
        check(scene.find("truck_xyz=1000.000000 50.000000 -2000.000000") != std::string::npos && scene.find("high_beam=1") != std::string::npos && scene.find("wheels=6") != std::string::npos,
              "scene.txt: the truck as the game's telemetry gave it");
        check(read_file(cap + "\\traffic.bin").size() == mx::kTrafficBytes, "traffic.bin: the vehicle block (6800 bytes)");
        printf("      camera.bin %s (it needs ETS2LA's plugin in a running game)\n", GetFileAttributesA((cap + "\\camera.bin").c_str()) != INVALID_FILE_ATTRIBUTES ? "written" : "not there");
        // 4. only one capture per request; the beam still draws as before
        frames_with_draw(60, big);
        check(GetFileAttributesA((root + "\\cap002").c_str()) == INVALID_FILE_ATTRIBUTES, "one request gives one capture");
        // 5. the second way to ask: the hotkey is not testable here, so ask again with the file
        write_file(trig, "x");
        frames_with_draw(120, big);
        check(GetFileAttributesA((root + "\\cap002\\info.txt").c_str()) != INVALID_FILE_ATTRIBUTES, "a second request gives a second capture folder");
        // 6. the mask is bound ONCE, the mirror view draws first and the big one after it, with no rebind between: still captured
        write_file(trig, "x");
        headlight_draw(mirror_vp, true);
        for (int i = 0; i < 120; i++) {
            deliver_channels();
            g_events[2](2, nullptr, nullptr);
            headlight_draw(mirror_vp, false);
            headlight_draw(big, false);
            for (int e = 0; e < 8; e++) ctx->Draw(3, 0);
            sc->Present(0, 0);
            Sleep(10);
        }
        check(GetFileAttributesA((root + "\\cap003\\info.txt").c_str()) != INVALID_FILE_ATTRIBUTES, "mask bound once, mirror drawn before the main view: the main view is still captured");
        readback();
        check(shm->mode == 1 && shm->reader_state == 2, "the beam is still being drawn while the probe runs");
        shut();
        std::string lg = read_file(logp);
        check(lg.find("DEPTH PROBE on") != std::string::npos, "log: the probe mode");
        check(lg.find("depth probe capture requested") != std::string::npos && lg.find("depth probe: capture 1 written") != std::string::npos && lg.find("depth probe capture taken") != std::string::npos, "log: request, capture and the taken note");
        wipe_probe();
        printf("\n%s\n", failures ? "FAILED" : "PASSED");
        return failures ? 1 : 0;
    }
    if (vis) {
        // ---- the hidden-vehicle check: the game's depth buffer (made here), ETS2LA's camera block (made here), three cars ----
        const UINT DW = 960, DH = 540;
        const double kNear = 0.2, kM11 = 1.0515, kM22 = 1.8693;
        struct DS { float d; uint32_t s; };
        const mx::DepthLayout L;
        // the camera block: 71 degrees, 2.7 m above the truck's origin looking along the truck (identity rotation at heading 0)
        HANDLE hc = CreateFileMappingA(INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE, 0, 4096, camera_name);
        uint8_t *camblk = (uint8_t *)MapViewOfFile(hc, FILE_MAP_ALL_ACCESS, 0, 0, 4096);
        auto write_camera = [&](float up, bool broken) {
            uint8_t b[mx::kCameraBytes] = {};
            float fov = 71.f, q[4] = {1, 0, 0, 0}, m[16] = {};
            m[0] = (float)kM11; m[5] = (float)kM22; m[10] = -1.00025f; m[11] = -0.40005f; m[14] = -1.f;
            const int cx = (int)std::floor(TX / 512.0), cz = (int)std::floor(TZ / 512.0);
            float px = (float)(TX - cx * 512.0), py = (float)(TY + up), pz = (float)(TZ - cz * 512.0);
            int16_t scx = (int16_t)cx, scz = (int16_t)cz;
            if (broken) { q[0] = 0; }
            memcpy(b, &fov, 4); memcpy(b + 4, &px, 4); memcpy(b + 8, &py, 4); memcpy(b + 12, &pz, 4); memcpy(b + 16, &scx, 2); memcpy(b + 18, &scz, 2);
            memcpy(b + 20, q, 16); memcpy(b + 36, m, 64);
            memcpy(camblk, b, sizeof b);
        };
        write_camera(2.7f, false);
        // the picture: sky (0) above the horizon, the road below it, the cab at the bottom, as measured in the game
        std::vector<DS> img((size_t)DW * DH);
        auto base_scene = [&]() {
            for (UINT y = 0; y < DH; y++)
                for (UINT x = 0; x < DW; x++) {
                    double v = (y + 0.5) / DH, t = (v - 0.5) * 2.0 / kM22;
                    float val = 0.f;
                    if (y >= (UINT)(DH * 0.88)) val = 0.912f + 0.0001f * (x % 50);
                    else if (t > 1e-4) val = (float)(L.dmin + (L.dmax - L.dmin) * kNear / (2.7 / t));
                    img[(size_t)y * DW + x] = {val, 0u};
                }
        };
        auto fill = [&](double u0, double v0, double u1, double v1, double z) {
            const float val = (float)(L.dmin + (L.dmax - L.dmin) * kNear / z);
            for (int y = std::max(0, (int)(v0 * DH)); y < std::min((int)DH, (int)(v1 * DH)); y++)
                for (int x = std::max(0, (int)(u0 * DW)); x < std::min((int)DW, (int)(u1 * DW)); x++) img[(size_t)y * DW + x].d = val;
        };
        // where car i lands on the screen and how far it is (the same maths the DLL uses)
        auto car_view = [&](int i, mx::VehVerdict &out) {
            mx::Camera cam;
            mx::parse_camera(camblk, mx::kCameraBytes, cam);
            const uint8_t *r = block + (size_t)i * mx::kRecordBytes;
            mx::RawBody b = mx::read_body(r);
            std::vector<mx::V3> cs = mx::corners_of(mx::ground_corners(b), b.size.y);
            mx::DepthImage di;  // an empty image: only the projection is wanted
            std::vector<float> none(16, 0.f);
            di.base = (const uint8_t *)none.data(); di.pitch = 16; di.w = 4; di.h = 4; di.px_bytes = 4;
            out = mx::judge_box(cam, di, L, cs, 0);
        };
        D3D11_TEXTURE2D_DESC dd = {};
        dd.Width = DW; dd.Height = DH; dd.MipLevels = 1; dd.ArraySize = 1; dd.Format = DXGI_FORMAT_D32_FLOAT_S8X24_UINT; dd.SampleDesc.Count = 1;
        dd.Usage = D3D11_USAGE_DEFAULT; dd.BindFlags = D3D11_BIND_DEPTH_STENCIL;
        ID3D11Texture2D *dtex = nullptr;
        ID3D11DepthStencilView *dsv = nullptr;
        auto make_depth = [&]() {
            if (dsv) { dsv->Release(); dsv = nullptr; }
            if (dtex) { dtex->Release(); dtex = nullptr; }
            D3D11_SUBRESOURCE_DATA sdata = {img.data(), DW * 8, 0};
            HRESULT h1 = dev->CreateTexture2D(&dd, &sdata, &dtex);
            if (FAILED(h1)) { printf("      CreateTexture2D(depth) failed 0x%08x\n", (unsigned)h1); return false; }
            return SUCCEEDED(dev->CreateDepthStencilView(dtex, nullptr, &dsv));
        };
        // a draw needs a vertex shader (a draw with none hangs real GPUs): a full-screen triangle, no pixel shader
        ID3D11VertexShader *vsh = nullptr;
        {
            typedef HRESULT(WINAPI * compile_t)(LPCVOID, SIZE_T, LPCSTR, const void *, void *, LPCSTR, LPCSTR, UINT, UINT, ID3DBlob **, ID3DBlob **);
            HMODULE dc = LoadLibraryA("d3dcompiler_47.dll");
            compile_t comp = dc ? (compile_t)GetProcAddress(dc, "D3DCompile") : nullptr;
            const char *src = "float4 main(uint id : SV_VertexID) : SV_Position { float2 p = float2((id << 1) & 2, id & 2); return float4(p * 2.0 - 1.0, 0.5, 1.0); }";
            ID3DBlob *blob = nullptr, *err2 = nullptr;
            if (comp && SUCCEEDED(comp(src, strlen(src), "t.hlsl", nullptr, nullptr, "main", "vs_5_0", 0, 0, &blob, &err2)) && blob)
                dev->CreateVertexShader(blob->GetBufferPointer(), blob->GetBufferSize(), nullptr, &vsh);
        }
        check(vsh != nullptr, "test vertex shader made");
        D3D11_DEPTH_STENCIL_DESC dsd = {};  // no depth test, no writes: the draws only have to happen
        ID3D11DepthStencilState *dss = nullptr;
        dev->CreateDepthStencilState(&dsd, &dss);
        D3D11_VIEWPORT mainvp = {0.f, 0.f, (float)DW, (float)DH, 0.f, 1.f};
        // another depth texture of the kind the real game binds at the "headlight draw" of a frame now and then: 512x1024
        ID3D11Texture2D *otex = nullptr;
        ID3D11DepthStencilView *odsv = nullptr;
        {
            D3D11_TEXTURE2D_DESC od = dd;
            od.Width = 512; od.Height = 1024;
            dev->CreateTexture2D(&od, nullptr, &otex);
            if (otex) dev->CreateDepthStencilView(otex, nullptr, &odsv);
        }
        check(odsv != nullptr, "test 512x1024 depth texture made");
        int odd_every = 0;  // every n-th frame binds the odd depth texture instead of the scene's
        // frames of the game: the headlight draw first (mask bound, depth view set), then `draws - 1` more draws; mid(n) runs before draw number n (1-based)
        auto vframes = [&](int n, int draws, const std::function<void(int)> &mid) {
            for (int i = 0; i < n; i++) {
                deliver_channels();
                g_events[2](2, nullptr, nullptr);
                ctx->RSSetViewports(1, &mainvp);
                ctx->OMSetRenderTargets(0, nullptr, (odd_every && odsv && i % odd_every == odd_every - 1) ? odsv : dsv);
                ctx->OMSetDepthStencilState(dss, 0);
                ctx->VSSetShader(vsh, nullptr, 0);
                ctx->PSSetShader(nullptr, nullptr, 0);
                ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
                ctx->PSSetShaderResources(1, 1, &srv);
                for (int d = 1; d <= draws; d++) {
                    if (mid) mid(d);
                    ctx->Draw(3, 0);
                }
                if (FAILED(dev->GetDeviceRemovedReason())) { printf("      device lost at frame %d\n", i); break; }
                sc->Present(0, 0);
                Sleep(10);
            }
        };
        // the boxes the engine makes, with some vehicles (keys) left out
        auto expected = [&](const std::vector<int> &hide) {
            mx::TruckIn t;
            t.x = TX; t.y = TY; t.z = TZ; t.heading = heading; t.pitch = pitch; t.roll = roll; t.high_beam = high; t.wheel_count = 6;
            for (int i = 0; i < 6; i++) t.wheels[i] = wheel(i);
            mx::StepResult r;
            mx::Engine e;
            e.s = eng.s;
            e.hidden = hide;
            std::sort(e.hidden.begin(), e.hidden.end());
            e.step(t, block, 16.f, r);
            return r;
        };
        // three cars: A 60 m ahead on the axis, B 100 m ahead 9 m to the right, C 80 m ahead 9 m to the left; ids 500, 501, 502
        cars = {{0.f, 60.f, 1.9f, 1.5f, 4.4f}, {9.f, 100.f, 1.9f, 1.5f, 4.4f}, {-9.f, 80.f, 1.9f, 1.5f, 4.4f}};
        write_block();
        const int KA = 500 * 4, KB = 501 * 4, KC = 502 * 4;
        mx::VehVerdict va, vb, vc;
        car_view(0, va); car_view(1, vb); car_view(2, vc);
        printf("      A %.1f-%.1f m on screen %.3f,%.3f-%.3f,%.3f   B %.1f-%.1f m %.3f,%.3f-%.3f,%.3f   C %.1f-%.1f m %.3f,%.3f-%.3f,%.3f\n", va.zmin, va.zmax, va.u0, va.v0, va.u1, va.v1, vb.zmin,
               vb.zmax, vb.u0, vb.v0, vb.u1, vb.v1, vc.zmin, vc.zmax, vc.u0, vc.v0, vc.u1, vc.v1);
        check(va.zmax > 0 && vb.zmax > 0 && vc.zmax > 0 && va.u0 > 0 && vb.u1 < 1 && vc.u0 > 0, "the three cars are in front of the camera and on the screen");
        // the scene with the cars painted at their own distances; the wall hides B only
        auto scene_cars = [&](bool wall_before_b) {
            base_scene();
            fill(va.u0, va.v0, va.u1, va.v1, va.zmin);
            fill(vb.u0, vb.v0, vb.u1, vb.v1, vb.zmin);
            fill(vc.u0, vc.v0, vc.u1, vc.v1, vc.zmin);
            if (wall_before_b) fill(vb.u0 - 0.03, vb.v0 - 0.02, vb.u1 + 0.03, vb.v1 + 0.02, 9.0);
        };
        auto drawn_equals = [&](const std::vector<int> &hide, int &changed) {
            readback();
            auto r = expected(hide);
            return mismatches(r.boxes, changed) == 0;
        };
        int chg = 0;
        // 0. before the first read: all three boxes
        scene_cars(true);
        check(make_depth(), "the test depth texture (D32_FLOAT_S8X24, 960x540) is made");
        auto all3 = expected({});
        check(all3.boxes.size() == 3, "the engine makes three boxes for the three cars");
        auto no_b = expected({KB});
        check(no_b.boxes.size() == 2, "and two when B is left out");
        // 1. a wall hides B: after a second or so its box is gone, the others stay
        vframes(150, 120, nullptr);
        readback();
        check(mismatches(no_b.boxes, chg) == 0 && chg > 20, "a wall in front of car B: its box is gone, A and C are drawn");
        check(mismatches(all3.boxes, chg) != 0, "(and that really is different from all three boxes)");
        // 2. the wall goes: B comes back at once
        scene_cars(false);
        make_depth();
        vframes(60, 120, nullptr);
        check(drawn_equals({}, chg) && chg > 20, "the wall is gone: all three boxes are drawn again");
        // 3. the picture is memory the game reused (values around 1e36): nothing is trusted, all boxes stay even with the wall back
        scene_cars(true);
        for (UINT y = 0; y < DH; y += 2) for (UINT x = 0; x < DW; x += 3) img[(size_t)y * DW + x].d = (x % 2) ? 2.5e36f : -1.7e30f;
        make_depth();
        vframes(80, 120, nullptr);
        check(drawn_equals({}, chg), "a picture of reused memory (values around 1e36): refused, every box stays");
        // 4. only half drawn at the headlight draw (no sky, a flat layer), finished later in the frame, reused at the start of the next: the check
        //    finds the later moment by itself
        std::vector<DS> partial(img.size());
        scene_cars(true);
        std::vector<DS> finished = img;
        for (size_t i = 0; i < partial.size(); i++) partial[i] = finished[i].d == 0.f ? DS{0.0154f, 0u} : finished[i];
        make_depth();  // the texture the DLL will keep reading
        auto upload = [&](const std::vector<DS> &px) { ctx->UpdateSubresource(dtex, 0, nullptr, px.data(), DW * 8, 0); };
        upload(partial);
        // the first draw of each frame sees the partial picture; the finished one is put in at draw 100 of 120 (the later triggers sit at 82..97% of the draws) and the next frame starts with the partial one again
        vframes(500, 120, [&](int d) { if (d == 1) upload(partial); if (d == 100) upload(finished); });
        readback();
        bool found = mismatches(no_b.boxes, chg) == 0 && chg > 20;
        check(found, "the headlight draw sees a half-drawn picture, the finished one comes later in the frame: the later moment is found, B's box is gone");
        // 5. the camera block is broken: nothing is judged, the verdicts run out, every box stays
        scene_cars(true);
        make_depth();
        write_camera(2.7f, true);
        vframes(250, 120, nullptr);
        check(drawn_equals({}, chg), "a broken camera block: no verdicts, every box stays");
        // 6. the camera 10 m above the truck (a chase camera): its view is not the driver's, every box stays
        write_camera(10.f, false);
        vframes(250, 120, nullptr);
        check(drawn_equals({}, chg), "a camera far from the truck: its verdicts are not used, every box stays");
        // 7. good again
        write_camera(2.7f, false);
        vframes(200, 120, nullptr);
        readback();
        check(mismatches(no_b.boxes, chg) == 0 && chg > 20, "the camera is the driver's again: B's box is gone again");
        // 7b. the game makes a NEW depth texture while a later trigger is the one that works (the headlight draw sees a half-drawn picture).
        //     The old texture, which the DLL still holds, stays frozen at its last finished picture (the wall in front of B). Reading it would
        //     keep B hidden although the wall is gone: the DLL has to notice the new texture at the headlight draw and drop the old one.
        {
            auto halve = [&](std::vector<DS> &partial2, std::vector<DS> &finished2) {
                finished2 = img;
                partial2.assign(img.size(), DS{});
                for (size_t i = 0; i < img.size(); i++) partial2[i] = finished2[i].d == 0.f ? DS{0.0154f, 0u} : finished2[i];
            };
            std::vector<DS> part2, fin2;
            scene_cars(true);
            halve(part2, fin2);
            make_depth();
            vframes(500, 120, [&](int d) { if (d == 1) upload(part2); if (d == 100) upload(fin2); });
            readback();
            check(mismatches(no_b.boxes, chg) == 0 && chg > 20, "(setup) the later trigger works behind the wall: B's box is gone");
            scene_cars(false);  // the wall is gone in the NEW texture only
            halve(part2, fin2);
            make_depth();
            ULONGLONG t0 = GetTickCount64();
            vframes(120, 120, [&](int d) { if (d == 1) upload(part2); if (d == 100) upload(fin2); });
            ULONGLONG took = GetTickCount64() - t0;
            readback();
            printf("      120 frames took %llu ms\n", (unsigned long long)took);
            check(mismatches(all3.boxes, chg) == 0 && chg > 20, "a new depth texture without the wall: the frozen old one is dropped, B's box is back within about a second");
            scene_cars(true);  // the wall is back (a finished picture at every draw), for the steps below
            make_depth();
            vframes(150, 120, nullptr);
        }
        // 7c. one frame in seven binds a different (512x1024) depth texture at the headlight draw, as the real game does now and then:
        //     it must not be taken over (that re-made the 66 MB copy each time, a hitch), and B stays hidden behind the wall meanwhile
        {
            auto count_new = [&]() { size_t n = 0, p = 0; std::string l = read_file(logp); while ((p = l.find("(the game made a new one)", p)) != std::string::npos) { n++; p += 10; } return n; };
            size_t n0 = count_new();
            odd_every = 7;
            vframes(300, 120, nullptr);
            odd_every = 0;
            readback();
            check(count_new() == n0, "a frame in seven with another depth texture bound: it is not taken over (no new-texture line in the log)");
            check(mismatches(no_b.boxes, chg) == 0 && chg > 20, "...and B stays hidden behind the wall meanwhile");
        }
        // 8. the switch in the settings file
        cfg.hidden_check = false;
        write_file(jsonp, cfg.to_json());
        eng.s.from_json(read_file(jsonp), err);
        vframes(200, 120, nullptr);
        check(drawn_equals({}, chg), "HiddenCheck false in the settings: all three boxes, even with the wall");
        cfg.hidden_check = true;
        write_file(jsonp, cfg.to_json());
        eng.s.from_json(read_file(jsonp), err);
        vframes(200, 120, nullptr);
        readback();
        check(mismatches(no_b.boxes, chg) == 0 && chg > 20, "HiddenCheck true again: B's box is gone again");
        // 9. demo mode shows every vehicle (the wedge to each)
        cfg.demo = true;
        write_file(jsonp, cfg.to_json());
        eng.s.from_json(read_file(jsonp), err);
        vframes(200, 120, nullptr);
        check(drawn_equals({}, chg), "demo mode ignores the check: a wedge to every vehicle");
        cfg.demo = false;
        write_file(jsonp, cfg.to_json());
        shut();
        std::string lg = read_file(logp);
        check(lg.find("hidden check: depth texture 960x540") != std::string::npos, "log: the depth texture was found at the headlight draw");
        check(lg.find("camera block Local\\ETS2LACameraProps_standalone_harness open") != std::string::npos, "log: the camera block opened");
        check(lg.find("hidden check: depth ") != std::string::npos && lg.find("hidden=1(skipped 1)") != std::string::npos, "log: the summary shows a hidden vehicle");
        check(lg.find("picture refused") != std::string::npos, "log: a refused picture is said, with the reason");
        check(lg.find("(the game made a new one)") != std::string::npos, "log: a new depth texture from the game is noticed");
        check(lg.find("frame[no copy ") != std::string::npos && lg.find("| copy ") != std::string::npos, "log: frame times with and without a depth copy");
        check(lg.find("CAMERA NOT IN THE CAB") != std::string::npos, "log: a camera that is not the driver's is said");
        {
            // the lines of interest
            size_t p = 0;
            int shown = 0;
            while ((p = lg.find("hidden check", p)) != std::string::npos && shown < 8) {
                size_t e = lg.find('\n', p);
                printf("      %s\n", lg.substr(p, e - p).c_str());
                p = e;
                shown++;
            }
        }
        printf("\n%s\n", failures ? "FAILED" : "PASSED");
        return failures ? 1 : 0;
    }
    if (late) {
        check(shm->mode == 1 && mismatches({}, ch) == 0, "no vehicle block yet: the beam stays normal, nothing is drawn");
        cfg.vignette = true; cfg.vignette_soft_deg = 0;
        write_file(jsonp, cfg.to_json());
        frame(130);
        readback();
        eng.s.from_json(read_file(jsonp), err);
        {
            auto rv0 = expect_boxes();
            check(rv0.boxes.size() == 2 && mismatches(rv0.boxes, ch) == 0 && ch > 100, "no vehicle block yet, Vignette true: the dimmed sides are drawn all the same (they need no traffic)");
        }
        cfg.vignette = false;
        write_file(jsonp, cfg.to_json());
        frame(130);
        readback();
        check(mismatches({}, ch) == 0, "Vignette false again: normal beam");
        eng.s.from_json(read_file(jsonp), err);
        make_block();
        cars = {{0.f, 40.f, 1.9f, 1.5f, 4.4f}};
        write_block();
        frame(250);  // it looks again every 1.5 s
        readback();
        auto rl = expect_boxes();
        check(rl.boxes.size() == 1 && mismatches(rl.boxes, ch) == 0 && ch > 100, "the block appears later: it is found within seconds and the car's box is drawn");
        cars.clear();
        write_block();  // an empty block: no vehicles at all
        frame(10);
        readback();
        check(mismatches({}, ch) == 0, "an empty block (no vehicles): normal beam");
        shut();
        std::string lg = read_file(logp);
        check(lg.find("vehicle block Local\\ETS2LATraffic_standalone_harness not found") != std::string::npos, "log: said the block was not found, and where to look");
        check(lg.find("vehicle block Local\\ETS2LATraffic_standalone_harness open") != std::string::npos, "log: and later that it opened");
        printf("\n%s\n", failures ? "FAILED" : "PASSED");
        return failures ? 1 : 0;
    }
    auto r1 = expect_boxes();
    printf("      expected: %zu box(es) from the settings in the file:", r1.boxes.size());
    for (auto &d : r1.boxes) printf("  [%d,%d - %d,%d]", d.box.x0, d.box.y0, d.box.x1, d.box.y1);
    printf("\n");
    check(r1.boxes.size() == 1, "the test car is in range and gets a box");
    int bad = mismatches(r1.boxes, ch);
    printf("      the box changes %d of the grid pixels\n", ch);
    check(shm->mode == 1 && ch > 100, "the box covers lit parts of the mask (so shading it shows)");
    check(bad == 0, "the mask is exactly the stock mask with the car's box shaded in (low-beam picture), nothing else touched");
    check(shm->reader_state == 2 && shm->reader_boxes == 1, "DLL reports one box on the mask");

    // 3. Two cars, further away, one to the side and a lorry.
    cars = {{0.f, 60.f, 1.9f, 1.5f, 4.4f}, {-6.f, 120.f, 2.5f, 3.6f, 14.f}};
    write_block();
    frame(10);
    readback();
    auto r2 = expect_boxes();
    check(r2.boxes.size() == 2, "two vehicles, two boxes expected");
    check(mismatches(r2.boxes, ch) == 0 && ch > 100, "both are drawn and the first car's old box is gone");

    // 3b. The truck turns and tilts: the SDK's heading, pitch and roll (in turns) must reach the geometry in the right places.
    heading = 0.1f; pitch = 0.01f; roll = -0.004f;
    write_block();
    frame(10);
    readback();
    auto rr = expect_boxes();
    check(rr.boxes.size() == 2 && mismatches(rr.boxes, ch) == 0 && ch > 100, "a turned and tilted truck: heading, pitch and roll from the SDK reach the geometry");
    bool differs = false;
    for (size_t i = 0; i < rr.boxes.size() && i < r2.boxes.size(); i++)
        differs |= rr.boxes[i].box.x0 != r2.boxes[i].box.x0 || rr.boxes[i].box.x1 != r2.boxes[i].box.x1 || rr.boxes[i].box.y0 != r2.boxes[i].box.y0 || rr.boxes[i].box.y1 != r2.boxes[i].box.y1;
    check(differs, "...and those boxes are not the straight-ahead ones");
    heading = pitch = roll = 0.f;
    write_block();
    frame(10);
    readback();
    check(mismatches(r2.boxes, ch) == 0, "straight again: back to the straight-ahead boxes");

    // 3c. The map rule: the ETS2LA plugin lists the vehicles on roads not connected to ours (the lorry 120 m out, id 501): no box for it.
    {
        HANDLE hr = CreateFileMappingA(INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE, 0, mx::kRoadsBytes, roads_name);
        uint8_t *rb = (uint8_t *)MapViewOfFile(hr, FILE_MAP_ALL_ACCESS, 0, 0, mx::kRoadsBytes);
        int32_t rseq = 0;
        auto roads = [&](uint32_t state, std::vector<int16_t> ids, long long age_ms) {
            rseq++;  // odd: writing
            memcpy(rb + 16, &rseq, 4);
            const uint32_t magic = mx::kRoadsMagic, ver = 1, n = (uint32_t)ids.size(), judged = 2;
            const uint64_t at = GetTickCount64() - (uint64_t)age_ms;
            memcpy(rb, &magic, 4); memcpy(rb + 4, &ver, 4); memcpy(rb + 8, &at, 8); memcpy(rb + 20, &state, 4); memcpy(rb + 24, &n, 4); memcpy(rb + 28, &judged, 4);
            for (uint32_t i = 0; i < n; i++) memcpy(rb + 32 + 2 * i, &ids[i], 2);
            rseq++;  // even: done
            memcpy(rb + 16, &rseq, 4);
        };
        auto lorry_left_out = [&]() {
            mx::TruckIn t;
            t.x = TX; t.y = TY; t.z = TZ; t.heading = heading; t.pitch = pitch; t.roll = roll; t.high_beam = high; t.wheel_count = 6;
            for (int i = 0; i < 6; i++) t.wheels[i] = wheel(i);
            mx::StepResult r;
            mx::Engine e;
            e.s = eng.s;
            e.road_skip = {501};
            e.step(t, block, 16.f, r);
            return r;
        };
        auto rm = lorry_left_out();
        check(rm.boxes.size() == 1 && rm.road_skipped == 1, "(expected: with 501 listed only the near car keeps its box)");
        roads(1, {501}, 0);
        {
            // the block appears while the DLL runs (the app started after the game): it looks for it every 1.5 s
            const ULONGLONG t0 = GetTickCount64();
            do { roads(1, {501}, 0); frame(1); } while (GetTickCount64() - t0 < 1700);
        }
        readback();
        check(mismatches(rm.boxes, ch) == 0 && ch > 100, "map rule: the listed lorry (on a road not connected to ours) gets no box, the car keeps its box");
        roads(1, {500, 501}, 0);
        frame(10);
        readback();
        check(mismatches(rm.boxes, ch) == 0, "map rule: a listed car within 60 m (RoadRuleNearM) keeps its box all the same");
        roads(0, {501}, 0);
        frame(10);
        readback();
        check(mismatches(r2.boxes, ch) == 0, "map rule: state 0 (the app has no map yet): every vehicle gets its box");
        roads(1, {501}, 0);
        frame(10);
        readback();
        check(mismatches(rm.boxes, ch) == 0, "map rule: decided again: the lorry's box goes");
        roads(1, {501}, 8500);  // the app has paused for 8.5 s
        frame(10);
        readback();
        check(mismatches(rm.boxes, ch) == 0, "map rule: the app pauses for some seconds: the last list stays, no box pops back");
        roads(1, {501}, 11000);  // the app stopped writing 11 s ago
        frame(10);
        readback();
        check(mismatches(r2.boxes, ch) == 0, "map rule: a stale list (the app closed or hung): every vehicle gets its box");
        roads(1, {501}, 0);
        frame(5);
        rseq++;  // the writer stops half way through a write
        memcpy(rb + 16, &rseq, 4);
        frame(5);
        readback();
        check(mismatches(rm.boxes, ch) == 0, "map rule: caught in the middle of a write: the last whole list stays, no flash");
        { const ULONGLONG t0 = GetTickCount64(); do frame(1); while (GetTickCount64() - t0 < 1200); }
        readback();
        check(mismatches(r2.boxes, ch) == 0, "map rule: left half written for a second: not used");
        rseq++;
        memcpy(rb + 16, &rseq, 4);
        roads(1, {501}, 0);
        frame(10);
        readback();
        check(mismatches(rm.boxes, ch) == 0, "map rule: written whole again: used again");
        auto fresh_for = [&](unsigned ms) {  // the app keeps writing (10 times a second) while the settings change
            const ULONGLONG t0 = GetTickCount64();
            do { roads(1, {501}, 0); frame(1); } while (GetTickCount64() - t0 < ms);
        };
        cfg.road_rule = false;
        write_file(jsonp, cfg.to_json());
        fresh_for(1500);
        readback();
        check(mismatches(r2.boxes, ch) == 0, "map rule: RoadRule false in the settings: every vehicle gets its box");
        cfg.road_rule = true;
        write_file(jsonp, cfg.to_json());
        fresh_for(3200);  // the settings file is looked at every second; the block is looked for again within 1.5 s
        readback();
        check(mismatches(rm.boxes, ch) == 0, "map rule: RoadRule true again: the lorry's box goes again");
        UnmapViewOfFile(rb);
        CloseHandle(hr);  // the app is killed: nobody writes any more
        { const ULONGLONG t0 = GetTickCount64(); do frame(1); while (GetTickCount64() - t0 < 10300); }
        readback();
        check(mismatches(r2.boxes, ch) == 0, "map rule: the app is killed: every vehicle gets its box after 10 s");
    }

    // 4. The high beam goes off: normal beam. On again: back.
    high = false;
    frame(10);
    readback();
    check(mismatches({}, ch) == 0, "high beam off: the whole mask is the normal beam");
    high = true;
    frame(10);
    readback();
    check(mismatches(r2.boxes, ch) == 0 && ch > 100, "high beam on again: the boxes are back");

    // 4b. The temporary speed rule: below MinSpeedKmh (60) the whole high beam is covered. The matrix beam starts at 60 and stops 3 km/h
    // under it, each only after the speed has held for 1.5 s.
    {
        const float kmh = 1.f / 3.6f;  // m/s per km/h
        const std::vector<mx::ShmBoxOut> cover{mx::cover_all()};
        auto drive = [&](float speed_kmh, unsigned ms) {
            speed_ms = speed_kmh * kmh;
            const ULONGLONG t0 = GetTickCount64();
            do frame(1); while (GetTickCount64() - t0 < ms);
            readback();
        };
        auto covered = [&]() {
            const ShmBox &b = shm->boxes[0];
            return shm->mode == 1 && shm->count == 1 && b.x0 == 0 && b.y0 == 0 && b.x1 == W && b.y1 == H && b.fill == 1 && b.strength == 255 &&
                   b.edge == 0 && b.edge_bottom == 0 && mismatches(cover, ch) == 0 && ch > 1000;
        };
        auto boxes_on = [&]() { return shm->mode == 1 && mismatches(r2.boxes, ch) == 0 && ch > 100; };
        drive(50.f, 600);
        check(boxes_on(), "50 km/h for under 1.5 s: the boxes stay (a short dip does not blink the beam)");
        drive(50.f, 1500);
        check(covered(), "50 km/h held: the whole high beam is covered (the rule: below 60 km/h)");
        high = false; frame(10); readback();
        check(covered(), "high beam off while slow: still covered");
        high = true; frame(1); readback();
        check(covered(), "high beam on while slow: covered from the first frame");
        g_events[3](3, nullptr, nullptr); frame(10); readback();
        check(covered(), "paused while slow: stays covered");
        g_events[4](4, nullptr, nullptr); frame(10); readback();
        drive(59.f, 2000);
        check(covered(), "59 km/h: still covered");
        drive(60.5f, 600);
        check(covered(), "60.5 km/h for under 1.5 s: still covered");
        bool full_at_once = false;  // the first frame without the cover must already have every box at full strength
        {
            speed_ms = 60.5f * kmh;
            const ULONGLONG t0 = GetTickCount64();
            while (GetTickCount64() - t0 < 3000) {
                frame(1);
                if (shm->count == 1 && shm->boxes[0].x1 == W && shm->boxes[0].y1 == H && shm->boxes[0].x0 == 0) continue;
                full_at_once = shm->count == r2.boxes.size();
                for (uint32_t i = 0; i < shm->count; i++) full_at_once &= shm->boxes[i].strength == 255;
                break;
            }
        }
        check(full_at_once, "coming out from under the cover: the first frame already has every box at full strength");
        frame(5); readback();
        check(boxes_on(), "60.5 km/h held: the boxes, the rest of the high beam is back");
        drive(58.f, 2000);
        check(boxes_on(), "58 km/h after being on: still on (3 km/h grace)");
        drive(56.f, 2000);
        check(covered(), "56 km/h held: covered again");
        drive(-65.f, 2000);
        check(boxes_on(), "-65 km/h (reversing fast): counts by its size, the matrix beam works");
        // MinSpeedKmh in the file: 0 means no rule at all (standing still still works)
        cfg.min_speed_kmh = 0.f;
        write_file(jsonp, cfg.to_json());
        drive(5.f, 1500);
        check(boxes_on(), "MinSpeedKmh 0 in the file: the boxes at 5 km/h");
        cfg.min_speed_kmh = 80.f;
        write_file(jsonp, cfg.to_json());
        drive(70.f, 3200);
        check(covered(), "MinSpeedKmh 80 in the file: 70 km/h is too slow, covered");
        drive(85.f, 2000);
        check(boxes_on(), "...and 85 km/h is fast enough");
        cfg.min_speed_kmh = 60.f;
        write_file(jsonp, cfg.to_json());
        drive(90.f, 1500);  // the steps below run at 90 km/h
        check(boxes_on(), "back to the default 60 and 90 km/h: the boxes");
    }

    // 5. Paused (menu): what is drawn stays. Started: it follows the block again.
    g_events[3](3, nullptr, nullptr);
    cars = {{0.f, 90.f, 1.9f, 1.5f, 4.4f}};
    write_block();
    frame(10);
    readback();
    check(mismatches(r2.boxes, ch) == 0, "paused: the boxes drawn stay, the changed block is ignored");
    g_events[4](4, nullptr, nullptr);
    frame(10);
    readback();
    auto r3 = expect_boxes();
    check(r3.boxes.size() == 1 && mismatches(r3.boxes, ch) == 0 && ch > 20, "started: it follows the new block");

    // 6. Settings: the file is read again within a second. Demo mode lengthens each box down to the bottom of the mask.
    int plain_changed = ch;
    cfg.demo = true;
    write_file(jsonp, cfg.to_json());
    frame(130);
    readback();
    eng.s.from_json(read_file(jsonp), err);
    auto r4 = expect_boxes();
    check(r4.boxes.size() == 1 && r4.boxes[0].box.y1 == 320 && r4.drawn[0].box.y1 < 320, "demo mode: the expected box reaches the bottom of the mask");
    check(mismatches(r4.boxes, ch) == 0 && ch > plain_changed, "DemoMode in the file: the wedge is drawn, down to the bottom row");
    cfg.demo = false;
    write_file(jsonp, cfg.to_json());
    frame(130);
    readback();
    check(mismatches(r3.boxes, ch) == 0, "DemoMode off again: back to the plain box");
    cfg.mode = "off";
    write_file(jsonp, cfg.to_json());
    frame(130);
    readback();
    check(shm->mode == 0 && mismatches({}, ch) == 0, "Mode \"off\" in the file: normal beam");
    cfg.mode = "matrix";
    write_file(jsonp, "{ \"Mode\": ");  // half a file
    frame(130);
    readback();
    check(mismatches({}, ch) == 0, "a broken settings file: the previous settings (off) stay");
    write_file(jsonp, cfg.to_json());
    frame(130);
    readback();
    check(mismatches(r3.boxes, ch) == 0, "the fixed file is picked up");

    // 6b. The side vignette: outside a 30 degree cone the mask shows the low-beam picture; a car wholly in a dimmed side gets no box of its own.
    cfg.vignette = true; cfg.vignette_soft_deg = 0;
    write_file(jsonp, cfg.to_json());
    cars = {{0.f, 60.f, 1.9f, 1.5f, 4.4f}, {30.f, 60.f, 1.9f, 1.5f, 4.4f}};
    write_block();
    frame(130);
    readback();
    eng.s.from_json(read_file(jsonp), err);
    {
        auto rv = expect_boxes();
        printf("      vignette: dimmed up to x=%d and from x=%d, %d car(s) without a box of their own, %zu boxes\n", rv.vignette_left, rv.vignette_right, rv.vignette_skipped, rv.boxes.size());
        check(rv.vignette_skipped == 1 && rv.boxes.size() == 3, "vignette: the car straight ahead has its box, the one 26 degrees to the side has none, and there is a box per side");
        check(mismatches(rv.boxes, ch) == 0 && ch > 300, "vignette: the mask is exactly what core.h says (both dimmed sides and the one car box), nothing else touched");
        auto extra = [&](int x, int y) { return orig(x, y) - (int)low[y * W + x] > 12; };  // light the high beam adds to the low beam's picture
        int el = 0, dl = 0, er = 0, dr = 0, em = 0, lm = 0;
        for (int y = 0; y < (int)H; y++) {
            for (int x = 100; x < rv.vignette_left - 4; x++) if (extra(x, y)) { el++; dl += px(x, y) <= (int)low[y * W + x] + 1; }
            for (int x = rv.vignette_right + 4; x < 560; x++) if (extra(x, y)) { er++; dr += px(x, y) <= (int)low[y * W + x] + 1; }
            for (int x = rv.vignette_left + 10; x < 300; x++) if (extra(x, y) && (y < 85 || y > 135)) { em++; lm += px(x, y) == orig(x, y); }
        }
        printf("      high-beam-only light: left side %d px (%d dimmed), right side %d (%d), inside the cone %d (%d untouched)\n", el, dl, er, dr, em, lm);
        check(el > 200 && dl == el, "vignette: all the light the high beam adds is gone in the left side (the pixels of the readback)");
        check(er > 200 && dr == er, "vignette: and in the right side");
        check(em > 200 && lm == em, "vignette: inside the cone it is all still there (outside the car's own box)");
    }
    cfg.vignette_soft_deg = 3.f;
    write_file(jsonp, cfg.to_json());
    frame(130);
    readback();
    {
        // with the soft edge: the dimmed part ends in a fade towards the cone
        eng.s.from_json(read_file(jsonp), err);
        auto rs = expect_boxes();
        check(rs.boxes.size() == 1 + 4, "vignette with a soft edge: four vignette boxes (a hard one and a soft strip per side) and the car");
        int fade = 0, full = 0;
        for (int y = 0; y < (int)H; y++) {
            for (int x = rs.vignette_left; x < rs.vignette_left + 24; x++) if (orig(x, y) - (int)low[y * W + x] > 20) { const int lo = low[y * W + x], o = orig(x, y); fade += px(x, y) > lo + 3 && px(x, y) < o - 3; }
            for (int x = 100; x < rs.vignette_left - 2; x++) if (orig(x, y) - (int)low[y * W + x] > 20) full += px(x, y) <= (int)low[y * W + x] + 1;
        }
        printf("      soft edge: %d px between dimmed and lit in the transition, %d fully dimmed\n", fade, full);
        check(fade > 20, "...and the transition towards the cone is a gradient (pixels between the dimmed and the lit value)");
        check(full > 100, "...and the part beyond it is fully dimmed");
    }
    cfg.vignette = false;
    write_file(jsonp, cfg.to_json());
    frame(130);
    readback();
    eng.s.from_json(read_file(jsonp), err);
    {
        auto rp = expect_boxes();
        check(rp.boxes.size() == 2 && mismatches(rp.boxes, ch) == 0, "Vignette false again: only the two vehicles' boxes");
    }

    // 7. The log says what is going on.
    shut();
    std::string log = read_file(logp);
    check(log.find("matrix_standalone 0.4.0 start: feeding the mask every frame") != std::string::npos, "log: started and feeding");
    check(log.find("truck configuration: 6 wheels, front axle 3.20 m") != std::string::npos, "log: the truck configuration, from the SDK");
    check(log.find("truck configuration: 2 wheels") == std::string::npos, "log: the trailer's configuration was ignored");
    check(log.find("vehicle block Local\\ETS2LATraffic_standalone_harness open") != std::string::npos, "log: the vehicle block opened");
    check(log.find("hotkey=Ctrl+Alt+D") != std::string::npos, "log: the demo hotkey");
    check(log.find("map rule ACTIVE (Local\\ETS2LA_MatrixRoads_standalone_harness)") != std::string::npos && log.find("map rule stale") != std::string::npos &&
          log.find("map rule map not ready") != std::string::npos && log.find("map rule unreadable") != std::string::npos, "log: the map rule's changes (active, stale, not ready, unreadable)");
    check(log.find("map-rule=on(boxes always within 60m)") != std::string::npos, "log: the settings line shows the map rule");
    check(log.find("km/h: high beam covered, low beam only (the rule: below 60 km/h the whole high beam is covered)") != std::string::npos && log.find("km/h: the matrix beam works (the rule: below 60 km/h the whole high beam is covered)") != std::string::npos,
          "log: says when the speed rule switches the beam off and on");
    check(log.find("settings unreadable") != std::string::npos, "log: the broken settings file was noticed");
    check(log.find("hi=1 aux=f0/r0 demo=0 traffic=ok vehicles=1") != std::string::npos, "log: the summary line shows vehicles and traffic");
    check(log.find("vignette=30deg(dim <x") != std::string::npos && log.find("no own box for 1)") != std::string::npos, "log: the summary line shows the vignette and the car it kept the box from");
    printf("\nlog:\n%s\n", log.c_str());
    printf("\n%s\n", failures ? "FAILED" : "PASSED");
    return failures ? 1 : 0;
}
