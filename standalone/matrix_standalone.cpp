// matrix_standalone.cpp - ETS2 matrix high beam in ONE DLL, no ETS2LA app needed.
//
// It is matrix_beam.cpp (hooks the game's D3D11, finds the 640x320 high-beam mask, draws dark boxes into it) plus the
// part that used to live in the ETS2LA plugin: it decides where the boxes go.
//   * your truck: the game's own telemetry SDK (this DLL is already a telemetry plugin): world placement every frame,
//     the high-beam channel, and the truck's configuration (wheel positions, for the front of the truck);
//   * the other vehicles: ETS2LA's in-game plugin (ets2la_plugin.dll, installed with ETS2LA's SDK) keeps them in a shared
//     block, Local\ETS2LATraffic. This DLL only reads it, so it needs that DLL in the plugins folder but not the ETS2LA app;
//   * the geometry, fades and settings are core.h, tested against the C# plugin (golden\);
//   * no box for a vehicle the driver cannot see (behind a wall, a fence, trees): the game's own depth buffer is read at a good
//     moment of the frame (matrix_beam.cpp, "hidden-vehicle check") and vis_core.h judges every vehicle against it, using the camera
//     ETS2LA's game plugin keeps in Local\ETS2LACameraProps. Setting HiddenCheck (default true). Anything unclear keeps the box.
// Every frame (SDK frame_end) it works out the boxes and hands them to the mask code through its own shared block
// (Local\ETS2LA_MatrixStandalone_v1, so it never meets the ETS2LA plugin's block).
//
// It does the same job as matrix_beam.dll, so the two must not be installed together: it stays passive, and says so in
// the log, if matrix_beam.dll is already loaded.
//   * Settings: %APPDATA%\ETS2LA\matrix-beam.json, the same file the ETS2LA plugin uses; written with defaults if missing,
//     re-read within a second of a change. DemoMode in it, or the DemoHotkey (default Ctrl+Alt+D, in the game window),
//     turns the dark wedge on the road on and off.
//   * Log: %APPDATA%\ETS2LA\matrix-beam.log (same file as the mask code). Off switch: matrix-beam.txt starting with "off".
//   * Depth gate (DepthGate, default on; DepthGateHotkey, none by default, can turn it on and off): each box goes with the distance of its vehicle,
//     and the game's headlight shader is swapped for a copy that darkens a box only from there on (matrix_beam.cpp, "depth gate"). While it
//     draws, the hidden-vehicle check is left out (nothing in front of a car gets its box any more). DepthGateTestHotkey (Ctrl+Alt+Shift+F8) puts
//     one box over the whole beam from DepthGateTestM (40 m if 0): the high beam should end there.

#define MATRIX_STANDALONE 1
#define scs_telemetry_init beam_scs_telemetry_init
#define scs_telemetry_shutdown beam_scs_telemetry_shutdown
#include "../beam/matrix_beam.cpp"
#undef scs_telemetry_init
#undef scs_telemetry_shutdown

#include "core.h"
#include "vis_core.h"

// ---- the telemetry SDK parts used here (scssdk_telemetry.h, scssdk_value.h, scssdk_telemetry_event.h; x64) ----
typedef void *scs_context_t;
struct sdk_vec3f { float x, y, z; };
struct sdk_vec3d { double x, y, z; };
struct sdk_euler { float heading, pitch, roll; };
struct sdk_value {
    scs_u32_t type, _padding;
    union {
        unsigned char v_bool;
        scs_u32_t v_u32;
        float v_float;
        sdk_vec3f v_fvector;
        struct { sdk_vec3d position; sdk_euler orientation; scs_u32_t _padding; } v_dplacement;
        unsigned long long v_u64;
        double v_double;
        const char *v_string;  // valid only during the callback: copied at once
    };
};
struct sdk_named_value { const char *name; scs_u32_t index, _padding; sdk_value value; };
struct sdk_configuration { const char *id; const sdk_named_value *attributes; };
static_assert(sizeof(sdk_value) == 48 && sizeof(sdk_named_value) == 64 && offsetof(sdk_value, v_dplacement) == 8, "SDK layouts (scs_check_size)");
typedef void (*sdk_event_cb)(scs_u32_t event, const void *info, scs_context_t ctx);
typedef void (*sdk_channel_cb)(const char *name, scs_u32_t index, const sdk_value *value, scs_context_t ctx);
typedef scs_result_t (*sdk_register_event)(scs_u32_t event, sdk_event_cb cb, scs_context_t ctx);
typedef scs_result_t (*sdk_register_channel)(const char *name, scs_u32_t index, scs_u32_t type, scs_u32_t flags, sdk_channel_cb cb, scs_context_t ctx);
struct sdk_telemetry_params {
    scs_sdk_init_params_v100_t common;
    sdk_register_event register_for_event;
    void *unregister_from_event;
    sdk_register_channel register_for_channel;
    void *unregister_from_channel;
};
static const scs_u32_t SDK_NIL = 0xFFFFFFFFu;
static const scs_u32_t EV_frame_end = 2, EV_paused = 3, EV_started = 4, EV_configuration = 5;
static const scs_u32_t VT_bool = 1, VT_u32 = 3, VT_float = 5, VT_fvector = 7, VT_dplacement = 11, VT_string = 12;
static const scs_u32_t CH_each_frame = 1;

// ---- state ------------------------------------------------------------------------------------------------
static const char SA_SHM_DEFAULT[] = "Local\\ETS2LA_MatrixStandalone_v1";
static const char SA_TRAFFIC_DEFAULT[] = "Local\\ETS2LATraffic";

static HANDLE sa_wh = nullptr;  // the block the mask code reads: this DLL writes it
static Shm *sa_w = nullptr;

static HANDLE sa_th = nullptr;  // ETS2LA's vehicle block, read only
static const uint8_t *sa_tv = nullptr;
static ULONGLONG sa_t_opened = 0, sa_t_try = 0;
static char sa_traffic_name[96];
static uint8_t sa_block[mx::kTrafficBytes], sa_prev_block[mx::kTrafficBytes];
static bool sa_have_prev = false;
static int sa_traffic_state = -1;  // -1 unknown, 0 missing, 1 open

static struct Tele {
    bool have_place = false, high = false, paused = false, have_cfg = false, have_speed = false;
    float speed = 0;  // truck.speed, m/s (negative in reverse)
    double x = 0, y = 0, z = 0;
    float heading = 0, pitch = 0, roll = 0;
    unsigned wheels = 0;
    mx::V3 wpos[16];
    // the cornering light's inputs: truck.wheel.steering (rotations, + left) per wheel, wheel.steerable from the configuration,
    // truck.local.velocity.angular (rotations per second; y = turning, + left)
    float steer[16] = {};
    uint32_t steer_have = 0;       // bit i: wheel i has a steering value
    bool steerable[16] = {};
    bool have_steerable = false;   // the configuration said which wheels steer
    // the truck lock: what the configuration named the truck, and the verdict (-1: no name yet or none given, 0: another truck, 1: Scania S)
    std::string brand_id, brand, id, name;
    int scania_s = -1;
    // the extra lights (truck.light.aux.front / .roof: 0 off, 1 dimmed, 2 full). While one is on the game draws the headlights with another
    // mask (front_beam_mask, roof_beam_mask, front_roof_beam_mask in the head_light def: trucklight_mask_front/roof/roofront), not the
    // high-beam mask this DLL edits, so the matrix beam may show nothing then. Logged, not acted on (not yet seen in the game).
    unsigned aux_front = 0, aux_roof = 0;
    bool aux_registered = false;
    float yaw = 0;
    bool have_yaw = false;
} sa_t;
static mxc::CornerLight sa_corner;
static int sa_steer_registered = 0;     // how many wheel indices the game let us register truck.wheel.steering for
static bool sa_yaw_registered = false;
static int sa_corner_logged = 0;        // -1 left, 0 straight, 1 right: the last state logged
static ULONGLONG sa_corner_log_ms = 0;

static mx::Engine sa_eng;
static mx::SpeedGate sa_speed;           // the temporary rule: high beam covered below Settings::min_speed_kmh
static bool sa_speed_registered = false;  // false: the game refused the truck.speed channel, so the rule cannot be applied (the log says so)
static int sa_fast_state = -1;            // -1 unknown, 0 slow (beam covered), 1 fast (matrix beam works): to log the changes
static std::vector<mx::ShmBoxOut> sa_last;
// the truck lock: on another truck the DLL is passive (stock high beam, no depth gate, no cornering light) and blinks the high beam when it is
// switched on (mx::TruckBlink)
static bool sa_truck_was_ok = true;      // last tick's verdict, to reset the beam's state when it changes
static bool sa_blink_prev_high = false;  // the high beam last tick (the blink starts when it goes on)
static ULONGLONG sa_blink_start = 0;     // 0: no blink running
static unsigned sa_aux_logged = 0xFFFFFFFFu;  // the extra lights last logged (front * 16 + roof)
static bool sa_last_corner_wanted = false;   // what sa_corner_tick was last told (tests read it)
static char sa_settings_path[MAX_PATH];
static FILETIME sa_stamp = {};
static DWORD sa_size = 0;
static ULONGLONG sa_next_settings = 0, sa_next_log = 0;
static std::string sa_note;
static bool sa_hk_ok = false, sa_hk_ctrl = false, sa_hk_alt = false, sa_hk_shift = false, sa_hk_was = false;
static int sa_hk_vk = 0;
struct SaHotkey { bool ok = false, ctrl = false, alt = false, shift = false, was = false; int vk = 0; };
static SaHotkey sa_hk_gate, sa_hk_test;  // the depth gate on/off, and its test cut
static bool sa_gate_live = false;        // the gate drew in the last 1.5 s (logged when it changes)
static LARGE_INTEGER sa_qpf = {}, sa_last_qpc = {};
static unsigned sa_frames = 0, sa_traffic_changes = 0;
static bool sa_running = false;

// ---- writing boxes for the mask code (same protocol the ETS2LA plugin uses) -----------------------------------
static void sa_write(uint32_t mode, const std::vector<mx::ShmBoxOut> &boxes) {
    if (!sa_w) return;
    LONG seq = sa_w->seq;
    if (seq & 1) seq++;
    sa_w->seq = seq + 1;
    MemoryBarrier();
    sa_w->magic = SHM_MAGIC;
    sa_w->version = 1;
    sa_w->mode = mode;
    uint32_t n = (uint32_t)std::min<size_t>(boxes.size(), SHM_MAX_BOXES);
    sa_w->count = n;
    ShmDist *sd = shm_dist(sa_w);  // the depth gate's start of each box (the block is 4096 bytes: mapped whole below)
    for (uint32_t i = 0; i < n; i++) {
        const mx::ShmBoxOut &b = boxes[i];
        sa_w->boxes[i] = {(uint16_t)b.box.x0, (uint16_t)b.box.y0, (uint16_t)b.box.x1, (uint16_t)b.box.y1, b.fill, b.strength, b.edge, b.edge_bottom};
        sd->d[i] = b.dist;
    }
    sd->count = n;
    sd->magic = SHM_DIST_MAGIC;
    sa_w->writer_ms = GetTickCount64();
    MemoryBarrier();
    sa_w->seq = seq + 2;
}

// ---- settings and the hotkey ------------------------------------------------------------------------------
static bool sa_parse_hotkey(const std::string &spec, bool &ctrl, bool &alt, bool &shift, int &vk) {
    ctrl = alt = shift = false;
    vk = 0;
    size_t i = 0;
    while (i <= spec.size()) {
        size_t j = spec.find('+', i);
        if (j == std::string::npos) j = spec.size();
        std::string t = mx::lower(spec.substr(i, j - i));
        while (!t.empty() && t.front() == ' ') t.erase(t.begin());
        while (!t.empty() && t.back() == ' ') t.pop_back();
        if (t == "ctrl" || t == "control") ctrl = true;
        else if (t == "alt") alt = true;
        else if (t == "shift") shift = true;
        else if (t.size() >= 2 && t[0] == 'f' && isdigit((unsigned char)t[1]) && atoi(t.c_str() + 1) >= 1 && atoi(t.c_str() + 1) <= 24) vk = VK_F1 + atoi(t.c_str() + 1) - 1;
        else if (t.size() == 1 && isalnum((unsigned char)t[0])) vk = toupper((unsigned char)t[0]);
        else if (!t.empty()) return false;
        i = j + 1;
    }
    return vk != 0;
}

static void sa_settings_tick(ULONGLONG now, bool force) {
    if (!force && now < sa_next_settings) return;
    sa_next_settings = now + 1000;
    WIN32_FILE_ATTRIBUTE_DATA d;
    if (!GetFileAttributesExA(sa_settings_path, GetFileExInfoStandard, &d)) {
        mx::Settings fresh;  // none yet: write the defaults so there is something to edit
        FILE *f = fopen(sa_settings_path, "wb");
        if (f) { std::string j = fresh.to_json(); fwrite(j.data(), 1, j.size(), f); fclose(f); logf(false, "standalone: settings written with defaults to %s", sa_settings_path); }
        if (!GetFileAttributesExA(sa_settings_path, GetFileExInfoStandard, &d)) return;
    }
    if (!force && CompareFileTime(&d.ftLastWriteTime, &sa_stamp) == 0 && d.nFileSizeLow == sa_size) return;
    std::string text;
    FILE *f = fopen(sa_settings_path, "rb");
    if (f) {
        char buf[4096];
        size_t n;
        while ((n = fread(buf, 1, sizeof buf, f)) > 0 && text.size() < (1u << 20)) text.append(buf, n);
        fclose(f);
    }
    mx::Settings s;
    std::string err;
    if (!f || !s.from_json(text, err)) {
        std::string note = std::string("settings unreadable (") + (f ? err : "cannot open") + "), previous settings kept until the file is fixed";
        if (note != sa_note) logf(false, "standalone: %s", note.c_str());
        sa_note = note;
        return;  // the stamp stays old, so the file is tried again
    }
    sa_stamp = d.ftLastWriteTime;
    sa_size = d.nFileSizeLow;
    sa_eng.s = s;
    sa_hk_ok = sa_parse_hotkey(s.demo_hotkey, sa_hk_ctrl, sa_hk_alt, sa_hk_shift, sa_hk_vk);
    sa_hk_gate.ok = sa_parse_hotkey(s.gate_hotkey, sa_hk_gate.ctrl, sa_hk_gate.alt, sa_hk_gate.shift, sa_hk_gate.vk);
    sa_hk_test.ok = sa_parse_hotkey(s.gate_test_hotkey, sa_hk_test.ctrl, sa_hk_test.alt, sa_hk_test.shift, sa_hk_test.vk);
    std::string line = "settings loaded: " + s.describe();
    if (!sa_hk_ok) line += " (DemoHotkey '" + s.demo_hotkey + "' not understood: no hotkey)";
    else line += " hotkey=" + s.demo_hotkey;
    line += sa_hk_gate.ok ? " gate-hotkey=" + s.gate_hotkey : s.gate_hotkey.empty() ? " gate-hotkey=none" : " (DepthGateHotkey '" + s.gate_hotkey + "' not understood)";
    line += sa_hk_test.ok ? " gate-test-hotkey=" + s.gate_test_hotkey : " (DepthGateTestHotkey '" + s.gate_test_hotkey + "' not understood)";
    if (line != sa_note) logf(false, "standalone: %s", line.c_str());
    sa_note = line;
}

// true once per press, with the game window in front
static bool sa_pressed(SaHotkey &h) {
    if (!h.ok) return false;
    auto down = [](int vk) { return (GetAsyncKeyState(vk) & 0x8000) != 0; };
    // the modifiers exactly as given (Ctrl+Alt+F8 and Ctrl+Alt+Shift+F8 are two different keys)
    const bool now = down(h.vk) && h.ctrl == down(VK_CONTROL) && h.alt == down(VK_MENU) && h.shift == down(VK_SHIFT);
    const bool edge = now && !h.was;
    h.was = now;
    if (!edge) return false;
    DWORD pid = 0;
    GetWindowThreadProcessId(GetForegroundWindow(), &pid);
    return pid == GetCurrentProcessId();
}

static void sa_hotkey() {
    if (sa_pressed(sa_hk_gate)) {
        sa_eng.s.depth_gate = !sa_eng.s.depth_gate;
        logf(false, "standalone: depth gate %s by hotkey %s", sa_eng.s.depth_gate ? "ON (boxes start at their vehicle)" : "off (boxes at every distance, as before)", sa_eng.s.gate_hotkey.c_str());
    }
    if (sa_pressed(sa_hk_test)) {
        static float last = 40.f;
        if (sa_eng.s.gate_test_m > 0) { last = sa_eng.s.gate_test_m; sa_eng.s.gate_test_m = 0; }
        else sa_eng.s.gate_test_m = last > 0 ? last : 40.f;
        logf(false, "standalone: depth gate TEST %s by hotkey %s", sa_eng.s.gate_test_m > 0 ? ("on: the whole high beam is boxed from " + std::to_string((int)sa_eng.s.gate_test_m) + " m on").c_str() : "off", sa_eng.s.gate_test_hotkey.c_str());
    }
    if (!sa_hk_ok) return;
    auto down = [](int vk) { return (GetAsyncKeyState(vk) & 0x8000) != 0; };
    bool now = down(sa_hk_vk) && (!sa_hk_ctrl || down(VK_CONTROL)) && (!sa_hk_alt || down(VK_MENU)) && (!sa_hk_shift || down(VK_SHIFT));
    if (now && !sa_hk_was) {
        DWORD pid = 0;
        GetWindowThreadProcessId(GetForegroundWindow(), &pid);
        if (pid == GetCurrentProcessId()) {
            sa_eng.s.demo = !sa_eng.s.demo;
            logf(false, "standalone: demo mode %s by hotkey %s", sa_eng.s.demo ? "ON (dark wedge to each vehicle)" : "off", sa_eng.s.demo_hotkey.c_str());
        }
    }
    sa_hk_was = now;
}

// ---- ETS2LA's vehicle block ---------------------------------------------------------------------------------
static void sa_traffic_close() {
    if (sa_tv) { UnmapViewOfFile(sa_tv); sa_tv = nullptr; }
    if (sa_th) { CloseHandle(sa_th); sa_th = nullptr; }
}

// Opens it if it is not open, and every 3 s opens it afresh (ETS2LA's own reader does this each second: the writer may have made a new one).
static void sa_traffic_open(ULONGLONG now) {
    if (sa_tv && now - sa_t_opened < 3000) return;
    if (now - sa_t_try < (sa_tv ? 3000u : 1500u)) return;
    sa_t_try = now;
    HANDLE h = OpenFileMappingA(FILE_MAP_READ, FALSE, sa_traffic_name);
    if (!h) {
        if (sa_traffic_state != 0 && !sa_tv) logf(false, "standalone: vehicle block %s not found (error %lu): is ets2la_plugin.dll in the game's plugins folder and the game running?", sa_traffic_name, GetLastError());
        if (!sa_tv) sa_traffic_state = 0;
        return;
    }
    const uint8_t *v = static_cast<const uint8_t *>(MapViewOfFile(h, FILE_MAP_READ, 0, 0, mx::kTrafficBytes));
    if (!v) {
        logf(false, "standalone: vehicle block found but cannot be mapped (error %lu)", GetLastError());
        CloseHandle(h);
        return;
    }
    sa_traffic_close();
    sa_th = h;
    sa_tv = v;
    sa_t_opened = now;
    if (sa_traffic_state != 1) logf(false, "standalone: vehicle block %s open", sa_traffic_name);
    sa_traffic_state = 1;
}

// ---- hidden-vehicle check ---------------------------------------------------------------------------------------
// Render thread (matrix_beam.cpp) <-> game thread (sa_tick). The game thread publishes the newest vehicle block, camera block and depth layout
// every frame; when the render thread issues a depth copy it takes a snapshot of those (so the picture and the vehicles are from the same
// moment), and when the copy is readable it judges every vehicle and posts the verdicts. The game thread feeds them to a HiddenTracker
// (hysteresis, expiry) and gives the engine the keys of the vehicles to leave out.
static const char SA_CAMERA_DEFAULT[] = "Local\\ETS2LACameraProps";
static char sa_camera_name[96];
static HANDLE sa_ch = nullptr;
static const uint8_t *sa_cv = nullptr;
static ULONGLONG sa_c_opened = 0, sa_c_try = 0;
static int sa_camera_state = -1;  // -1 unknown, 0 missing, 1 open

static std::mutex sa_pub_mx;  // published by the game thread, snapshotted by the render thread
static uint8_t sa_pub_block[mx::kTrafficBytes], sa_pub_cam[mx::kCameraBytes];
static bool sa_pub_have_block = false, sa_pub_have_cam = false;
static mx::DepthLayout sa_pub_layout;
static uint8_t sa_snap_block[mx::kTrafficBytes], sa_snap_cam[mx::kCameraBytes];  // render thread only
static bool sa_snap_ok = false;
static mx::DepthLayout sa_snap_layout;

struct SaVisResult { unsigned seq = 0; ULONGLONG at_ms = 0; double cx = 0, cy = 0, cz = 0; int trig = 0; std::vector<mx::VehVerdict> v; };
static std::mutex sa_res_mx;  // posted by the render thread, taken by the game thread
static SaVisResult sa_res;
static char sa_vis_why[160] = "";  // why the last picture was refused (the render thread writes, the game thread logs)
static unsigned sa_vis_why_seq = 0, sa_vis_why_logged = 0;
static unsigned sa_res_taken = 0;
static mx::HiddenTracker sa_tracker;
static mx::CoveredViewGate sa_covered;           // render thread only
static std::atomic<unsigned> sa_vis_covered{0};  // pictures taken although they had no sky (render thread writes, the game thread logs)
static unsigned sa_vis_reads = 0;      // pictures judged (game thread's count of results taken)
static int sa_prev_in_range = 0;
static bool sa_prev_active = false;
static int sa_vis_vis = 0, sa_vis_hid = 0, sa_vis_unc = 0, sa_vis_unk = 0, sa_vis_trig = -1;  // the last result's counts
static ULONGLONG sa_vis_last_ms = 0;
static float sa_vis_cam_dist = 0;
static bool sa_vis_cam_far = false;

static void sa_camera_close() {
    if (sa_cv) { UnmapViewOfFile(sa_cv); sa_cv = nullptr; }
    if (sa_ch) { CloseHandle(sa_ch); sa_ch = nullptr; }
}
// Like the vehicle block: opened if not open, and afresh every 3 s (the writer may have made a new one).
static bool sa_camera_read(ULONGLONG now, uint8_t *out) {
    if (!sa_cv || now - sa_c_opened >= 3000) {
        if (now - sa_c_try >= (sa_cv ? 3000u : 1500u)) {
            sa_c_try = now;
            HANDLE h = OpenFileMappingA(FILE_MAP_READ, FALSE, sa_camera_name);
            if (!h) {
                if (sa_camera_state != 0 && !sa_cv) logf(false, "standalone: camera block %s not found (error %lu): the hidden-vehicle check needs ets2la_plugin.dll running; every box stays", sa_camera_name, GetLastError());
                if (!sa_cv) sa_camera_state = 0;
            } else if (const uint8_t *v = static_cast<const uint8_t *>(MapViewOfFile(h, FILE_MAP_READ, 0, 0, mx::kCameraBytes))) {
                sa_camera_close();
                sa_ch = h;
                sa_cv = v;
                sa_c_opened = now;
                if (sa_camera_state != 1) logf(false, "standalone: camera block %s open", sa_camera_name);
                sa_camera_state = 1;
            } else CloseHandle(h);
        }
    }
    if (!sa_cv) return false;
    memcpy(out, sa_cv, mx::kCameraBytes);
    return true;
}

// ---- map rule ----------------------------------------------------------------------------------------------------
// The Matrix Beam plugin in the ETS2LA app reads the map and lists the vehicles on no road connected to ours (core.h RoadsBlock). Opened
// like the camera block; read every frame. Missing, stale (> kRoadsStaleMs: the app was killed or hung) or "map not ready": every vehicle gets its box.
static const char SA_ROADS_DEFAULT[] = "Local\\ETS2LA_MatrixRoads_v1";
static char sa_roads_name[96];
static HANDLE sa_rh = nullptr;
static const uint8_t *sa_rv = nullptr;
static ULONGLONG sa_r_opened = 0, sa_r_try = 0;
static mx::RoadsState sa_roads_state = mx::RoadsState::Missing;
static bool sa_roads_logged = false;
static ULONGLONG sa_roads_good = 0;  // when a whole, decided list was last read
static uint32_t sa_roads_judged = 0;
static DWORD sa_roads_err = 0;  // why the block could not be opened (2: not there; 5: access denied, e.g. ETS2LA run as administrator)
static int sa_roads_skipped_max = 0;  // the most vehicles left out by the map rule in one frame, since the last status line

static void sa_roads_close() {
    if (sa_rv) { UnmapViewOfFile(sa_rv); sa_rv = nullptr; }
    if (sa_rh) { CloseHandle(sa_rh); sa_rh = nullptr; }
}
static void sa_roads_tick(ULONGLONG now) {
    if (!sa_eng.s.road_rule) {
        sa_eng.road_skip.clear();
        if (sa_rv) sa_roads_close();
        return;
    }
    if (!sa_rv || now - sa_r_opened >= 3000) {
        if (now - sa_r_try >= (sa_rv ? 3000u : 1500u)) {
            sa_r_try = now;
            HANDLE h = OpenFileMappingA(FILE_MAP_READ, FALSE, sa_roads_name);
            if (!h) sa_roads_err = GetLastError();
            if (h) {
                if (const uint8_t *v = static_cast<const uint8_t *>(MapViewOfFile(h, FILE_MAP_READ, 0, 0, mx::kRoadsBytes))) {
                    sa_roads_close();
                    sa_rh = h;
                    sa_rv = v;
                    sa_r_opened = now;
                } else CloseHandle(h);
            }
        }
    }
    static std::vector<int> list;
    const mx::RoadsState st = mx::read_roads(sa_rv, now, mx::kRoadsStaleMs, list, &sa_roads_judged);
    if (st == mx::RoadsState::Active) sa_roads_good = now;
    else if (st == mx::RoadsState::Garbled && sa_roads_state == mx::RoadsState::Active && now - sa_roads_good < 1000) return;  // read in the middle of a write: keep the last whole list, or every box would flash for a frame
    sa_eng.road_skip.swap(list);
    if (st != sa_roads_state || !sa_roads_logged) {
        if (st == mx::RoadsState::Active)
            logf(false, "standalone: map rule ACTIVE (%s): vehicles on roads not connected to yours get no box", sa_roads_name);
        else
            logf(false, "standalone: map rule %s (%s%s): every vehicle gets its box%s", mx::roads_state_name(st), sa_roads_name,
                 st == mx::RoadsState::Missing ? (" error " + std::to_string(sa_roads_err)).c_str() : "",
                 st == mx::RoadsState::Missing ? (sa_roads_err == ERROR_ACCESS_DENIED ? " (access denied: is ETS2LA running as administrator and the game not?)"
                                                                                       : " (it needs the ETS2LA app running with the Matrix Beam plugin)") : "");
        sa_roads_state = st;
        sa_roads_logged = true;
    }
}

// render thread: a depth copy was just issued
static void sa_vis_snapshot() {
    std::lock_guard<std::mutex> lk(sa_pub_mx);
    sa_snap_ok = sa_pub_have_block && sa_pub_have_cam;
    if (!sa_snap_ok) return;
    memcpy(sa_snap_block, sa_pub_block, sizeof sa_snap_block);
    memcpy(sa_snap_cam, sa_pub_cam, sizeof sa_snap_cam);
    sa_snap_layout = sa_pub_layout;
}
static void sa_vis_note(const char *why) {
    std::lock_guard<std::mutex> lk(sa_res_mx);
    snprintf(sa_vis_why, sizeof sa_vis_why, "%s", why);
    ++sa_vis_why_seq;
}
// render thread: the depth copy is readable. 1 a finished scene (verdicts posted), 0 not one, -1 could not judge
static int sa_vis_consume(const VisImage &im, int trig) {
    if (!sa_snap_ok) return -1;
    mx::DepthImage di;
    di.base = im.base; di.pitch = im.pitch; di.w = im.w; di.h = im.h; di.px_bytes = im.px_bytes;
    mx::SceneCheck c = mx::check_scene(di, sa_snap_layout);
    if (!c.valid) {
        // a covered view (wall, garage door, tunnel, trees) has no sky: taken when picture after picture, from several triggers, says so
        if (sa_covered.take(c, trig, GetTickCount64())) sa_vis_covered.store(sa_covered.taken());
        else {
            char b[160];
            snprintf(b, sizeof b, "trigger %d: %s (garbage %.3f, sky %.3f, cab %.3f)", trig, c.why, c.bad, c.sky_top, c.cab);
            sa_vis_note(b);
            return 0;
        }
    } else sa_covered.take(c, trig, 0);  // a finished picture ends a covered stretch
    mx::Camera cam;
    if (!mx::parse_camera(sa_snap_cam, sizeof sa_snap_cam, cam)) { sa_vis_note("the camera block is not usable"); return -1; }
    const double aspect_cam = (double)cam.m22 / cam.m11, aspect_img = (double)im.w / im.h;
    if (std::fabs(aspect_cam / aspect_img - 1.0) > 0.03) {
        char b[160];
        snprintf(b, sizeof b, "the depth picture (%dx%d) does not fit the camera (aspect %.3f): not judged", im.w, im.h, aspect_cam);
        sa_vis_note(b);
        return -1;
    }
    std::vector<mx::VehVerdict> v;
    mx::judge_vehicles(cam, sa_snap_block, di, sa_snap_layout, v);
    std::lock_guard<std::mutex> lk(sa_res_mx);
    ++sa_res.seq;
    sa_res.at_ms = GetTickCount64();
    sa_res.cx = cam.x; sa_res.cy = cam.y; sa_res.cz = cam.z;
    sa_res.trig = trig;
    sa_res.v.swap(v);
    return 1;
}

// game thread, once a frame before the engine steps: publish, take new verdicts, tell the render thread whether reads are wanted
static void sa_vis_tick(ULONGLONG now, bool have_block, const mx::TruckIn &t) {
    // the depth gate does the hidden check's job better (per pixel, no blind spells): while it draws, the check is left out
    const ULONGLONG gate_ms = g_gate_live_ms.load(std::memory_order_relaxed);
    const bool live = sa_eng.s.depth_gate && gate_ms && now - gate_ms < 1500;
    if (live != sa_gate_live) {
        sa_gate_live = live;
        logf(false, "standalone: depth gate %s", live ? "DRAWING: boxes start at their vehicle; the hidden-vehicle check is left out meanwhile"
                                                       : sa_eng.s.hidden_check ? "not drawing: the hidden-vehicle check is back" : "not drawing");
    }
    const bool hidden_check = sa_eng.s.hidden_check && !live;
    uint8_t cam[mx::kCameraBytes];
    const bool have_cam = hidden_check && have_block && sa_camera_read(now, cam);
    {
        std::lock_guard<std::mutex> lk(sa_pub_mx);
        sa_pub_have_block = have_block;
        sa_pub_have_cam = have_cam;
        if (have_block) memcpy(sa_pub_block, sa_block, sizeof sa_pub_block);
        if (have_cam) memcpy(sa_pub_cam, cam, sizeof sa_pub_cam);
        sa_pub_layout.dmin = sa_eng.s.hidden_depth_min;
        sa_pub_layout.dmax = sa_eng.s.hidden_depth_max;
    }
    if (!hidden_check) { sa_tracker.clear(); sa_eng.hidden.clear(); g_vis_want = false; return; }
    SaVisResult r;
    bool fresh = false;
    {
        std::lock_guard<std::mutex> lk(sa_res_mx);
        if (sa_res.seq != sa_res_taken) { sa_res_taken = sa_res.seq; r = sa_res; fresh = true; }
        if (sa_vis_why_seq != sa_vis_why_logged) {
            sa_vis_why_logged = sa_vis_why_seq;
            static ULONGLONG last_why_log = 0;
            if (now - last_why_log >= 5000) { last_why_log = now; logf(false, "standalone: hidden check: picture refused, boxes stay: %s", sa_vis_why); }
        }
    }
    if (fresh) {
        // the verdicts come from the camera's view: only worth anything when that is the driver's (the cab camera, about 2 m from the truck's origin)
        const double dx = r.cx - t.x, dy = r.cy - t.y, dz = r.cz - t.z;
        sa_vis_cam_dist = (float)std::sqrt(dx * dx + dy * dy + dz * dz);
        sa_vis_cam_far = sa_vis_cam_dist > 4.5f;
        if (sa_vis_cam_far) sa_tracker.clear();
        else sa_tracker.update(r.v, now);
        sa_vis_reads++;
        sa_vis_vis = sa_vis_hid = sa_vis_unc = sa_vis_unk = 0;
        for (const auto &v : r.v) { sa_vis_vis += v.v == mx::V_VISIBLE; sa_vis_hid += v.v == mx::V_HIDDEN; sa_vis_unc += v.v == mx::V_UNCLEAR; sa_vis_unk += v.v == mx::V_UNKNOWN; }
        sa_vis_trig = r.trig;
        sa_vis_last_ms = now;
    } else sa_tracker.expire(now);
    sa_eng.hidden = sa_tracker.hidden_keys();
    // reads are wanted while there is something to shade: high beam lit and vehicles ahead (as of the last frame)
    g_vis_want = have_cam && sa_prev_active && sa_prev_in_range > 0;
}

// ---- cornering light (corner.h) ---------------------------------------------------------------------------------
// The steered wheels: those the configuration calls steerable in the front half of the truck (a steered rear tag axle would mislead), or
// the frontmost axle if it said nothing. The wheelbase runs from them to the middle of the other wheels (a tandem's middle).
static void sa_corner_geometry(float &wheelbase, int &steered) {
    wheelbase = 0.f; steered = 0;
    const int n = (int)sa_t.wheels;
    if (n < 2) return;
    float zmin = 1e9f, zmean = 0.f;
    for (int i = 0; i < n; i++) { zmin = std::min(zmin, sa_t.wpos[i].z); zmean += sa_t.wpos[i].z / n; }
    float zs = 0.f, zr = 0.f;
    int nr = 0;
    for (int i = 0; i < n; i++) {
        const bool st = sa_t.have_steerable ? (sa_t.steerable[i] && sa_t.wpos[i].z < zmean) : sa_t.wpos[i].z < zmin + 0.3f;
        if (st) { zs += sa_t.wpos[i].z; steered++; }
        else { zr += sa_t.wpos[i].z; nr++; }
    }
    if (steered && nr) wheelbase = zr / nr - zs / steered;
}
static bool sa_is_steered(int i) {
    const int n = (int)sa_t.wheels;
    float zmin = 1e9f, zmean = 0.f;
    for (int k = 0; k < n; k++) { zmin = std::min(zmin, sa_t.wpos[k].z); zmean += sa_t.wpos[k].z / n; }
    return sa_t.have_steerable ? (sa_t.steerable[i] && sa_t.wpos[i].z < zmean) : sa_t.wpos[i].z < zmin + 0.3f;
}
// Once a frame: how far the beam reaches into the bend, handed to the mask code (0 when the matrix beam is not wanted).
static void sa_corner_tick(ULONGLONG now, float dt, bool wanted) {
    const mxc::CornerSettings &cs = sa_eng.s.corner;
    g_corner_style.store(cs.style, std::memory_order_relaxed);
    g_corner_fov_cdeg.store((int)std::lround(sa_eng.s.lamp.fov_deg * 100.f), std::memory_order_relaxed);
    mxc::CornerIn in;
    in.speed_ms = sa_t.have_speed ? sa_t.speed : 0.f;
    float wb = 0.f;
    int ns = 0;
    sa_corner_geometry(wb, ns);
    float sum = 0.f;
    int got = 0;
    for (int i = 0; i < (int)sa_t.wheels; i++)
        if ((sa_t.steer_have >> i & 1u) && sa_is_steered(i)) { sum += sa_t.steer[i]; got++; }
    in.have_steer = got > 0 && wb > 1.f;
    in.steer_rad = got ? sum / got * 6.2831853f : 0.f;
    in.wheelbase_m = wb;
    in.have_yaw = sa_t.have_yaw;
    in.yaw_rad_s = sa_t.yaw * 6.2831853f;
    if (!wanted || !cs.on) in.speed_ms = 0.f;  // goes back to straight at the usual rate
    const float out = sa_corner.update(cs, in, dt);
    const int cd = (int)std::lround(out * 10.f) * 10;  // 0.1 degree steps: the mask is redrawn only when it moves that much
    g_corner_cdeg.store(wanted && cs.on ? cd : 0, std::memory_order_relaxed);
    const int state = cd > 0 ? 1 : cd < 0 ? -1 : 0;
    if (state != sa_corner_logged && now - sa_corner_log_ms >= 1000) {
        sa_corner_logged = state;
        sa_corner_log_ms = now;
        logf(false, "standalone: cornering light %s (bend ahead %+.1f deg from %s, radius %.0f m, %.0f km/h; beam %+.1f deg, target %+.1f)",
             state > 0 ? "to the RIGHT" : state < 0 ? "to the LEFT" : "straight", sa_corner.aim_deg, sa_corner.source, sa_corner.radius_m,
             std::fabs(in.speed_ms) * 3.6f, out, sa_corner.target_deg);
    }
}

// ---- telemetry callbacks (game thread) -------------------------------------------------------------------------
static void sa_on_channel(const char *name, scs_u32_t index, const sdk_value *v, scs_context_t) {
    if (!name) return;
    if (!v) {  // the game has no value (no truck: main menu, between jobs): forget the last one rather than keep shading for it
        if (!strcmp(name, "truck.world.placement")) sa_t.have_place = false;
        else if (!strcmp(name, "truck.light.beam.high")) sa_t.high = false;
        else if (!strcmp(name, "truck.speed")) sa_t.have_speed = false;
        else if (!strcmp(name, "truck.wheel.steering") && index < 16) sa_t.steer_have &= ~(1u << index);
        else if (!strcmp(name, "truck.local.velocity.angular")) sa_t.have_yaw = false;
        else if (!strcmp(name, "truck.light.aux.front")) sa_t.aux_front = 0;
        else if (!strcmp(name, "truck.light.aux.roof")) sa_t.aux_roof = 0;
        return;
    }
    if (v->type == VT_dplacement && !strcmp(name, "truck.world.placement")) {
        sa_t.x = v->v_dplacement.position.x; sa_t.y = v->v_dplacement.position.y; sa_t.z = v->v_dplacement.position.z;
        sa_t.heading = v->v_dplacement.orientation.heading; sa_t.pitch = v->v_dplacement.orientation.pitch; sa_t.roll = v->v_dplacement.orientation.roll;
        sa_t.have_place = true;
    } else if (v->type == VT_bool && !strcmp(name, "truck.light.beam.high")) {
        sa_t.high = v->v_bool != 0;
    } else if (v->type == VT_float && !strcmp(name, "truck.speed")) {
        sa_t.speed = v->v_float;
        sa_t.have_speed = true;
    } else if (v->type == VT_float && index < 16 && !strcmp(name, "truck.wheel.steering")) {
        sa_t.steer[index] = v->v_float;
        sa_t.steer_have |= 1u << index;
    } else if (v->type == VT_u32 && !strcmp(name, "truck.light.aux.front")) {
        sa_t.aux_front = v->v_u32;
    } else if (v->type == VT_u32 && !strcmp(name, "truck.light.aux.roof")) {
        sa_t.aux_roof = v->v_u32;
    } else if (v->type == VT_fvector && !strcmp(name, "truck.local.velocity.angular")) {
        sa_t.yaw = v->v_fvector.y;
        sa_t.have_yaw = true;
    }
}

static void sa_tick();

static void sa_on_event(scs_u32_t event, const void *info, scs_context_t) {
    if (event == EV_frame_end) { if (sa_running) sa_tick(); }
    else if (event == EV_paused) sa_t.paused = true;
    else if (event == EV_started) sa_t.paused = false;
    else if (event == EV_configuration && info) {
        const sdk_configuration *c = static_cast<const sdk_configuration *>(info);
        if (!c->id || strcmp(c->id, "truck")) return;
        unsigned count = 0;
        mx::V3 pos[16];
        bool steers[16] = {}, any_steer_attr = false;
        std::string brand_id, brand, id, name;
        for (const sdk_named_value *a = c->attributes; a && a->name; ++a) {
            if (a->value.type == VT_string && a->value.v_string) {
                if (!strcmp(a->name, "brand_id")) brand_id = a->value.v_string;
                else if (!strcmp(a->name, "brand")) brand = a->value.v_string;
                else if (!strcmp(a->name, "id")) id = a->value.v_string;
                else if (!strcmp(a->name, "name")) name = a->value.v_string;
                continue;
            }
            if (!strcmp(a->name, "wheels.count") && a->value.type == VT_u32) count = a->value.v_u32;
            else if (!strcmp(a->name, "wheel.position") && a->value.type == VT_fvector && a->index < 16) pos[a->index] = {a->value.v_fvector.x, a->value.v_fvector.y, a->value.v_fvector.z};
            else if (!strcmp(a->name, "wheel.steerable") && a->value.type == VT_bool && a->index < 16) { steers[a->index] = a->value.v_bool != 0; any_steer_attr = true; }
        }
        sa_t.wheels = std::min(count, 16u);
        for (int i = 0; i < 16; i++) { sa_t.wpos[i] = pos[i]; sa_t.steerable[i] = steers[i]; }
        sa_t.have_steerable = any_steer_attr;
        sa_t.have_cfg = true;
        // The truck lock: judged on every configuration (it comes again when the player changes truck). No id: not judged (no truck, or a game
        // that does not name it), and the DLL stays passive on a lock.
        sa_t.brand_id = brand_id; sa_t.brand = brand; sa_t.id = id; sa_t.name = name;
        sa_t.scania_s = id.empty() ? -1 : mx::is_scania_s(brand_id, id) ? 1 : 0;
        logf(sa_t.scania_s == 0, "standalone: truck: %s %s (brand_id \"%s\", id \"%s\"): %s", brand.empty() ? "?" : brand.c_str(), name.empty() ? "?" : name.c_str(),
             brand_id.c_str(), id.c_str(),
             sa_t.scania_s == 1 ? "a Scania S, the matrix beam works"
             : sa_t.scania_s == 0 ? "NOT a Scania S: the matrix beam is made for the Scania S only, so this truck keeps the stock high beam (it blinks 3 times when switched on)"
                                  : "the game did not name the truck: the matrix beam waits for a name");
        float front = 0;
        for (unsigned i = 0; i < sa_t.wheels; i++) front = std::max(front, -pos[i].z);
        logf(false, "standalone: truck configuration: %u wheels, front axle %.2f m ahead of the origin", sa_t.wheels, front);
        float wb = 0.f;
        int ns = 0;
        sa_corner_geometry(wb, ns);
        logf(false, "standalone: cornering light: %d steered wheel(s)%s, wheelbase %.2f m", ns, sa_t.have_steerable ? "" : " (the front axle: the configuration did not say)", wb);
    }
}

// ---- depth probe (matrix-beam.txt = "depthprobe") -------------------------------------------------------------
// Ctrl+Alt+P in the game window, or a file %APPDATA%\ETS2LA\depthprobe.now (deleted when taken), asks for ONE capture:
// the scene (truck, vehicles, boxes, ETS2LA's camera block) is written to %APPDATA%\ETS2LA\depthprobe\capNNN\ here,
// and the mask code adds what the game gives the headlight draw (depth buffer, constants) to the same folder on its next
// pass. Nothing is drawn differently. Take a screenshot (F10) right after, with the truck standing or crawling.
static mx::StepResult sa_last_r;
static mx::TruckIn sa_last_t;
static bool sa_last_block = false;
static bool sa_dp_hk_was = false, sa_dp_waiting = false;
static ULONGLONG sa_dp_next_file = 0, sa_dp_asked = 0;
static char sa_dp_note[MAX_PATH];

static void sa_dp_request(const char *why) {
    if (g_dp_req.load()) return;  // the last one has not been taken yet
    char base[MAX_PATH], root[MAX_PATH], dir[MAX_PATH];
    if (!GetEnvironmentVariableA("APPDATA", base, MAX_PATH)) return;
    snprintf(root, sizeof root, "%s\\ETS2LA\\depthprobe", base);
    CreateDirectoryA(root, nullptr);
    bool made = false;
    for (int n = 1; n < 1000 && !made; n++) {
        snprintf(dir, sizeof dir, "%s\\cap%03d", root, n);
        made = CreateDirectoryA(dir, nullptr) != 0;
    }
    if (!made) { logf(false, "standalone: depth probe: cannot make a capture folder in %s", root); return; }
    char p[MAX_PATH + 32];
    snprintf(p, sizeof p, "%s\\scene.txt", dir);
    if (FILE *f = fopen(p, "w")) {
        fprintf(f, "why=%s\ntick_ms=%llu\n", why, (unsigned long long)GetTickCount64());
        fprintf(f, "truck_xyz=%.6f %.6f %.6f\ntruck_heading_pitch_roll_turns=%.8f %.8f %.8f\nhigh_beam=%d\n", sa_last_t.x, sa_last_t.y, sa_last_t.z, sa_last_t.heading,
                sa_last_t.pitch, sa_last_t.roll, sa_last_t.high_beam ? 1 : 0);
        fprintf(f, "wheels=%d front=%.4f\n", sa_last_t.wheel_count, sa_last_r.front);
        for (int i = 0; i < sa_last_t.wheel_count && i < 16; i++) fprintf(f, "wheel%d=%.4f %.4f %.4f\n", i, sa_last_t.wheels[i].x, sa_last_t.wheels[i].y, sa_last_t.wheels[i].z);
        fprintf(f, "settings=%s\n", sa_eng.s.describe().c_str());
        fprintf(f, "traffic_block=%s seen=%d in_range=%d\n", sa_last_block ? "yes (traffic.bin)" : "none", sa_last_r.seen, sa_last_r.in_range);
        for (auto &d : sa_last_r.drawn) fprintf(f, "drawn id=%d slot=%d box=%d,%d-%d,%d\n", d.id, d.slot, d.box.x0, d.box.y0, d.box.x1, d.box.y1);
        for (auto &b : sa_last_r.boxes) fprintf(f, "sent box=%d,%d-%d,%d fill=%d strength=%d edge=%d edge_bottom=%d\n", b.box.x0, b.box.y0, b.box.x1, b.box.y1, b.fill, b.strength, b.edge, b.edge_bottom);
        fclose(f);
    }
    if (sa_last_block) {
        snprintf(p, sizeof p, "%s\\traffic.bin", dir);
        if (FILE *f = fopen(p, "wb")) { fwrite(sa_block, 1, mx::kTrafficBytes, f); fclose(f); }
    }
    // ETS2LA's game plugin keeps the camera (field of view, position, rotation, a 4x4 matrix) in this block; 128 bytes
    if (HANDLE h = OpenFileMappingA(FILE_MAP_READ, FALSE, "Local\\ETS2LACameraProps")) {
        if (const uint8_t *v = static_cast<const uint8_t *>(MapViewOfFile(h, FILE_MAP_READ, 0, 0, 128))) {
            uint8_t cam[128];
            memcpy(cam, v, sizeof cam);
            UnmapViewOfFile(v);
            snprintf(p, sizeof p, "%s\\camera.bin", dir);
            if (FILE *f = fopen(p, "wb")) { fwrite(cam, 1, sizeof cam, f); fclose(f); }
        }
        CloseHandle(h);
    }
    strcpy(g_dp_dir, dir);
    g_dp_req.store(true);
    sa_dp_waiting = true;
    sa_dp_asked = GetTickCount64();
    strcpy(sa_dp_note, dir);
    logf(false, "standalone: depth probe capture requested (%s) -> %s: the headlight must be lit for the game side to take it", why, dir);
}

static void sa_dp_tick(ULONGLONG now) {
    if (!g_dp) return;
    auto down = [](int vk) { return (GetAsyncKeyState(vk) & 0x8000) != 0; };
    bool hk = down('P') && down(VK_CONTROL) && down(VK_MENU);
    if (hk && !sa_dp_hk_was) {
        DWORD pid = 0;
        GetWindowThreadProcessId(GetForegroundWindow(), &pid);
        if (pid == GetCurrentProcessId()) sa_dp_request("hotkey");
    }
    sa_dp_hk_was = hk;
    if (now >= sa_dp_next_file) {
        sa_dp_next_file = now + 500;
        char base[MAX_PATH], f[MAX_PATH];
        if (GetEnvironmentVariableA("APPDATA", base, MAX_PATH)) {
            snprintf(f, sizeof f, "%s\\ETS2LA\\depthprobe.now", base);
            if (GetFileAttributesA(f) != INVALID_FILE_ATTRIBUTES && !g_dp_req.load()) {
                DeleteFileA(f);
                sa_dp_request("file");
            }
        }
    }
    if (sa_dp_waiting) {
        if (!g_dp_req.load()) {
            sa_dp_waiting = false;
            logf(false, "standalone: depth probe capture taken: %s", sa_dp_note);
        } else if (now - sa_dp_asked > 4000) {
            sa_dp_asked = now;
            logf(false, "standalone: depth probe: still waiting for a headlight draw (lights on? a save loaded?)");
        }
    }
}

// ---- one frame -----------------------------------------------------------------------------------------------
static void sa_tick() {
    const ULONGLONG now = GetTickCount64();
    LARGE_INTEGER q;
    QueryPerformanceCounter(&q);
    float dt = 1000.f / 60.f;
    if (sa_last_qpc.QuadPart) dt = std::min(std::max((float)((q.QuadPart - sa_last_qpc.QuadPart) * 1000.0 / (double)sa_qpf.QuadPart), 0.f), 200.f);
    sa_last_qpc = q;
    sa_frames++;
    sa_settings_tick(now, false);
    sa_hotkey();
    sa_dp_tick(now);

    std::string mode = mx::lower(sa_eng.s.mode);
    while (!mode.empty() && mode.back() == ' ') mode.pop_back();
    while (!mode.empty() && mode.front() == ' ') mode.erase(mode.begin());
    // The truck lock: on anything but a Scania S (or before the game named the truck) everything is off, as with Mode "off": the gate and the
    // cornering light too, whose geometry is the Scania's. Only the blink below writes to the mask.
    const bool truck_ok = !sa_eng.s.scania_s_only || sa_t.scania_s == 1;
    if ((sa_t.aux_front * 16 + sa_t.aux_roof) != sa_aux_logged && sa_t.aux_registered) {
        sa_aux_logged = sa_t.aux_front * 16 + sa_t.aux_roof;
        static const char *st[] = {"off", "dimmed", "full"};
        logf(false, "standalone: extra lights: front %s, roof %s%s", st[std::min(sa_t.aux_front, 2u)], st[std::min(sa_t.aux_roof, 2u)],
             sa_aux_logged ? " (while they are on the game may draw the headlights with its front/roof masks, which the matrix beam does not edit)" : "");
    }
    g_gate_want.store(mode != "off" && truck_ok && sa_eng.s.depth_gate, std::memory_order_relaxed);
    sa_last_corner_wanted = mode != "off" && truck_ok && sa_t.have_place && sa_t.have_cfg && sa_t.wheels > 0 && !sa_t.paused && sa_eng.s.gate_test_m <= 0;
    sa_corner_tick(now, dt, sa_last_corner_wanted);
    if (mode == "off") { g_vis_want = false; sa_eng.hidden.clear(); sa_eng.fader.clear(); sa_last.clear(); sa_write(0, sa_last); return; }
    if (truck_ok != sa_truck_was_ok) {  // the truck changed: start clean either way
        sa_truck_was_ok = truck_ok;
        g_vis_want = false;
        sa_eng.hidden.clear(); sa_eng.was_hidden_.clear(); sa_eng.fader.clear(); sa_last.clear();
        sa_speed.reset(); sa_fast_state = -1;
        sa_blink_start = 0;
        sa_blink_prev_high = false;  // a wrong truck with the high beam already on blinks at once
    }
    if (!truck_ok) {
        g_vis_want = false;
        sa_last.clear();
        if (sa_t.scania_s == 0 && sa_t.high && !sa_blink_prev_high && !sa_t.paused) sa_blink_start = now ? now : 1;
        sa_blink_prev_high = sa_t.high;
        if (sa_blink_start && mx::TruckBlink::covered((float)(now - sa_blink_start)) && sa_t.high) {
            sa_write(1, std::vector<mx::ShmBoxOut>(1, mx::cover_all()));
            return;
        }
        if (sa_blink_start && (float)(now - sa_blink_start) >= mx::TruckBlink::total_ms()) sa_blink_start = 0;
        sa_write(0, {});
        return;
    }
    if (!sa_t.have_place || !sa_t.have_cfg || sa_t.wheels == 0) { g_vis_want = false; sa_write(0, {}); return; }
    if (sa_t.paused) { g_vis_want = false; sa_write(1, sa_last); return; }
    if (sa_eng.s.gate_test_m > 0) {  // the depth gate's test: the whole high beam boxed from that distance on, nothing else
        g_vis_want = false;
        sa_eng.hidden.clear(); sa_eng.was_hidden_.clear(); sa_eng.fader.clear();
        sa_last.assign(1, mx::cover_all());
        sa_last[0].dist = sa_eng.s.gate_test_m;
        sa_write(1, sa_last);
        return;
    }

    // The temporary speed rule: below MinSpeedKmh (60 by default) the whole high beam is covered, so only the low-beam picture shows (no
    // depth reads, whatever the high beam switch says, so switching it on while slow never shows the full beam). No speed yet counts as
    // standing still. If the game refused the truck.speed channel the rule cannot be applied and the matrix beam works at every speed.
    const float speed_ms = sa_t.have_speed ? sa_t.speed : 0.f;
    const bool fast = !sa_speed_registered || sa_speed.update(speed_ms, sa_eng.s.min_speed_kmh, dt);
    if ((fast ? 1 : 0) != sa_fast_state) {
        sa_eng.snap = fast && sa_fast_state == 0;  // coming out from under the cover: the boxes start at full strength
        sa_fast_state = fast ? 1 : 0;
        if (fast) { sa_frames = 0; sa_traffic_changes = 0; }  // the 2 s status line was silent while slow: do not let it report minutes of frames and updates as one interval
        logf(false, "standalone: speed %.1f km/h: %s (the rule: below %g km/h the whole high beam is covered%s)", std::fabs(speed_ms) * 3.6f,
             fast ? "the matrix beam works" : "high beam covered, low beam only", sa_eng.s.min_speed_kmh, sa_speed_registered ? "" : "; truck.speed was refused, so no rule");
    }
    if (!fast) {
        g_vis_want = false;
        sa_eng.hidden.clear(); sa_eng.was_hidden_.clear(); sa_eng.fader.clear();
        sa_prev_in_range = 0; sa_prev_active = false;
        sa_last.assign(1, mx::cover_all());  // kept in sa_last, so pausing does not uncover the beam
        sa_write(1, sa_last);
        return;
    }

    sa_traffic_open(now);
    bool have_block = false;
    int vehicles = 0;
    if (sa_tv) {
        memcpy(sa_block, sa_tv, mx::kTrafficBytes);
        have_block = true;
        if (sa_have_prev && memcmp(sa_block, sa_prev_block, sizeof sa_block)) sa_traffic_changes++;
        memcpy(sa_prev_block, sa_block, sizeof sa_block);
        sa_have_prev = true;
        for (int i = 0; i < mx::kVehicleSlots; i++) {
            float p[3];
            memcpy(p, sa_block + (size_t)i * mx::kRecordBytes, sizeof p);
            if (p[0] != 0 || p[1] != 0 || p[2] != 0) vehicles++;
        }
    }

    mx::TruckIn t;
    t.x = sa_t.x; t.y = sa_t.y; t.z = sa_t.z;
    t.heading = sa_t.heading; t.pitch = sa_t.pitch; t.roll = sa_t.roll;
    t.high_beam = sa_t.high;
    t.wheel_count = (int)sa_t.wheels;
    for (int i = 0; i < 16; i++) t.wheels[i] = sa_t.wpos[i];
    sa_vis_tick(now, have_block, t);
    sa_roads_tick(now);
    mx::StepResult r;
    sa_eng.step(t, have_block ? sa_block : nullptr, dt, r);
    if (r.road_skipped > sa_roads_skipped_max) sa_roads_skipped_max = r.road_skipped;
    sa_prev_in_range = r.in_range;  // counts the hidden ones too: they must keep being judged so they can come back
    sa_prev_active = !sa_eng.s.needs_high_beam || t.high_beam;
    if (g_dp) { sa_last_t = t; sa_last_r = r; sa_last_block = have_block; }
    sa_last = r.boxes;  // without a vehicle block these are the dimmed sides alone (or nothing, with the vignette off)
    sa_write(1, sa_last);

    if (now >= sa_next_log) {
        sa_next_log = now + 2000;
        std::string dll = "dll=never";
        if (sa_w && sa_w->reader_ms) {
            ULONGLONG age = now - sa_w->reader_ms;
            char b[80];
            snprintf(b, sizeof b, "dll=%s/%llums/u%u/b%u", age > 1000 ? "silent" : sa_w->reader_state == 0 ? "no-mask" : sa_w->reader_state == 1 ? "mask" : "drawing", (unsigned long long)age,
                     sa_w->reader_updates, sa_w->reader_boxes);
            dll = b;
        }
        char vis[400] = "";
        if (sa_eng.s.vignette) snprintf(vis, sizeof vis, " vignette=%.0fdeg(dim <x%d >x%d, no own box for %d)", sa_eng.s.vignette_cone_deg, r.vignette_left, r.vignette_right, r.vignette_skipped);
        if (sa_eng.s.hidden_check) {
            const size_t used = strlen(vis);
            ULONGLONG age = sa_vis_last_ms ? now - sa_vis_last_ms : 0;
            snprintf(vis + used, sizeof vis - used, " hidden=%zu(skipped %d) flips=%u reads=%u covered=%u last[%svis %d hid %d unc %d unk %d trig %d age %llums cam %.1fm]", sa_eng.hidden.size(), r.hidden_skipped, sa_tracker.flips(), sa_vis_reads, sa_vis_covered.load(),
                     sa_vis_cam_far ? "CAMERA NOT IN THE CAB: " : "", sa_vis_vis, sa_vis_hid, sa_vis_unc, sa_vis_unk, sa_vis_trig, (unsigned long long)age, sa_vis_cam_dist);
        }
        char gate[120] = "";
        if (sa_eng.s.depth_gate) {
            float dmin = 0, dmax = 0;
            for (size_t i = 0; i < r.drawn.size(); i++) { dmin = i ? std::min(dmin, r.drawn[i].gate_m) : r.drawn[i].gate_m; dmax = std::max(dmax, r.drawn[i].gate_m); }
            snprintf(gate, sizeof gate, " gate=%s starts=%.0f-%.0fm", sa_gate_live ? "drawing" : "on-not-drawing", dmin, dmax);
        }
        char roads[96] = "";
        if (sa_eng.s.road_rule) {
            snprintf(roads, sizeof roads, " map=%s(list %zu of %u, left out now %d, most %d)", sa_roads_state == mx::RoadsState::Active ? "active" : mx::roads_state_name(sa_roads_state),
                     sa_eng.road_skip.size(), sa_roads_judged, r.road_skipped, sa_roads_skipped_max);
            sa_roads_skipped_max = 0;
        }
        char corner[200] = "";
        if (sa_eng.s.corner.on) {
            // both inputs, whichever is used: the drive log shows whether they agree (and the turn rate's sign); R + = a bend to the right
            const float v = sa_t.have_speed ? sa_t.speed : 0.f, w = sa_t.yaw * 6.2831853f;
            char yr[40] = "none";
            if (sa_t.have_yaw && std::fabs(v) > 1.f) {
                if (std::fabs(w) > 1e-4f) snprintf(yr, sizeof yr, "%+.0fm", -v / w);
                else snprintf(yr, sizeof yr, "straight");
            }
            snprintf(corner, sizeof corner, " corner=%+.1fdeg(bend %+.1f from %s, R %.0fm; turn-rate R %s)", sa_corner.out_deg, sa_corner.aim_deg, sa_corner.source,
                     sa_corner.radius_m, yr);
        }
        logf(false, "standalone: hi=%d aux=f%u/r%u demo=%d traffic=%s vehicles=%d seen=%d ahead=%d drawn=%zu sent=%zu fading=%d pos=(%.1f %.1f %.1f) hdg=%.4f front=%.2f frames=%u updates=%u %s%s%s%s%s", t.high_beam ? 1 : 0, sa_t.aux_front, sa_t.aux_roof,
             sa_eng.s.demo ? 1 : 0, have_block ? "ok" : "none", vehicles, r.seen, r.in_range, r.drawn.size(), r.boxes.size(), r.fading, t.x, t.y, t.z, t.heading, r.front, sa_frames,
             sa_traffic_changes, dll.c_str(), vis, gate, roads, corner);
        sa_frames = 0;
        sa_traffic_changes = 0;
    }
}

// ---- tests only (standalone_harness truck) ------------------------------------------------------------------------
struct SaTruckDebug { int scania_s, gate_want, corner_wanted, blinking; unsigned aux_front, aux_roof; };
extern "C" __declspec(dllexport) void matrix_truck_debug(SaTruckDebug *out) {
    if (!out) return;
    out->scania_s = sa_t.scania_s;
    out->gate_want = g_gate_want.load() ? 1 : 0;
    out->corner_wanted = sa_last_corner_wanted ? 1 : 0;
    out->blinking = sa_blink_start ? 1 : 0;
    out->aux_front = sa_t.aux_front; out->aux_roof = sa_t.aux_roof;
}

// ---- tests only (standalone_harness gate) ------------------------------------------------------------------------
// The depth gate's texture (a view with a reference for the caller, or null) and counters; and a way to make a shader count as made before
// this DLL started (the case where the gate must guess the variant). Called on the thread that draws.
struct SaGateDebug { ID3D11ShaderResourceView *srv; long long draws, refused, ps_made; int known; char state[200]; };
extern "C" __declspec(dllexport) void matrix_gate_debug(SaGateDebug *out) {
    if (!out) return;
    out->srv = g_gate_srv;
    if (out->srv) out->srv->AddRef();
    out->draws = n_gate_draws;
    out->refused = n_gate_refused;
    out->ps_made = n_ps_made.load();
    { std::lock_guard<std::mutex> lk(g_gps_mx); out->known = (int)g_gps_known.size(); }
    snprintf(out->state, sizeof out->state, "%s", g_gate_state);
}
extern "C" __declspec(dllexport) void matrix_gate_debug_forget(ID3D11PixelShader *ps) {
    std::lock_guard<std::mutex> lk(g_gps_mx);
    g_gps_all.erase(ps);
    for (auto it = g_gps_known.begin(); it != g_gps_known.end(); ++it)
        if (it->first == ps) { it->first->Release(); g_gps_known.erase(it); break; }
}

// ---- entry points -----------------------------------------------------------------------------------------------
extern "C" __declspec(dllexport) scs_result_t scs_telemetry_init(const scs_u32_t version, const void *const params) {
    if (GetModuleHandleA("matrix_beam.dll")) {  // two copies of the mask code would hook the same functions and fight over the mask
        char p[MAX_PATH];
        if (!g_log && appdata_path("matrix-beam.log", p, sizeof p)) g_log = fopen(p, "a");
        logf(false, "matrix_standalone: matrix_beam.dll is loaded too. Only one of them may be installed: standalone stays passive. Move matrix_beam.dll out of the plugins folder.");
        if (version >> 16 == 1 && params) { auto gl = static_cast<const scs_sdk_init_params_v100_t *>(params)->log; if (gl) gl(0, "[matrix_standalone] matrix_beam.dll is installed too: standalone stays passive"); }
        return SCS_RESULT_ok;
    }
    char tmp[8];
    if (!GetEnvironmentVariableA("MATRIX_BEAM_SHM", tmp, sizeof tmp)) SetEnvironmentVariableA("MATRIX_BEAM_SHM", SA_SHM_DEFAULT);  // the mask code reads this name
    char shm_name[96];
    DWORD nn = GetEnvironmentVariableA("MATRIX_BEAM_SHM", shm_name, sizeof shm_name);
    if (nn == 0 || nn >= sizeof shm_name) strcpy(shm_name, SA_SHM_DEFAULT);
    nn = GetEnvironmentVariableA("MATRIX_STANDALONE_TRAFFIC", sa_traffic_name, sizeof sa_traffic_name);  // tests only
    if (nn == 0 || nn >= sizeof sa_traffic_name) strcpy(sa_traffic_name, SA_TRAFFIC_DEFAULT);
    nn = GetEnvironmentVariableA("MATRIX_STANDALONE_CAMERA", sa_camera_name, sizeof sa_camera_name);  // tests only
    if (nn == 0 || nn >= sizeof sa_camera_name) strcpy(sa_camera_name, SA_CAMERA_DEFAULT);
    nn = GetEnvironmentVariableA("MATRIX_STANDALONE_ROADS", sa_roads_name, sizeof sa_roads_name);  // tests only
    if (nn == 0 || nn >= sizeof sa_roads_name) strcpy(sa_roads_name, SA_ROADS_DEFAULT);
    g_vis_snapshot = sa_vis_snapshot;  // the hidden-vehicle check: the mask code asks for depth reads and hands them to these
    g_vis_consume = sa_vis_consume;
    g_vis_hook = true;                 // before the hooks go in: the draw hooks are wanted

    scs_result_t res = beam_scs_telemetry_init(version, params);  // opens the log, finds and hooks the mask
    if (g_disabled.load()) {
        logf(false, "standalone: the mask code is off or could not start, so nothing is fed");
        return res;
    }
    QueryPerformanceFrequency(&sa_qpf);
    sa_wh = CreateFileMappingA(INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE, 0, 4096, shm_name);
    if (sa_wh) sa_w = static_cast<Shm *>(MapViewOfFile(sa_wh, FILE_MAP_ALL_ACCESS, 0, 0, SHM_MAP_BYTES));
    if (!sa_w || !appdata_path("matrix-beam.json", sa_settings_path, sizeof sa_settings_path)) {
        logf(true, "standalone: cannot set up (shared block %s, settings path): nothing will be shaded", shm_name);
        return res;
    }
    sa_settings_tick(GetTickCount64(), true);

    if (version >> 16 != 1 || !params) { logf(true, "standalone: telemetry SDK version 0x%08x not understood: nothing will be shaded", version); return res; }
    const sdk_telemetry_params *P = static_cast<const sdk_telemetry_params *>(params);
    if (!P->register_for_event || !P->register_for_channel) { logf(true, "standalone: the game gave no register functions (SDK 0x%08x)", version); return res; }
    int bad = 0;
    bad += P->register_for_event(EV_configuration, sa_on_event, nullptr) != SCS_RESULT_ok;
    bad += P->register_for_event(EV_paused, sa_on_event, nullptr) != SCS_RESULT_ok;
    bad += P->register_for_event(EV_started, sa_on_event, nullptr) != SCS_RESULT_ok;
    bad += P->register_for_channel("truck.world.placement", SDK_NIL, VT_dplacement, CH_each_frame, sa_on_channel, nullptr) != SCS_RESULT_ok;
    bad += P->register_for_channel("truck.light.beam.high", SDK_NIL, VT_bool, CH_each_frame, sa_on_channel, nullptr) != SCS_RESULT_ok;
    bad += P->register_for_event(EV_frame_end, sa_on_event, nullptr) != SCS_RESULT_ok;
    // the speed is no reason to give up the rest: without it only the 60 km/h rule is lost (logged)
    sa_speed_registered = P->register_for_channel("truck.speed", SDK_NIL, VT_float, CH_each_frame, sa_on_channel, nullptr) == SCS_RESULT_ok;
    if (!sa_speed_registered) logf(true, "standalone: the game refused the truck.speed channel: the matrix beam works at every speed (no 60 km/h rule)");
    // the cornering light: the steered wheels' angle (one registration per wheel index) and the turn rate; none of it is needed for the rest
    sa_steer_registered = 0;
    for (scs_u32_t i = 0; i < 16; i++)
        sa_steer_registered += P->register_for_channel("truck.wheel.steering", i, VT_float, CH_each_frame, sa_on_channel, nullptr) == SCS_RESULT_ok;
    sa_yaw_registered = P->register_for_channel("truck.local.velocity.angular", SDK_NIL, VT_fvector, CH_each_frame, sa_on_channel, nullptr) == SCS_RESULT_ok;
    sa_t.aux_registered = P->register_for_channel("truck.light.aux.front", SDK_NIL, VT_u32, 0, sa_on_channel, nullptr) == SCS_RESULT_ok;
    sa_t.aux_registered = (P->register_for_channel("truck.light.aux.roof", SDK_NIL, VT_u32, 0, sa_on_channel, nullptr) == SCS_RESULT_ok) && sa_t.aux_registered;
    logf(true, "standalone: cornering light inputs: truck.wheel.steering for %d wheel indices, truck.local.velocity.angular %s", sa_steer_registered,
         sa_yaw_registered ? "yes" : "REFUSED");
    sa_running = bad == 0;
    logf(true, "matrix_standalone 0.4.0 start: %s, shared block %s, vehicle block %s", sa_running ? "feeding the mask every frame" : "SDK registration FAILED, nothing will be shaded", shm_name, sa_traffic_name);
    return res;
}

extern "C" __declspec(dllexport) void scs_telemetry_shutdown(void) {
    sa_running = false;
    g_corner_cdeg.store(0);
    g_vis_want = false;
    if (sa_w) { std::vector<mx::ShmBoxOut> none; sa_write(0, none); }
    beam_scs_telemetry_shutdown();
    sa_traffic_close();
    sa_camera_close();
    sa_roads_close();
    if (sa_w) { UnmapViewOfFile(sa_w); sa_w = nullptr; }
    if (sa_wh) { CloseHandle(sa_wh); sa_wh = nullptr; }
}
