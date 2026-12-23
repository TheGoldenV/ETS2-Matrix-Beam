// test_vis.cpp - checks vis_core.h offline: made-up scenes (a wall in front of a car, a window in the wall, the cab covering it ...) and
// the real depth reads in golden_vis\ (a street with a fence and a bus far down it; reads the game had not finished; reused memory).
//   test_vis.exe [golden_vis dir]
#include <cstdio>
#include <string>
#include "vis_core.h"

using namespace mx;

static int failures = 0, checks = 0;
static void check(bool ok, const char *what) {
    checks++;
    printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
    if (!ok) failures++;
}

static std::vector<uint8_t> slurp(const std::string &p) {
    std::vector<uint8_t> v;
    FILE *f = fopen(p.c_str(), "rb");
    if (!f) return v;
    fseek(f, 0, SEEK_END);
    long n = ftell(f);
    fseek(f, 0, SEEK_SET);
    v.resize((size_t)n);
    if (n) fread(v.data(), 1, (size_t)n, f);
    fclose(f);
    return v;
}

static void covered_view_tests(const std::string &dir);

// ---- made-up scenes ----------------------------------------------------------------------------------------------------
// A camera at the origin looking down -z (the identity rotation), 2.7 m above a flat road, 16:9, near 0.2 m; the depth in the game's layout.

static const double kNear = 0.2, kM11 = 1.0515, kM22 = 1.8693;
static const int W = 960, H = 540;

static Camera make_camera() {
    Camera c;
    c.qw = 1; c.m11 = (float)kM11; c.m22 = (float)kM22; c.near_m = (float)kNear; c.fov = 71.f;
    return c;
}

struct Scene {
    std::vector<float> d;
    DepthLayout L;
    Scene() : d((size_t)W * H, 0.f) {
        // sky above the horizon, the road below it (distance from the ray that meets the ground 2.7 m below the camera), the cab at the bottom
        for (int y = 0; y < H; y++)
            for (int x = 0; x < W; x++) {
                double v = (y + 0.5) / H;
                double t = (v - 0.5) * 2.0 / kM22;  // -(oy / zf) of that ray
                float val = 0.f;
                if (y >= (int)(H * 0.88)) val = 0.912f + 0.0001f * (x % 50);                      // the cab
                else if (t > 1e-4) val = (float)(L.dmin + (L.dmax - L.dmin) * kNear / (2.7 / t)); // the road
                d[(size_t)y * W + x] = val;
            }
    }
    DepthImage image() const { DepthImage im; im.base = (const uint8_t *)d.data(); im.pitch = W * 4; im.w = W; im.h = H; im.px_bytes = 4; return im; }
    // a flat surface z metres ahead over a screen rectangle (0..1 coordinates)
    void fill(double u0, double v0, double u1, double v1, float value) {
        for (int y = std::max(0, (int)(v0 * H)); y < std::min(H, (int)(v1 * H)); y++)
            for (int x = std::max(0, (int)(u0 * W)); x < std::min(W, (int)(u1 * W)); x++)
                d[(size_t)y * W + x] = value;
    }
    void plane(double u0, double v0, double u1, double v1, double z) { fill(u0, v0, u1, v1, (float)(L.dmin + (L.dmax - L.dmin) * kNear / z)); }
};

// an upright box, x metres right of the camera, z metres ahead (to its near face), w wide, len long, h high, standing on the road
static std::vector<V3> box_at(float x, float z, float w, float len, float h) {
    std::vector<V3> g = {{x - w / 2, -2.7f, -z}, {x + w / 2, -2.7f, -z}, {x + w / 2, -2.7f, -z - len}, {x - w / 2, -2.7f, -z - len}};
    return corners_of(g, h);
}
// where the box lands on the screen, 0..1
static void screen_of(const std::vector<V3> &cs, double &u0, double &v0, double &u1, double &v1) {
    u0 = v0 = 1e9; u1 = v1 = -1e9;
    for (auto &p : cs) {
        double zf = -p.z, u = kM11 * p.x / zf * 0.5 + 0.5, v = 0.5 - kM22 * p.y / zf * 0.5;
        u0 = std::min(u0, u); u1 = std::max(u1, u); v0 = std::min(v0, v); v1 = std::max(v1, v);
    }
}
static void paint_vehicle(Scene &s, const std::vector<V3> &cs, double z) {
    double u0, v0, u1, v1;
    screen_of(cs, u0, v0, u1, v1);
    s.plane(u0, v0, u1, v1, z);
}

static void synthetic_tests() {
    const Camera cam = make_camera();
    {
        Scene s;
        check(check_scene(s.image(), s.L).valid, "made-up open road: a finished picture");
    }
    {
        Scene s;
        auto car = box_at(0.f, 60.f, 2.5f, 8.f, 3.f);
        paint_vehicle(s, car, 60.0);
        VehVerdict r = judge_box(cam, s.image(), s.L, car, 7);
        check(r.v == V_VISIBLE && r.key == 7 && r.veh >= 30, "a car on the open road 60 m ahead is visible");
        check(r.zmin > 59.9f && r.zmin < 60.1f && r.zmax > 67.9f && r.zmax < 68.1f, "its distances are 60..68 m");
    }
    {
        Scene s;
        auto car = box_at(0.f, 100.f, 2.5f, 8.f, 3.f);
        paint_vehicle(s, car, 100.0);
        s.plane(0.0, 0.40, 1.0, 0.88, 9.0);  // a fence 9 m ahead over everything between the sky and the cab
        VehVerdict r = judge_box(cam, s.image(), s.L, car, 1);
        check(r.v == V_HIDDEN && r.veh == 0 && r.occl >= 40, "the same car behind a wall 9 m ahead is hidden");
        check(check_scene(s.image(), s.L).valid, "(the picture with the wall is still a valid scene)");
    }
    {
        Scene s;
        auto car = box_at(0.f, 100.f, 2.5f, 8.f, 3.f);
        paint_vehicle(s, car, 100.0);
        s.plane(0.0, 0.40, 1.0, 0.88, 9.0);
        double u0, v0, u1, v1;
        screen_of(car, u0, v0, u1, v1);
        s.plane(u0 + (u1 - u0) * 0.5, v0, u1 + 0.1, v1, 100.0);  // a gap in the fence: the right half of the car shows
        VehVerdict r = judge_box(cam, s.image(), s.L, car, 1);
        check(r.v == V_VISIBLE, "half of it seen through a gap in the wall: visible");
    }
    {
        Scene s;
        auto car = box_at(0.f, 100.f, 2.5f, 8.f, 3.f);
        paint_vehicle(s, car, 100.0);
        // a thin tree trunk 15 m ahead right in front of the car's middle (a few percent of its box)
        double u0, v0, u1, v1;
        screen_of(car, u0, v0, u1, v1);
        s.plane((u0 + u1) / 2 - 0.0015, 0.3, (u0 + u1) / 2 + 0.0015, 0.88, 15.0);
        VehVerdict r = judge_box(cam, s.image(), s.L, car, 1);
        check(r.v == V_VISIBLE, "a thin trunk in front of a car does not hide it");
    }
    {
        Scene s;
        auto car = box_at(0.f, 100.f, 2.5f, 8.f, 3.f);
        paint_vehicle(s, car, 100.0);
        s.plane(0.0, 0.40, 1.0, 0.88, 99.0);  // something just 1 m nearer than the car's face: inside the margin, so it is not "in front of" it
        VehVerdict r = judge_box(cam, s.image(), s.L, car, 1);
        check(r.v != V_HIDDEN, "a surface only 1 m in front of a car 100 m away does not hide it (margin)");
    }
    {
        Scene s;
        auto car = box_at(0.f, 100.f, 2.5f, 8.f, 3.f);
        s.plane(0.0, 0.40, 1.0, 0.88, 40.0);  // a cutting wall 40 m ahead, car at 100 m: hidden by the wide margin rule (60 m nearer)
        VehVerdict r = judge_box(cam, s.image(), s.L, car, 1);
        check(r.v == V_HIDDEN, "a hillside 40 m ahead hides a car 100 m ahead");
    }
    {
        Scene s;
        auto car = box_at(40.f, 30.f, 2.5f, 8.f, 3.f);  // 40 m to the right at 30 m ahead: outside the 71 degree view
        VehVerdict r = judge_box(cam, s.image(), s.L, car, 1);
        check(r.v == V_UNKNOWN, "a car outside the view is unknown (its box stays)");
    }
    {
        Scene s;
        auto car = box_at(0.f, -20.f, 2.5f, 8.f, 3.f);  // behind the camera
        VehVerdict r = judge_box(cam, s.image(), s.L, car, 1);
        check(r.v == V_UNKNOWN, "a car behind the camera is unknown");
    }
    {
        Scene s;
        auto car = box_at(0.f, 5.f, 2.5f, 6.f, 3.f);  // 5 m ahead: its box lands low in the picture, in the cab
        VehVerdict r = judge_box(cam, s.image(), s.L, car, 1);
        check(r.v != V_HIDDEN, "a car whose box is mostly on the cab is never judged hidden");
    }
    {
        Scene s;
        auto car = box_at(0.f, 150.f, 2.5f, 8.f, 3.f);
        // a car on a crest: sky all round its box, its own surface painted
        double u0, v0, u1, v1;
        screen_of(car, u0, v0, u1, v1);
        s.fill(u0 - 0.05, v0 - 0.05, u1 + 0.05, v1 + 0.05, 0.f);
        paint_vehicle(s, car, 150.0);
        VehVerdict r = judge_box(cam, s.image(), s.L, car, 1);
        check(r.v == V_VISIBLE, "a car seen against the sky is visible");
    }
    // ---- is it a finished picture? ----
    {
        Scene s;
        for (auto &v : s.d) if (v == 0.f) v = 0.0154f;  // no sky: every pixel above the horizon holds a flat layer, as in the half-drawn reads
        SceneCheck c = check_scene(s.image(), s.L);
        check(!c.valid, "no sky anywhere (a flat layer instead): not a finished picture");
    }
    {
        Scene s;
        for (int y = 0; y < H; y += 2) for (int x = 0; x < W; x += 3) s.d[(size_t)y * W + x] = (x % 2) ? 2.5e36f : -1.7e30f;  // reused memory
        SceneCheck c = check_scene(s.image(), s.L);
        check(!c.valid && c.bad > kMaxBad, "values around +-1e36: not a finished picture");
    }
    {
        Scene s;
        for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) if (s.d[(size_t)y * W + x] > 0.9f) s.d[(size_t)y * W + x] = 0.f;  // no cab
        SceneCheck c = check_scene(s.image(), s.L);
        check(!c.valid, "no cab in view (not the cab camera): not usable");
    }
    {
        Scene s;
        s.plane(0.0, 0.40, 1.0, 0.88, 9.0);  // a wall seen head-on fills half the picture with one depth: still a finished picture
        SceneCheck c = check_scene(s.image(), s.L);
        check(c.valid && c.plateau > 0.3f, "a wall seen head-on (one flat layer over half the picture) is still a finished picture");
    }
    {
        Scene s;
        s.fill(0.0, 0.0, 1.0, 0.55, 0.f);
        s.plane(0.0, 0.0, 1.0, 0.56, 20.0);  // a building face covering all the sky (the upper 55 % of the picture): nothing to tell a finished picture from the cab-only reads
        check(!check_scene(s.image(), s.L).valid, "sky completely covered: refused (the boxes simply stay)");
        {   // a street scene: buildings over most of the sky (the real game gave 7.8 % of the upper rows, which a limit of 8 % refused)
            Scene s2;
            s2.plane(0.08, 0.0, 1.0, 0.56, 20.0);
            SceneCheck c2 = check_scene(s2.image(), s2.L);
            printf("      street with a little sky: sky_top %.3f\n", c2.sky_top);
            check(c2.valid && c2.sky_top > 0.05f && c2.sky_top < 0.12f, "a street with only a little sky (about 8 % of the upper rows) is still a finished picture");
            Scene s3;
            s3.plane(0.01, 0.0, 1.0, 0.56, 20.0);
            check(!check_scene(s3.image(), s3.L).valid, "with next to no sky (about 1 %) it is refused");
        }
    }
    {
        Scene s;
        for (int x = 0; x < W; x += 5) for (int y = 10; y < 40; y += 3) s.d[(size_t)y * W + x] = std::nanf("");
        SceneCheck c = check_scene(s.image(), s.L);
        check(!c.valid, "NaNs in the picture: rejected");
    }
    // a D32_FLOAT_S8X24 image has 8-byte pixels
    {
        Scene s;
        std::vector<float> wide((size_t)W * H * 2, 0.f);
        for (size_t i = 0; i < (size_t)W * H; i++) wide[i * 2] = s.d[i];
        DepthImage im; im.base = (const uint8_t *)wide.data(); im.pitch = W * 8; im.w = W; im.h = H; im.px_bytes = 8;
        check(check_scene(im, s.L).valid, "8-byte pixels (depth + stencil) read the same");
        auto car = box_at(0.f, 100.f, 2.5f, 8.f, 3.f);
        for (auto &v : s.d) (void)v;
        paint_vehicle(s, car, 100.0);
        for (size_t i = 0; i < (size_t)W * H; i++) wide[i * 2] = s.d[i];
        check(judge_box(cam, im, s.L, car, 1).v == V_VISIBLE, "... and are judged the same");
    }
}

static void camera_tests() {
    uint8_t b[kCameraBytes] = {};
    float fov = 71.f, px = 10.f, py = 2.f, pz = 20.f, q[4] = {1, 0, 0, 0}, m[16] = {};
    m[0] = 1.0515f; m[5] = 1.8693f; m[10] = -1.00025f; m[11] = -0.40005f; m[14] = -1.f;
    int16_t cx = 111, cz = 73;
    memcpy(b, &fov, 4); memcpy(b + 4, &px, 4); memcpy(b + 8, &py, 4); memcpy(b + 12, &pz, 4); memcpy(b + 16, &cx, 2); memcpy(b + 18, &cz, 2);
    memcpy(b + 20, q, 16); memcpy(b + 36, m, 64);
    Camera c;
    check(parse_camera(b, sizeof b, c) && std::fabs(c.x - (111 * 512.0 + 10)) < 1e-9 && std::fabs(c.z - (73 * 512.0 + 20)) < 1e-9 && std::fabs(c.near_m - 0.2f) < 1e-3f, "a camera block parses: world = sector * 512 + position, near plane 0.2 m");
    float nan = std::nanf("");
    memcpy(b + 24, &nan, 4);
    check(!parse_camera(b, sizeof b, c), "a camera block with a NaN is refused");
    memcpy(b + 24, &q[1], 4);
    float zero[4] = {0, 0, 0, 0};
    memcpy(b + 20, zero, 16);
    check(!parse_camera(b, sizeof b, c), "a zero rotation is refused");
    memcpy(b + 20, q, 16);
    check(!parse_camera(b, 50, c), "a short block is refused");
    float bad_m = 0.f;
    memcpy(b + 36, &bad_m, 4);
    check(!parse_camera(b, sizeof b, c), "a projection without a field of view is refused");
}

static void tracker_tests() {
    HiddenTracker t;
    auto vv = [](int key, Verdict v) { VehVerdict r; r.key = key; r.v = v; return r; };
    t.update({vv(1, V_HIDDEN)}, 1000);
    check(!t.hidden(1), "one hidden read does not hide a box yet");
    t.update({vv(1, V_HIDDEN)}, 1100);
    check(t.hidden(1), "two in a row do");
    t.update({vv(1, V_UNCLEAR)}, 1200);
    check(t.hidden(1), "one unclear read keeps it hidden");
    t.update({vv(1, V_UNCLEAR)}, 1300);
    check(!t.hidden(1), "two unclear reads bring it back");
    t.update({vv(1, V_HIDDEN)}, 1400);
    t.update({vv(1, V_HIDDEN)}, 1500);
    check(t.hidden(1), "hidden again");
    t.update({vv(1, V_VISIBLE)}, 1600);
    check(!t.hidden(1), "one visible read brings it back at once");
    t.update({vv(2, V_HIDDEN)}, 1700); t.update({vv(2, V_UNKNOWN), vv(1, V_HIDDEN)}, 1800);
    check(!t.hidden(2), "an unknown read neither hides nor shows (and does not count towards hidden)");
    t.update({vv(3, V_HIDDEN)}, 2000); t.update({vv(3, V_HIDDEN)}, 2100);
    check(t.hidden(3), "vehicle 3 hidden");
    t.update({vv(4, V_VISIBLE)}, 3700);
    check(!t.hidden(3) && t.count() == 1, "a vehicle not seen for 1.5 s counts as visible and is forgotten");
    t.update({vv(5, V_HIDDEN)}, 4000); t.update({vv(6, V_HIDDEN)}, 4100); t.update({vv(5, V_HIDDEN)}, 4200); t.update({vv(6, V_HIDDEN)}, 4300);
    auto keys = t.hidden_keys();
    check(keys.size() == 2 && keys[0] == 5 && keys[1] == 6, "the hidden keys come out sorted");
    t.expire(9999);
    check(t.hidden_keys().empty(), "with no valid read for a while nothing is hidden");
    {
        HiddenTracker f;
        f.update({vv(1, V_HIDDEN)}, 100); f.update({vv(1, V_HIDDEN)}, 200);
        check(f.flips() == 1, "the tracker counts a flip when a vehicle becomes hidden");
        f.update({vv(1, V_VISIBLE)}, 300); f.update({vv(1, V_HIDDEN)}, 400);
        check(f.flips() == 2, "and when it comes back (a single hidden read after that is no flip)");
    }
}

// ---- the engine: hidden vehicles and the fades ---------------------------------------------------------------------------

static void engine_tests() {
    Engine e;
    e.s.vignette = false;  // these tests are about hidden vehicles and fades
    e.s.fade_in_ms = 100.f; e.s.fade_out_ms = 300.f;  // the defaults
    const float WZ[3] = {-3.2f, 0.6f, 1.9f};
    TruckIn t;
    t.x = 1000; t.y = 50; t.z = -2000; t.high_beam = true; t.wheel_count = 6;
    for (int i = 0; i < 6; i++) t.wheels[i] = V3{(i % 2) ? 0.95f : -0.95f, 0.5f, WZ[i / 2]};
    std::vector<uint8_t> blk(kTrafficBytes, 0);
    auto put = [&](int slot, float lateral, float ahead, int id) {  // a car of 1.9 x 1.5 x 4.4 m, `ahead` m in front of the truck's origin
        float f[10] = {(float)t.x + lateral, (float)t.y + 0.75f, (float)t.z - ahead, 0.f, 0.f, 0.f, 1.f, 1.9f, 1.5f, 4.4f};
        uint8_t *r = blk.data() + (size_t)slot * kRecordBytes;
        memcpy(r, f, sizeof f);
        int16_t i16 = (int16_t)id;
        memcpy(r + 50, &i16, 2);
    };
    put(0, 0.f, 40.f, 500);
    const int key = 500 * 4;
    StepResult r;
    int strength = 0;
    for (int i = 0; i < 12; i++) { e.step(t, blk.data(), 16.f, r); strength = r.boxes.empty() ? 0 : r.boxes[0].strength; }
    check(r.boxes.size() == 1 && strength == 255, "a car in view: its box has faded in to full strength");
    e.hidden = {key};
    for (int i = 0; i < 5; i++) e.step(t, blk.data(), 16.f, r);
    check(r.boxes.size() == 1 && r.hidden_skipped == 1 && r.fading == 1 && r.boxes[0].strength < 255 && r.boxes[0].strength > 100, "hidden: its box is fading out (not cut)");
    e.hidden.clear();
    e.step(t, blk.data(), 16.f, r);
    check(r.boxes.size() == 1 && r.boxes[0].strength == 255 && r.fading == 0, "in view again while still fading: the box is back at full strength at once");
    e.hidden = {key};
    for (int i = 0; i < 40; i++) e.step(t, blk.data(), 16.f, r);
    check(r.boxes.empty() && r.hidden_skipped == 1, "hidden for 0.6 s: no box left");
    e.hidden.clear();
    e.step(t, blk.data(), 16.f, r);
    check(r.boxes.size() == 1 && r.boxes[0].strength == 255, "in view again after the box was gone: full strength at once, no fade-in");
    e.step(t, blk.data(), 16.f, r);
    check(r.boxes.size() == 1 && r.boxes[0].strength == 255, "and it stays");
    put(1, 4.f, 60.f, 501);
    e.step(t, blk.data(), 16.f, r);
    int s501 = 0;
    for (const auto &b : r.boxes) if (b.strength < 255) s501 = b.strength;
    check(r.boxes.size() == 2 && s501 > 30 && s501 < 60, "a car that was never hidden still fades in (16 of 100 ms)");
    e.s.demo = true;
    e.hidden = {key, 501 * 4};
    e.step(t, blk.data(), 16.f, r);
    check(r.hidden_skipped == 0, "demo mode ignores the hidden list");
    e.s.demo = false;
    e.hidden.clear();
    e.step(t, blk.data(), 16.f, r);
    // the high beam off clears what was remembered: nothing comes back "instantly" later by accident
    e.hidden = {key};
    e.step(t, blk.data(), 16.f, r);
    t.high_beam = false;
    e.step(t, blk.data(), 16.f, r);
    t.high_beam = true;
    e.hidden.clear();
    e.step(t, blk.data(), 16.f, r);
    int sn = r.boxes.empty() ? 0 : r.boxes[0].strength;
    check(r.boxes.size() >= 1 && sn < 255, "after the high beam went off and on, boxes fade in as ever (nothing remembered)");
}

// ---- the side vignette ------------------------------------------------------------------------------------------------------

static void vignette_tests() {
    Engine e;
    check(!e.s.vignette, "the vignette is off by default (the stock mask has no extra light outside +-10 degrees: it would change nothing)");
    e.s.vignette = true;
    e.s.fade_in_ms = 0.f; e.s.fade_out_ms = 0.f;
    const float WZ[3] = {-3.2f, 0.6f, 1.9f};
    TruckIn t;
    t.x = 1000; t.y = 50; t.z = -2000; t.high_beam = true; t.wheel_count = 6;
    for (int i = 0; i < 6; i++) t.wheels[i] = V3{(i % 2) ? 0.95f : -0.95f, 0.5f, WZ[i / 2]};
    std::vector<uint8_t> blk(kTrafficBytes, 0);
    int n = 0;
    auto put = [&](float lateral, float ahead) {
        float f[10] = {(float)t.x + lateral, (float)t.y + 0.75f, (float)t.z - ahead, 0.f, 0.f, 0.f, 1.f, 1.9f, 1.5f, 4.4f};
        uint8_t *r = blk.data() + (size_t)n * kRecordBytes;
        memcpy(r, f, sizeof f);
        int16_t id = (int16_t)(700 + n);
        memcpy(r + 50, &id, 2);
        n++;
    };
    StepResult r;
    e.step(t, nullptr, 16.f, r);
    const float ppd = e.s.lamp.pixels_per_degree();
    check(r.vignette_left > 100 && r.vignette_left < 220 && r.vignette_right > 420 && r.vignette_right < 540, "the vignette's full dimming ends at the cone: left and right of the middle of the mask");
    const float lit = (r.vignette_right - r.vignette_left) / ppd;
    printf("      cone: fully dimmed up to x=%d and from x=%d: %.1f degrees between (30 degrees cone plus the soft edges)\n", r.vignette_left, r.vignette_right, lit);
    check(lit > 30.f && lit < 40.f, "...and what stays fully lit is the 30 degree cone plus its soft edges");
    check(std::abs((r.vignette_left + r.vignette_right) / 2 - 320) < 12, "the cone is centred on the mask");
    bool hard_l = false, hard_r = false, ok_fill = true;
    for (const auto &b : r.boxes) { hard_l |= b.box.x0 == 0 && b.edge == 0 && b.box.x1 == r.vignette_left; hard_r |= b.box.x1 == kMaskW && b.edge == 0 && b.box.x0 == r.vignette_right; ok_fill &= b.fill == 1 && b.strength == 255 && b.box.y0 == 0 && b.box.y1 == kMaskH; }
    check(r.boxes.size() == 4 && hard_l && hard_r && ok_fill, "four boxes (a hard one and a soft strip per side), full height, the low-beam picture, nothing at the outer mask edge fades");
    check(r.boxes.size() == 4 && r.vignette_skipped == 0, "no vehicle block (no ETS2LA plugin): the dimmed sides are drawn all the same");
    // vehicles: one straight ahead, one far to the side at a junction, one at the cone's edge
    put(0.f, 40.f);      // straight ahead
    put(30.f, 60.f);     // 26 degrees to the right: outside the cone
    put(-16.f, 30.f);    // 28 degrees to the left: outside the cone, still inside the beam
    put(15.f, 60.f);     // 14 degrees: at the cone's edge
    e.step(t, blk.data(), 16.f, r);
    printf("      in_range %d drawn %zu skipped %d boxes %zu\n", r.in_range, r.drawn.size(), r.vignette_skipped, r.boxes.size());
    for (const auto &d : r.drawn) printf("        drawn id %d box x %d-%d y %d-%d\n", d.id, d.box.x0, d.box.x1, d.box.y0, d.box.y1);
    check(r.in_range == 4 && r.vignette_skipped == 2, "two of the four vehicles lie wholly in a dimmed side: no box of their own");
    check(r.drawn.size() == 2 && r.boxes.size() == 4 + 2, "the one straight ahead and the one at the cone's edge keep theirs (on top of the four vignette boxes)");
    e.s.demo = true;
    e.step(t, blk.data(), 16.f, r);
    check(r.vignette_skipped == 0 && r.drawn.size() == 4, "demo mode still shows a wedge to every vehicle");
    e.s.demo = false;
    t.high_beam = false;
    e.step(t, blk.data(), 16.f, r);
    check(r.boxes.empty(), "high beam off: no vignette, nothing");
    t.high_beam = true;
    e.s.vignette = false;
    e.step(t, blk.data(), 16.f, r);
    check(r.vignette_skipped == 0 && r.drawn.size() == 4 && r.boxes.size() == 4, "Vignette false: only the vehicles' boxes, as before");
    e.s.vignette = true;
    e.s.vignette_cone_deg = 60.f;
    e.step(t, blk.data(), 16.f, r);
    check(r.vignette_skipped == 0 && r.vignette_left < 60, "a wider cone (60 degrees) leaves only a thin dimmed strip: the side vehicles keep their boxes");
    e.s.vignette_cone_deg = 30.f; e.s.vignette_soft_deg = 0.f;
    e.step(t, blk.data(), 16.f, r);
    check(r.boxes.size() == 2 + 2 && r.vignette_skipped == 2, "no soft edge: one hard box per side");
    Settings a; a.vignette = true; a.vignette_cone_deg = 22.f; a.vignette_soft_deg = 1.5f;
    Settings b2; std::string err;
    check(b2.from_json(a.to_json(), err) && b2.vignette && b2.vignette_cone_deg == 22.f && b2.vignette_soft_deg == 1.5f, "the vignette keys write out and read back (Vignette, VignetteConeDeg, VignetteSoftDeg)");
}

// The stock high-beam mask against the low-beam picture a box shows: where can a box change anything at all?
static void mask_zone_tests(const std::string &dir) {
    const int W = 640, H = 320;
    std::vector<uint8_t> mask(W * H * 4), low(W * H);
    FILE *f = fopen((dir + "\\..\\..\\probe\\mask_src\\material\\custom\\trucklight_mask_high.dds").c_str(), "rb");
    bool ok = f && fseek(f, 148, SEEK_SET) == 0 && fread(mask.data(), 1, mask.size(), f) == mask.size();
    if (f) fclose(f);
    FILE *g = fopen((dir + "\\..\\..\\beam\\lowfill.bin").c_str(), "rb");
    ok = ok && g && fread(low.data(), 1, low.size(), g) == low.size();
    if (g) fclose(g);
    check(ok, "the stock high-beam mask and the low-beam picture are there");
    if (!ok) return;
    int x0 = W, x1 = -1, y0 = H, y1 = -1;
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++)
            if (mask[(y * W + x) * 4 + 1] > low[y * W + x] + 12) { x0 = std::min(x0, x); x1 = std::max(x1, x); y0 = std::min(y0, y); y1 = std::max(y1, y); }
    printf("      the high beam adds light only in columns %d-%d, rows %d-%d (of 640 x 320)\n", x0, x1, y0, y1);
    check(x0 > 200 && x1 < 440 && y0 > 60 && y1 < 180, "the stock high beam adds light only in about +-10 degrees: a box (the low-beam picture) outside it changes no pixel");
    Settings s;
    const float ppd = s.lamp.pixels_per_degree();
    check((320 - x0) / ppd < 12.f && (x1 - 320) / ppd < 12.f, "...which is well inside the 30 degree cone of the vignette");

    // The wide mask (probe\\make_wide_mask.py, +-15 degrees): the same picture with the extra light stretched sideways.
    std::vector<uint8_t> wide(W * H * 4);
    FILE *w = fopen((dir + "\\..\\..\\probe\\wide15\\mask_src\\material\\custom\\trucklight_mask_high.dds").c_str(), "rb");
    const bool wok = w && fseek(w, 148, SEEK_SET) == 0 && fread(wide.data(), 1, wide.size(), w) == wide.size();
    if (w) fclose(w);
    if (!wok) { printf("skip  wide mask (probe\\wide15 not built)\n"); return; }
    int wx0 = W, wx1 = -1, wy0 = H, wy1 = -1, below = 0, sig = 0, same_x = 0, peak_old = 0, peak_new = 0;
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) {
            const int i = (y * W + x) * 4, n = wide[i + 1], l = low[y * W + x];
            if (n > l + 12) { wx0 = std::min(wx0, x); wx1 = std::max(wx1, x); wy0 = std::min(wy0, y); wy1 = std::max(wy1, y); }
            below += n < l;
            same_x += wide[i + 3] == mask[i + 3];
            peak_old = std::max(peak_old, (int)mask[i + 1]); peak_new = std::max(peak_new, n);
        }
    for (int i = 0; i < 8; i++) sig += wide[i * 4 + 3] == "MATRIXv1"[i];
    printf("      the wide mask adds light in columns %d-%d, rows %d-%d (stock %d-%d, %d-%d)\n", wx0, wx1, wy0, wy1, x0, x1, y0, y1);
    check(sig == 8 && same_x == W * H, "the wide mask keeps the hidden signature and the X byte of every pixel (the DLL finds it the same way)");
    check(below == 0, "the wide mask is never darker than the low-beam picture");
    check(peak_new == peak_old, "the wide mask is never brighter than the stock high beam's peak");
    check(wy0 == y0 && wy1 == y1, "the wide mask lights the same rows as the stock one");
    check(std::fabs((wx0 - 320) / ppd) > 13.f && std::fabs((wx0 - 320) / ppd) < 16.f && (wx1 + 1 - 320) / ppd > 13.f && (wx1 + 1 - 320) / ppd < 16.f, "the wide mask's lit zone reaches about +-15 degrees");
}


// ---- the cornering light (corner.h) ------------------------------------------------------------------------------------
// The picture on the real masks (the stock one and the wide one the game has now), and how far into a bend the beam reaches.
static void corner_tests(const std::string &dir) {
    using namespace mxc;
    const int W = 640, H = 320;
    std::vector<uint8_t> stock(W * H * 4), wide(W * H * 4), low(W * H);
    auto load = [&](const std::string &p, uint8_t *dst, size_t n, long skip) {
        FILE *f = fopen(p.c_str(), "rb");
        const bool ok = f && fseek(f, skip, SEEK_SET) == 0 && fread(dst, 1, n, f) == n;
        if (f) fclose(f);
        return ok;
    };
    const bool ok = load(dir + "\\..\\..\\probe\\mask_src\\material\\custom\\trucklight_mask_high.dds", stock.data(), stock.size(), 148) &&
                    load(dir + "\\..\\..\\probe\\wide15\\mask_src\\material\\custom\\trucklight_mask_high.dds", wide.data(), wide.size(), 148) &&
                    load(dir + "\\..\\..\\beam\\lowfill.bin", low.data(), low.size(), 0);
    check(ok, "corner: the stock mask, the wide mask and the low-beam picture are there");
    if (!ok) return;
    const float FOV = 65.f;
    // the lit zone's edges in degrees: where the picture is clearly brighter than the low beam (as the DLL finds it)
    auto zone = [&](const std::vector<uint8_t> &px, float &a0, float &a1, int &peak_x) {
        int x0 = W, x1 = -1, best = -1;
        peak_x = -1;
        for (int y = 1; y < H; y++)
            for (int x = 0; x < W; x++) {
                const int e = px[((size_t)y * W + x) * 4 + 1] - low[(size_t)y * W + x];
                if (e > CornerMask::kThresh) { x0 = std::min(x0, x); x1 = std::max(x1, x); }
            }
        // the brightest column of the row with the most extra light
        int brow = 1, bsum = -1;
        for (int y = 1; y < H; y++) {
            int sum = 0;
            for (int x = 0; x < W; x++) sum += std::max(0, px[((size_t)y * W + x) * 4 + 1] - low[(size_t)y * W + x]);
            if (sum > bsum) { bsum = sum; brow = y; }
        }
        for (int x = 0; x < W; x++) {
            const int e = px[((size_t)brow * W + x) * 4 + 1] - low[(size_t)brow * W + x];
            if (e > best) { best = e; peak_x = x; }
        }
        a0 = CornerMask::ang(x0 - 0.5f, W, FOV);
        a1 = CornerMask::ang(x1 + 0.5f, W, FOV);
    };
    for (int which = 0; which < 2; which++) {
        const std::vector<uint8_t> &orig = which ? wide : stock;
        const char *nm = which ? "wide" : "stock";
        CornerMask cm;
        cm.init(orig.data(), low.data(), W, H);
        char m[200];
        snprintf(m, sizeof m, "corner (%s mask): lit zone found (%s)", nm, cm.why);
        check(cm.ok, m);
        if (!cm.ok) continue;
        float a0, a1;
        int pk;
        zone(orig, a0, a1, pk);
        const float pk_deg = CornerMask::ang((float)pk, W, FOV);
        std::vector<uint8_t> out = orig;
        // straight: the game's mask, byte for byte, in both styles
        bool same = true;
        for (int st = 0; st < 2; st++) { out = orig; cm.build(orig.data(), 0.f, st, FOV, out.data()); same = same && out == orig; }
        snprintf(m, sizeof m, "corner (%s): 0 degrees is the game's mask byte for byte (zone %.1f to %.1f deg)", nm, a0, a1);
        check(same, m);
        auto never_below_low = [&](const std::vector<uint8_t> &px) {
            int bad = 0, peak = 0, opeak = 0;
            for (int i = 0; i < W * H; i++) {
                bad += px[i * 4 + 1] < std::min(low[i], orig[i * 4 + 1]);
                bad += px[i * 4] != px[i * 4 + 1] || px[i * 4 + 2] != px[i * 4 + 1] || px[i * 4 + 3] != orig[i * 4 + 3];
                peak = std::max(peak, (int)px[i * 4 + 1]); opeak = std::max(opeak, (int)orig[i * 4 + 1]);
            }
            return bad == 0 && peak <= opeak;
        };
        for (float e : {8.f, -8.f, 15.f}) {
            out = orig;
            cm.build(orig.data(), e, 0, FOV, out.data());
            float b0, b1;
            int bp;
            zone(out, b0, b1, bp);
            bool other_side_same = true;
            const int xc = (cm.x0 + cm.x1) / 2;
            for (int y = 0; y < H; y++)
                for (int x = 0; x < W; x++)
                    if ((e > 0 && x < xc) || (e < 0 && x > xc + 1)) other_side_same = other_side_same && out[((size_t)y * W + x) * 4 + 1] == orig[((size_t)y * W + x) * 4 + 1];
            const float moved = e > 0 ? b1 - a1 : a0 - b0, stayed = e > 0 ? b0 - a0 : b1 - a1;
            snprintf(m, sizeof m, "corner (%s), widen %+g deg: the edge on that side moves %.2f deg out, the other edge %.2f, the other half untouched", nm, e, moved, stayed);
            check(std::fabs(moved - std::fabs(e)) < 0.6f && std::fabs(stayed) < 0.05f && other_side_same, m);
            snprintf(m, sizeof m, "corner (%s), widen %+g deg: never below the low-beam picture, never above the peak, grey, X bytes kept", nm, e);
            check(never_below_low(out), m);
            snprintf(m, sizeof m, "corner (%s), widen %+g deg: the brightest spot stays put (%.1f -> %.1f deg)", nm, e, pk_deg, CornerMask::ang((float)bp, W, FOV));
            check(std::fabs(CornerMask::ang((float)bp, W, FOV) - pk_deg) < 1.f, m);
        }
        for (float e : {8.f, -6.f}) {
            out = orig;
            cm.build(orig.data(), e, 1, FOV, out.data());
            float b0, b1;
            int bp;
            zone(out, b0, b1, bp);
            // where the extra light is, on average (the brightest column is no guide here: the peak cap makes a plateau on the right)
            auto centre = [&](const std::vector<uint8_t> &px) {
                double sw = 0, sa = 0;
                for (int y = 1; y < H; y++)
                    for (int x = 0; x < W; x++) {
                        const int ex = std::max(0, px[((size_t)y * W + x) * 4 + 1] - low[(size_t)y * W + x]);
                        sw += ex; sa += ex * CornerMask::ang((float)x, W, FOV);
                    }
                return sw > 0 ? (float)(sa / sw) : 0.f;
            };
            const float c_moved = centre(out) - centre(orig);
            snprintf(m, sizeof m, "corner (%s), swivel %+g deg: both edges and the light's centre move with it (%.2f, %.2f, %.2f)", nm, e, b0 - a0, b1 - a1, c_moved);
            check(std::fabs(b0 - a0 - e) < 0.6f && std::fabs(b1 - a1 - e) < 0.6f && std::fabs(c_moved - e) < 1.f, m);
            snprintf(m, sizeof m, "corner (%s), swivel %+g deg: never below the low-beam picture, never above the peak", nm, e);
            check(never_below_low(out), m);
        }
        // rows without extra light are never written
        out.assign(orig.size(), 0x5A);
        cm.build(orig.data(), 10.f, 0, FOV, out.data());
        bool untouched = cm.r0 >= 1;
        for (int y = 0; y < H; y++)
            if (y < cm.r0 || y >= cm.r1)
                for (int x = 0; x < W * 4; x++) untouched = untouched && out[(size_t)y * W * 4 + x] == 0x5A;
        snprintf(m, sizeof m, "corner (%s): only rows %d-%d are drawn (the signature row 0 never)", nm, cm.r0, cm.r1 - 1);
        check(untouched, m);
    }
    {
        std::vector<uint8_t> flat(W * H * 4, 0);
        CornerMask cm;
        cm.init(flat.data(), low.data(), W, H);
        check(!cm.ok, "corner: a mask with no lit zone gets no cornering light");
        cm.init(stock.data(), nullptr, W, H);
        check(!cm.ok, "corner: without the low-beam picture, no cornering light");
    }

    // ---- how far into the bend ----
    CornerSettings s;
    s.min_speed_kmh = 60.f; s.max_deg = 15.f; s.source = 0;  // the numbers below were worked out for these
    const float L = 4.45f;  // the harness truck's wheelbase
    auto steer_for = [&](float radius_right) { CornerIn in; in.have_steer = true; in.wheelbase_m = L; in.steer_rad = -std::atan(L / radius_right); return in; };
    auto settle = [&](CornerLight &c, CornerIn in, float kmh, int frames = 200) { in.speed_ms = kmh / 3.6f; float o = 0; for (int i = 0; i < frames; i++) o = c.update(s, in, 16.f); return o; };
    {
        CornerLight c;
        const float o = settle(c, steer_for(250.f), 90.f);
        const float aim = std::atan(25.f * 3.f / (2.f * 250.f)) / kCDeg;
        char m[200];
        snprintf(m, sizeof m, "corner: 90 km/h, a 250 m bend to the right: bend ahead %.2f deg, beam %+.2f deg (2 x (%.2f - 5))", c.aim_deg, o, aim);
        check(std::fabs(c.aim_deg - aim) < 0.01f && std::fabs(o - 2.f * (aim - 5.f)) < 0.01f && std::string(c.source) == "steering", m);
        CornerLight l;
        check(std::fabs(settle(l, steer_for(-250.f), 90.f) + o) < 1e-4f, "corner: the same bend to the left: the same amount, to the left");
    }
    {
        CornerLight c;
        check(settle(c, steer_for(250.f), 55.f) == 0.f && !c.fast, "corner: below 60 km/h nothing, whatever the steering");
        CornerLight d;
        check(settle(d, steer_for(700.f), 90.f) == 0.f && d.aim_deg > 2.f && d.aim_deg < 5.f, "corner: a gentle bend (700 m, about 3 deg ahead) is inside the dead zone: nothing");
        CornerLight e;
        check(settle(e, steer_for(80.f), 90.f) == s.max_deg, "corner: a tight bend: at most CornerMaxDeg (15)");
        CornerLight f;
        CornerIn straight; straight.have_steer = true; straight.wheelbase_m = L;
        check(settle(f, straight, 120.f) == 0.f, "corner: straight at 120 km/h: nothing");
    }
    {
        CornerLight c;
        CornerIn in = steer_for(150.f);
        in.speed_ms = 25.f;
        const float first = c.update(s, in, 100.f);
        check(std::fabs(first - 2.5f) < 1e-4f && c.target_deg > 2.5f, "corner: the beam moves at CornerRateDegS (25 deg/s: 2.5 deg in the first 0.1 s)");
        settle(c, in, 90.f);
        const float full = c.out_deg;
        in.speed_ms = 58.f / 3.6f;
        c.update(s, in, 16.f);
        check(c.fast && c.target_deg > 0.f && full > 0.f, "corner: dropping to 58 km/h keeps it on (3 km/h grace; the shorter look-ahead makes it smaller)");
        in.speed_ms = 56.f / 3.6f;
        float o = 0.f;
        for (int i = 0; i < 100; i++) o = c.update(s, in, 16.f);
        check(o == 0.f && !c.fast, "corner: at 56 km/h it goes back to straight");
    }
    {
        CornerLight c;
        CornerIn in;
        in.have_yaw = true;
        in.yaw_rad_s = 25.f / 200.f;  // a 200 m bend to the LEFT at 90 km/h, as the turn rate (+ left)
        const float o = settle(c, in, 90.f);
        check(o < 0.f && std::string(c.source) == "turn rate" && std::fabs(c.radius_m - 200.f) < 1.f, "corner: no steering value: the turn rate is used (+ left is a bend to the left)");
        CornerSettings y = s;
        y.source = 1;
        CornerLight d;
        CornerIn both = steer_for(400.f);
        both.have_yaw = true; both.yaw_rad_s = -25.f / 150.f;
        both.speed_ms = 25.f;
        for (int i = 0; i < 200; i++) d.update(y, both, 16.f);
        check(std::string(d.source) == "turn rate" && std::fabs(d.radius_m - 150.f) < 1.f && d.out_deg > 0.f, "corner: CornerSource turnrate prefers the turn rate");
    }
    {
        Settings a;
        a.corner.on = false; a.corner.min_speed_kmh = 70; a.corner.deadzone_deg = 3; a.corner.gain = 1.5f; a.corner.max_deg = 12;
        a.corner.lookahead_s = 2.5f; a.corner.rate_deg_s = 15; a.corner.style = 1; a.corner.source = 1;
        Settings b;
        std::string err;
        const bool rt = b.from_json(a.to_json(), err);
        check(rt && !b.corner.on && b.corner.min_speed_kmh == 70 && b.corner.deadzone_deg == 3 && b.corner.gain == 1.5f && b.corner.max_deg == 12 &&
                  b.corner.lookahead_s == 2.5f && b.corner.rate_deg_s == 15 && b.corner.style == 1 && b.corner.source == 1,
              "corner: the nine Corner* keys write out and read back (swivel, turnrate)");
        Settings d;
        check(d.corner.on && d.corner.min_speed_kmh == 15 && d.corner.deadzone_deg == 5 && d.corner.gain == 2 && d.corner.max_deg == 20 && d.corner.style == 0 && d.corner.source == 1,
              "corner: defaults: on, above 15 km/h, dead zone 5 deg, gain 2, at most 20 deg, widen, from the turn rate");
        Settings old;
        check(old.from_json("{\"Mode\": \"matrix\", \"DemoMode\": false}", err) && old.corner.on, "corner: a settings file from before gets it on");
        Settings big;
        check(big.from_json("{\"CornerMaxDeg\": 40, \"CornerStyle\": \"SWIVEL\"}", err) && big.corner.max_deg == 25.f && big.corner.style == 1, "corner: CornerMaxDeg is capped at 25 (the mask ends at 32.5), style names in any case");
        check(d.describe().find("cornering=on(widen from turn rate, above 15km/h, deadzone 5deg") != std::string::npos, "corner: the settings log line says how it is set");
    }
}

// ---- the real reads ------------------------------------------------------------------------------------------------------

static bool load_depth(const std::string &dir, const char *name, std::vector<float> &out) {
    auto b = slurp(dir + "\\" + name);
    if (b.size() != (size_t)W * H * 4) return false;
    out.resize((size_t)W * H);
    memcpy(out.data(), b.data(), b.size());
    return true;
}

static void real_tests(const std::string &dir) {
    std::vector<float> f90, f90b, mask, reused, half3, half5, mid;
    auto cam9 = slurp(dir + "\\cap009.camera.bin"), tr9 = slurp(dir + "\\cap009.traffic.bin");
    auto cam8 = slurp(dir + "\\cap008.camera.bin"), tr8 = slurp(dir + "\\cap008.traffic.bin");
    if (!load_depth(dir, "cap009.f90.f32", f90) || !load_depth(dir, "cap008.f90.f32", f90b) || !load_depth(dir, "cap009.maskdraw.f32", mask) || !load_depth(dir, "cap009.reused.f32", reused) ||
        !load_depth(dir, "cap003.halfdrawn.f32", half3) || !load_depth(dir, "cap005.halfdrawn.f32", half5) || !load_depth(dir, "cap009.midpass.f32", mid) || cam9.size() != 128 || tr9.size() != (size_t)kTrafficBytes ||
        cam8.size() != 128 || tr8.size() != (size_t)kTrafficBytes) {
        printf("skip  real captures (golden_vis\\ not complete: %s)\n", dir.c_str());
        return;
    }
    DepthLayout L;
    auto img = [](std::vector<float> &v) { DepthImage im; im.base = (const uint8_t *)v.data(); im.pitch = W * 4; im.w = W; im.h = H; im.px_bytes = 4; return im; };
    SceneCheck c;
    c = check_scene(img(f90), L);
    printf("      cap009 f90: bad %.4f sky %.3f cab %.3f plateau %.3f  -> %s\n", c.bad, c.sky_top, c.cab, c.plateau, c.why);
    check(c.valid, "real: the finished scene read at 90 % of the frame (cap009) is valid");
    check(check_scene(img(f90b), L).valid, "real: the same in the other capture (cap008)");
    check(check_scene(img(mask), L).valid, "real: the read at the headlight draw of that session is valid too");
    check(check_scene(img(mid), L).valid, "real: the main pass half done is accepted (it only lacks occluders, so it hides less)");
    c = check_scene(img(reused), L);
    printf("      cap009 reused: bad %.4f sky %.3f cab %.3f plateau %.3f  -> %s\n", c.bad, c.sky_top, c.cab, c.plateau, c.why);
    check(!c.valid, "real: memory the game reused (cab + values around 1e36) is refused");
    c = check_scene(img(half3), L);
    printf("      cap003 half-drawn: bad %.4f sky %.3f cab %.3f plateau %.3f  -> %s\n", c.bad, c.sky_top, c.cab, c.plateau, c.why);
    check(!c.valid, "real: the half-drawn read with one flat layer (cap003, earlier session) is refused");
    check(!check_scene(img(half5), L).valid, "real: the half-drawn forest read (cap005) is refused");

    // The verdicts of cap009 (and cap008, a second earlier), checked by eye against the screenshot taken a moment after the capture
    // (shots in the session notes): the lit bus (vehicle 111, 91-100 m) is the one vehicle that stands out; a white car on the grass is
    // vehicle 122; the vehicles at x > 870 px are behind the house and the trees. Cars far down the street whose boxes are in the open
    // (123-125, 114...) are visible in the depth as well: it holds unlit cars too.
    Camera cam, cam2;
    check(parse_camera(cam9.data(), cam9.size(), cam) && parse_camera(cam8.data(), cam8.size(), cam2), "real: the camera blocks of cap009 and cap008 parse");
    struct Run { const char *what; Camera *c; const std::vector<uint8_t> *tr; std::vector<float> *d; };
    Run runs[] = {{"cap009 f90", &cam, &tr9, &f90}, {"cap009 at the headlight draw", &cam, &tr9, &mask}, {"cap008 f90", &cam2, &tr8, &f90b}};
    // vehicles whose boxes sit behind the fence, buildings and trees (all their samples are nearer surfaces) in cap009
    const int hidden_ids[] = {42, 124, 126, 14, 128, 107, 59, 20, 103};
    for (const Run &r : runs) {
        std::vector<VehVerdict> res;
        judge_vehicles(*r.c, r.tr->data(), img(*r.d), L, res);
        auto verdict_of = [&](int id, int slot) { for (auto &v : res) if (v.key == id * 4 + slot) return v.v; return V_UNKNOWN; };
        int hid = 0, vis = 0;
        for (auto &v : res) { hid += v.v == V_HIDDEN; vis += v.v == V_VISIBLE; }
        printf("      %s: %d vehicles judged, %d visible, %d hidden\n", r.what, (int)res.size(), vis, hid);
        std::string w = std::string("real: ") + r.what;
        check(verdict_of(111, 0) == V_VISIBLE, (w + ": the lit bus is visible").c_str());
        int found = 0, wrong = 0;
        for (int id : hidden_ids) { Verdict v = verdict_of(id, 0); found += v == V_HIDDEN; wrong += v == V_VISIBLE; }
        check(wrong == 0, (w + ": none of the vehicles behind the house and trees is called visible").c_str());
        check(found >= 6, (w + ": most of those are called hidden").c_str());
        check(hid >= 8, (w + ": at least 8 hidden in all").c_str());
    }
    {
        std::vector<VehVerdict> res;
        judge_vehicles(cam, tr9.data(), img(f90), L, res);
        for (auto &r : res) printf("      cap009 id %3d slot %d  %6.1f-%6.1f m  veh %2d occl %2d bg %2d unk %2d  %s  box %.0f,%.0f-%.0f,%.0f\n", r.key / 4, r.key % 4, r.zmin, r.zmax, r.veh, r.occl, r.bg, r.unk,
                                    verdict_name(r.v), r.u0 * 1920, r.v0 * 1080, r.u1 * 1920, r.v1 * 1080);
    }
}

// A covered view (a garage door filling the view) has no sky. The gate takes such pictures once several of them agree.
static void covered_view_tests(const std::string &dir) {
    SceneCheck sky_only;  // refused for "no sky" and nothing else
    sky_only.valid = false; sky_only.only_sky_missing = true; sky_only.bad = 0.f; sky_only.sky_top = 0.f; sky_only.cab = 0.45f;
    SceneCheck good; good.valid = true; good.sky_top = 0.17f; good.cab = 0.4f;
    SceneCheck garbage; garbage.valid = false; garbage.only_sky_missing = false; garbage.bad = 0.067f; garbage.sky_top = 0.08f; garbage.cab = 0.4f;
    {
        CoveredViewGate g;
        bool a = g.take(sky_only, 0, 1000), b = g.take(sky_only, 1, 1100), c = g.take(sky_only, 2, 1200), d = g.take(sky_only, 3, 1300), e = g.take(sky_only, 4, 1400);
        check(!a && !b && !c, "covered view: the first three pictures without sky are still refused");
        check(d && e, "covered view: the fourth, from several triggers, is taken (and the ones after it)");
        check(g.taken() == 2, "covered view: the gate counts the pictures it took");
    }
    {
        CoveredViewGate g;
        int took = 0;
        for (int i = 0; i < 40; i++) took += g.take(sky_only, 0, 1000 + i * 50);
        check(took == 0, "covered view: pictures from ONE trigger only are never taken (a half-drawn read is a one-off at one trigger)");
    }
    {
        CoveredViewGate g;
        int took = 0;
        for (int i = 0; i < 12; i++) took += g.take(sky_only, i % 6, 1000 + i * 3000);
        check(took == 0, "covered view: one picture every 3 s is not a streak (4 s window)");
    }
    {
        CoveredViewGate g;
        bool r[8];
        r[0] = g.take(sky_only, 0, 1000); r[1] = g.take(sky_only, 1, 1100); r[2] = g.take(sky_only, 2, 1200);
        g.take(good, 3, 1250);  // sky again: the view is not covered
        r[3] = g.take(sky_only, 4, 1300); r[4] = g.take(sky_only, 5, 1400); r[5] = g.take(sky_only, 0, 1500);
        r[6] = g.take(sky_only, 1, 1600);
        check(!r[3] && !r[4] && !r[5] && r[6], "covered view: a finished picture with sky ends the streak, a new one has to build up again");
    }
    {
        CoveredViewGate g;
        int took = 0;
        for (int i = 0; i < 30; i++) took += g.take(garbage, i % 6, 1000 + i * 40);
        check(took == 0, "covered view: garbage pictures are never taken");
        // and they neither count for nor against a streak
        CoveredViewGate h;
        bool a = h.take(sky_only, 0, 1000), b = h.take(garbage, 1, 1050), c = h.take(sky_only, 1, 1100), d = h.take(garbage, 2, 1150), e = h.take(sky_only, 2, 1200), f = h.take(sky_only, 3, 1300);
        check(!a && !b && !c && !d && !e && f, "covered view: garbage pictures in between neither count nor reset");
    }
    // the check itself: a wall over the whole upper picture is "only the sky is missing"
    const Camera cam = make_camera();
    Scene s;
    s.plane(0.0, 0.0, 1.0, 0.88, 9.0);  // a wall 9 m ahead from the top of the picture down to the cab
    SceneCheck c = check_scene(s.image(), s.L);
    check(!c.valid && c.only_sky_missing, "covered view: a wall filling the view is refused for the sky alone (no garbage, the cab in view)");
    {
        Scene open;
        check(!check_scene(open.image(), open.L).only_sky_missing, "covered view: an open street does not look like a covered one");
        for (auto &v : open.d) if (v > 0.9f) v = 0.f;
        SceneCheck nocab = check_scene(open.image(), open.L);
        check(!nocab.only_sky_missing, "covered view: no cab in view is not the covered view");
    }
    // and judged the way it is meant: a car behind the wall is hidden, a car in front of it is seen
    auto behind = box_at(0.f, 60.f, 2.5f, 8.f, 3.f);
    auto front = box_at(0.f, 7.f, 2.5f, 4.f, 2.f);
    paint_vehicle(s, behind, 60.0);  // (the wall is painted over it by the plane below)
    s.plane(0.0, 0.0, 1.0, 0.88, 9.0);
    paint_vehicle(s, front, 7.0);
    check(judge_box(cam, s.image(), s.L, behind, 1).v == V_HIDDEN, "covered view: a car behind the garage door is hidden");
    check(judge_box(cam, s.image(), s.L, front, 2).v == V_VISIBLE, "covered view: a car in front of it is visible");
    // the real half-drawn reads (flat layer, no sky) from a single trigger are never taken
    std::vector<float> half3, half5;
    if (load_depth(dir, "cap003.halfdrawn.f32", half3) && load_depth(dir, "cap005.halfdrawn.f32", half5)) {
        DepthLayout L;
        auto img = [](std::vector<float> &v) { DepthImage im; im.base = (const uint8_t *)v.data(); im.pitch = W * 4; im.w = W; im.h = H; im.px_bytes = 4; return im; };
        SceneCheck h3 = check_scene(img(half3), L), h5 = check_scene(img(half5), L);
        printf("      half-drawn reads: only_sky_missing %d / %d (cab %.3f / %.3f)\n", (int)h3.only_sky_missing, (int)h5.only_sky_missing, h3.cab, h5.cab);
        CoveredViewGate g;
        int took = 0;
        for (int i = 0; i < 20; i++) took += g.take(i % 2 ? h3 : h5, 0, 1000 + i * 100);
        check(took == 0, "covered view: real half-drawn reads arriving from a single trigger are never taken");
    }
}

int main(int argc, char **argv) {
    std::string dir = argc > 1 ? argv[1] : "golden_vis";
    synthetic_tests();
    camera_tests();
    tracker_tests();
    engine_tests();
    vignette_tests();
    mask_zone_tests(dir);
    corner_tests(dir);
    real_tests(dir);
    covered_view_tests(dir);
    printf("\n%d checks, %d failed\n", checks, failures);
    return failures ? 1 : 0;
}
