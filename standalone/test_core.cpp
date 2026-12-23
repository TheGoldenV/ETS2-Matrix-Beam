// test_core.cpp - checks core.h offline: the settings reader, and the whole matrix pipeline against golden.txt, which
// golden\ wrote by running the real plugin code (Lamp.cs, Fade.cs, Plugin.Parts) and ETS2LA's BaseVehicle on random scenes.
//   test_core.exe [golden\golden.txt]
#include <array>
#include <cstdio>
#include <fstream>
#include <limits>
#include <sstream>
#include <tuple>
#include "core.h"

using namespace mx;

static int failures = 0, checks = 0;
static void check(bool ok, const char *what) {
    checks++;
    printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
    if (!ok) failures++;
}

static std::vector<uint8_t> from_hex(const std::string &h) {
    std::vector<uint8_t> v(h.size() / 2);
    for (size_t i = 0; i < v.size(); i++) v[i] = (uint8_t)strtoul(h.substr(i * 2, 2).c_str(), nullptr, 16);
    return v;
}

static void settings_tests() {
    Settings s;
    std::string err;
    // the user's live file, as written by the plugin (with the demo switch on)
    const char *live = "{\n  \"Mode\": \"matrix\",\n  \"Lamp\": {\n    \"FovDeg\": 65,\n    \"FovIsHorizontal\": true,\n    \"Aspect\": 2,\n    \"AimRightDeg\": 0,\n"
                       "    \"AimUpDeg\": 0,\n    \"LeftAimRightDeg\": 0.855,\n    \"LeftAimUpDeg\": -3.0,\n    \"LeftAimRollDeg\": 0,\n    \"RightAimRightDeg\": -0.855,\n"
                       "    \"RightAimUpDeg\": -3.0,\n    \"RightAimRollDeg\": 0,\n    \"LeftMirrored\": false,\n    \"RightMirrored\": false,\n    \"LampSideM\": 1.045,\n"
                       "    \"LampHeightM\": 0.8223,\n    \"LampBackFromFrontM\": 0.3,\n    \"LampForwardM\": 2.979\n  },\n  \"MatrixMarginDeg\": 1,\n  \"MatrixFromHeightM\": 0,\n"
                       "  \"MatrixBottomMarginDeg\": 0,\n  \"MatrixSoftEdgeDeg\": 0.6,\n  \"MatrixSoftEdgeBottomDeg\": 0.3,\n  \"MatrixFadeInMs\": 100,\n  \"MatrixFadeOutMs\": 300,\n"
                       "  \"RangeM\": 250,\n  \"MinAheadM\": 4,\n  \"MatrixNeedsHighBeam\": true,\n  \"LogPerSecond\": 10,\n  \"DemoMode\": true\n}";
    check(s.from_json(live, err), "the live matrix-beam.json parses");
    check(s.demo && s.mode == "matrix" && s.lamp.has_forward && std::fabs(s.lamp.forward_m - 2.979f) < 1e-6f && std::fabs(s.lamp.l_up + 3.f) < 1e-6f &&
              std::fabs(s.soft_edge_deg - 0.6f) < 1e-6f && s.fade_out_ms == 300.f && s.range_m == 250.f,
          "its values land in the right settings");
    Settings d;
    check(std::fabs(d.lamp.side_m - 1.045f) < 1e-6f && std::fabs(d.margin_deg - 0.6f) < 1e-6f && d.range_m == 170.f && d.road_near_m == 50.f && !d.demo, "the defaults are the tuned Scania S values, demo off");

    Settings c;
    check(c.from_json("// my notes\n{ /* x */ \"mode\": \"OFF\", \"lamp\": { \"FOVDEG\": 70, \"LampForwardM\": null, }, \"matrixmargindeg\": 1.7e0, \"DemoMode\": true, \"Extra\": [1, {\"a\": 2}, \"x\"], }", err),
          "comments, trailing commas, odd key case and arrays are accepted");
    check(c.mode == "OFF" && c.lamp.fov_deg == 70.f && !c.lamp.has_forward && std::fabs(c.margin_deg - 1.7f) < 1e-6f && c.demo, "and read as written");
    Settings bad;
    check(!bad.from_json("{ \"Mode\": ", err) && !err.empty(), "half a file is refused");
    check(!bad.from_json("[1,2]", err), "a file that is not an object is refused");
    check(!bad.from_json("{ \"a\": 1 } trailing", err), "text after the object is refused");
    Settings keep;
    keep.margin_deg = 2.f;
    keep.from_json("{ \"MatrixMarginDeg\": ", err);
    check(keep.margin_deg == 2.f, "a refused file leaves the settings as they were");

    Settings rt;
    rt.margin_deg = 1.3f; rt.demo = true; rt.lamp.has_forward = false; rt.lamp.l_up = -2.25f; rt.fade_in_ms = 55.f; rt.demo_hotkey = "Ctrl+Shift+F9";
    Settings back;
    check(back.from_json(rt.to_json(), err) && std::fabs(back.margin_deg - 1.3f) < 1e-5f && back.demo && !back.lamp.has_forward && std::fabs(back.lamp.l_up + 2.25f) < 1e-5f &&
              back.fade_in_ms == 55.f && back.demo_hotkey == "Ctrl+Shift+F9",
          "the file written when none exists reads back as the same settings");
}

// The temporary speed rule: high beam covered below MinSpeedKmh (60 by default); matrix beam from that speed, off again 3 km/h under it,
// each only after the speed has held for SpeedGate::kHoldMs.
static void speed_tests() {
    Settings d;
    std::string err;
    check(d.min_speed_kmh == 0.f, "no speed rule by default");
    Settings live;  // the live file has no MinSpeedKmh key: the default must stay
    check(live.from_json("{ \"Mode\": \"matrix\", \"DemoMode\": true, \"RangeM\": 250 }", err) && live.min_speed_kmh == 0.f, "a settings file without MinSpeedKmh has no speed rule");
    Settings set;
    check(set.from_json("{ \"minspeedkmh\": 80 }", err) && set.min_speed_kmh == 80.f, "MinSpeedKmh is read (any key case)");
    Settings rt, back;
    rt.min_speed_kmh = 45.5f;
    check(back.from_json(rt.to_json(), err) && back.min_speed_kmh == 45.5f, "MinSpeedKmh survives the written file");
    check(d.describe().find("min-speed=0km/h") != std::string::npos, "the log's settings line shows the speed rule");

    const float kmh = 1.f / 3.6f;
    // the thresholds, with every tick as long as the hold (so each one decides at once)
    const float H = SpeedGate::kHoldMs;
    SpeedGate g;
    check(!g.update(0.f, 60.f, H) && !g.update(50.f * kmh, 60.f, H) && !g.update(59.9f * kmh, 60.f, H), "below 60 km/h: off");
    check(g.update(60.f * kmh + 0.01f, 60.f, H), "at 60 km/h: on");
    check(g.update(58.f * kmh, 60.f, H) && g.update(57.2f * kmh, 60.f, H), "once on it stays on down to 57 km/h (3 km/h grace)");
    check(!g.update(56.9f * kmh, 60.f, H), "below 57 km/h: off again");
    check(!g.update(58.f * kmh, 60.f, H), "and 58 km/h is not enough to switch it on again");
    check(g.update(61.f * kmh, 60.f, H), "61 km/h: on again");
    check(g.update(-70.f * kmh, 60.f, H), "reversing at 70 km/h counts by its size");
    check(!g.update(0.f, 60.f, H) && !g.on(), "standing still: off");
    check(g.update(0.f, 0.f, 16.f) && g.update(0.f, -5.f, 16.f), "a limit of 0 (or less): no rule, on at once");
    check(!g.update(0.f, 60.f, H), "...and a limit of 60 again at standstill: off after the hold");
    g.update(90.f * kmh, 60.f, H);
    check(!g.update(std::nanf(""), 60.f, 16.f) && !g.update(std::numeric_limits<float>::quiet_NaN(), 60.f, 16.f), "a speed that is not a number: off at once");
    SpeedGate hi;
    check(!hi.update(70.f * kmh, 80.f, H) && hi.update(80.5f * kmh, 80.f, H) && hi.update(77.5f * kmh, 80.f, H) && !hi.update(76.5f * kmh, 80.f, H), "a limit of 80 km/h works the same way");
    SpeedGate low;
    check(low.update(2.01f * kmh, 2.f, H) && low.update(1.5f * kmh, 2.f, H) && !low.update(0.5f * kmh, 2.f, H), "a limit of 2 km/h: the grace is half of it, so standstill is off");
    // the hold: a change needs the speed on the other side for kHoldMs in a row
    SpeedGate fresh_fast, fresh_slow;
    check(fresh_fast.update(90.f * kmh, 60.f, 16.f) && !fresh_slow.update(0.f, 60.f, 16.f), "the very first decision needs no hold");
    SpeedGate w;
    check(!w.update(0.f, 60.f, 100.f), "standing still at the start");
    bool early = false;
    for (int i = 0; i < 14; i++) early |= w.update(70.f * kmh, 60.f, 100.f);
    check(!early && w.update(70.f * kmh, 60.f, 100.f), "on only after 1.5 s at speed");
    bool dropped = false;
    for (int i = 0; i < 14; i++) dropped |= !w.update(40.f * kmh, 60.f, 100.f);  // a 1.4 s dip
    dropped |= !w.update(58.f * kmh, 60.f, 100.f);
    check(!dropped, "a dip shorter than the hold does not switch it off");
    for (int i = 0; i < 14; i++) dropped |= !w.update(40.f * kmh, 60.f, 100.f);
    check(!dropped, "...and the hold starts again from zero after it");
    check(!w.update(40.f * kmh, 60.f, 100.f), "1.5 s below: off");
    bool spike = false;
    for (int i = 0; i < 10; i++) spike |= w.update(60.5f * kmh, 60.f, 100.f);  // a 1 s spike
    spike |= w.update(59.f * kmh, 60.f, 100.f);
    check(!spike, "a spike shorter than the hold does not switch it on");
    g.reset();
    check(!g.on(), "reset: off");
    const ShmBoxOut c = cover_all();
    check(c.box.x0 == 0 && c.box.y0 == 0 && c.box.x1 == kMaskW && c.box.y1 == kMaskH && c.fill == 1 && c.strength == 255 && c.edge == 0 && c.edge_bottom == 0,
          "the cover: the whole mask, low-beam picture, full strength, no soft edges");

    // coming out from under the cover: the first boxes are at full strength, not fading in from a lit mask
    {
        Engine e;
        TruckIn t;
        t.high_beam = true;
        t.wheel_count = 1;
        t.wheels[0] = V3{0.f, 0.f, -2.f};
        std::vector<uint8_t> block(kTrafficBytes, 0);
        float f[10] = {0.f, 0.75f, -40.f, 0.f, 0.f, 0.f, 1.f, 1.9f, 1.5f, 4.4f};
        memcpy(block.data(), f, sizeof f);
        StepResult r;
        e.step(t, block.data(), 16.f, r);
        const bool fades = r.boxes.size() == 1 && r.boxes[0].strength < 255;
        e.fader.clear();
        e.snap = true;
        e.step(t, block.data(), 16.f, r);
        check(fades && r.boxes.size() == 1 && r.boxes[0].strength == 255 && !e.snap, "after the cover: the box starts at full strength (without the flag it fades in)");
    }
}

struct Tick {
    float dt = 0;
    TruckIn truck;
    std::vector<uint8_t> block;
    int seen = 0, in_range = 0;
    std::vector<std::array<int, 6>> drawn;  // id slot x0 y0 x1 y1
    std::vector<std::array<int, 8>> out;    // x0 y0 x1 y1 strength edge edge_bottom seen
};
struct Scene { int n = 0; std::string settings; std::vector<Tick> ticks; };

static bool near1(int a, int b) { return std::abs(a - b) <= 1; }

static void golden_tests(const char *path) {
    std::ifstream in(path);
    if (!in) { check(false, "golden.txt can be opened (run golden\\ first)"); return; }
    std::vector<Scene> scenes;
    std::string line;
    Scene *sc = nullptr;
    Tick *tk = nullptr;
    int wheels_left = 0;
    while (std::getline(in, line)) {
        std::istringstream ss(line);
        std::string tag;
        ss >> tag;
        if (tag == "SCENE") { scenes.emplace_back(); sc = &scenes.back(); ss >> sc->n; }
        else if (tag == "SETTINGS") { sc->settings = line.substr(9); }
        else if (tag == "TICK") { sc->ticks.emplace_back(); tk = &sc->ticks.back(); ss >> tk->dt; }
        else if (tag == "TRUCK") { int hi; ss >> tk->truck.x >> tk->truck.y >> tk->truck.z >> tk->truck.heading >> tk->truck.pitch >> tk->truck.roll >> hi >> tk->truck.wheel_count; tk->truck.high_beam = hi != 0; wheels_left = 0; }
        else if (tag == "W") { int i = wheels_left++; ss >> tk->truck.wheels[i].x >> tk->truck.wheels[i].y >> tk->truck.wheels[i].z; }
        else if (tag == "BLOCK") { std::string h; ss >> h; tk->block = from_hex(h); }
        else if (tag == "SEEN") ss >> tk->seen >> tk->in_range;
        else if (tag == "D") { std::array<int, 6> a; for (auto &v : a) ss >> v; tk->drawn.push_back(a); }
        else if (tag == "O") { std::array<int, 8> a; for (auto &v : a) ss >> v; tk->out.push_back(a); }
    }
    int ticks = 0, boxes = 0, exact = 0, off1 = 0, bad_drawn = 0, bad_out = 0, bad_seen = 0, bad_count = 0, outs = 0;
    std::string first_bad;
    for (const Scene &s : scenes) {
        Engine eng;
        std::string err;
        if (!eng.s.from_json(s.settings, err)) { check(false, "a golden scene's settings parse"); printf("      %s\n", err.c_str()); continue; }
        eng.s.vignette = false;  // the golden scenes come from the ETS2LA plugin, which has no vignette; core.h's own tests are in test_vis.cpp
        for (const Tick &t : s.ticks) {
            StepResult r;
            eng.step(t.truck, t.block.data(), t.dt, r);
            ticks++;
            auto note = [&](const char *what) { if (first_bad.empty()) { char b[200]; snprintf(b, sizeof b, "scene %d: %s", s.n, what); first_bad = b; } };
            if (r.seen != t.seen) { bad_seen++; note("vehicles with a position differ"); }
            if (r.in_range != t.in_range) { bad_count++; note("vehicles in range differ"); }
            if (r.drawn.size() != t.drawn.size()) { bad_drawn++; note("number of boxes differs"); }
            else {
                for (size_t i = 0; i < r.drawn.size(); i++) {
                    const auto &a = r.drawn[i];
                    const auto &e = t.drawn[i];
                    boxes++;
                    bool same_id = a.id == e[0] && a.slot == e[1];
                    bool is_exact = a.box.x0 == e[2] && a.box.y0 == e[3] && a.box.x1 == e[4] && a.box.y1 == e[5];
                    bool is_near = near1(a.box.x0, e[2]) && near1(a.box.y0, e[3]) && near1(a.box.x1, e[4]) && near1(a.box.y1, e[5]);
                    if (same_id && is_exact) exact++;
                    else if (same_id && is_near) off1++;
                    else { bad_drawn++; note("a box differs by more than 1 px"); }
                }
            }
            // after fading: compared as a set, the order of fading-out boxes may differ
            std::vector<std::array<int, 8>> mine;
            for (const auto &o : r.boxes) mine.push_back({o.box.x0, o.box.y0, o.box.x1, o.box.y1, o.strength, o.edge, o.edge_bottom, 0});
            for (size_t i = 0; i < mine.size() && i < r.faded.size(); i++) mine[i][7] = r.faded[i].seen ? 1 : 0;
            auto theirs = t.out;
            auto key = [](const std::array<int, 8> &a) { return std::make_tuple(-a[7], a[4], a[0], a[1], a[2], a[3]); };
            std::sort(mine.begin(), mine.end(), [&](auto &a, auto &b) { return key(a) < key(b); });
            std::sort(theirs.begin(), theirs.end(), [&](auto &a, auto &b) { return key(a) < key(b); });
            if (mine.size() != theirs.size()) { bad_out++; note("number of faded boxes differs"); }
            else
                for (size_t i = 0; i < mine.size(); i++) {
                    outs++;
                    bool ok = near1(mine[i][0], theirs[i][0]) && near1(mine[i][1], theirs[i][1]) && near1(mine[i][2], theirs[i][2]) && near1(mine[i][3], theirs[i][3]) &&
                              mine[i][4] == theirs[i][4] && mine[i][5] == theirs[i][5] && mine[i][6] == theirs[i][6] && mine[i][7] == theirs[i][7];
                    if (!ok) { bad_out++; note("a faded box differs (strength, edges or position)"); }
                }
        }
    }
    printf("      %zu scenes, %d ticks, %d boxes (%d identical, %d within 1 px), %d faded boxes\n", scenes.size(), ticks, boxes, exact, off1, outs);
    if (!first_bad.empty()) printf("      first difference: %s\n", first_bad.c_str());
    check(!scenes.empty() && ticks > 100 && boxes > 300, "golden.txt holds enough scenes to mean something");
    check(bad_seen == 0, "the same vehicles are found in the block as ETS2LA's own reader sees");
    check(bad_count == 0, "the same vehicles are ahead and in range");
    check(bad_drawn == 0, "every box before fading matches the C# plugin within 1 px, same vehicle, same order");
    check(bad_out == 0, "every box after fading and soft edges matches: strength, edges and place");
    check(boxes > 0 && exact * 100 >= boxes * 95, "at least 95% of the boxes are pixel-identical to the C# result");
}


// The depth gate's distances: along each lamp's own axis (what the game's headlight shader measures), the nearer lamp, the nearest point.
static void gate_tests() {
    using namespace mx;
    Settings st;
    std::vector<LampSpec> lamps = lamps_of(st.lamp, 4.7f);
    // a point 50 m straight down the left lamp's axis: 50 m along it
    {
        const LampSpec &l = lamps[0];
        Q aim = from_ypr(-l.aim_right * kDeg, l.aim_up * kDeg, l.aim_roll * kDeg);
        V3 p = l.pos + transform(V3{0, 0, -50.f}, aim);
        check(std::fabs(lamp_distance(st.lamp, {l}, {p}) - 50.f) < 1e-3f, "gate: a point 50 m down a lamp's axis is 50 m along it");
        V3 side = l.pos + transform(V3{10.f, 0, -50.f}, aim);
        check(std::fabs(lamp_distance(st.lamp, {l}, {side}) - 50.f) < 1e-3f, "gate: 10 m off the axis it is still 50 m along it (not the straight-line 51 m)");
        check(std::fabs(lamp_distance(st.lamp, lamps, {p, l.pos + transform(V3{0, 0, -30.f}, aim)}) - 30.f) < 0.05f, "gate: the nearest of the points counts");
    }
    // the engine: one car 40 m ahead; the box starts the margin before its nearest corner; margin 0 and 10
    uint8_t block[kTrafficBytes] = {};
    TruckIn t;
    t.high_beam = true;
    t.wheel_count = 2;
    t.wheels[0] = {-1, 0.5f, -3.2f};
    t.wheels[1] = {1, 0.5f, -3.2f};
    auto put = [&](float ahead) {
        memset(block, 0, sizeof block);
        float f[10] = {0.f, 0.75f, -ahead, 0, 0, 0, 1, 1.9f, 1.5f, 4.4f};
        memcpy(block, f, sizeof f);
        int16_t id = 7;
        memcpy(block + 50, &id, 2);
    };
    put(40.f);
    auto start = [&](float margin) {
        Engine e;
        e.s.fade_in_ms = 0;
        e.s.gate_margin_m = margin;
        StepResult r;
        e.step(t, block, 16.f, r);
        return r.boxes.size() == 1 ? r.boxes[0].dist : -1.f;
    };
    const float d0 = start(0.f), d3 = start(3.f), d10 = start(10.f);
    // the car's back is at 40 - 2.2 = 37.8 m ahead of the truck's origin, the lamps 2.979 m ahead of it (LampForwardM): ~34.8 m, a little more along the tilted axis
    check(d0 > 34.5f && d0 < 35.5f, ("gate: car 40 m ahead (back at 37.8 m), lamps 2.98 m ahead: starts at " + std::to_string(d0) + " m").c_str());
    check(std::fabs(d3 - (d0 - 3.f)) < 1e-4f && std::fabs(d10 - (d0 - 10.f)) < 1e-4f, "gate: DepthGateMarginM is taken off the start");
    check(start(-5.f) == d0, "gate: a negative margin counts as 0");
    put(12.f);
    check(start(30.f) == 0.f, "gate: a margin past the lamp gives 0 (the box darkens everything, as without the gate)");
    // fading out keeps the last start
    {
        Engine e;
        e.s.fade_out_ms = 300;
        e.s.fade_in_ms = 0;
        put(40.f);
        StepResult r;
        e.step(t, block, 16.f, r);
        const float was = r.boxes.empty() ? -1.f : r.boxes[0].dist;
        memset(block, 0, sizeof block);
        e.step(t, block, 16.f, r);
        check(r.boxes.size() == 1 && r.fading == 1 && r.boxes[0].dist == was && was > 0, "gate: a box fading out keeps its vehicle's start");
    }
    // the vignette's boxes and the cover have none (they darken at every distance)
    {
        Engine e;
        e.s.vignette = true;
        e.s.vignette_cone_deg = 20.f;
        put(40.f);
        StepResult r;
        e.step(t, block, 16.f, r);
        int with = 0, zero = 0;
        for (auto &b : r.boxes) (b.dist > 0 ? with : zero)++;
        check(with == 1 && zero >= 2, "gate: the vignette's boxes start at 0, the car's box at the car");
        check(cover_all().dist == 0.f, "gate: the cover starts at 0");
    }
    // settings
    {
        Settings a;
        a.depth_gate = false; a.gate_margin_m = 4.5f; a.gate_test_m = 25.f; a.gate_hotkey = "Ctrl+Shift+F7"; a.gate_test_hotkey = "Alt+F8";
        Settings b;
        std::string err;
        check(b.from_json(a.to_json(), err) && !b.depth_gate && b.gate_margin_m == 4.5f && b.gate_test_m == 25.f && b.gate_hotkey == "Ctrl+Shift+F7" && b.gate_test_hotkey == "Alt+F8",
              "gate: DepthGate, DepthGateMarginM, DepthGateTestM and the two hotkeys read back");
        Settings d;
        check(d.depth_gate && d.gate_margin_m == 3.f && d.gate_test_m == 0.f && d.gate_hotkey.empty() && d.gate_test_hotkey == "Ctrl+Alt+Shift+F8", "gate: defaults on, 3 m, no test, no on/off hotkey, Ctrl+Alt+Shift+F8 for the test");
        Settings old;
        check(old.from_json("{\"Mode\": \"matrix\"}", err) && old.depth_gate, "gate: a settings file from before the gate gets it on");
        check(a.describe().find("depth-gate=off(margin 4.5m, TEST cut at 25 m)") != std::string::npos, "gate: the log line says how it is set");
    }
}

int main(int argc, char **argv) {
    settings_tests();
    speed_tests();
    gate_tests();
    golden_tests(argc > 1 ? argv[1] : "golden\\golden.txt");
    printf("\n%d checks, %d failed\n%s\n", checks, failures, failures ? "FAILED" : "PASSED");
    return failures ? 1 : 0;
}
