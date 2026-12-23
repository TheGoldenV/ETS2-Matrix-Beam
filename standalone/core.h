// core.h - the matrix beam's own logic for the standalone DLL: where each vehicle ahead lands in the
// 640x320 high-beam mask, how its box fades in and out, and how settings and the ETS2LA vehicle block are read.
//
// No Windows and no game access here, so test_core.cpp can run it offline. It is a port of the ETS2LA plugin
// (plugin\Lamp.cs, Fade.cs, Settings.cs and the matrix branch of Plugin.cs), and golden\ checks it against the
// real C# code and ETS2LA's own BaseVehicle.GetCornersOnGround. Everything stays in float, as System.Numerics does.
#pragma once
#include <algorithm>
#include <atomic>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include "corner.h"
#include <vector>

namespace mx {

constexpr float kPi = 3.14159274f;   // MathF.PI
constexpr float kDeg = kPi / 180.f;  // Lamp.Deg
constexpr int kMaskW = 640, kMaskH = 320;
constexpr int kMaxBoxes = 64;

// ---- System.Numerics, as the C# side computes it --------------------------------------------------

struct V3 { float x = 0, y = 0, z = 0; };
inline V3 operator+(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline V3 operator-(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline V3 operator*(V3 a, float s) { return {a.x * s, a.y * s, a.z * s}; }
inline bool is_zero(V3 a) { return a.x == 0 && a.y == 0 && a.z == 0; }
inline bool finite(V3 a) { return std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z); }
inline V3 lerp(V3 a, V3 b, float t) { return a * (1.0f - t) + b * t; }

struct Q { float x = 0, y = 0, z = 0, w = 1; };
inline Q conj(Q q) { return {-q.x, -q.y, -q.z, q.w}; }
inline Q normalize(Q q) {
    float ls = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    float inv = 1.0f / std::sqrt(ls);
    return {q.x * inv, q.y * inv, q.z * inv, q.w * inv};
}
inline Q from_ypr(float yaw, float pitch, float roll) {  // Quaternion.CreateFromYawPitchRoll
    float sr = std::sin(roll * 0.5f), cr = std::cos(roll * 0.5f);
    float sp = std::sin(pitch * 0.5f), cp = std::cos(pitch * 0.5f);
    float sy = std::sin(yaw * 0.5f), cy = std::cos(yaw * 0.5f);
    return {cy * sp * cr + sy * cp * sr, sy * cp * cr - cy * sp * sr, cy * cp * sr - sy * sp * cr, cy * cp * cr + sy * sp * sr};
}
inline V3 transform(V3 v, Q q) {  // Vector3.Transform(Vector3, Quaternion)
    float x2 = q.x + q.x, y2 = q.y + q.y, z2 = q.z + q.z;
    float wx2 = q.w * x2, wy2 = q.w * y2, wz2 = q.w * z2;
    float xx2 = q.x * x2, xy2 = q.x * y2, xz2 = q.x * z2;
    float yy2 = q.y * y2, yz2 = q.y * z2, zz2 = q.z * z2;
    return {v.x * (1.0f - yy2 - zz2) + v.y * (xy2 - wz2) + v.z * (xz2 + wy2),
            v.x * (xy2 + wz2) + v.y * (1.0f - xx2 - zz2) + v.z * (yz2 - wx2),
            v.x * (xz2 - wy2) + v.y * (yz2 + wx2) + v.z * (1.0f - xx2 - yy2)};
}
// TruckLib.MathExtensions.ToEuler (what ETS2LA uses to turn a vehicle's rotation into its corners): x pitch, y yaw, z roll.
inline V3 to_euler(Q q) {
    q = normalize(q);
    float t = q.x * q.w - q.y * q.z;
    double a, b, c;
    if (t > 0.4995f) { a = 1.5707963267948966; b = 2.0 * std::atan2((double)q.y, (double)q.x); c = 0.0; }
    else if (t < -0.4995f) { a = -1.5707963267948966; b = -2.0 * std::atan2((double)q.y, (double)q.x); c = 0.0; }
    else {
        a = std::asin((double)(2.0f * (q.w * q.x - q.y * q.z)));
        b = std::atan2((double)(2.0f * (q.w * q.y + q.z * q.x)), (double)(1.0f - 2.0f * (q.x * q.x + q.y * q.y)));
        c = std::atan2((double)(2.0f * (q.w * q.z + q.x * q.y)), (double)(1.0f - 2.0f * (q.z * q.z + q.x * q.x)));
    }
    return {(float)a, (float)b, (float)c};
}

// ---- settings --------------------------------------------------------------------------------------

struct JVal { char t = 'n'; bool b = false; double d = 0; std::string s; };  // t: n null, b bool, d number, s string
typedef std::map<std::string, JVal> JMap;                                   // keys lower-cased, nested as "lamp.fovdeg"

inline std::string lower(std::string s) { for (char &c : s) c = (char)std::tolower((unsigned char)c); return s; }

// Reads the settings file's JSON (the same one the ETS2LA plugin uses): comments and trailing commas allowed, keys
// case-insensitive, arrays ignored.
struct JParser {
    const char *p, *e;
    std::string err;
    void ws() {
        for (;;) {
            while (p < e && (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n')) ++p;
            if (p + 1 < e && p[0] == '/' && p[1] == '/') { while (p < e && *p != '\n') ++p; continue; }
            if (p + 1 < e && p[0] == '/' && p[1] == '*') {
                p += 2;
                while (p + 1 < e && !(p[0] == '*' && p[1] == '/')) ++p;
                p = (p + 2 <= e) ? p + 2 : e;
                continue;
            }
            break;
        }
    }
    bool fail(const char *m) { if (err.empty()) err = m; return false; }
    bool str(std::string &out) {  // at the opening quote
        ++p; out.clear();
        while (p < e && *p != '"') {
            if (*p == '\\' && p + 1 < e) {
                ++p;
                switch (*p) {
                    case 'n': out += '\n'; break;
                    case 't': out += '\t'; break;
                    case 'u': if (p + 4 < e) { unsigned v = (unsigned)strtoul(std::string(p + 1, 4).c_str(), nullptr, 16); out += v < 128 ? (char)v : '?'; p += 4; } break;
                    default: out += *p;
                }
                ++p;
            } else out += *p++;
        }
        if (p >= e) return fail("unterminated string");
        ++p;
        return true;
    }
    bool value(const std::string &key, JMap &out, int depth = 0) {
        if (depth > 16) return fail("nested too deep");
        ws();
        if (p >= e) return fail("unexpected end of file");
        if (*p == '{') {
            ++p;
            for (;;) {
                ws();
                if (p < e && *p == '}') { ++p; return true; }
                if (p >= e || *p != '"') return fail("expected a key");
                std::string k;
                if (!str(k)) return false;
                ws();
                if (p >= e || *p != ':') return fail("expected ':'");
                ++p;
                if (!value(key.empty() ? lower(k) : key + "." + lower(k), out, depth + 1)) return false;
                ws();
                if (p < e && *p == ',') { ++p; continue; }
                if (p < e && *p == '}') { ++p; return true; }
                return fail("expected ',' or '}'");
            }
        }
        if (*p == '[') {
            ++p;
            JMap scratch;
            for (;;) {
                ws();
                if (p < e && *p == ']') { ++p; return true; }
                if (!value("", scratch, depth + 1)) return false;
                ws();
                if (p < e && *p == ',') { ++p; continue; }
                if (p < e && *p == ']') { ++p; return true; }
                return fail("expected ',' or ']'");
            }
        }
        JVal v;
        if (*p == '"') { v.t = 's'; if (!str(v.s)) return false; }
        else if (e - p >= 4 && !strncmp(p, "true", 4)) { v.t = 'b'; v.b = true; p += 4; }
        else if (e - p >= 5 && !strncmp(p, "false", 5)) { v.t = 'b'; v.b = false; p += 5; }
        else if (e - p >= 4 && !strncmp(p, "null", 4)) { v.t = 'n'; p += 4; }
        else {
            std::string num(p, std::min<size_t>(40, (size_t)(e - p)));
            char *endp = nullptr;
            double d = strtod(num.c_str(), &endp);
            if (endp == num.c_str()) return fail("unexpected character");
            v.t = 'd'; v.d = d; p += endp - num.c_str();
        }
        if (!key.empty()) out[key] = v;
        return true;
    }
};

inline bool parse_json(const std::string &text, JMap &out, std::string &err) {
    JParser ps{text.data(), text.data() + text.size(), ""};
    ps.ws();
    if (ps.p >= ps.e || *ps.p != '{') { err = "settings file is not a JSON object"; return false; }
    bool ok = ps.value("", out);
    if (ok) { ps.ws(); if (ps.p < ps.e) { ps.fail("text after the closing brace"); ok = false; } }
    if (!ok) err = ps.err;
    return ok;
}

// The headlight model. Defaults are the Scania S with the lamp-aim mod (calibrated 2026-12-11).
struct LampModel {
    float fov_deg = 65.f, aspect = 2.f;
    bool fov_horizontal = true;
    float aim_right = 0.f, aim_up = 0.f;
    float l_right = 0.855f, l_up = -3.0f, r_right = -0.855f, r_up = -3.0f, l_roll = 0.f, r_roll = 0.f;
    bool l_mirrored = false, r_mirrored = false;
    float side_m = 1.045f, height_m = 0.8223f, back_from_front_m = 0.3f;
    bool has_forward = true;
    float forward_m = 2.979f;

    void tans(float &th, float &tv) const {
        float t = std::tan(fov_deg * kPi / 360.f);
        if (fov_horizontal) { th = t; tv = t / aspect; } else { th = t * aspect; tv = t; }
    }
    float pixels_per_degree() const { float th, tv; tans(th, tv); return kMaskW / (2.f * th) * kPi / 180.f; }
};

struct Settings {
    std::string mode = "matrix";  // matrix, or off (anything else counts as matrix)
    LampModel lamp;
    float margin_deg = 0.6f, from_height_m = 0.f, bottom_margin_deg = 0.f;
    float soft_edge_deg = 0.6f, soft_edge_bottom_deg = 0.3f;
    float fade_in_ms = 100.f, fade_out_ms = 300.f;
    bool demo = false;
    float range_m = 170.f, min_ahead_m = 4.f;
    // Optional rule, off by default since the release (it was 60): below this speed, km/h, the whole high beam is covered (low-beam picture only). The matrix beam starts at this speed
    // and stops 3 km/h under it (SpeedGate). 0 or less: no rule, the matrix beam works at every speed (also what demo mode on the spot needs).
    float min_speed_kmh = 0.f;
    bool needs_high_beam = true;
    std::string demo_hotkey = "Ctrl+Alt+D";
    // No box for a vehicle the driver cannot see (behind a wall, a fence, trees), judged from the game's depth buffer (vis_core.h).
    bool hidden_check = true;
    float hidden_depth_min = 0.01f, hidden_depth_max = 0.90f;  // the depth range the game draws the world in (measured); only for hand tuning
    // Side vignette: outside a cone straight ahead (VignetteConeDeg wide in total) the mask always shows the low-beam picture, over the whole
    // height, with a soft inner edge (VignetteSoftDeg). Vehicles whose box lies wholly in the dimmed sides get no box of their own, so
    // nothing is boxed over a junction and no car-shaped patch lands on a wall at the side. Boxes work only straight ahead.
    // OFF by default: the stock high-beam mask is brighter than the low beam only in columns 231-406 and rows 79-156 (about +-10 degrees at the
    // default 65 degree FOV; test_vis checks it on the real mask), so at +-15 degrees this changes no pixel and only costs a full-height upload
    // per update. It starts to matter when the beam is widened (a larger FOV stretches that zone).
    bool vignette = false;
    float vignette_cone_deg = 30.f, vignette_soft_deg = 3.f;
    // Depth gate: the game's headlight shader is swapped for a copy that knows each box's distance (gate\make_gate.py), so a box darkens only
    // what is at or beyond its vehicle: a tree, wall or hill in front of a hidden car stays lit and shows no box. While it works the
    // CPU hidden-vehicle check is not needed and is left out. DepthGateMarginM: how far before the vehicle's nearest corner the box starts.
    // DepthGateTestM > 0: a test, one box over the whole beam that starts at that distance (the high beam should end there, sharply).
    bool depth_gate = true;
    float gate_margin_m = 3.f, gate_test_m = 0.f;
    // Map rule (2026-12-20): the Matrix Beam plugin in the ETS2LA app reads the map and lists the vehicles that are on no road connected to
    // ours (Local\ETS2LA_MatrixRoads_v1, RoadsBlock below): they get no box. Without the app, or with RoadRule false, every vehicle does.
    bool road_rule = true;
    float road_near_m = 50.f;  // RoadRuleNearM: a vehicle nearer than this always gets its box, whatever the list says
    // Truck lock (2026-12-20): the lamp geometry, the defaults and the lamp-aim mod are the Scania S's, so on any other truck (is_scania_s
    // below) the DLL leaves the high beam stock and blinks it three times when it is switched on. false: every truck (not on the page).
    bool scania_s_only = true;
    // The on/off hotkey is empty (none) since 2026-12-19: switching back to the old way was confusing. F8 because it is the only
    // F key the game leaves free in the default controls (G and T are the garage manager and attach trailer).
    std::string gate_hotkey = "", gate_test_hotkey = "Ctrl+Alt+Shift+F8";
    // High-speed cornering light (corner.h): above CornerMinSpeedKmh, once the bend ahead is more than CornerDeadzoneDeg off straight, the
    // high beam's bright zone reaches CornerGain x (bend - deadzone) degrees further into it, at most CornerMaxDeg. Boxes still work there.
    mxc::CornerSettings corner;

    void apply(const JMap &m) {
        auto S = [&](const char *k, std::string &d) { auto it = m.find(k); if (it != m.end() && it->second.t == 's') d = it->second.s; };
        auto F = [&](const char *k, float &d) { auto it = m.find(k); if (it != m.end() && it->second.t == 'd') d = (float)it->second.d; };
        auto B = [&](const char *k, bool &d) { auto it = m.find(k); if (it != m.end() && it->second.t == 'b') d = it->second.b; };
        S("mode", mode);
        F("lamp.fovdeg", lamp.fov_deg); B("lamp.fovishorizontal", lamp.fov_horizontal); F("lamp.aspect", lamp.aspect);
        F("lamp.aimrightdeg", lamp.aim_right); F("lamp.aimupdeg", lamp.aim_up);
        F("lamp.leftaimrightdeg", lamp.l_right); F("lamp.leftaimupdeg", lamp.l_up);
        F("lamp.rightaimrightdeg", lamp.r_right); F("lamp.rightaimupdeg", lamp.r_up);
        F("lamp.leftaimrolldeg", lamp.l_roll); F("lamp.rightaimrolldeg", lamp.r_roll);
        B("lamp.leftmirrored", lamp.l_mirrored); B("lamp.rightmirrored", lamp.r_mirrored);
        F("lamp.lampsidem", lamp.side_m); F("lamp.lampheightm", lamp.height_m); F("lamp.lampbackfromfrontm", lamp.back_from_front_m);
        {
            auto it = m.find("lamp.lampforwardm");
            if (it != m.end()) {
                if (it->second.t == 'd') { lamp.has_forward = true; lamp.forward_m = (float)it->second.d; }
                else if (it->second.t == 'n') lamp.has_forward = false;
            }
        }
        F("matrixmargindeg", margin_deg); F("matrixfromheightm", from_height_m); F("matrixbottommargindeg", bottom_margin_deg);
        F("matrixsoftedgedeg", soft_edge_deg); F("matrixsoftedgebottomdeg", soft_edge_bottom_deg);
        F("matrixfadeinms", fade_in_ms); F("matrixfadeoutms", fade_out_ms);
        B("demomode", demo); F("rangem", range_m); F("minaheadm", min_ahead_m); F("minspeedkmh", min_speed_kmh); B("matrixneedshighbeam", needs_high_beam);
        S("demohotkey", demo_hotkey);
        B("hiddencheck", hidden_check); F("hiddendepthmin", hidden_depth_min); F("hiddendepthmax", hidden_depth_max);
        B("vignette", vignette); F("vignetteconedeg", vignette_cone_deg); F("vignettesoftdeg", vignette_soft_deg);
        B("depthgate", depth_gate); F("depthgatemarginm", gate_margin_m); F("depthgatetestm", gate_test_m); B("roadrule", road_rule); F("roadrulenearm", road_near_m);
        B("scaniasonly", scania_s_only);
        S("depthgatehotkey", gate_hotkey); S("depthgatetesthotkey", gate_test_hotkey);
        B("cornering", corner.on); F("cornerminspeedkmh", corner.min_speed_kmh); F("cornerdeadzonedeg", corner.deadzone_deg); F("cornergain", corner.gain);
        F("cornermaxdeg", corner.max_deg); F("cornerlookaheads", corner.lookahead_s); F("cornerratedegs", corner.rate_deg_s);
        {
            std::string st = corner.style == 1 ? "swivel" : "widen", src = corner.source == 1 ? "turnrate" : "steering";
            S("cornerstyle", st); S("cornersource", src);
            st = lower(st); src = lower(src);
            corner.style = st == "swivel" ? 1 : 0;
            corner.source = (src == "turnrate" || src == "turn rate" || src == "yaw") ? 1 : 0;
        }
        corner.max_deg = std::min(std::max(corner.max_deg, 0.f), 25.f);  // the mask ends at 32.5 degrees; the zone's edge is at 10-15 already
        corner.rate_deg_s = std::max(corner.rate_deg_s, 1.f);
    }
    bool from_json(const std::string &text, std::string &err) {
        JMap m;
        if (!parse_json(text, m, err)) return false;
        apply(m);
        return true;
    }
    // The file written when none exists: every key, so it can be edited by hand. Reads back as the same settings.
    std::string to_json() const {
        char b[5200];
        snprintf(b, sizeof b,
                 "{\n  \"Mode\": \"%s\",\n  \"Lamp\": {\n    \"FovDeg\": %g,\n    \"FovIsHorizontal\": %s,\n    \"Aspect\": %g,\n"
                 "    \"AimRightDeg\": %g,\n    \"AimUpDeg\": %g,\n    \"LeftAimRightDeg\": %g,\n    \"LeftAimUpDeg\": %g,\n    \"LeftAimRollDeg\": %g,\n"
                 "    \"RightAimRightDeg\": %g,\n    \"RightAimUpDeg\": %g,\n    \"RightAimRollDeg\": %g,\n    \"LeftMirrored\": %s,\n    \"RightMirrored\": %s,\n"
                 "    \"LampSideM\": %g,\n    \"LampHeightM\": %g,\n    \"LampBackFromFrontM\": %g,\n    \"LampForwardM\": %s\n  },\n"
                 "  \"MatrixMarginDeg\": %g,\n  \"MatrixFromHeightM\": %g,\n  \"MatrixBottomMarginDeg\": %g,\n  \"MatrixSoftEdgeDeg\": %g,\n"
                 "  \"MatrixSoftEdgeBottomDeg\": %g,\n  \"MatrixFadeInMs\": %g,\n  \"MatrixFadeOutMs\": %g,\n  \"RangeM\": %g,\n  \"MinAheadM\": %g,\n  \"MinSpeedKmh\": %g,\n"
                 "  \"MatrixNeedsHighBeam\": %s,\n  \"HiddenCheck\": %s,\n  \"HiddenDepthMin\": %g,\n  \"HiddenDepthMax\": %g,\n  \"Vignette\": %s,\n  \"VignetteConeDeg\": %g,\n  \"VignetteSoftDeg\": %g,\n  \"DepthGate\": %s,\n  \"DepthGateMarginM\": %g,\n  \"DepthGateTestM\": %g,\n"
                 "  \"DepthGateHotkey\": \"%s\",\n  \"DepthGateTestHotkey\": \"%s\",\n  \"RoadRule\": %s,\n  \"RoadRuleNearM\": %g,\n  \"ScaniaSOnly\": %s,\n"
                 "  \"Cornering\": %s,\n  \"CornerMinSpeedKmh\": %g,\n  \"CornerDeadzoneDeg\": %g,\n  \"CornerGain\": %g,\n  \"CornerMaxDeg\": %g,\n"
                 "  \"CornerLookAheadS\": %g,\n  \"CornerRateDegS\": %g,\n  \"CornerStyle\": \"%s\",\n  \"CornerSource\": \"%s\",\n"
                 "  \"DemoMode\": %s,\n  \"DemoHotkey\": \"%s\"\n}\n",
                 mode.c_str(), lamp.fov_deg, lamp.fov_horizontal ? "true" : "false", lamp.aspect, lamp.aim_right, lamp.aim_up, lamp.l_right, lamp.l_up,
                 lamp.l_roll, lamp.r_right, lamp.r_up, lamp.r_roll, lamp.l_mirrored ? "true" : "false", lamp.r_mirrored ? "true" : "false", lamp.side_m,
                 lamp.height_m, lamp.back_from_front_m, lamp.has_forward ? std::to_string(lamp.forward_m).c_str() : "null", margin_deg, from_height_m,
                 bottom_margin_deg, soft_edge_deg, soft_edge_bottom_deg, fade_in_ms, fade_out_ms, range_m, min_ahead_m, min_speed_kmh,
                 needs_high_beam ? "true" : "false", hidden_check ? "true" : "false", hidden_depth_min, hidden_depth_max, vignette ? "true" : "false", vignette_cone_deg,
                 vignette_soft_deg, depth_gate ? "true" : "false", gate_margin_m, gate_test_m, gate_hotkey.c_str(), gate_test_hotkey.c_str(), road_rule ? "true" : "false", road_near_m, scania_s_only ? "true" : "false",
                 corner.on ? "true" : "false", corner.min_speed_kmh, corner.deadzone_deg, corner.gain, corner.max_deg, corner.lookahead_s, corner.rate_deg_s,
                 corner.style == 1 ? "swivel" : "widen", corner.source == 1 ? "turnrate" : "steering", demo ? "true" : "false", demo_hotkey.c_str());
        return b;
    }
    std::string describe() const {
        char b[1300];
        char corner_s[200];
        snprintf(corner_s, sizeof corner_s, corner.on ? " cornering=on(%s from %s, above %gkm/h, deadzone %gdeg, gain %g, max %gdeg, look-ahead %gs, %gdeg/s)" : " cornering=off",
                 corner.style == 1 ? "swivel" : "widen", corner.source == 1 ? "turn rate" : "steering", corner.min_speed_kmh, corner.deadzone_deg, corner.gain, corner.max_deg,
                 corner.lookahead_s, corner.rate_deg_s);
        snprintf(b, sizeof b, "mode=%s fov=%g%s aspect=%g L+=(%.3fr,%.2fu) R+=(%.3fr,%.2fu) lamps=+-%g h%g fwd%g margin=%g deg from=%gm bottom=%g deg soft=%g/%g deg fade=%g/%gms range=%g min-speed=%gkm/h hidden-check=%s vignette=%s(%gdeg cone, %gdeg soft) depth-gate=%s(margin %gm%s) map-rule=%s(boxes always within %gm) trucks=%s%s%s",
                 mode.c_str(), lamp.fov_deg, lamp.fov_horizontal ? "h" : "v", lamp.aspect, lamp.l_right, lamp.l_up, lamp.r_right, lamp.r_up, lamp.side_m, lamp.height_m,
                 lamp.has_forward ? lamp.forward_m : -1.f, margin_deg, from_height_m, bottom_margin_deg, soft_edge_deg, soft_edge_bottom_deg, fade_in_ms, fade_out_ms,
                 range_m, min_speed_kmh, hidden_check ? "on" : "off", vignette ? "on" : "off", vignette_cone_deg, vignette_soft_deg, depth_gate ? "on" : "off", gate_margin_m,
                 gate_test_m > 0 ? (", TEST cut at " + std::to_string((int)gate_test_m) + " m").c_str() : "", road_rule ? "on" : "off", road_near_m, scania_s_only ? "Scania-S-only" : "all", corner_s, demo ? " DEMO(wedge to the truck)" : "");
        return b;
    }
};

// ---- the truck lock -------------------------------------------------------------------------------------
// The lamp geometry (def/vehicle/truck/scania.s_2016/head_light: led and standard have the same lamps and aims), the defaults and the
// lamp-aim mod are the Scania S's. The game names the truck in its configuration event: brand_id "scania" and an id with "scania.s_2016"
// in it (whether the id carries a "vehicle." prefix is not known yet, so both forms are taken; the DLL logs what the game sent).
// The Scania R 2016 (scania.r_2016) has the same lamps but is not taken: the lock is the Scania S, as asked.
inline bool is_scania_s(const std::string &brand_id, const std::string &id) {
    const std::string b = lower(brand_id), i = lower(id);
    if (i.find("scania.s_2016") != std::string::npos) return true;
    return b == "scania" && i.find("s_2016") != std::string::npos;
}

// The blink that tells a driver of another truck the matrix beam is not working: three times the low-beam picture for kOnMs, kOffMs
// apart, from the moment the high beam is switched on. ms: time since that moment. true = cover the high beam now.
struct TruckBlink {
    static constexpr int kPulses = 3;
    static constexpr float kOnMs = 300.f, kOffMs = 300.f;
    static constexpr float total_ms() { return kPulses * kOnMs + (kPulses - 1) * kOffMs; }
    static bool covered(float ms) {
        if (!(ms >= 0.f) || ms >= total_ms()) return false;
        return std::fmod(ms, kOnMs + kOffMs) < kOnMs;
    }
};

// ---- lamp geometry (Lamp.cs) -------------------------------------------------------------------------

struct PixelBox {
    int x0 = 0, y0 = 0, x1 = 0, y1 = 0;
    bool operator==(const PixelBox &o) const { return x0 == o.x0 && y0 == o.y0 && x1 == o.x1 && y1 == o.y1; }
};
struct LampSpec { V3 pos; float aim_right, aim_up; bool mirrored; float aim_roll; };

inline Q truck_rotation(float heading, float pitch, float roll) {  // from SCS turns
    const float tau = 6.28318548f;
    return from_ypr(heading * tau, pitch * tau, roll * tau);
}
inline V3 to_truck(V3 world, V3 origin, Q truck) { return transform(world - origin, conj(truck)); }

inline std::vector<LampSpec> lamps_of(const LampModel &m, float front) {
    float z = m.has_forward ? -m.forward_m : -(front - m.back_from_front_m);
    return {{{-m.side_m, m.height_m, z}, m.aim_right + m.l_right, m.aim_up + m.l_up, m.l_mirrored, m.l_roll},
            {{m.side_m, m.height_m, z}, m.aim_right + m.r_right, m.aim_up + m.r_up, m.r_mirrored, m.r_roll}};
}

// Where one lamp sees a truck-frame point in the mask: pixel x, y and metres forward.
inline void lamp_pixel(const LampModel &m, const LampSpec &lamp, V3 local, float &px, float &py, float &fwd_out) {
    V3 d = local - lamp.pos;
    Q aim = from_ypr(-lamp.aim_right * kDeg, lamp.aim_up * kDeg, lamp.aim_roll * kDeg);
    d = transform(d, conj(aim));
    float fwd = -d.z;
    float f = std::max(fwd, 0.5f);
    float tx = d.x / f, ty = d.y / f;
    float th, tv;
    m.tans(th, tv);
    float u = 0.5f + tx / (2.f * th);
    if (lamp.mirrored) u = 1.f - u;
    px = u * kMaskW;
    py = (0.5f - ty / (2.f * tv)) * kMaskH;
    fwd_out = fwd;
}

// How far along its own axis the nearer lamp has to the nearest of these points: the distance the game's headlight shader measures (its z,
// metres along the lamp's aim). The depth gate starts a vehicle's box a margin before this.
inline float lamp_distance(const LampModel &m, const std::vector<LampSpec> &lamps, const std::vector<V3> &pts) {
    float best = 3.402823466e38f;
    for (const auto &lamp : lamps)
        for (const auto &p : pts) {
            float x, y, fwd;
            lamp_pixel(m, lamp, p, x, y, fwd);
            best = std::min(best, fwd);
        }
    return best;
}

// The box that hides these truck-frame points from both lamps, grown by the margins and clipped to the mask.
inline bool cover(const LampModel &m, const std::vector<LampSpec> &lamps, const std::vector<V3> &pts, float margin_px, float bottom_margin_px, PixelBox &out) {
    if (pts.empty()) return false;
    float x0 = 3.402823466e38f, y0 = 3.402823466e38f, x1 = -3.402823466e38f, y1 = -3.402823466e38f;
    bool any_ahead = false;
    for (const auto &lamp : lamps)
        for (const auto &p : pts) {
            float x, y, fwd;
            lamp_pixel(m, lamp, p, x, y, fwd);
            any_ahead |= fwd > 0.5f;
            x0 = std::min(x0, x); x1 = std::max(x1, x);
            y0 = std::min(y0, y); y1 = std::max(y1, y);
        }
    if (!any_ahead) return false;
    int bx0 = (int)std::floor(std::max(x0 - margin_px, 0.f)), by0 = (int)std::floor(std::max(y0 - margin_px, 0.f));
    int bx1 = (int)std::ceil(std::min(x1 + margin_px, (float)kMaskW));
    int by1 = (int)std::ceil(std::min(y1 + bottom_margin_px, (float)kMaskH));
    if (bx0 >= bx1 || by0 >= by1) return false;
    out = {bx0, by0, bx1, by1};
    return true;
}

inline std::vector<V3> corners_of(const std::vector<V3> &ground, float height) {
    std::vector<V3> all(ground.size() * 2);
    for (size_t i = 0; i < ground.size(); i++) { all[i] = ground[i]; all[i + ground.size()] = ground[i] + V3{0, height, 0}; }
    return all;
}
// The part of an upright box from from_m above its ground to its top (MatrixFromHeightM).
inline std::vector<V3> band_of(const std::vector<V3> &corners, float from_m, float height) {
    size_t n = corners.size() / 2;
    float f = height > 0 ? std::min(std::max(from_m / height, 0.f), 0.75f) : 0.f;
    std::vector<V3> band(n * 2);
    for (size_t i = 0; i < n; i++) { band[i] = lerp(corners[i], corners[i + n], f); band[i + n] = corners[i + n]; }
    return band;
}

// ---- vehicles from ETS2LA's shared block (Local\ETS2LATraffic) ------------------------------------------

constexpr int kTrafficBytes = 6800, kVehicleSlots = 39, kRecordBytes = 174, kTrailerSlots = 3;

// ---- the map rule's block (written by the Matrix Beam plugin in the ETS2LA app, MapRule.cs) ----
// Local\ETS2LA_MatrixRoads_v1, 4096 bytes, little-endian:
//   0 u32 magic 'MXR1'   4 u32 version 1   8 u64 writer_ms (GetTickCount64 / Environment.TickCount64: the same clock)
//  16 i32 seq (odd while the writer writes)   20 u32 state (0 = the map is not ready: decide nothing, 1 = decided)   24 u32 count
//  28 u32 vehicles judged (for the log)   32 i16 ids[count] (at most kRoadsMaxIds): the vehicles to leave out
constexpr int kRoadsBytes = 4096, kRoadsMaxIds = 2000;
constexpr uint32_t kRoadsMagic = 0x3152584Du;  // "MXR1"
enum class RoadsState { Missing, Garbled, Stale, NotReady, Active };
inline const char *roads_state_name(RoadsState s) {
    switch (s) {
    case RoadsState::Missing: return "no block";
    case RoadsState::Garbled: return "unreadable";
    case RoadsState::Stale: return "stale";
    case RoadsState::NotReady: return "map not ready";
    default: return "active";
    }
}
// Reads the block (a copy, or the live view: a torn read shows as a changed seq). The ids to leave out come back sorted. stale_ms: older is
// ignored, because the app may have closed or hung; then every vehicle gets its box again.
// How long the last list stays in use when the app stops writing. The app pauses for 2-8 s now and then (30 times in 4 h on 2026-12-20..22);
// dropping the list at 1.5 s brought every stray box back each time. A vehicle that is new meanwhile gets its box. Turning the plugin off
// writes state 0, which counts at once; only a killed app takes this long.
constexpr uint64_t kRoadsStaleMs = 10000;

inline RoadsState read_roads(const uint8_t *b, uint64_t now_ms, uint64_t stale_ms, std::vector<int> &skip, uint32_t *judged = nullptr) {
    skip.clear();
    if (!b) return RoadsState::Missing;
    auto u32 = [&](int o) { uint32_t v; memcpy(&v, b + o, 4); return v; };
    // the sequence number is read as a real load before and after the copy, with fences, so the compiler cannot fold the two reads
    auto seq = [&]() { return *reinterpret_cast<const volatile uint32_t *>(b + 16); };
    const uint32_t s1 = seq();
    std::atomic_thread_fence(std::memory_order_acquire);
    if (u32(0) != kRoadsMagic || u32(4) != 1 || (s1 & 1u)) return RoadsState::Garbled;
    uint64_t at;
    memcpy(&at, b + 8, 8);
    const uint32_t state = u32(20), count = u32(24);
    if (judged) *judged = u32(28);
    if (count > (uint32_t)kRoadsMaxIds) return RoadsState::Garbled;
    if (at == 0 || now_ms > at + stale_ms || at > now_ms + 5000) return RoadsState::Stale;
    if (state != 1) return RoadsState::NotReady;
    skip.reserve(count);
    for (uint32_t i = 0; i < count; i++) {
        int16_t id;
        memcpy(&id, b + 32 + 2 * i, 2);
        skip.push_back(id);
    }
    std::atomic_thread_fence(std::memory_order_acquire);
    if (seq() != s1) { skip.clear(); return RoadsState::Garbled; }
    std::sort(skip.begin(), skip.end());
    skip.erase(std::unique(skip.begin(), skip.end()), skip.end());
    return RoadsState::Active;
}

struct RawBody { V3 pos; Q rot; V3 size; };

inline RawBody read_body(const uint8_t *p) {
    float f[10];
    memcpy(f, p, sizeof f);
    return {{f[0], f[1], f[2]}, {f[3], f[4], f[5], f[6]}, {f[7], f[8], f[9]}};
}

// BaseVehicle.GetCornersOnGround from ETS2LA.Game: four corners at the bottom of the box, turned about its centre.
inline std::vector<V3> ground_corners(const RawBody &b) {
    V3 h = b.size * 0.5f;
    std::vector<V3> c = {b.pos + V3{-h.x, -h.y, -h.z}, b.pos + V3{h.x, -h.y, -h.z}, b.pos + V3{h.x, -h.y, h.z}, b.pos + V3{-h.x, -h.y, h.z}};
    V3 e = to_euler(conj(b.rot));
    Q q = from_ypr(-e.y + kPi, -e.z + kPi, -e.x);
    for (auto &v : c) v = transform(v - b.pos, q) + b.pos;
    return c;
}

struct Part {
    int id;
    int slot;  // 0 the vehicle, 1-3 its trailers
    std::vector<V3> corners;  // 8, truck frame
    V3 center, size;
    float ahead;
};

// Every vehicle and trailer that is ahead and in range, as the plugin's Parts does. `seen` counts the ones with a position.
inline void parts_of(const Settings &s, const uint8_t *block, V3 origin, Q truck, float front, std::vector<Part> &out, int &seen) {
    out.clear();
    seen = 0;
    auto add = [&](const RawBody &b, int id, int slot) {
        if (is_zero(b.pos)) return;
        if (!finite(b.pos) || !finite(b.size) || !std::isfinite(b.rot.x) || !std::isfinite(b.rot.y) || !std::isfinite(b.rot.z) || !std::isfinite(b.rot.w)) return;
        if (std::fabs(b.size.x) > 100.f || std::fabs(b.size.y) > 100.f || std::fabs(b.size.z) > 100.f) return;
        seen++;
        std::vector<V3> corners = corners_of(ground_corners(b), b.size.y);
        float nearest = 3.402823466e38f, farthest = -3.402823466e38f;
        for (auto &c : corners) {
            c = to_truck(c, origin, truck);
            nearest = std::min(nearest, -c.z);
            farthest = std::max(farthest, -c.z);
        }
        nearest -= front; farthest -= front;
        if (farthest < s.min_ahead_m || nearest > s.range_m) return;
        V3 center = to_truck(b.pos, origin, truck);
        out.push_back({id, slot, std::move(corners), center, b.size, -center.z - front});
    };
    for (int i = 0; i < kVehicleSlots; i++) {
        const uint8_t *r = block + (size_t)i * kRecordBytes;
        int16_t id;
        memcpy(&id, r + 50, 2);
        add(read_body(r), id, 0);
        for (int k = 0; k < kTrailerSlots; k++) add(read_body(r + 54 + 40 * k), id, 1 + k);
    }
}

// ---- fades (Fade.cs) ----------------------------------------------------------------------------------

struct OutBox { PixelBox box; float strength; bool seen; float dist = 0.f; };

class BoxFader {
    struct State { int key; PixelBox box; float strength; bool seen; float dist; };
    std::vector<State> states_;
public:
    size_t count() const { return states_.size(); }
    void clear() { states_.clear(); }
    // This tick's boxes, by vehicle key, in; every box to draw with its strength out: the vehicles seen now first, in
    // the order given, then the ones fading out.
    // `instant`: keys whose box comes back at full strength at once (a vehicle that was behind something and is in view again: the box
    // protects its driver, so it must not fade in).
    // `dists`: per entry of `now`, where the box starts (depth gate); a box fading out keeps its last one.
    std::vector<OutBox> step(const std::vector<std::pair<int, PixelBox>> &now, float dt_ms, float fade_in_ms, float fade_out_ms, const std::vector<int> *instant = nullptr,
                             const std::vector<float> *dists = nullptr) {
        for (auto &st : states_) st.seen = false;
        std::vector<OutBox> out;
        for (size_t i = 0; i < now.size(); i++) {
            const auto &kv = now[i];
            State *st = nullptr;
            for (auto &s : states_) if (s.key == kv.first) { st = &s; break; }
            if (!st) { states_.push_back({kv.first, {}, 0.f, false, 0.f}); st = &states_.back(); }
            if (st->seen) continue;  // the same key twice: keep the first
            st->box = kv.second;
            st->dist = dists && i < dists->size() ? (*dists)[i] : 0.f;
            st->seen = true;
            const bool now_full = instant && std::find(instant->begin(), instant->end(), kv.first) != instant->end();
            st->strength = (fade_in_ms <= 0 || now_full) ? 1.f : std::min(1.f, st->strength + dt_ms / fade_in_ms);
            out.push_back({kv.second, st->strength, true, st->dist});
        }
        std::vector<State> kept;
        kept.reserve(states_.size());
        for (auto &st : states_) {
            if (st.seen) { kept.push_back(st); continue; }
            st.strength = fade_out_ms <= 0 ? 0.f : st.strength - dt_ms / fade_out_ms;
            if (st.strength <= 0.f) continue;
            out.push_back({st.box, st.strength, false, st.dist});
            kept.push_back(st);
        }
        states_.swap(kept);
        return out;
    }
};

inline uint8_t strength_byte(float s) { return (uint8_t)std::min(std::max((int)std::nearbyint(s * 255.f), 1), 255); }
inline void edge_px(const Settings &s, float ppd, uint8_t &edge, uint8_t &edge_bottom) {
    float side = std::max(0.f, std::min(s.soft_edge_deg, s.margin_deg)) * ppd;
    float bottom = std::max(0.f, s.soft_edge_bottom_deg) * ppd;
    edge = (uint8_t)std::min(std::max((int)std::nearbyint(side), 0), 255);
    edge_bottom = (uint8_t)std::min(std::max((int)std::nearbyint(bottom), 0), 255);
}

// ---- the speed rule (temporary) ----------------------------------------------------------------------
// The matrix beam works only at or above Settings::min_speed_kmh. Below that the whole high beam is covered (cover_all), so only the low
// beam's picture shows. It switches on at the limit and off 3 km/h under it, and only after the speed has been on the other side for
// kHoldMs: the speed the game reports dips and spikes for under a second (gear changes), and each flip would blink the whole beam.
// The very first decision is immediate (nothing is showing yet that could blink).
// min_kmh <= 0 means no rule. The speed is truck.speed (m/s, negative in reverse). A speed that is not a number counts as too slow at once.
class SpeedGate {
public:
    static constexpr float kGraceKmh = 3.f;
    static constexpr float kHoldMs = 1500.f;
    bool update(float speed_ms, float min_kmh, float dt_ms) {
        const bool first = !decided_;
        decided_ = true;
        if (!(min_kmh > 0.f)) { wait_ms_ = 0.f; return on_ = true; }
        const float kmh = std::fabs(speed_ms) * 3.6f;
        if (std::isnan(kmh)) { wait_ms_ = 0.f; return on_ = false; }
        const float grace = std::min(kGraceKmh, 0.5f * min_kmh);  // never more than half the limit, so a tiny limit still switches off at standstill
        const bool wants = kmh >= (on_ ? min_kmh - grace : min_kmh);
        if (wants == on_) wait_ms_ = 0.f;
        else if (first || (wait_ms_ += dt_ms) >= kHoldMs) { on_ = wants; wait_ms_ = 0.f; }
        return on_;
    }
    bool on() const { return on_; }
    void reset() { on_ = false; decided_ = false; wait_ms_ = 0.f; }
private:
    bool on_ = false, decided_ = false;
    float wait_ms_ = 0.f;
};

// ---- one tick -----------------------------------------------------------------------------------------

struct TruckIn {
    double x = 0, y = 0, z = 0;            // world position
    float heading = 0, pitch = 0, roll = 0;  // SCS turns
    bool high_beam = false;
    int wheel_count = 0;
    V3 wheels[16];
};

struct Drawn { int id; int slot; PixelBox box; float gate_m = 0.f; };
// dist: the depth gate's start, metres along the lamps (0: the box darkens at every distance, as without the gate)
struct ShmBoxOut { PixelBox box; uint8_t fill, strength, edge, edge_bottom; float dist = 0.f; };

// The whole mask as the low-beam picture, at full strength and with no soft edges (a soft edge would leave a lit strip at the border).
inline ShmBoxOut cover_all() { return {PixelBox{0, 0, kMaskW, kMaskH}, 1, 255, 0, 0}; }

struct StepResult {
    int seen = 0;                  // vehicles and trailers with a position
    int in_range = 0;              // of those, ahead and in range
    int hidden_skipped = 0;        // in range, but behind something (hidden check): no box
    int road_skipped = 0;          // in range, but on no road connected to ours (map rule, from the ETS2LA app): no box
    int vignette_skipped = 0;      // in range, but wholly inside a dimmed side (vignette): no box of its own
    int vignette_left = 0, vignette_right = 0;  // the mask columns where the full dimming of each side ends (0 = no vignette)
    std::vector<Drawn> drawn;      // boxes before fading, nearest first
    std::vector<OutBox> faded;     // after fading
    std::vector<ShmBoxOut> boxes;  // what goes to the mask
    int fading = 0;
    float front = 0;
};

class Engine {
public:
    Settings s;
    BoxFader fader;
    std::vector<int> hidden;  // sorted vehicle keys (id * 4 + slot) the driver cannot see: no box for them (their boxes fade out)
    std::vector<int> road_skip;  // sorted vehicle ids (trailers follow their truck) on no road connected to ours: no box (they fade out)
    std::vector<int> was_hidden_;  // the keys left out in the last step: when one is back, its box returns at full strength at once
    bool snap = false;             // set when the speed cover comes off: the next boxes drawn start at full strength

    // The columns where the full dimming of the left side ends and of the right side starts, for both lamps (the mask is the same picture
    // for both: take the cone as narrow as the narrower lamp sees it, so every direction outside the cone is dimmed for both).
    bool vignette_edges(const std::vector<LampSpec> &lamps, float &xl_full, float &xr_full, float &soft_px) const {
        if (!s.vignette || s.vignette_cone_deg <= 0.f || s.vignette_cone_deg >= 170.f) return false;
        const float half = s.vignette_cone_deg * 0.5f * kPi / 180.f;
        float xl = -1e9f, xr = 1e9f;
        for (const auto &lamp : lamps) {
            float px, py, fwd;
            lamp_pixel(s.lamp, lamp, lamp.pos + V3{-1000.f * std::sin(half), 0.f, -1000.f * std::cos(half)}, px, py, fwd);
            xl = std::max(xl, px);
            lamp_pixel(s.lamp, lamp, lamp.pos + V3{1000.f * std::sin(half), 0.f, -1000.f * std::cos(half)}, px, py, fwd);
            xr = std::min(xr, px);
        }
        soft_px = std::max(0.f, s.vignette_soft_deg) * s.lamp.pixels_per_degree();
        if (soft_px > 120.f) soft_px = 120.f;
        xl_full = xl - soft_px;
        xr_full = xr + soft_px;
        return xl_full > 0.5f || xr_full < kMaskW - 0.5f;
    }
    // The boxes of the vignette: per side a hard one for the fully dimmed part and a soft strip (soft on both its sides inside the
    // box, so its outer side lies under the hard box) for the transition towards the cone.
    void vignette_boxes(float xl_full, float xr_full, float soft_px, StepResult &r) const {
        const uint8_t e = (uint8_t)std::min(255.f, std::nearbyint(soft_px));
        auto add = [&](int x0, int x1, uint8_t edge) {
            x0 = std::max(x0, 0); x1 = std::min(x1, (int)kMaskW);
            if (x0 < x1) r.boxes.push_back({PixelBox{x0, 0, x1, kMaskH}, 1, 255, edge, 0});
        };
        const int l = (int)std::floor(xl_full), rr = (int)std::ceil(xr_full);
        add(0, l, 0);
        if (e > 0) add(l - 2 * (int)e, l + (int)e, e);
        add(rr, kMaskW, 0);
        if (e > 0) add(rr - (int)e, rr + 2 * (int)e, e);
        r.vignette_left = l > 0 ? l : 0;
        r.vignette_right = rr < kMaskW ? rr : 0;
    }

    // block: the 6800-byte traffic block, or null when there is none (nothing is drawn, fades are left as they are).
    void step(const TruckIn &t, const uint8_t *block, float dt_ms, StepResult &r) {
        r = StepResult();
        float zmax = -3.402823466e38f;
        int wheels = std::min(std::max(t.wheel_count, 0), 16);
        for (int i = 0; i < wheels; i++) zmax = std::max(zmax, -t.wheels[i].z);
        float front = zmax + 1.5f;
        r.front = front;
        bool active = !s.needs_high_beam || t.high_beam;
        auto lamps = lamps_of(s.lamp, front);
        float xl_full = 0.f, xr_full = (float)kMaskW, soft_px = 0.f;
        const bool vig = active && wheels > 0 && vignette_edges(lamps, xl_full, xr_full, soft_px);
        if (!block) {
            if (!active) { fader.clear(); was_hidden_.clear(); }
            else if (vig) vignette_boxes(xl_full, xr_full, soft_px, r);  // the dimmed sides do not depend on the traffic
            return;
        }
        V3 origin{(float)t.x, (float)t.y, (float)t.z};
        Q truck = truck_rotation(t.heading, t.pitch, t.roll);
        std::vector<Part> parts;
        parts_of(s, block, origin, truck, front, parts, r.seen);  // counted for the log even with the high beam off, as the plugin does
        r.in_range = (int)parts.size();
        if (!active) { fader.clear(); was_hidden_.clear(); return; }
        std::stable_sort(parts.begin(), parts.end(), [](const Part &a, const Part &b) { return a.ahead < b.ahead; });
        float ppd = s.lamp.pixels_per_degree();
        float margin = s.margin_deg * ppd, bottom = s.bottom_margin_deg * ppd;
        std::vector<int> left_out, back;
        for (const Part &p : parts) {
            if ((int)r.drawn.size() >= kMaxBoxes) break;
            const int key = p.id * 4 + p.slot;
            if (!road_skip.empty() && !s.demo && p.ahead > s.road_near_m && std::binary_search(road_skip.begin(), road_skip.end(), p.id)) { r.road_skipped++; continue; }
            if (!hidden.empty() && !s.demo && std::binary_search(hidden.begin(), hidden.end(), key)) { r.hidden_skipped++; left_out.push_back(key); continue; }
            PixelBox b;
            if (cover(s.lamp, lamps, band_of(p.corners, s.from_height_m, p.size.y), margin, bottom, b)) {
                if (vig && !s.demo && (b.x1 <= xl_full || b.x0 >= xr_full)) { r.vignette_skipped++; continue; }  // wholly inside a dimmed side: no box of its own
                r.drawn.push_back({p.id, p.slot, b, std::max(0.f, lamp_distance(s.lamp, lamps, p.corners) - std::max(0.f, s.gate_margin_m))});
                if (std::find(was_hidden_.begin(), was_hidden_.end(), key) != was_hidden_.end()) back.push_back(key);
            }
        }
        was_hidden_.swap(left_out);
        uint8_t edge, edge_bottom;
        edge_px(s, ppd, edge, edge_bottom);
        std::vector<std::pair<int, PixelBox>> now;
        std::vector<float> dists;
        for (const auto &d : r.drawn) { now.push_back({d.id * 4 + d.slot, s.demo ? PixelBox{d.box.x0, d.box.y0, d.box.x1, kMaskH} : d.box}); dists.push_back(d.gate_m); }
        if (snap) { for (const auto &kv : now) back.push_back(kv.first); snap = false; }  // the cover just came off: no fade-in from a lit mask
        r.faded = fader.step(now, dt_ms, s.fade_in_ms, s.fade_out_ms, &back, &dists);
        if (vig) vignette_boxes(xl_full, xr_full, soft_px, r);
        for (const auto &o : r.faded) {
            if ((int)r.boxes.size() >= kMaxBoxes) break;
            r.boxes.push_back({o.box, 1, strength_byte(o.strength), edge, edge_bottom, o.dist});
            if (!o.seen) r.fading++;
        }
    }
};

}  // namespace mx
