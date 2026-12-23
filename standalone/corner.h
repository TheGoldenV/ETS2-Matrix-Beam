// corner.h - the high-speed cornering light: how far the beam should reach into a bend (CornerLight, from the steering), and the mask
// picture that does it (CornerMask). No Windows, no D3D: used by matrix_beam.cpp (the mask code), matrix_standalone.cpp and the tests.
//
// The mask (640 x 320, the lamp's 65 degree field across) is the low-beam picture plus the high beam's EXTRA light in a zone straight ahead
// (about +-15 degrees with the wide mask mod, +-10 with the stock one). The cornering light moves that extra light sideways:
//   widen  (default): the half of the zone on the side of the bend is stretched, so its edge reaches E degrees further; straight ahead and
//                     the other side stay as they are.
//   swivel:           the whole zone turns by E degrees, as a swivelling headlamp does.
// Everything else stays: the low-beam picture, the boxes (they are drawn over this picture, so cars in the newly lit side get theirs), the
// depth gate (its copy of the mask without boxes is this picture too). With E = 0 the picture is the game's mask, byte for byte.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

namespace mxc {

constexpr float kCPi = 3.14159265358979f;
constexpr float kCDeg = kCPi / 180.f;

// ---- the picture ----------------------------------------------------------------------------------------------------
struct CornerMask {
    int w = 0, h = 0;
    std::vector<int16_t> extra;  // per pixel: the mask's grey minus the low-beam picture, never below 0
    int x0 = -1, x1 = -1;        // the lit zone: columns where the mask is clearly brighter than the low beam (inclusive)
    int r0 = 0, r1 = 0;          // rows that have any extra light: the only rows a corner changes
    int peak = 255;              // the mask's brightest grey: never more (the low beam is brighter on the right, so moved light could add up past it)
    bool ok = false;
    char why[160] = "not set up";
    static constexpr int kThresh = 12;  // "clearly brighter", as make_wide_mask.py measures the zone

    // orig: the game's mask, B G R X per pixel (grey); low: the low-beam picture, one byte per pixel (null: no cornering light)
    void init(const uint8_t *orig, const uint8_t *low, int width, int height) {
        w = width; h = height; ok = false; x0 = x1 = -1; r0 = r1 = 0;
        extra.assign((size_t)w * h, 0);
        if (!orig || !low || w < 16 || h < 2) { snprintf(why, sizeof why, "no low-beam picture: no cornering light"); return; }
        int first_row = h, last_row = -1, zx0 = w, zx1 = -1;
        peak = 0;
        for (int y = 1; y < h; y++)  // row 0 holds the probe mask's signature, never light
            for (int x = 0; x < w; x++) {
                peak = std::max(peak, (int)orig[((size_t)y * w + x) * 4 + 1]);
                const int e = (int)orig[((size_t)y * w + x) * 4 + 1] - (int)low[(size_t)y * w + x];
                if (e > 0) { extra[(size_t)y * w + x] = (int16_t)e; first_row = std::min(first_row, y); last_row = std::max(last_row, y); }
                if (e > kThresh) { zx0 = std::min(zx0, x); zx1 = std::max(zx1, x); }
            }
        if (zx1 < zx0 || zx1 - zx0 + 1 < 8) { snprintf(why, sizeof why, "the mask has no lit zone brighter than the low beam: no cornering light"); return; }
        if (zx1 - zx0 + 1 > w * 8 / 10) { snprintf(why, sizeof why, "the lit zone is columns %d-%d, nearly the whole mask: no cornering light", zx0, zx1); return; }
        x0 = zx0; x1 = zx1; r0 = first_row; r1 = last_row + 1;
        ok = true;
        snprintf(why, sizeof why, "lit zone columns %d-%d, rows with extra light %d-%d", x0, x1, r0, r1 - 1);
    }
    // the angle (degrees, + right) of a column's centre, and back, for a mask fov_deg wide
    static float ang(float x, int w, float fov_deg) { const float F = (w / 2.f) / std::tan(fov_deg * kCDeg / 2.f); return std::atan((x + 0.5f - w / 2.f) / F) / kCDeg; }
    static float col(float a, int w, float fov_deg) { const float F = (w / 2.f) / std::tan(fov_deg * kCDeg / 2.f); return w / 2.f + F * std::tan(a * kCDeg) - 0.5f; }
    // the zone's edges and middle, in degrees
    void zone_deg(float fov_deg, float &a0, float &ac, float &a1) const {
        a0 = ang(x0 - 0.5f, w, fov_deg);
        a1 = ang(x1 + 0.5f, w, fov_deg);
        ac = ang((x0 + x1) / 2.f, w, fov_deg);
    }
    // For each column, where its extra light comes from (a fractional column; outside 0..w-1 means none). style 0 widen, 1 swivel.
    void source_columns(float e_deg, int style, float fov_deg, std::vector<float> &src) const {
        src.resize(w);
        float a0, ac, a1;
        zone_deg(fov_deg, a0, ac, a1);
        for (int x = 0; x < w; x++) {
            const float a = ang((float)x, w, fov_deg);
            float as = a;
            if (style == 1) as = a - e_deg;
            else if (e_deg > 0 && a > ac) as = ac + (a - ac) * (a1 - ac) / (a1 - ac + e_deg);
            else if (e_deg < 0 && a < ac) as = ac + (a - ac) * (ac - a0) / (ac - a0 - e_deg);
            src[x] = (as == a) ? (float)x : (std::fabs(as) < 89.f ? col(as, w, fov_deg) : -1e9f);
        }
    }
    // out = orig with the extra light moved for a corner of e_deg (only rows r0..r1-1 are written; the rest is not touched). X is kept.
    void build(const uint8_t *orig, float e_deg, int style, float fov_deg, uint8_t *out) const {
        if (!ok) return;
        std::vector<float> src;
        source_columns(e_deg, style, fov_deg, src);
        for (int y = r0; y < r1; y++) {
            const int16_t *ex = &extra[(size_t)y * w];
            for (int x = 0; x < w; x++) {
                const size_t i = ((size_t)y * w + x) * 4;
                int v = orig[i + 1];
                if (src[x] != (float)x) {
                    float moved = 0.f;
                    const float sx = src[x];
                    if (sx > -1.f && sx < (float)w) {
                        const int xa = (int)std::floor(sx);
                        const float f = sx - xa;
                        const float ea = xa >= 0 ? ex[xa] : 0.f, eb = xa + 1 < w ? ex[xa + 1] : 0.f;
                        moved = ea + (eb - ea) * f;
                    }
                    v = (int)std::lround(v + moved - ex[x]);
                    v = std::min(std::max(peak, (int)orig[i + 1]), std::max(v, (int)orig[i + 1] - ex[x]));  // never darker than the low-beam picture, never past the peak
                }
                out[i + 0] = out[i + 1] = out[i + 2] = (uint8_t)v;
                out[i + 3] = orig[i + 3];
            }
        }
    }
};

// ---- how far into the bend ------------------------------------------------------------------------------------------
struct CornerSettings {
    bool on = true;
    float min_speed_kmh = 15.f;  // below this (3 km/h grace on the way down) the beam goes back to straight
    float deadzone_deg = 5.f;    // while the bend ahead is less than this off straight, nothing happens
    float gain = 2.f;            // then the beam reaches gain x (bend - deadzone) degrees further into it
    float max_deg = 20.f;        // at most this
    float lookahead_s = 3.f;     // the bend is judged at the point the truck reaches in this time (20 to 150 m)
    float rate_deg_s = 25.f;     // how fast the beam may move
    int style = 0;               // 0 widen, 1 swivel
    int source = 1;              // 0 the steered wheels, 1 the truck's turn rate
};

struct CornerIn {
    float speed_ms = 0.f;       // truck.speed
    bool have_steer = false;    // truck.wheel.steering of the steered wheels: mean, radians, + left (as the SDK counts)
    float steer_rad = 0.f;
    float wheelbase_m = 0.f;    // from the configuration: front (steered) axle to the middle of the others
    bool have_yaw = false;      // truck.local.velocity.angular.y, radians per second, + left
    float yaw_rad_s = 0.f;
};

class CornerLight {
public:
    float aim_deg = 0.f;     // where the bend's look-ahead point lies, degrees, + right
    float radius_m = 0.f;    // the bend's radius (0: straight)
    float target_deg = 0.f;  // what the beam should do now
    float out_deg = 0.f;     // what it does (moved towards the target at rate_deg_s)
    bool fast = false;
    const char *source = "none";

    float update(const CornerSettings &s, const CornerIn &in, float dt_ms) {
        const float kmh = std::fabs(in.speed_ms) * 3.6f;
        fast = s.on && kmh >= (fast ? s.min_speed_kmh - 3.f : s.min_speed_kmh);
        float curv = 0.f;  // 1/m, + right
        source = "none";
        if (s.source == 0 && in.have_steer && in.wheelbase_m > 1.f) { curv = -std::tan(in.steer_rad) / in.wheelbase_m; source = "steering"; }
        else if (in.have_yaw && std::fabs(in.speed_ms) > 1.f) { curv = -in.yaw_rad_s / std::fabs(in.speed_ms); source = "turn rate"; }
        else if (in.have_steer && in.wheelbase_m > 1.f) { curv = -std::tan(in.steer_rad) / in.wheelbase_m; source = "steering"; }
        if (!std::isfinite(curv)) curv = 0.f;
        radius_m = std::fabs(curv) > 1e-5f ? 1.f / std::fabs(curv) : 0.f;
        const float d = std::min(150.f, std::max(20.f, std::fabs(in.speed_ms) * s.lookahead_s));
        aim_deg = std::atan(curv * d / 2.f) / kCDeg;  // a point d along a circle lies half its turning angle off the heading
        target_deg = 0.f;
        if (fast) {
            const float over = std::fabs(aim_deg) - s.deadzone_deg;
            if (over > 0.f) target_deg = std::copysign(std::min(s.max_deg, s.gain * over), aim_deg);
        }
        const float step = s.rate_deg_s * std::max(0.f, dt_ms) / 1000.f;
        out_deg += std::max(-step, std::min(step, target_deg - out_deg));
        return out_deg;
    }
    void reset() { *this = CornerLight(); }
};

}  // namespace mxc
