// vis_core.h - "is this vehicle in the driver's view, or behind a wall / fence / tree?", from the game's own depth buffer.
//
// The headlight boxes are made for every vehicle in ETS2LA's block, hidden ones too, and a box over a car behind a wall
// leaves a dark patch ON the wall. The game's depth buffer holds what the camera sees: for every pixel the distance to the
// nearest surface. A vehicle whose projected box is covered by surfaces much nearer than the vehicle is hidden; one whose
// box shows surfaces at its own distance is visible. (This is a screen-space test from the camera, which sits above the lamps:
// over a low wall the camera may see a roof the lamps cannot, and that box simply stays.)
//
// No Windows and no game access here, so test_vis.cpp can run it on real captures (golden_vis\). What was measured in the real game
// (2026-12-12, depth probe): the depth texture is D32_FLOAT_S8X24, reverse-Z, drawn through a viewport of depth range [0.01, 0.90]:
//     d = dmin + (dmax - dmin) * near / z        z = distance along the view axis; sky is cleared to exactly 0; the cab interior is
//                                                drawn above dmax (0.91 - 0.92); near = 0.2 m from the camera matrix
// The camera comes from ETS2LA's game plugin (Local\ETS2LACameraProps, 128 bytes), the vehicles from Local\ETS2LATraffic.
//
// Fail-safe, always: anything unclear (no valid depth, off screen, behind the cab, no camera) keeps the box. A box for a hidden
// car only costs a dark patch; hiding the box of a visible car would dazzle somebody.
#pragma once
#include "core.h"

namespace mx {

// ---- the camera (Local\ETS2LACameraProps) ----------------------------------------------------------------------------

constexpr int kCameraBytes = 128;

struct Camera {
    double x = 0, y = 0, z = 0;  // world, sector * 512 + position
    float qw = 1, qx = 0, qy = 0, qz = 0;
    float m11 = 0, m22 = 0, near_m = 0, fov = 0;
};

inline bool parse_camera(const uint8_t *b, size_t n, Camera &c) {
    if (n < 100) return false;
    float fov, px, py, pz, q[4], m[16];
    int16_t cx, cz;
    memcpy(&fov, b, 4);
    memcpy(&px, b + 4, 4); memcpy(&py, b + 8, 4); memcpy(&pz, b + 12, 4);
    memcpy(&cx, b + 16, 2); memcpy(&cz, b + 18, 2);
    memcpy(q, b + 20, 16);
    memcpy(m, b + 36, 64);
    for (float v : {fov, px, py, pz, q[0], q[1], q[2], q[3], m[0], m[5], m[10], m[11]}) if (!std::isfinite(v)) return false;
    float qn = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    if (qn < 0.9f || qn > 1.1f) return false;
    if (m[0] < 0.2f || m[0] > 10.f || m[5] < 0.2f || m[5] > 10.f || m[10] > -0.5f || m[11] >= 0.f) return false;
    float nr = m[11] / (m[10] - 1.f);
    if (nr < 0.02f || nr > 3.f || fov < 5.f || fov > 170.f) return false;
    c.x = cx * 512.0 + px; c.y = py; c.z = cz * 512.0 + pz;
    c.qw = q[0]; c.qx = q[1]; c.qy = q[2]; c.qz = q[3];
    c.m11 = m[0]; c.m22 = m[5]; c.near_m = nr; c.fov = fov;
    return true;
}

// the world point as the camera sees it: o[0] right, o[1] up, o[2] backwards (so the distance along the view is -o[2])
inline void camera_space(const Camera &c, const double v[3], double o[3]) {
    double qw = c.qw, qx = -c.qx, qy = -c.qy, qz = -c.qz;  // the inverse rotation
    double n = std::sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
    qw /= n; qx /= n; qy /= n; qz /= n;
    double tx = 2 * (qy * v[2] - qz * v[1]), ty = 2 * (qz * v[0] - qx * v[2]), tz = 2 * (qx * v[1] - qy * v[0]);
    o[0] = v[0] + qw * tx + (qy * tz - qz * ty);
    o[1] = v[1] + qw * ty + (qz * tx - qx * tz);
    o[2] = v[2] + qw * tz + (qx * ty - qy * tx);
}

// ---- the depth image --------------------------------------------------------------------------------------------------

struct DepthLayout {
    double dmin = 0.01, dmax = 0.90;
    double cab_above() const { return dmax + 0.005; }                          // above this: the cab interior, not the scene
    double distance(float d, double near_m) const {                          // metres along the view; 1e9 for sky / the far end
        if (d <= dmin + 1e-5) return 1e9;
        return (dmax - dmin) * near_m / ((double)d - dmin);
    }
};

// A mapped depth texture: float depth at the start of each pixel (D32_FLOAT_S8X24 pixels are 8 bytes, a plain float image 4).
struct DepthImage {
    const uint8_t *base = nullptr;
    size_t pitch = 0;
    int w = 0, h = 0, px_bytes = 4;
    float at(int x, int y) const { float v; memcpy(&v, base + (size_t)y * pitch + (size_t)x * (size_t)px_bytes, 4); return v; }
};

// Is this a finished picture of the scene (and not the cab alone, a half-drawn frame, or memory the game reused)?  Measured on real reads:
// a finished scene has no values outside 0..1, 17 % sky (exact zeros) in the upper part, the cab in the lower part; the cab-only and
// reused reads have 4 % zeros or values around +-1e36; the half-drawn ones have no sky at all (and one flat layer at about 33 m).
// "plateau" (the share of the picture in one depth step) is only reported: a wall seen head-on is a plateau too, and it is the very
// case this is for.
struct SceneCheck {
    bool valid = false;
    const char *why = "not checked";
    int samples = 0;
    float bad = 0, sky_top = 0, cab = 0, plateau = 0;
    bool only_sky_missing = false;  // refused for the one reason "no sky" (no garbage, the cab in view): see CoveredViewGate
};

constexpr float kMaxBad = 0.002f, kMinSkyTop = 0.02f, kMinCab = 0.05f;  // sky: a street scene in the real game gave 0.078; the half-drawn reads had none at all

inline SceneCheck check_scene(const DepthImage &im, const DepthLayout &L) {
    SceneCheck r;
    if (!im.base || im.w < 64 || im.h < 64) { r.why = "no image"; return r; }
    // a lattice with odd strides, so it does not line up with the tiles in which the game's reused memory is garbage
    int n = 0, bad = 0, top_n = 0, sky = 0, cab = 0, mid = 0;
    int hist[2048] = {};
    const int top_rows = (int)(im.h * 0.55);
    for (int j = 0, y = 3; y < im.h; y += 19, j++)
        for (int x = 5 + (j % 7); x < im.w; x += 17) {
            float v = im.at(x, y);
            ++n;
            if (y < top_rows) ++top_n;
            if (!(v >= 0.f && v <= 1.f)) { ++bad; continue; }  // also catches NaN
            if (v == 0.f) { if (y < top_rows) ++sky; continue; }
            if (v > L.cab_above()) { ++cab; continue; }
            ++mid;
            int b = (int)(v / 0.0005f);
            if (b >= 0 && b < 2048) ++hist[b];
        }
    r.samples = n;
    if (n < 500) { r.why = "too few samples"; return r; }
    int top_hist = 0;
    for (int i = 0; i < 2048; i++) top_hist = std::max(top_hist, hist[i]);
    r.bad = (float)bad / n;
    r.sky_top = top_n ? (float)sky / top_n : 0.f;
    r.cab = (float)cab / n;
    r.plateau = mid ? (float)top_hist / mid : 0.f;
    if (r.bad > kMaxBad) r.why = "garbage values (memory the game reused)";
    else if (r.sky_top < kMinSkyTop) r.why = "no sky in the upper part (half-drawn, cab only, or a covered view)";
    else if (r.cab < kMinCab) r.why = "no cab in view (not the cab camera)";
    else { r.valid = true; r.why = "ok"; }
    r.only_sky_missing = r.bad <= kMaxBad && r.sky_top < kMinSkyTop && r.cab >= kMinCab;
    return r;
}

// A covered view (a garage door, a wall, a tunnel, a road under trees) has no sky, and it is exactly where the check matters most: everything
// behind the wall is hidden. One picture without sky cannot be told from a half-drawn read. But the covered view shows up in picture after
// picture, from every trigger, while a half-drawn read is a one-off. So the pictures whose only fault is "no sky" (no garbage, the cab in
// view) are taken once kNeed of them, from at least kTrigs different triggers, came within kWindowMs with no finished picture between them.
// (Real game, 2026-12-12 20:09-20:10, a garage door filling the view: 27 boxes on the wall for 20 s, every picture refused, sky 0.000.)
class CoveredViewGate {
    struct E { uint64_t ms; int trig; };
    std::vector<E> es_;
    unsigned taken_ = 0;
public:
    static constexpr int kNeed = 4, kTrigs = 2;
    static constexpr uint64_t kWindowMs = 4000;
    unsigned taken() const { return taken_; }
    void reset() { es_.clear(); }
    // call for every picture that was checked; true: take this one although it has no sky
    bool take(const SceneCheck &c, int trig, uint64_t now_ms) {
        if (c.valid) { es_.clear(); return false; }  // a finished picture with sky: the view is not covered (any more)
        if (!c.only_sky_missing) return false;       // garbage or no cab: not this gate's business, and no evidence either way
        size_t k = 0;
        for (size_t i = 0; i < es_.size(); i++) if (now_ms - es_[i].ms <= kWindowMs) es_[k++] = es_[i];
        es_.resize(k);
        es_.push_back({now_ms, trig});
        if (es_.size() > 16) es_.erase(es_.begin());
        unsigned seen = 0;
        for (const E &e : es_) seen |= 1u << (e.trig & 31);
        int distinct = 0;
        for (; seen; seen &= seen - 1) ++distinct;
        const bool ok = (int)es_.size() >= kNeed && distinct >= kTrigs;
        if (ok) ++taken_;
        return ok;
    }
};

// ---- one vehicle -----------------------------------------------------------------------------------------------------

enum Verdict { V_UNKNOWN = 0, V_VISIBLE = 1, V_HIDDEN = 2, V_UNCLEAR = 3 };
inline const char *verdict_name(Verdict v) { return v == V_VISIBLE ? "visible" : v == V_HIDDEN ? "hidden" : v == V_UNCLEAR ? "unclear" : "unknown"; }

struct VehVerdict {
    int key = 0;  // id * 4 + slot, as the engine keys its boxes
    Verdict v = V_UNKNOWN;
    int veh = 0, occl = 0, bg = 0, unk = 0;  // samples: on the vehicle's own distance, nearer than it, farther, or not usable
    float zmin = 0, zmax = 0;
    float u0 = 0, v0 = 0, u1 = 0, v1 = 0;  // where the box lands on the screen, 0..1
};

// How much nearer than the vehicle's front a surface must be to count as in front of it. The depth value has fewer and fewer steps with
// distance (and the layout constants carry some error), so the margin grows with it: 1 m + 10 %.
inline double occluder_margin(double zmin) { return 1.0 + 0.10 * zmin; }

inline VehVerdict judge_box(const Camera &c, const DepthImage &im, const DepthLayout &L, const std::vector<V3> &corners, int key) {
    VehVerdict r;
    r.key = key;
    double zmin = 1e30, zmax = -1e30, u0 = 1e30, v0 = 1e30, u1 = -1e30, v1 = -1e30;
    for (const V3 &p : corners) {
        double w[3] = {p.x - c.x, p.y - c.y, p.z - c.z}, o[3];
        camera_space(c, w, o);
        double zf = -o[2];
        if (zf < 0.5) return r;  // a corner at or behind the camera: the box is beside or around us, not a distant view of it
        zmin = std::min(zmin, zf); zmax = std::max(zmax, zf);
        double u = (c.m11 * o[0] / zf) * 0.5 + 0.5, v = 0.5 - (c.m22 * o[1] / zf) * 0.5;
        u0 = std::min(u0, u); u1 = std::max(u1, u); v0 = std::min(v0, v); v1 = std::max(v1, v);
    }
    r.zmin = (float)zmin; r.zmax = (float)zmax;
    r.u0 = (float)u0; r.v0 = (float)v0; r.u1 = (float)u1; r.v1 = (float)v1;
    double full = (u1 - u0) * (v1 - v0);
    double cu0 = std::max(u0, 0.0), cu1 = std::min(u1, 1.0), cv0 = std::max(v0, 0.0), cv1 = std::min(v1, 1.0);
    if (cu0 >= cu1 || cv0 >= cv1 || full <= 0) return r;  // off screen
    if ((cu1 - cu0) * (cv1 - cv0) < 0.5 * full) return r;  // mostly off screen
    const double mg = occluder_margin(zmin);
    for (int a = 0; a < 8; a++)
        for (int b = 0; b < 8; b++) {
            double u = cu0 + (cu1 - cu0) * (2 * a + 1) / 16.0, v = cv0 + (cv1 - cv0) * (2 * b + 1) / 16.0;
            int x = std::min(std::max((int)(u * im.w), 0), im.w - 1), y = std::min(std::max((int)(v * im.h), 0), im.h - 1);
            float d = im.at(x, y);
            if (!(d >= 0.f && d <= 1.f) || d > L.cab_above()) { ++r.unk; continue; }
            double dz = L.distance(d, c.near_m);
            if (dz < zmin - mg) ++r.occl;
            else if (dz <= zmax + mg) ++r.veh;
            else ++r.bg;
        }
    int valid = r.veh + r.occl + r.bg;
    if (valid < 8) r.v = V_UNKNOWN;
    else if (r.veh >= std::max(2, (int)std::ceil(0.06 * valid))) r.v = V_VISIBLE;
    else if (r.veh == 0 && r.occl >= std::max(6, valid / 2)) r.v = V_HIDDEN;
    else r.v = V_UNCLEAR;
    return r;
}

// Every vehicle and trailer in the block (the same ones the engine makes boxes for), judged against the depth image.
inline void judge_vehicles(const Camera &c, const uint8_t *block, const DepthImage &im, const DepthLayout &L, std::vector<VehVerdict> &out) {
    out.clear();
    auto add = [&](const RawBody &b, int id, int slot) {
        if (is_zero(b.pos) || !finite(b.pos) || !finite(b.size) || !std::isfinite(b.rot.x) || !std::isfinite(b.rot.y) || !std::isfinite(b.rot.z) || !std::isfinite(b.rot.w)) return;
        if (std::fabs(b.size.x) > 100.f || std::fabs(b.size.y) > 100.f || std::fabs(b.size.z) > 100.f) return;
        VehVerdict r = judge_box(c, im, L, corners_of(ground_corners(b), b.size.y), id * 4 + slot);
        if (r.v != V_UNKNOWN || r.zmax > 0) out.push_back(r);
    };
    for (int i = 0; i < kVehicleSlots; i++) {
        const uint8_t *rec = block + (size_t)i * kRecordBytes;
        int16_t id;
        memcpy(&id, rec + 50, 2);
        add(read_body(rec), id, 0);
        for (int k = 0; k < kTrailerSlots; k++) add(read_body(rec + 54 + 40 * k), id, 1 + k);
    }
}

// ---- remembering the verdicts ------------------------------------------------------------------------------------------
//
// A read comes every ~100 ms. Visible wins at once; hidden needs two hidden reads in a row; hidden goes back to visible after two reads
// that are not hidden; a vehicle not seen by any read for 1.5 s counts as visible, and so does everything when no valid read came for
// 1.5 s. (Fades then make the box come and go smoothly.)

class HiddenTracker {
    struct E { int key; int hid_streak, other_streak; bool hidden; uint64_t last_ms; };
    std::vector<E> es_;
    unsigned flips_ = 0;  // times a vehicle went from visible to hidden or back (a lot of them means verdicts that cannot make up their mind)
public:
    unsigned flips() const { return flips_; }
    static constexpr uint64_t kStaleMs = 1500;
    void clear() { es_.clear(); }
    size_t count() const { return es_.size(); }
    void update(const std::vector<VehVerdict> &read, uint64_t now_ms) {
        for (const VehVerdict &v : read) {
            if (v.v == V_UNKNOWN) continue;
            E *e = nullptr;
            for (auto &x : es_) if (x.key == v.key) { e = &x; break; }
            if (!e) { es_.push_back({v.key, 0, 0, false, now_ms}); e = &es_.back(); }
            e->last_ms = now_ms;
            const bool was_hidden = e->hidden;
            if (v.v == V_HIDDEN) {
                e->other_streak = 0;
                if (++e->hid_streak >= 2) e->hidden = true;
            } else if (v.v == V_VISIBLE) {
                e->hid_streak = 0; e->other_streak = 0; e->hidden = false;
            } else {  // unclear: not enough to hide, and two in a row bring a hidden box back
                e->hid_streak = 0;
                if (++e->other_streak >= 2) e->hidden = false;
            }
            if (e->hidden != was_hidden) ++flips_;
        }
        expire(now_ms);
    }
    void expire(uint64_t now_ms) {
        size_t k = 0;
        for (size_t i = 0; i < es_.size(); i++) if (now_ms - es_[i].last_ms <= kStaleMs) es_[k++] = es_[i];
        es_.resize(k);
    }
    bool hidden(int key) const { for (const auto &x : es_) if (x.key == key) return x.hidden; return false; }
    std::vector<int> hidden_keys() const { std::vector<int> k; for (const auto &x : es_) if (x.hidden) k.push_back(x.key); std::sort(k.begin(), k.end()); return k; }
};

}  // namespace mx
