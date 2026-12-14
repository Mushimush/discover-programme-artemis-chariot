/* Second-stage verifier for the toy rocket (full-resolution, no neural net).
 *
 * WHAT IT LOOKS FOR
 * The rocket, seen from any side, is a vertical stack:
 *     dark slate nose cap        (top)
 *     white body                 (middle; may carry a lime porthole)
 *     dark base + LIME thruster tips and base ring   (bottom)
 * The lime is the strongest clue: very saturated yellow-green with almost no
 * blue, which few things in a room have. So:
 *
 *   1. White-balance every pixel against nearby bright pixels (wall/floor),
 *      which cancels the camera's colour cast and the room's light colour.
 *   2. Mark LIME pixels (green high, red close to green, blue far below both)
 *      and DARK pixels (much darker than the local background).
 *   3. Group nearby lime blobs (tips + ring + porthole = one rocket).
 *   4. Above each lime group, walk up a narrow column and require the stack:
 *      [base: anything] -> [white body] -> [dark cap] -> [not dark again].
 *      Its height must fit the lime group's width (the rocket is ~0.75 as wide
 *      as it is tall).
 *   5. Frames too dark to judge colour give "don't know", treated as "no".
 *
 * Returns the rocket's outline (lime width x cap-to-base height) for steering
 * and distance. No Arduino dependencies: the same code is compiled into the
 * desktop bench (esp32cam/bench) and replayed over photos.
 */
#ifndef ROCKET_VERIFIER_H
#define ROCKET_VERIFIER_H

#include <stdint.h>
#include <string.h>

struct RocketParams {
    int min_scene_luma = 60;   // 75th-percentile luma below this = too dark to judge
    int bright_pct = 70;       // background reference pixels: luma >= this % of scene P75
    // Lime test on white-balanced RGB (percent of green):
    int lime_min_g = 55;       // green channel at least this bright
    int lime_max_b_pct = 60;   // blue  <= 60% of green (loose: distant lime blurs pale)
    int strong_b_pct = 45;     // "strong" lime: blue <= 45% of green. Each lime blob needs
    int min_strong_pct = 25;   // ...this % of strong pixels (glass edges: blue ~58%, none)
    int lime_min_r_pct = 55;   // red   >= 55% of green (rejects plant / pure green)
    int lime_max_r_pct = 115;  // red   <= 115% of green (rejects yellow-orange, wood)
    int dark_pct = 50;         // dark pixel: luma < 50% of local background luma
    int body_pct = 55;         // body pixel: luma >= 55% of local background, not lime
    // Shape:
    int min_lime_w = 8;        // px; lime group narrower than this = too far to trust
    int min_lime_px = 6;       // lime pixels in a group
    float min_aspect = 0.45f;  // width / height of the whole rocket (~0.75 expected)
    float max_aspect = 1.15f;
};

struct RocketBlob {
    int x0, y0, x1, y1;   // inclusive bounding box, frame pixels
    int area;             // bounding-box area
    int cx, cy;           // centre
    float fill, aspect;
    int mean_excess;      // lime pixel count in the group (strength)
    bool clipped;         // touches the frame edge
    bool is_tin;          // passed every gate (name kept so main.cpp code is shared)
    int lime_px;
    int body_rows, cap_rows;
    char why[16];         // first gate that failed, for the bench
    int width() const { return x1 - x0 + 1; }
    int height() const { return y1 - y0 + 1; }
};

enum RocketSceneStatus { ROCKET_SCENE_OK = 0, ROCKET_SCENE_TOO_DARK = 1 };

class RocketVerifier {
public:
    static const int BLOCK = 20;
    static const int MAX_GW = 32, MAX_GH = 24;
    static const int MAX_COMP = 64;

    RocketParams p;
    int scene_p75 = 0;
    RocketSceneStatus status = ROCKET_SCENE_OK;

    /* Scratch the caller provides once (PSRAM on the ESP32):
     *   cls   : w*h bytes   (pixel class: 0 other, 1 dark, 2 body, 3 lime, 4 strong lime; 0x80 = visited)
     *   queue : w*h uint32  (flood-fill work list) */
    static size_t excessBytes(int w, int h) { return (size_t)w * h; }
    static size_t queueBytes(int w, int h) { return (size_t)w * h * sizeof(uint32_t); }

    enum { C_OTHER = 0, C_DARK = 1, C_BODY = 2, C_LIME = 3, C_STRONG = 4 };

    int analyse(const uint8_t *frame, int w, int h, int r_off, int b_off,
                uint8_t *cls, uint32_t *queue, RocketBlob *out, int max_out)
    {
        const int g_off = 1, n = w * h;

        // ---- 1. scene exposure
        uint32_t hist[256];
        memset(hist, 0, sizeof(hist));
        for (int i = 0; i < n; i++) {
            const uint8_t *px = frame + 3 * i;
            hist[luma(px[r_off], px[g_off], px[b_off])]++;
        }
        uint32_t acc = 0;
        scene_p75 = 255;
        for (int v = 0; v < 256; v++) {
            acc += hist[v];
            if (acc * 4 >= (uint32_t)n * 3) { scene_p75 = v; break; }
        }
        if (scene_p75 < p.min_scene_luma) { status = ROCKET_SCENE_TOO_DARK; return 0; }
        status = ROCKET_SCENE_OK;
        const int bright_thr = scene_p75 * p.bright_pct / 100;

        // ---- 2. local background colour from bright pixels (5x5 blocks pooled)
        const int gw = (w + BLOCK - 1) / BLOCK, gh = (h + BLOCK - 1) / BLOCK;
        if (gw > MAX_GW || gh > MAX_GH) return 0;
        static uint32_t sr[MAX_GW * MAX_GH], sg[MAX_GW * MAX_GH], sb[MAX_GW * MAX_GH], sn[MAX_GW * MAX_GH];
        static uint16_t kr[MAX_GW * MAX_GH], kg[MAX_GW * MAX_GH], kb[MAX_GW * MAX_GH]; // balance gains x256
        static uint8_t  bg_y[MAX_GW * MAX_GH];
        memset(sr, 0, sizeof(sr)); memset(sg, 0, sizeof(sg));
        memset(sb, 0, sizeof(sb)); memset(sn, 0, sizeof(sn));
        for (int y = 0; y < h; y++) {
            const int gy = y / BLOCK;
            for (int x = 0; x < w; x++) {
                const uint8_t *px = frame + 3 * (y * w + x);
                const int r = px[r_off], g = px[g_off], b = px[b_off];
                if (luma(r, g, b) < bright_thr) continue;
                const int gi = gy * gw + x / BLOCK;
                sr[gi] += r; sg[gi] += g; sb[gi] += b; sn[gi]++;
            }
        }
        uint32_t tr = 0, tg = 0, tb = 0, tn = 0;
        for (int i = 0; i < gw * gh; i++) { tr += sr[i]; tg += sg[i]; tb += sb[i]; tn += sn[i]; }
        if (tn == 0) { status = ROCKET_SCENE_TOO_DARK; return 0; }
        for (int gy = 0; gy < gh; gy++) {
            for (int gx = 0; gx < gw; gx++) {
                uint32_t r = 0, g = 0, b = 0, c = 0;
                for (int dy = -2; dy <= 2; dy++)
                    for (int dx = -2; dx <= 2; dx++) {
                        const int yy = gy + dy, xx = gx + dx;
                        if (yy < 0 || yy >= gh || xx < 0 || xx >= gw) continue;
                        const int gi = yy * gw + xx;
                        r += sr[gi]; g += sg[gi]; b += sb[gi]; c += sn[gi];
                    }
                if (c < 40) { r = tr; g = tg; b = tb; c = tn; }
                const int gi = gy * gw + gx;
                const uint32_t ar = r / c + 1, ag = g / c + 1, ab = b / c + 1;
                const uint32_t mx = ar > ag ? (ar > ab ? ar : ab) : (ag > ab ? ag : ab);
                kr[gi] = (uint16_t)(mx * 256 / ar);   // gains that make the background neutral
                kg[gi] = (uint16_t)(mx * 256 / ag);
                kb[gi] = (uint16_t)(mx * 256 / ab);
                bg_y[gi] = (uint8_t)luma(ar, ag, ab);
            }
        }

        // ---- 3. classify pixels
        for (int y = 0; y < h; y++) {
            const int gy = y / BLOCK;
            for (int x = 0; x < w; x++) {
                const int i = y * w + x, gi = gy * gw + x / BLOCK;
                const uint8_t *px = frame + 3 * i;
                const int r = (px[r_off] * kr[gi]) >> 8, g = (px[g_off] * kg[gi]) >> 8, b = (px[b_off] * kb[gi]) >> 8;
                const int yv = luma(px[r_off], px[g_off], px[b_off]) * 100;
                uint8_t c = C_OTHER;
                if (g >= p.lime_min_g && b * 100 <= g * p.lime_max_b_pct &&
                    r * 100 >= g * p.lime_min_r_pct && r * 100 <= g * p.lime_max_r_pct)
                    c = (b * 100 <= g * p.strong_b_pct) ? C_STRONG : C_LIME;
                else if (yv < p.dark_pct * bg_y[gi]) c = C_DARK;
                else if (yv >= p.body_pct * bg_y[gi]) c = C_BODY;
                cls[i] = c;
            }
        }

        // ---- 4. lime components
        int nc = 0;
        static int cx0[MAX_COMP], cy0[MAX_COMP], cx1[MAX_COMP], cy1[MAX_COMP], cpx[MAX_COMP];
        for (int seed = 0; seed < n; seed++) {
            if (cls[seed] != C_LIME && cls[seed] != C_STRONG) continue;
            int x0, y0, x1, y1, cnt, strong;
            floodLime(cls, w, h, seed, queue, x0, y0, x1, y1, cnt, strong);
            if (cnt < 2 || nc >= MAX_COMP) continue;
            if (strong * 100 < cnt * p.min_strong_pct) continue;   // pale green (glass, tint): not lime
            cx0[nc] = x0; cy0[nc] = y0; cx1[nc] = x1; cy1[nc] = y1; cpx[nc] = cnt; nc++;
        }
        for (int i = 0; i < n; i++) cls[i] &= 0x7F;

        // ---- 5. merge nearby lime components into rocket candidates
        bool merged = true;
        while (merged) {
            merged = false;
            for (int a = 0; a < nc && !merged; a++)
                for (int b = a + 1; b < nc && !merged; b++) {
                    const int wa = cx1[a] - cx0[a] + 1, wb = cx1[b] - cx0[b] + 1;
                    const int s = (wa > wb ? wa : wb) + 4;
                    const int hgap = gap(cx0[a], cx1[a], cx0[b], cx1[b]);
                    const int vgap = gap(cy0[a], cy1[a], cy0[b], cy1[b]);
                    if (hgap <= s && vgap <= s * 3 / 2) {
                        cx0[a] = min_(cx0[a], cx0[b]); cy0[a] = min_(cy0[a], cy0[b]);
                        cx1[a] = max_(cx1[a], cx1[b]); cy1[a] = max_(cy1[a], cy1[b]);
                        cpx[a] += cpx[b];
                        cx0[b] = cx0[nc - 1]; cy0[b] = cy0[nc - 1]; cx1[b] = cx1[nc - 1];
                        cy1[b] = cy1[nc - 1]; cpx[b] = cpx[nc - 1]; nc--;
                        merged = true;
                    }
                }
        }

        // ---- 6. check the vertical stack above each candidate
        int count = 0;
        for (int k = 0; k < nc && count < max_out; k++) {
            if (cpx[k] < p.min_lime_px / 2) continue;
            RocketBlob bl;
            judge(cls, w, h, cx0[k], cy0[k], cx1[k], cy1[k], cpx[k], bl);
            out[count++] = bl;
        }
        return count;
    }

    static int matchPoint(const RocketBlob *blobs, int count, int x, int y, int slack)
    {
        int best = -1;
        for (int i = 0; i < count; i++) {
            if (!blobs[i].is_tin) continue;
            if (x >= blobs[i].x0 - slack && x <= blobs[i].x1 + slack &&
                y >= blobs[i].y0 - slack && y <= blobs[i].y1 + slack)
                if (best < 0 || blobs[i].area > blobs[best].area) best = i;
        }
        return best;
    }

private:
    static inline int luma(int r, int g, int b) { return (r * 77 + g * 150 + b * 29) >> 8; }
    static inline int min_(int a, int b) { return a < b ? a : b; }
    static inline int max_(int a, int b) { return a > b ? a : b; }
    static inline int gap(int a0, int a1, int b0, int b1) {
        if (a1 < b0) return b0 - a1 - 1;
        if (b1 < a0) return a0 - b1 - 1;
        return 0;
    }

    static void floodLime(uint8_t *m, int w, int h, int seed, uint32_t *q,
                          int &x0, int &y0, int &x1, int &y1, int &cnt, int &strong)
    {
        int head = 0, tail = 0;
        x0 = x1 = seed % w; y0 = y1 = seed / w; cnt = 0; strong = 0;
        q[tail++] = seed; m[seed] |= 0x80;
        while (head < tail) {
            const int i = q[head++], x = i % w, y = i / w;
            cnt++;
            if ((m[i] & 0x7F) == C_STRONG) strong++;
            if (x < x0) x0 = x; if (x > x1) x1 = x;
            if (y < y0) y0 = y; if (y > y1) y1 = y;
            for (int dy = -1; dy <= 1; dy++) {
                const int yy = y + dy;
                if (yy < 0 || yy >= h) continue;
                for (int dx = -1; dx <= 1; dx++) {
                    const int xx = x + dx;
                    if (xx < 0 || xx >= w) continue;
                    const int j = yy * w + xx;
                    if (m[j] != C_LIME && m[j] != C_STRONG) continue;   // visited ones carry 0x80
                    m[j] |= 0x80; q[tail++] = j;
                }
            }
        }
    }

    enum { R_OTHER, R_DARK, R_BODY };

    // Classify one row of the centre column band.
    static int rowClass(const uint8_t *cls, int w, int y, int bx0, int bx1)
    {
        int d = 0, b = 0, t = bx1 - bx0 + 1;
        for (int x = bx0; x <= bx1; x++) {
            const uint8_t c = cls[y * w + x];
            if (c == C_DARK) d++; else if (c == C_BODY) b++;
        }
        if (d * 2 >= t) return R_DARK;
        if (b * 2 >= t) return R_BODY;
        return R_OTHER;
    }

    void judge(const uint8_t *cls, int w, int h, int lx0, int ly0, int lx1, int ly1, int lime_px, RocketBlob &bl)
    {
        const int lw = lx1 - lx0 + 1, cx = (lx0 + lx1) / 2;
        int half = lw * 3 / 10; if (half < 1) half = 1;
        const int bx0 = max_(0, cx - half), bx1 = min_(w - 1, cx + half);
        int L = lw * 2; if (L > ly1) L = ly1;      // rows above the lime bottom we look at
        static uint8_t rc[512];
        if (L >= 512) L = 511;
        for (int t = 0; t <= L; t++) rc[t] = (uint8_t)rowClass(cls, w, ly1 - t, bx0, bx1);

        // Every dark run (1-row gaps bridged) is a possible nose cap. Keep the
        // HIGHEST one that has white body below it and something not-dark above
        // it; lettering, stripes and the porthole sit lower and are skipped.
        int best_top = -1, best_cap = 0, best_body = 0;
        const char *why = "no cap";
        int t = 0;
        while (t <= L) {
            if (rc[t] != R_DARK) { t++; continue; }
            int s0 = t, e = t;
            while (e + 1 <= L && (rc[e + 1] == R_DARK || (e + 2 <= L && rc[e + 2] == R_DARK))) e++;
            t = e + 1;
            const int cap = e - s0 + 1;
            // above the run: at least 2 non-dark rows, or the frame top
            const int top_y = ly1 - e;
            bool open_above = true;
            for (int k = 1; k <= 2; k++) {
                // past the scan window: fine only if that is the frame top
                if (e + k > L) { open_above = (top_y - k < 0); break; }
                if (rc[e + k] == R_DARK) open_above = false;
            }
            int body = 0;
            for (int k = 0; k < s0; k++) if (rc[k] == R_BODY) body++;
            const int hgt = e + 1;
            const float aspect = (float)lw / (float)hgt;
            const char *fail = 0;
            if (!open_above) fail = "cap too tall";
            else if (cap > lw * 7 / 10) fail = "cap too tall";
            else if (cap < max_(1, lw / 12)) fail = "thin cap";
            else if (body < max_(2, lw / 4) || body * 100 < s0 * 35) fail = "short body";
            else if (top_y > 0 && (aspect < p.min_aspect || aspect > p.max_aspect)) fail = "aspect";
            if (!fail) { best_top = top_y; best_cap = cap; best_body = body; }
            else if (best_top < 0) why = fail;
        }
        const bool hit_top = best_top == 0;
        const int cap_top = best_top;
        const int body = best_body, cap = best_cap;
        int y = cap_top;
        const int phase = cap_top >= 0 ? 2 : 0;
        if (cap_top >= 0) why = "ok";
        bl.x0 = lx0; bl.x1 = lx1;
        bl.y1 = ly1;
        bl.y0 = cap_top >= 0 ? cap_top : max_(0, ly1 - L);
        (void)y; (void)ly0;
        bl.lime_px = lime_px; bl.mean_excess = lime_px;
        bl.body_rows = body; bl.cap_rows = cap;
        bl.area = bl.width() * bl.height();
        bl.cx = (bl.x0 + bl.x1) / 2; bl.cy = (bl.y0 + bl.y1) / 2;
        bl.aspect = (float)bl.width() / (float)bl.height();
        bl.fill = 1.0f;
        bl.clipped = (bl.x0 <= 0 || bl.y0 <= 0 || bl.x1 >= w - 1 || bl.y1 >= h - 1);

        bool ok = (phase == 2);
        if (ok && lw < p.min_lime_w) { ok = false; why = "too far"; }
        if (ok && lime_px < p.min_lime_px) { ok = false; why = "few lime"; }
        if (ok && hit_top && lw < 60) { ok = false; why = "clipped far"; }
        bl.is_tin = ok;
        strncpy(bl.why, ok ? "ok" : why, sizeof(bl.why) - 1);
        bl.why[sizeof(bl.why) - 1] = 0;
    }
};

#endif // ROCKET_VERIFIER_H
