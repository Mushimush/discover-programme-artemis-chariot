/* Second-stage verifier for the matcha tin (full-resolution, no neural net).
 *
 * WHY THIS EXISTS
 * The FOMO model looks at a 96x96 thumbnail and has learned "dark blob on a
 * light scene". Measured on the desktop bench, it calls a plain black rectangle
 * "matcha" 97% of the time. This file checks every candidate against the
 * 320x240 frame (11x more pixels) with rules the model never learned:
 *
 *   1. The pixels must be GREENER THAN THEIR SURROUNDINGS. Colour is measured
 *      relative to nearby bright pixels (wall/floor), which cancels the
 *      camera's green cast, lens vignetting and the room's light colour.
 *   2. They must be DARKER than their surroundings.
 *   3. They must form ONE COMPACT, UPRIGHT, TIN-SHAPED region.
 *   4. The frame must be bright enough to judge colour at all. If not, the
 *      answer is "don't know", which is treated as "no".
 *
 * It also returns the tin's true outline, which FOMO cannot (FOMO only gives
 * 8px grid cells), so steering and size-based distance become meaningful.
 *
 * This header has no Arduino dependencies on purpose: the exact same code is
 * compiled into the desktop bench (esp32cam/bench) and replayed over photos.
 */
#ifndef TIN_VERIFIER_H
#define TIN_VERIFIER_H

#include <stdint.h>
#include <string.h>

struct TinParams {
    // Scene exposure gate: 75th-percentile luma below this = too dark to judge.
    int min_scene_luma = 70;
    // A pixel is "background reference" if its luma >= this % of scene P75.
    int bright_pct = 70;
    // Tin pixel: green chromaticity (per-mille) above local background by this much...
    int min_green_excess = 22;
    // ...and luma below this % of the local background luma.
    int max_luma_pct = 80;
    // Shape gates for a blob to count as the tin.
    int   min_area = 70;          // px; about a 9x10 tin, i.e. the far limit
    int   min_w = 7, min_h = 8;
    float min_aspect = 0.55f;     // width/height; the tin is ~0.85
    float max_aspect = 1.25f;
    float min_fill = 0.55f;       // blob area / bounding-box area
    int   min_mean_excess = 34;   // mean green excess over the whole blob
};

struct TinBlob {
    int x0, y0, x1, y1;   // inclusive bounding box, frame pixels
    int area;
    int cx, cy;           // centroid
    float fill, aspect;
    int mean_excess;      // mean green excess (per-mille)
    bool clipped;         // touches the frame edge
    bool is_tin;          // passed every gate
    int width() const { return x1 - x0 + 1; }
    int height() const { return y1 - y0 + 1; }
};

enum TinSceneStatus { TIN_SCENE_OK = 0, TIN_SCENE_TOO_DARK = 1 };

class TinVerifier {
public:
    static const int BLOCK = 20;        // background grid cell, px
    static const int MAX_GW = 32, MAX_GH = 24;

    TinParams p;
    int scene_p75 = 0;
    TinSceneStatus status = TIN_SCENE_OK;

    /* Scratch memory the caller provides once (use PSRAM on the ESP32):
     *   excess : w*h bytes   (per-pixel green excess, 0 = not a tin pixel)
     *   queue  : w*h uint32  (flood-fill work list)
     */
    static size_t excessBytes(int w, int h) { return (size_t)w * h; }
    static size_t queueBytes(int w, int h) { return (size_t)w * h * sizeof(uint32_t); }

    /* Find tin-like blobs in the whole frame.
     * frame: w*h*3 bytes. r_off/b_off: byte offset of red/blue inside a pixel
     * (0 and 2 for RGB, 2 and 0 for BGR, which is what the ESP32 decoder gives).
     * Returns how many blobs were written to `out` (largest area first is NOT
     * guaranteed; check is_tin). */
    int analyse(const uint8_t *frame, int w, int h, int r_off, int b_off,
                uint8_t *excess, uint32_t *queue, TinBlob *out, int max_out)
    {
        const int g_off = 1;
        const int n = w * h;

        // ---- 1. scene exposure: luma histogram -> 75th percentile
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
        if (scene_p75 < p.min_scene_luma) {
            status = TIN_SCENE_TOO_DARK;
            return 0;
        }
        status = TIN_SCENE_OK;
        const int bright_thr = scene_p75 * p.bright_pct / 100;

        // ---- 2. local background colour + brightness from bright pixels only
        const int gw = (w + BLOCK - 1) / BLOCK, gh = (h + BLOCK - 1) / BLOCK;
        if (gw > MAX_GW || gh > MAX_GH) return 0;
        static uint32_t sr[MAX_GW * MAX_GH], sg[MAX_GW * MAX_GH], sb[MAX_GW * MAX_GH], sn[MAX_GW * MAX_GH];
        static uint16_t bg_g[MAX_GW * MAX_GH];   // background green chromaticity, per-mille
        static uint8_t  bg_y[MAX_GW * MAX_GH];   // background luma
        memset(sr, 0, sizeof(sr)); memset(sg, 0, sizeof(sg));
        memset(sb, 0, sizeof(sb)); memset(sn, 0, sizeof(sn));
        uint32_t tr = 0, tg = 0, tb = 0, tn = 0;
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
        for (int i = 0; i < gw * gh; i++) { tr += sr[i]; tg += sg[i]; tb += sb[i]; tn += sn[i]; }
        if (tn == 0) { status = TIN_SCENE_TOO_DARK; return 0; }
        for (int gy = 0; gy < gh; gy++) {
            for (int gx = 0; gx < gw; gx++) {
                // pool a 5x5 neighbourhood of blocks so one object cannot be its own background
                uint32_t r = 0, g = 0, b = 0, c = 0;
                for (int dy = -2; dy <= 2; dy++) {
                    for (int dx = -2; dx <= 2; dx++) {
                        const int yy = gy + dy, xx = gx + dx;
                        if (yy < 0 || yy >= gh || xx < 0 || xx >= gw) continue;
                        const int gi = yy * gw + xx;
                        r += sr[gi]; g += sg[gi]; b += sb[gi]; c += sn[gi];
                    }
                }
                if (c < 40) { r = tr; g = tg; b = tb; c = tn; }   // nothing bright nearby: use whole scene
                const int gi = gy * gw + gx;
                bg_g[gi] = (uint16_t)((uint64_t)g * 1000 / (r + g + b + 1));
                bg_y[gi] = (uint8_t)luma(r / c, g / c, b / c);
            }
        }

        // ---- 3. per-pixel test: darker AND greener than local background
        for (int y = 0; y < h; y++) {
            const int gy = y / BLOCK;
            for (int x = 0; x < w; x++) {
                const int i = y * w + x;
                const uint8_t *px = frame + 3 * i;
                const int r = px[r_off], g = px[g_off], b = px[b_off];
                const int gi = gy * gw + x / BLOCK;
                int e = 0;
                if (luma(r, g, b) * 100 < p.max_luma_pct * bg_y[gi]) {
                    const int gp = g * 1000 / (r + g + b + 1);
                    const int d = gp - (int)bg_g[gi];
                    if (d >= p.min_green_excess) e = d > 254 ? 254 : d;
                }
                excess[i] = (uint8_t)e;
            }
        }

        // ---- 4. close small gaps (white label text, JPEG chroma blocks): 3x3 majority
        //         done in place row by row using the queue buffer as a temporary row store
        closeGaps(excess, w, h, (uint8_t *)queue);

        // ---- 5. connected components (8-neighbour flood fill), shape gates
        int count = 0;
        for (int seed = 0; seed < n; seed++) {
            if (excess[seed] == 0 || excess[seed] == 255) continue;
            TinBlob bl;
            flood(excess, w, h, seed, queue, bl);
            if (bl.area < p.min_area / 2) continue;      // ignore specks entirely
            judge(bl, w, h);
            if (count < max_out) out[count++] = bl;
            else {
                // keep the best ones: replace the smallest non-tin
                int worst = -1;
                for (int k = 0; k < max_out; k++)
                    if (!out[k].is_tin && (worst < 0 || out[k].area < out[worst].area)) worst = k;
                if (worst >= 0 && (bl.is_tin || bl.area > out[worst].area)) out[worst] = bl;
            }
        }
        return count;
    }

    /* Does any verified tin blob contain (or lie within `slack` px of) this point? Returns index or -1. */
    static int matchPoint(const TinBlob *blobs, int count, int x, int y, int slack)
    {
        int best = -1;
        for (int i = 0; i < count; i++) {
            if (!blobs[i].is_tin) continue;
            if (x >= blobs[i].x0 - slack && x <= blobs[i].x1 + slack &&
                y >= blobs[i].y0 - slack && y <= blobs[i].y1 + slack) {
                if (best < 0 || blobs[i].area > blobs[best].area) best = i;
            }
        }
        return best;
    }

private:
    static inline int luma(int r, int g, int b) { return (r * 77 + g * 150 + b * 29) >> 8; }

    static void closeGaps(uint8_t *m, int w, int h, uint8_t *tmp)
    {
        // tmp holds a copy of the original mask (w*h bytes; queue buffer is 4x that)
        memcpy(tmp, m, (size_t)w * h);
        for (int y = 1; y < h - 1; y++) {
            for (int x = 1; x < w - 1; x++) {
                const int i = y * w + x;
                int on = 0, sum = 0;
                for (int dy = -1; dy <= 1; dy++)
                    for (int dx = -1; dx <= 1; dx++) {
                        const uint8_t v = tmp[i + dy * w + dx];
                        if (v) { on++; sum += v; }
                    }
                if (tmp[i] == 0 && on >= 6) m[i] = (uint8_t)(sum / on);   // fill hole
                else if (tmp[i] != 0 && on <= 2) m[i] = 0;                // drop speck
            }
        }
    }

    void flood(uint8_t *m, int w, int h, int seed, uint32_t *q, TinBlob &bl)
    {
        int head = 0, tail = 0;
        long sx = 0, sy = 0, se = 0;
        bl.x0 = bl.x1 = seed % w; bl.y0 = bl.y1 = seed / w; bl.area = 0;
        q[tail++] = seed; se += m[seed]; m[seed] = 255;
        while (head < tail) {
            const int i = q[head++];
            const int x = i % w, y = i / w;
            bl.area++; sx += x; sy += y;
            if (x < bl.x0) bl.x0 = x; if (x > bl.x1) bl.x1 = x;
            if (y < bl.y0) bl.y0 = y; if (y > bl.y1) bl.y1 = y;
            for (int dy = -1; dy <= 1; dy++) {
                const int yy = y + dy;
                if (yy < 0 || yy >= h) continue;
                for (int dx = -1; dx <= 1; dx++) {
                    const int xx = x + dx;
                    if (xx < 0 || xx >= w) continue;
                    const int j = yy * w + xx;
                    if (m[j] == 0 || m[j] == 255) continue;
                    se += m[j]; m[j] = 255; q[tail++] = j;
                }
            }
        }
        bl.mean_excess = (int)(se / bl.area);

        // Trim thin leaks (cables, shadows, a dark skirting board the tin stands in
        // front of). For every column take its vertical extent (top-most to
        // bottom-most blob pixel, so holes from white label text do not count
        // against it) and keep the outermost columns whose extent is at least half
        // the tallest. Then the same for rows. What survives is the solid core.
        static uint16_t lo[640], hi[640];
        if (w > 640 || h > 640) return;
        int x0 = bl.x0, x1 = bl.x1, y0 = bl.y0, y1 = bl.y1;
        for (int pass = 0; pass < 2; pass++) {
            const bool cols = (pass == 0);
            const int a0 = cols ? x0 : y0, a1 = cols ? x1 : y1;
            for (int a = a0; a <= a1; a++) { lo[a] = 65535; hi[a] = 0; }
            for (int k = 0; k < tail; k++) {
                const int x = q[k] % w, y = q[k] / w;
                if (x < x0 || x > x1 || y < y0 || y > y1) continue;
                const int a = cols ? x : y, b = cols ? y : x;
                if (b < lo[a]) lo[a] = (uint16_t)b;
                if (b > hi[a]) hi[a] = (uint16_t)b;
            }
            int best = 0;
            for (int a = a0; a <= a1; a++) if (lo[a] != 65535 && hi[a] - lo[a] + 1 > best) best = hi[a] - lo[a] + 1;
            int n0 = a0, n1 = a1;
            while (n0 < n1 && (lo[n0] == 65535 || (hi[n0] - lo[n0] + 1) * 2 < best)) n0++;
            while (n1 > n0 && (lo[n1] == 65535 || (hi[n1] - lo[n1] + 1) * 2 < best)) n1--;
            if (cols) { x0 = n0; x1 = n1; } else { y0 = n0; y1 = n1; }
        }
        int area = 0; sx = 0; sy = 0;
        for (int k = 0; k < tail; k++) {
            const int x = q[k] % w, y = q[k] / w;
            if (x >= x0 && x <= x1 && y >= y0 && y <= y1) { area++; sx += x; sy += y; }
        }
        if (area > 0) {
            bl.x0 = x0; bl.x1 = x1; bl.y0 = y0; bl.y1 = y1; bl.area = area;
        }
        bl.cx = (int)(sx / bl.area); bl.cy = (int)(sy / bl.area);
    }

    void judge(TinBlob &bl, int w, int h)
    {
        const int bw = bl.width(), bh = bl.height();
        bl.fill = (float)bl.area / (float)(bw * bh);
        bl.aspect = (float)bw / (float)bh;
        bl.clipped = (bl.x0 <= 0 || bl.y0 <= 0 || bl.x1 >= w - 1 || bl.y1 >= h - 1);
        bool ok = bl.area >= p.min_area && bw >= p.min_w && bh >= p.min_h &&
                  bl.fill >= p.min_fill && bl.mean_excess >= p.min_mean_excess;
        if (ok) {
            if (!bl.clipped) {
                ok = bl.aspect >= p.min_aspect && bl.aspect <= p.max_aspect;
            } else {
                // Partly out of view: shape is unreliable, so only accept when it is
                // big (close) and not absurdly elongated.
                ok = bl.area >= 1500 && bl.aspect >= 0.35f && bl.aspect <= 1.8f;
            }
        }
        bl.is_tin = ok;
    }
};

#endif // TIN_VERIFIER_H
