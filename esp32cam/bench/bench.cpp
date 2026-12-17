// Replays 320x240 RGB888 frames through the same pipeline as esp32cam/src/main.cpp:
//   centre-crop + resize to 96x96 -> FOMO model -> full-resolution tin verifier.
// usage: bench frames.bin [mask_out.bin]   (frames.bin = concatenated raw RGB frames)
// Prints one line per frame:  idx | status p75 | F label,conf,x,y,w,h ... | B x0,y0,x1,y1,area,fill,aspect,excess,clipped,is_tin ...
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <vector>
#include "edge-impulse-sdk/classifier/ei_run_classifier.h"
#include "edge-impulse-sdk/dsp/image/image.hpp"
#include "tin_verifier.h"

static uint8_t *model_buf;
static int get_data(size_t offset, size_t length, float *out) {
    size_t ix = offset * 3;
    for (size_t i = 0; i < length; i++, ix += 3)
        out[i] = (model_buf[ix] << 16) + (model_buf[ix + 1] << 8) + model_buf[ix + 2];
    return 0;
}

int main(int argc, char **argv) {
    const int W = 320, H = 240;
    if (argc < 2) { fprintf(stderr, "usage: bench frames.bin [mask_out.bin]\n"); return 1; }
    FILE *f = fopen(argv[1], "rb");
    if (!f) { perror("open"); return 1; }
    FILE *mf = argc > 2 ? fopen(argv[2], "wb") : nullptr;
    std::vector<uint8_t> frame(W * H * 3), small(W * H * 3), excess(W * H);
    std::vector<uint32_t> queue(W * H);
    model_buf = small.data();
    TinVerifier tv;
    TinBlob blobs[16];
    int n = 0;
    while (fread(frame.data(), 1, frame.size(), f) == frame.size()) {
        ei::image::processing::crop_and_interpolate_rgb888(frame.data(), W, H, small.data(), 96, 96);
        ei::signal_t signal;
        signal.total_length = 96 * 96;
        signal.get_data = &get_data;
        ei_impulse_result_t result = {0};
        EI_IMPULSE_ERROR e = run_classifier(&signal, &result, false);
        printf("%d | %d %d | F", n, 0, 0);
        if (e == EI_IMPULSE_OK)
            for (uint32_t i = 0; i < result.bounding_boxes_count; i++) {
                auto bb = result.bounding_boxes[i];
                if (bb.value == 0) continue;
                printf(" %s,%.3f,%u,%u,%u,%u", bb.label, bb.value, bb.x, bb.y, bb.width, bb.height);
            }
        int nb = tv.analyse(frame.data(), W, H, 0, 2, excess.data(), queue.data(), blobs, 16);
        printf(" | S %d %d | B", (int)tv.status, tv.scene_p75);
        for (int i = 0; i < nb; i++) {
            const TinBlob &b = blobs[i];
            printf(" %d,%d,%d,%d,%d,%.2f,%.2f,%d,%d,%d", b.x0, b.y0, b.x1, b.y1, b.area, b.fill, b.aspect,
                   b.mean_excess, (int)b.clipped, (int)b.is_tin);
        }
        printf("\n");
        if (mf) fwrite(excess.data(), 1, excess.size(), mf);
        n++;
    }
    return 0;
}
