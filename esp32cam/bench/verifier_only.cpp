// Runs ONLY the rocket verifier (no model) over raw 320x240 RGB frames.
// usage: verifier_only frames.bin   -> one line per frame:
//   idx status p75 | x0,y0,x1,y1,lime_px,body_rows,cap_rows,aspect,is_tin,why ...
#include <cstdio>
#include <vector>
#include "../src/rocket_verifier.h"
int main(int argc, char **argv) {
    const int W = 320, H = 240;
    if (argc < 2) { fprintf(stderr, "usage: verifier_only frames.bin\n"); return 1; }
    FILE *f = fopen(argv[1], "rb");
    if (!f) { perror("open"); return 1; }
    std::vector<uint8_t> frame(W * H * 3), cls(W * H);
    std::vector<uint32_t> q(W * H);
    RocketVerifier v; RocketBlob b[16];
    for (int n = 0; fread(frame.data(), 1, frame.size(), f) == frame.size(); n++) {
        int nb = v.analyse(frame.data(), W, H, 0, 2, cls.data(), q.data(), b, 16);
        printf("%d %d %d |", n, (int)v.status, v.scene_p75);
        for (int i = 0; i < nb; i++) {
            for (char *c = b[i].why; *c; c++) if (*c == ' ') *c = '_';
            printf(" %d,%d,%d,%d,%d,%d,%d,%.2f,%d,%s", b[i].x0, b[i].y0, b[i].x1, b[i].y1, b[i].lime_px,
                   b[i].body_rows, b[i].cap_rows, b[i].aspect, (int)b[i].is_tin, b[i].why);
        }
        printf("\n");
    }
}
