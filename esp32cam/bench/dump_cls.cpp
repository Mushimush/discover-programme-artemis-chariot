#include <cstdio>
#include <vector>
#include "../src/rocket_verifier.h"
int main(int argc,char**argv){const int W=320,H=240;FILE*f=fopen(argv[1],"rb");std::vector<uint8_t> fr(W*H*3),c(W*H),o(W*H*3);std::vector<uint32_t>q(W*H);
fread(fr.data(),1,fr.size(),f);RocketVerifier v;RocketBlob b[16];int nb=v.analyse(fr.data(),W,H,0,2,c.data(),q.data(),b,16);
const uint8_t col[4][3]={{128,128,128},{0,0,0},{255,255,255},{0,255,0}};for(int i=0;i<W*H;i++)for(int k=0;k<3;k++)o[i*3+k]=col[c[i]][k];
FILE*g=fopen(argv[2],"wb");fwrite(o.data(),1,o.size(),g);for(int i=0;i<nb;i++)printf("%d,%d,%d,%d lime=%d body=%d cap=%d %s\n",b[i].x0,b[i].y0,b[i].x1,b[i].y1,b[i].lime_px,b[i].body_rows,b[i].cap_rows,b[i].why);}
