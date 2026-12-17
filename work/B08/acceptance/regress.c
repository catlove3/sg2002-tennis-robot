// Run unchanged against the previous and the new kernel. No hardware access.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "fused_rvv_ops.c"

static int failed;
static void check(const char *name, int errors) {
    printf("%s errors=%d\n", name, errors);
    failed += errors != 0;
}

int main(void) {
    static uint8_t src[131072], out[65536];
    for (int i=0; i<65536; i++) {
        src[i] = i >> 8;
        src[i+65536] = i & 255;
    }
    fused_downsample_i422_chroma_rvv(src, out, 65536, 2);
    int errors=0;
    for (int i=0; i<65536; i++)
        errors += out[i] != ((i>>8)+(i&255)+1)/2;
    check("chroma_65536", errors);

    enum { N=6300 };
    static float raw[5*N];
    Box5 det[16];
    raw[N-1]=raw[2*N-1]=raw[3*N-1]=raw[4*N-1]=1.0f;
    raw[5*N-1]=2.0f;
    int n=fused_yolo_postprocess_rawhead_rvv(raw,N,640,480,640,480,.5f,.5f,0,det,16);
    check("raw_last", n!=1 || det[0].x1!=592 || det[0].y1!=432);
    raw[5*N-1]=10;
    n=fused_yolo_postprocess_rawhead_rvv(raw,N,640,480,640,480,.5f,.5f,0,det,16);
    check("raw_high_logit", n!=1 || det[0].score<.999f);
    raw[N-1]=raw[2*N-1]=.5f;
    raw[3*N-1]=raw[4*N-1]=.25f;
    raw[5*N-1]=.8f;
    n=fused_yolo_postprocess_normdec_rvv(raw,N,640,480,640,480,.5f,.5f,0,det,16);
    check("normalized_last", n!=1 || det[0].x1!=240);
    // vsetvl may pick a smaller vl than VLMAX for AVL in (VLMAX,2*VLMAX).
    errors=0;
    for(int count=1; count<=63; ++count) {
        for(int i=0; i<count; ++i) {
            float t[5*63]={0};
            t[i]=t[i+count]=100;
            t[i+2*count]=t[i+3*count]=8;
            t[i+4*count]=.8f;
            errors += fused_yolo_postprocess_rvv(t,count,640,480,640,480,.5f,.5f,det,16)!=1;
        }
    }
    check("tails_2016",errors);
    // Same-score cluster saturates 128 slots before a distinct target and the winner.
    memset(raw,0,sizeof(raw));
    for(int i=0; i<267; ++i) {
        raw[i]=i==266 ? 400 : (i==265 ? 200 : 100);
        raw[i+N]=100;
        raw[i+2*N]=raw[i+3*N]=8;
        raw[i+4*N]=i==266 ? .99f : .6f;
    }
    n=fused_yolo_postprocess_rvv(raw,N,640,480,640,480,.5f,.5f,det,16);
    check("crowded",n!=3 || det[0].x1!=396 || det[2].x1!=196);
    printf("failed_cases=%d\n",failed);
    return failed!=0;
}
