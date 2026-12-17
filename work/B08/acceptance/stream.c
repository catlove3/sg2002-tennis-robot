// Binary protocol for replaying CModel tensors on a stock Linux host or in C906 QEMU.
#include <stdio.h>
#include <stdlib.h>
#include "fused_rvv_ops.c"

int main(void) {
    int hdr[6];
    Box5 out[64];
    float tensor[5*25500];
    while (fread(hdr, sizeof(int), 6, stdin) == 6) {
        int n=hdr[0], sw=hdr[1], sh=hdr[2], dw=hdr[3], dh=hdr[4];
        if (n<1 || n>25500 || fread(tensor,sizeof(float),5*n,stdin)!=(size_t)5*n) return 1;
        int k = hdr[5] ?
            fused_yolo_postprocess_rawhead_rvv(tensor,n,sw,sh,dw,dh,.5f,.5f,0,out,64) :
            fused_yolo_postprocess_rvv(tensor,n,sw,sh,dw,dh,.5f,.5f,out,64);
        if (fwrite(&k,sizeof(int),1,stdout)!=1 || fwrite(out,sizeof(Box5),k,stdout)!=(size_t)k) return 2;
        fflush(stdout);
    }
    return ferror(stdin) != 0;
}
