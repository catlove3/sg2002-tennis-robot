/*
 * AKA-00 camera and single-class YOLO kernels. Compile with -ffp-contract=off
 * for the same rounding as akars. C callers must supply disjoint, correctly
 * sized buffers. The Rust bridge checks the sizes before crossing the ABI.
 */
#include <float.h>
#include <limits.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#if defined(__riscv_xtheadvector)
#include <riscv_vector_v0p10.h>
/* ceil((a+b)/2) = (a|b) - floor((a^b)/2), no overflow or vxrm dependency. */
static inline vuint8m2_t avg_up(vuint8m2_t a, vuint8m2_t b, size_t vl) {
    vuint8m2_t d = __riscv_vxor_vv_u8m2(a, b, vl);
    return __riscv_vsub_vv_u8m2(__riscv_vor_vv_u8m2(a,b,vl),
                               __riscv_vsrl_vx_u8m2(d,1,vl), vl);
}
static inline uint8_t block_max(vuint8m2_t v, size_t vl) {
    vuint8m1_t zero = __riscv_vmv_s_x_u8m1(0, 1);
    return __riscv_vmv_x_s_u8m1_u8(__riscv_vredmaxu_vs_u8m2_u8m1(v, zero, vl));
}
#endif

static inline uint8_t avg(uint8_t a, uint8_t b) { return (a + b + 1) >> 1; }

void fused_downsample_i422_chroma_rvv(const uint8_t *src, uint8_t *dst, size_t cw, size_t h) {
    if (!src || !dst || !cw || h % 2 || h > SIZE_MAX / cw) return;
    for (size_t r=0; r<h; r+=2) {
        const uint8_t *a = src + r*cw, *b = a+cw;
        uint8_t *out = dst + (r/2)*cw;
#if defined(__riscv_xtheadvector)
        for (size_t x=0; x<cw;) {
            size_t vl = __riscv_vsetvl_e8m2(cw-x);
            vuint8m2_t v = avg_up(__riscv_th_vlbu_v_u8m2(a+x,vl),
                                  __riscv_th_vlbu_v_u8m2(b+x,vl), vl);
            __riscv_th_vsb_v_u8m2(out+x,v,vl);
            x += vl;
        }
#else
        for (size_t x=0; x<cw; ++x) out[x] = avg(a[x], b[x]);
#endif
    }
}

typedef struct { int w, h, left, top; float scale; } Window;

static Window letterbox(int sw, int sh, int dw, int dh) {
    double scale = fmin((double)dw/sw, (double)dh/sh);
    int w = (int)(sw*scale) & ~1, h = (int)(sh*scale) & ~1;
    if (w < 2) w = 2;
    if (h < 2) h = 2;
    return (Window){w, h, (dw-w)/2, (dh-h)/2, (float)scale};
}

typedef struct { unsigned a, b, weight; } Tap;
static Tap tap(unsigned i, unsigned len, unsigned dst) {
    double p = (i+0.5)*((double)len/dst)-0.5;
    if (p <= 0) return (Tap){0,0,0};
    if (p >= len-1) return (Tap){len-1,len-1,0};
    unsigned a = (unsigned)p;
    return (Tap){a, a+1, (unsigned)((p-a)*256+0.5)};
}

/* Read virtual I420 chroma samples directly from I422, before interpolation. */
static inline unsigned blend(const uint8_t *row, size_t step, Tap x) {
    unsigned a = step ? avg(row[x.a],row[x.a+step]) : row[x.a];
    unsigned b = step ? avg(row[x.b],row[x.b+step]) : row[x.b];
    return a*(256-x.weight) + b*x.weight;
}

static void scale_plane(const uint8_t *src, size_t sw, size_t sh, uint8_t *dst,
                        size_t stride, size_t w, size_t h, int chroma) {
    if (sw == w && sh == h && stride == w) {
        if (chroma) fused_downsample_i422_chroma_rvv(src,dst,w,2*h);
        else memcpy(dst,src,w*h);
        return;
    }
    const size_t step = chroma ? sw : 0;
    /* Bounded scratch even for larger camera frames. */
    enum { TILE = 128 };
    Tap xs[TILE];
    for (size_t start=0; start<w; start+=TILE) {
        size_t n = w-start < TILE ? w-start : TILE;
        for (size_t x=0; x<n; ++x) xs[x] = tap(start+x,sw,w);
        for (size_t y=0; y<h; ++y) {
            Tap t = tap(y,sh,h);
            const uint8_t *a = src + t.a*(sw+step), *b = src + t.b*(sw+step);
            for (size_t x=0; x<n; ++x) {
                unsigned v = blend(a,step,xs[x])*(256-t.weight) + blend(b,step,xs[x])*t.weight;
                dst[y*stride+start+x] = (uint8_t)((v+32768)>>16);
            }
        }
    }
}

static int valid_frame(size_t w, size_t h) {
    return w && h && !((w|h)&1) && w <= INT_MAX && h <= INT_MAX && h <= SIZE_MAX/2/w;
}

void fused_i422_to_i420_letterbox_rvv(
    const uint8_t *y, const uint8_t *u, const uint8_t *v, size_t sw, size_t sh,
    uint8_t *out, size_t dw, size_t dh
) {
    if (!y || !u || !v || !out || !valid_frame(sw,sh) || !valid_frame(dw,dh)) return;
    size_t n = dw*dh;
    if (sw == dw && sh == dh) {
        memcpy(out,y,n);
        fused_downsample_i422_chroma_rvv(u,out+n,sw/2,sh);
        fused_downsample_i422_chroma_rvv(v,out+n+n/4,sw/2,sh);
        return;
    }
    Window r = letterbox(sw,sh,dw,dh);
    if (r.left || r.top) {
        memset(out,0,n);
        memset(out+n,128,n/2);
    }
    scale_plane(y,sw,sh,out+r.top*dw+r.left,dw,r.w,r.h,0);
    uint8_t *c = out+n+(r.top/2)*(dw/2)+r.left/2;
    scale_plane(u,sw/2,sh/2,c,    dw/2,r.w/2,r.h/2,1);
    scale_plane(v,sw/2,sh/2,c+n/4,dw/2,r.w/2,r.h/2,1);
}

/* One sample per horizontal pair in akars. The older full-size mask APIs
 * retain one decision per pixel. The two representations are not interchangeable. */
static inline int byte(int x) { return x < 0 ? 0 : (x > 255 ? 255 : x); }

static inline int is_red_yuv_exact(uint8_t y, uint8_t u8, uint8_t v8) {
    int u = u8-128, v = v8-128;
    int r = byte(y + ((91881*v)>>16));
    if (r < 50) return 0;
    int g = byte(y - ((22554*u + 46802*v)>>16));
    int b = byte(y + ((116130*u)>>16));
    if (r < g || r < b) return 0;
    int d = r - (g < b ? g : b);
    if (d*255 < r*80) return 0;
    /* Integer hue truncation gives [0,21) and [340,360). */
    return g >= b ? 60*(g-b) < 21*d : 60*(b-g) <= 20*d;
}

static inline void red_row(const uint8_t *y, const uint8_t *u, const uint8_t *v,
                           uint8_t *mask, size_t n, int grid) {
    for (size_t i=0; i<n; ++i) {
        if (v[i] < 135) continue;
        if (grid) {
            mask[i] = is_red_yuv_exact((y[2*i]+y[2*i+1])/2,u[i],v[i]);
        } else {
            mask[2*i]   = is_red_yuv_exact(y[2*i],u[i],v[i]);
            mask[2*i+1] = is_red_yuv_exact(y[2*i+1],u[i],v[i]);
        }
    }
}

static void camera(const uint8_t *y, const uint8_t *u, const uint8_t *v,
                   size_t w, size_t h, uint8_t *i420, uint8_t *mask, int grid) {
    if (!y || !u || !v || !mask || !valid_frame(w,h)) return;
    size_t cw = w/2, n = w*h, mstep = grid ? 1 : 2;
    if (i420) memcpy(i420,y,n);
    memset(mask,0,cw*h*mstep);
    for (size_t i=0; i<cw*h; i+=2*cw) {
        for (size_t x=0; x<cw;) {
            size_t k = i+x;
#if defined(__riscv_xtheadvector)
            size_t vl = __riscv_vsetvl_e8m2(cw-x);
            vuint8m2_t v0 = __riscv_th_vlbu_v_u8m2(v+k,vl);
            vuint8m2_t v1 = __riscv_th_vlbu_v_u8m2(v+k+cw,vl);
            if (i420) {
                vuint8m2_t u0 = __riscv_th_vlbu_v_u8m2(u+k,vl);
                vuint8m2_t u1 = __riscv_th_vlbu_v_u8m2(u+k+cw,vl);
                uint8_t *dst = i420+n+i/2+x;
                __riscv_th_vsb_v_u8m2(dst,avg_up(u0,u1,vl),vl);
                __riscv_th_vsb_v_u8m2(dst+n/4,avg_up(v0,v1,vl),vl);
            }
            int first = block_max(v0,vl) >= 135, second = block_max(v1,vl) >= 135;
#else
            size_t vl = cw-x;
            int first = 1, second = 1;
            if (i420) {
                uint8_t *dst = i420+n+i/2+x;
                for (size_t j=0; j<vl; ++j) {
                    dst[j] = avg(u[k+j],u[k+cw+j]);
                    dst[n/4+j] = avg(v[k+j],v[k+cw+j]);
                }
            }
#endif
            if (first) red_row(y+2*k,u+k,v+k,mask+k*mstep,vl,grid);
            k += cw;
            if (second) red_row(y+2*k,u+k,v+k,mask+k*mstep,vl,grid);
            x += vl;
        }
    }
}

void fused_yuv422_red_bucket_mask_rvv(const uint8_t *y, const uint8_t *u, const uint8_t *v,
                                      size_t w, size_t h, uint8_t *mask) {
    camera(y,u,v,w,h,NULL,mask,0);
}

void fused_i422_to_i420_and_redmask_rvv(const uint8_t *y, const uint8_t *u, const uint8_t *v,
                                         size_t w, size_t h, uint8_t *out, uint8_t *mask) {
    camera(y,u,v,w,h,out,mask,0);
}

/* W/2 by H output, compatible with bucket.rs. NULL out skips I420 conversion. */
void fused_i422_to_i420_and_redgrid_rvv(const uint8_t *y, const uint8_t *u, const uint8_t *v,
                                         size_t w, size_t h, uint8_t *out, uint8_t *grid) {
    camera(y,u,v,w,h,out,grid,1);
}

typedef struct { float x1, y1, x2, y2, score; } Box5;
typedef enum { PIXELS, NORMALIZED, RAW } Layout;
typedef struct { int first, end, cols, stride; } Level;

static inline int next_hit(const float *scores, int pos, int n, float lo, float hi) {
#if defined(__riscv_xtheadvector)
    while (pos < n) {
        size_t vl = __riscv_vsetvl_e32m4((size_t)(n-pos));
        vfloat32m4_t v = __riscv_th_vlw_v_f32m4(scores+pos, vl);
        vbool8_t a = __riscv_vmfgt_vf_f32m4_b8(v, lo, vl);
        vbool8_t b = __riscv_vmfle_vf_f32m4_b8(v, hi, vl);
        long hit = __riscv_vfirst_m_b8(__riscv_vmand_mm_b8(a,b,vl), vl);
        if (hit >= 0) return pos+(int)hit;
        pos += (int)vl; /* vl can be smaller than VLMAX on the penultimate block. */
    }
#else
    while (pos < n && !(scores[pos] > lo && scores[pos] <= hi)) ++pos;
#endif
    return pos;
}

static int pyramid(Level levels[4], int w, int h, int n) {
    if (w%32 || h%32) return 0;
    int64_t blocks = (int64_t)(w/32)*(h/32);
    if (n != 21*blocks && n != 85*blocks) return 0;
    int nl = 0, offset = 0;
    for (int s = n == 85*blocks ? 4 : 8; s <= 32; s *= 2) {
        int end = offset + (w/s)*(h/s);
        levels[nl++] = (Level){offset,end,w/s,s};
        offset = end;
    }
    return nl;
}

static inline int overlaps(Box5 a, Box5 b, float iou, float iom) {
    float w = fminf(a.x2,b.x2)-fmaxf(a.x1,b.x1);
    float h = fminf(a.y2,b.y2)-fmaxf(a.y1,b.y1);
    if (w<=0 || h<=0) return 0;
    float inter = w*h, aa = (a.x2-a.x1)*(a.y2-a.y1), ab = (b.x2-b.x1)*(b.y2-b.y1);
    return inter > iou*(aa+ab-inter) || (iom>0 && inter > iom*fminf(aa,ab));
}

static inline int decode(const float *t, int n, int i, Layout type, const Level *levels,
                         Window win, int sw, int sh, int dw, int dh, Box5 *box) {
    float a=t[i], b=t[n+i], c=t[2*n+i], d=t[3*n+i];
    if (!isfinite(a) || !isfinite(b) || !isfinite(c) || !isfinite(d)) return 0;
    float x1,y1,x2,y2;
    if (type == RAW) {
        const Level *l = levels;
        while (i >= l->end) ++l;
        int k = i-l->first;
        float x = k%l->cols+0.5f, y = k/l->cols+0.5f;
        x1 = (x-a)*l->stride;
        y1 = (y-b)*l->stride;
        x2 = (x+c)*l->stride;
        y2 = (y+d)*l->stride;
    } else {
        if (type == NORMALIZED) { a*=dw; b*=dh; c*=dw; d*=dh; }
        x1 = a-c*0.5f; y1 = b-d*0.5f;
        x2 = a+c*0.5f; y2 = b+d*0.5f;
    }
    if (!isfinite(x1) || !isfinite(y1) || !isfinite(x2) || !isfinite(y2)) return 0;
    box->x1 = fmaxf(0,(x1-win.left)/win.scale);
    box->y1 = fmaxf(0,(y1-win.top)/win.scale);
    box->x2 = fminf(sw,(x2-win.left)/win.scale);
    box->y2 = fminf(sh,(y2-win.top)/win.scale);
    return box->x2-box->x1 >= 1 && box->y2-box->y1 >= 1;
}

/* Stable global descending score order, even with >128 hits. Sort indices
 * only, then decode the winners. If all 128 overlap, resume below the last
 * (score,index) pair. Stack use is independent of the number of anchors. */
static int post(const float *t, int n, int sw, int sh, int dw, int dh, float conf,
                float iou, float iom, Box5 *out, int cap, Layout type) {
    if (!t || !out || n<=0 || n>INT_MAX/5 || sw<=0 || sh<=0 || !valid_frame(dw,dh) ||
        !(conf>=0 && conf<1) || !(iou>=0 && iou<=1) || !isfinite(iom) || iom>1 || cap<=0)
        return 0;
    Level levels[4];
    if (type==RAW && !pyramid(levels,dw,dh,n)) return 0;
    Window win = letterbox(sw,sh,dw,dh);
    float lo = type==RAW ? (conf>0 ? logf(conf/(1-conf)) : -INFINITY) : conf;
    float hi = type==RAW ? FLT_MAX : 1.0f;
    const float *scores = t+4*n;
    enum { BLOCK=128 };
    int hits[BLOCK], count=0, last=-1;
    for (;;) {
        int len=0, more=0;
        for (int p=0; p<n;) {
            int i = next_hit(scores,p,n,lo,hi);
            if (i==n) break;
            p=i+1;
            float key = scores[i];
            if (last>=0 && key==hi && i<=last) continue;
            if (len==BLOCK) {
                more=1;
                if (key<=scores[hits[len-1]]) continue;
                --len;
            }
            int k=len++;
            while (k && scores[hits[k-1]] < key) {
                hits[k]=hits[k-1];
                --k;
            }
            hits[k]=i;
        }
        for (int k=0; k<len; ++k) {
            int i=hits[k];
            Box5 box = {0};
            if (!decode(t,n,i,type,levels,win,sw,sh,dw,dh,&box)) continue;
            int j=0;
            while (j<count && !overlaps(box,out[j],iou,iom)) ++j;
            if (j!=count) continue;
            box.score = type==RAW ? 1.0f/(1.0f+expf(-scores[i])) : scores[i];
            out[count++] = box;
            if (count==cap) return count;
        }
        if (!more) return count;
        last=hits[len-1];
        hi=scores[last];
    }
}

int fused_yolo_postprocess_rvv(const float *t, int n, int sw, int sh, int dw, int dh,
                               float conf, float iou, Box5 *out, int cap) {
    return post(t,n,sw,sh,dw,dh,conf,iou,0,out,cap,PIXELS);
}
int fused_yolo_postprocess_normdec_rvv(const float *t, int n, int sw, int sh, int dw, int dh,
                                       float conf, float iou, float iom, Box5 *out, int cap) {
    return post(t,n,sw,sh,dw,dh,conf,iou,iom,out,cap,NORMALIZED);
}
int fused_yolo_postprocess_rawhead_rvv(const float *t, int n, int sw, int sh, int dw, int dh,
                                       float conf, float iou, float iom, Box5 *out, int cap) {
    return post(t,n,sw,sh,dw,dh,conf,iou,iom,out,cap,RAW);
}
