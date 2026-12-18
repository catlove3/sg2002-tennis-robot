// Independent host check with the board SDK's CRC and LZMA decoder.
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "LzmaDec.h"
#include "crc16.h"

static void *take(ISzAllocPtr ctx, size_t n) { (void)ctx; return malloc(n); }
static void release(ISzAllocPtr ctx, void *p) { (void)ctx; free(p); }
static uint32_t le32(const uint8_t *p) {
    return p[0] | (p[1]<<8) | (p[2]<<16) | ((uint32_t)p[3]<<24);
}
int main(void) {
    static uint8_t in[235009], out[496740];
    size_t n = fread(in, 1, sizeof(in), stdin);
    if (ferror(stdin) || n != 235008 || memcmp(in+4, "B3MA", 4)
        || le32(in+12) != n || le32(in+16) != 0x80200000
        || le32(in+8) != crc16_ccitt_with_tag(in+12, (int)n-12))
        return 1;
    ISzAlloc mem = { take, release };
    ELzmaStatus status;
    SizeT dst = sizeof(out), src = n - 45;
    int r = LzmaDecode(out, &dst, in+45, &src, in+32, LZMA_PROPS_SIZE,
                       LZMA_FINISH_END, &status, &mem);
    if (r != SZ_OK || status != LZMA_STATUS_FINISHED_WITH_MARK || dst != 496739) return 2;
    for (size_t i = 45 + src; i < n; i++) if (in[i]) return 3;
    return fwrite(out, 1, dst, stdout) != dst;
}
