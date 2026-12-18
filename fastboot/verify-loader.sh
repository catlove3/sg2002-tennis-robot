#!/bin/bash
# Host-only round trip through the bundled U-Boot decoder, with unaligned
# loads/stores mapped to memcpy on this little-endian build host.
set -euo pipefail
umask 077
cd "$(dirname "$0")/.."
src=.local/qemu-10.2.0/roms/u-boot/lib
dst=.local/fastboot
if [[ ${1:-} == timing ]]; then dst=$dst/clock-kernel; fi
{
cat <<'C'
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <errno.h>
#include <stdio.h>
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
#define likely(x) (x)
#define unlikely(x) (x)
#define min(a,b) ((a)<(b)?(a):(b))
#define LZ4F_MAGIC 0x184D2204U
#define get_unaligned(p) ({ __typeof__(*(p)+0ULL) tmp = 0; memcpy(&tmp,p,sizeof(*(p))); tmp; })
#define get_unaligned_le16(p) get_unaligned((const u16 *)(p))
#define get_unaligned_le32(p) get_unaligned((const u32 *)(p))
#define put_unaligned(x,p) do { __typeof__(*(p)) y=(x); memcpy(p,&y,sizeof(y)); } while(0)
C
sed '/^#include </d' "$src/lz4_wrapper.c"
cat <<'C'
static unsigned char input[8<<20], output[8<<20];
int main(void) {
    size_t received=fread(input,1,sizeof(input),stdin), n=sizeof(output);
    if (ferror(stdin) || !feof(stdin) || ulz4fn(input,received,output,&n)) return 1;
    return fwrite(output,1,n,stdout) != n;
}
C
} | cc -O2 -I "$src" -x c - -o "$dst/verify-loader"
"$dst/verify-loader" < "$dst/board.lz4" | cmp "$dst/board.bin" -
echo 'U-Boot ulz4fn round trip passed'
