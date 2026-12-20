#include <stdio.h>
#include "bench_prims.h"
int main(void) {
    printf("add %08x mul32 %08x mulq31 %08x fmac %08x fdiv %08x\n", bp_add(1000, 1, 3), bp_mul32(1000, 3, 1103515245),
           bp_mulq31(1000, 0x40000000, 0x7A000000), bp_fmac(1000, 0.1f, 0.7f), bp_fdiv(1000, 0.1f, 0.9f));
}
