// The Mac's answers for the console's bench: same source, same shim, no fused multiply-add
#include "bench_bruno.cpp"
#include <cstdio>
int main() {
	printf("hard fmac %08x fdiv %08x\n", bench_hard_fmac(1000), bench_hard_fdiv(1000));
	for (int all = 0; all < 2; all++) {
		uint32_t h = bench_bruno_hash(all);
		printf("%s hash %08x last %d\n", all ? "all" : "saw", h, bench_bruno_sample(63));
	}
}
