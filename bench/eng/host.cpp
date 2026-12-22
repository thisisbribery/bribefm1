// SPDX-License-Identifier: GPL-3.0-only
// The Mac's answers for the console's engs: the same bench code and engine sources, with the Mac's NEON and maths, as the
// Deluge runs them. host <set> <index> <half>...  prints 128 samples a half, hex
#define ENG_HOST
#include "../bench_engines.cpp"
#include <cstdio>
#include <cstdlib>
int main(int argc, char** argv) {
	if (argc < 2) { for (int s = 0; s < 4; s++) for (int i = 0; i < eng_count(s); i++) printf("%d %d %s\n", s, i, eng_name(s, i)); return 0; }
	if (getenv("ALT")) eng_set_alt(atoi(getenv("ALT")));
	for (int a = 1; a + 2 < argc; a += 3) {
		const int32_t* x = eng_sound(atoi(argv[a]), atoi(argv[a + 1]), atoi(argv[a + 2]));
		printf("s "); for (int i = 0; i < kHalf; i++) printf("%08x", (uint32_t)x[i]); printf("\n");
	}
}
