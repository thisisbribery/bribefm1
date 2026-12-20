// The Mac's answers for the console's tribe: the same patterns, hashed; with a file name, the audio too
#define TRIBE_HOST
#include <cstdint>
#include "bench_tribe.cpp"
#include <cstdio>
#include <cstdlib>
int main(int argc, char** argv) {
	FILE* f = argc > 1 ? fopen(argv[1], "wb") : nullptr;
	for (int kit = 0; kit < kNumKits; kit++)
		for (int pattern = 1; pattern <= 3; pattern++)
			for (int moving : {0, 1, 8, 9}) {
				tribe_start(kit, pattern, moving);
				for (int i = 0; i < 700; i++) {
					tribe_job(0);
					if (f)
						fwrite(tribe_out[0], 4, kHalf, f);
				}
				printf("%d %d %d %08x\n", kit, pattern, moving, tribe_stat(3));
			}
}
