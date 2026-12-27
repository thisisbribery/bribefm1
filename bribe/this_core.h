// SPDX-License-Identifier: GPL-3.0-only
// Which core this is running on. What a voice's block is worked out in is each core's own (a track may play on either)
#pragma once
namespace fm1 {
[[gnu::always_inline]] inline int thisCore() {
#ifdef BRIBE_FM1
	int core;
	__asm__ volatile("%0 = cnum" : "=r"(core));
	return core & 1;
#else
	return 0;
#endif
}
} // namespace fm1
