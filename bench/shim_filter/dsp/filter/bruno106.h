/* SPDX-License-Identifier: GPL-3.0-only
 * Stands in for the Deluge's Bruno106Filter: kit rows on the FM-1 don't take this filter (share_setup.cpp canPlayRow). */
#pragma once
#include "dsp/filter/filter.h"
namespace deluge::dsp::filter {
class Bruno106Filter : public Filter<Bruno106Filter> {
public:
	q31_t setConfig(q31_t, q31_t, FilterMode, q31_t, q31_t gain) { return gain; }
	void doFilter(q31_t*, q31_t*, int32_t) {}
	void doFilterStereo(q31_t*, q31_t*) {}
	void doFilterFeedback(q31_t*, q31_t*, int32_t, FeedbackChannel&, q31_t) {}
	void doFilterStereoFeedback(q31_t*, q31_t*, FeedbackChannel&, FeedbackChannel&, q31_t) {}
	void resetFilter() {}
};
} // namespace deluge::dsp::filter
