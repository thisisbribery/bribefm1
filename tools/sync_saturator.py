#!/usr/bin/env python3
"""sync_saturator.py <Deluge src/deluge>: bribe/saturator.h, the Deluge's own drive curves (dsp/saturator.h), its plain loop on
floats in place of whole numbers, without the NEON one and without what C++17 hasn't"""
import re, sys
s = open(sys.argv[1] + '/dsp/saturator.h').read()
s = re.sub(r'#if defined\(__ARM_NEON\).*?#endif\n', '', s, flags=re.S)
while '#ifdef DELUGE_SATURATOR_NEON' in s:
    a = s.index('#ifdef DELUGE_SATURATOR_NEON'); e = s.index('#endif\n', a); o = s.find('#else\n', a, e)
    s = s[:a] + (s[o + 6:e] if o > 0 else '') + s[e + 7:]
for head in ('cstddef', 'cstring', 'iterator'):
    s = s.replace('#include <' + head + '>\n', '')
s = s.replace('<cstdint>', '<stdint.h>').replace('size_t', 'int32_t')
a = s.index('inline constexpr const char* kSaturationTypeNames'); s = s[:a] + s[s.index('/// User-facing settings', a):]
s = s.replace('\tbool operator==(const SaturationSettings&) const = default;\n\n', '')
for a, b in (('int32_t* buffer', 'float* buffer'), ('int32_t* const end', 'float* const end'), ('for (int32_t* p = buffer', 'for (float* p = buffer'),
             ('*p = static_cast<int32_t>(std::clamp(y * outGain_, -2147483520.f, 2147483520.f));', '*p = y * outGain_;'),
             ('static_cast<float>(*buffer)', '*buffer'), ('static_cast<float>(*p)', '*p')):
    assert a in s, a
    s = s.replace(a, b)
assert 'int32_t*' not in s
open('bribe/saturator.h', 'w').write('// From the Deluge\'s dsp/saturator.h by tools/sync_saturator.py\n' + s)
