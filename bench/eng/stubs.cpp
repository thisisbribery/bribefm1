// SPDX-License-Identifier: GPL-3.0-only
// What drum_synth.cpp hooks in that this speed test leaves out (GIN, ULTRAKIK, RINGS, TIA/IIA, BRASH101), and the
// Deluge's lookup tables that the engines and filters read.
#include <cstdint>
extern "C" {
void _ZN6deluge3dsp10drum_synth3xia5resetERNS2_8TiaStateE() {}
void _ZN6deluge3dsp10drum_synth5rings6renderERNS2_5VoiceERKNS2_8SettingsEjPii() {}
void _ZN6deluge3dsp10drum_synth5rings5levelERKNS2_5VoiceE() {}
void _ZN6deluge3dsp10drum_synth8ultrakik11holdSecondsEf() {}
void _ZN6deluge3dsp10drum_synth8ultrakik15ampDecaySecondsEf() {}
void _ZN6deluge3dsp10drum_synth3gin5Voice6renderERKNS2_8SettingsEjPii() {}
void _ZN6deluge3dsp10drum_synth3xia6renderERNS2_8TiaStateERKNS2_11TiaSettingsEbbPi() {}
void _ZN6deluge3dsp10drum_synth8brash1016renderERNS2_5VoiceERKNS2_8SettingsEjPfi() {}
void _ZNK6deluge3dsp10drum_synth3gin5Voice5quietEv() {}
void _ZN6deluge3dsp10drum_synth8ultrakik5Voice6renderERKNS2_8SettingsEjfPii() {}
void _ZN6deluge3dsp10drum_synth3xia6renderERNS2_8IiaStateERKNS2_11IiaSettingsEbbPi() {}
void _ZN6deluge3dsp10drum_synth5rings5resetERNS2_5VoiceE() {}
void _ZN6deluge3dsp10drum_synth3xia5resetERNS2_8IiaStateE() {}
void _ZN6deluge3dsp10drum_synth8brash1017triggerERNS2_5VoiceEfj() {}
void _ZN6deluge3dsp10drum_synth3xia14phaseIncrementEi() {}
void _ZN6deluge3dsp10drum_synth8ultrakik5Voice5resetEv() {}
void _ZN6deluge3dsp10drum_synth3gin9levelGainEf() {}
void _ZN6deluge3dsp10drum_synth5rings7triggerERNS2_5VoiceE() {}
void _ZN6deluge3dsp10drum_synth3gin5Voice5resetEv() {}
extern const uint32_t _ZN6deluge3dsp10drum_synth13kNumTribeKitsE[4]; const uint32_t _ZN6deluge3dsp10drum_synth13kNumTribeKitsE[4] = {0};
extern const uint32_t _ZN6deluge3dsp10drum_synth3gin5kKitsE[4]; const uint32_t _ZN6deluge3dsp10drum_synth3gin5kKitsE[4] = {0};
extern const uint32_t _ZN6deluge3dsp10drum_synth8ultrakik8kPresetsE[4]; const uint32_t _ZN6deluge3dsp10drum_synth8ultrakik8kPresetsE[4] = {0};
extern const uint32_t _ZN6deluge3dsp10drum_synth10kTribeKitsE[4]; const uint32_t _ZN6deluge3dsp10drum_synth10kTribeKitsE[4] = {0};
}
extern const int16_t sineWaveSmall[257] = {
0, 804, 1608, 2410, 3212, 4011, 4808, 5602, 6393, 7179, 7962, 8739, 9512, 10278, 11039, 11793,
12539, 13279, 14010, 14732, 15446, 16151, 16846, 17530, 18204, 18868, 19519, 20159, 20787, 21403, 22005, 22594,
23170, 23731, 24279, 24811, 25329, 25832, 26319, 26790, 27245, 27683, 28105, 28510, 28898, 29268, 29621, 29956,
30273, 30571, 30852, 31113, 31356, 31580, 31785, 31971, 32137, 32285, 32412, 32521, 32609, 32678, 32728, 32757,
32767, 32757, 32728, 32678, 32609, 32521, 32412, 32285, 32137, 31971, 31785, 31580, 31356, 31113, 30852, 30571,
30273, 29956, 29621, 29268, 28898, 28510, 28105, 27683, 27245, 26790, 26319, 25832, 25329, 24811, 24279, 23731,
23170, 22594, 22005, 21403, 20787, 20159, 19519, 18868, 18204, 17530, 16846, 16151, 15446, 14732, 14010, 13279,
12539, 11793, 11039, 10278, 9512, 8739, 7962, 7179, 6393, 5602, 4808, 4011, 3212, 2410, 1608, 804,
0, -804, -1608, -2410, -3212, -4011, -4808, -5602, -6393, -7179, -7962, -8739, -9512, -10278, -11039, -11793,
-12539, -13279, -14010, -14732, -15446, -16151, -16846, -17530, -18204, -18868, -19519, -20159, -20787, -21403, -22005, -22594,
-23170, -23731, -24279, -24811, -25329, -25832, -26319, -26790, -27245, -27683, -28105, -28510, -28898, -29268, -29621, -29956,
-30273, -30571, -30852, -31113, -31356, -31580, -31785, -31971, -32137, -32285, -32412, -32521, -32609, -32678, -32728, -32757,
-32767, -32757, -32728, -32678, -32609, -32521, -32412, -32285, -32137, -31971, -31785, -31580, -31356, -31113, -30852, -30571,
-30273, -29956, -29621, -29268, -28898, -28510, -28105, -27683, -27245, -26790, -26319, -25832, -25329, -24811, -24279, -23731,
-23170, -22594, -22005, -21403, -20787, -20159, -19519, -18868, -18204, -17530, -16846, -16151, -15446, -14732, -14010, -13279,
-12539, -11793, -11039, -10278, -9512, -8739, -7962, -7179, -6393, -5602, -4808, -4011, -3212, -2410, -1608, -804,
0, };
extern const int32_t releaseRateTable64[65] = {
1959518848, 240577040, 126456408, 84972672, 63518640, 50408868, 41567836, 35202512,
30400724, 26649400, 23637820, 21166812, 19102814, 17352918, 15850494, 14546511,
13404089, 12394955, 11497068, 10692993, 9968758, 9313033, 8716538, 8171592,
7671792, 7211749, 6786901, 6393359, 6027784, 5687299, 5369406, 5071928,
4792960, 4530827, 4284050, 4051316, 3831462, 3623446, 3426337, 3239300,
3061582, 2892503, 2731448, 2577859, 2431229, 2291096, 2157036, 2028664,
1905625, 1787593, 1674270, 1565377, 1460662, 1359888, 1262836, 1169305,
1079105, 992062, 908014, 826807, 748301, 672363, 598870, 527703,
458757, };
