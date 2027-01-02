# BribeFM1

Firmware for the M-VAVE FM-1 that turns it into a satellite for a Synthstrom Audible Deluge running
[Bribeluge](https://thisisbribery.com/bribeluge/). The Deluge sends notes and settings over USB, the FM-1 makes the
sound of synth and kit tracks on its two cores, and the sound goes back over the same cable into the Deluge's mix, or
out of the FM-1's own jack. It also passes [Glass](https://thisisbribery.com/bribeluge/glass/), Bribeluge's screen in a
browser, on over its Bluetooth.

With it on, the FM-1 does nothing without the Deluge. To put it on, or to go back to the factory firmware, use the
installer: <https://thisisbribery.com/bribeluge/fm1/>

This is beta software from a hobbyist. It isn't affiliated with M-VAVE, Synthstrom Audible, JieLi or any of the projects
below. Use it at your own risk.

## Versions

The FM-1 and the Deluge work as a pair: the Deluge checks the FM-1's link version, and if it isn't its own it plays
everything itself. A pair has the same number. Beta 1.81.8 adds Glass over Bluetooth, which needs 1.81.8 on both. Beta 1.81.6 adds PALM. An older one with the same link version still works
with it, and tracks with PALM on then play on the Deluge. Beta 1.81.7 is the same package as 1.81.6, and betas
1.81.3 to 1.81.5 are the same as 1.81.2, renumbered to match Bribeluge.

| BribeFM1 | Bribeluge | Link version | SHA-256 of the package |
| --- | --- | --- | --- |
| beta 1.81.8 | beta 1.81.8 | 12 | `fdb49609ab29f3e978e7962662b7b99ad9edc4b8faec47ac9382b7e0faaf4a95` |
| beta 1.81.7 | beta 1.81.7 | 12 | `ea4b03c55532182c97d61e4ba4c96610566baaeb0a1242780841e81cdd2c49c9` |
| beta 1.81.6 | beta 1.81.6 | 12 | `ea4b03c55532182c97d61e4ba4c96610566baaeb0a1242780841e81cdd2c49c9` |
| beta 1.81.5 | beta 1.81.5 | 12 | `55834d34a3fe15e66bd46cd8c7a536437afd9d893d6510bda3342e9fdb5e0e53` |
| beta 1.81.4 | beta 1.81.4 | 12 | `55834d34a3fe15e66bd46cd8c7a536437afd9d893d6510bda3342e9fdb5e0e53` |
| beta 1.81.3 | beta 1.81.3 | 12 | `55834d34a3fe15e66bd46cd8c7a536437afd9d893d6510bda3342e9fdb5e0e53` |
| beta 1.81.2 | beta 1.81.2 | 12 | `55834d34a3fe15e66bd46cd8c7a536437afd9d893d6510bda3342e9fdb5e0e53` |

## Building

The compiler, the SDK and the other things needed are in [BUILDING.md](BUILDING.md). The options for this firmware are
in one script:

```
./build_bribefm1.sh        # build/BribeFM1.fwsc
```

`./build.sh` without them still builds FMini-1.

## Where things are

| Folder | What |
| --- | --- |
| `bribe/` | the satellite: the link, sharing out voices between the cores, effects, the screens |
| `bribe/ble/` | Glass over Bluetooth: the relay, the Bluetooth stack and the radio |
| `bench/src_*` | the synth and drum engines, from Bribeluge's source, changed for this chip by `tools/sync_*.sh` and `tools/eng_fm1_*.py` |
| `bench/` (the rest) | speed tests that run on the FM-1 |
| `firmware/` | Felucca and FMini-1's base: hardware, USB, screen, updating |

## Where it comes from

BribeFM1 is a changed version of [FMini-1](https://github.com/ruppert/fmini-1) 2.6.8 by Guilherme Ruppert (from commit
`193f47f`), which is a changed version of [Felucca](https://github.com/hugelton/Felucca) by Leo Kuroshita, Hügelton
Instruments. The changes were made in December 2026 and are all in this repository's history, which keeps theirs too.
FMini-1's web site, browser emulator and videos aren't here: see its own repository.

The engines are ports of other people's open source work as well. [CREDITS.md](CREDITS.md) lists everyone.

Developed with the help of [Claude](https://claude.ai), an AI model by Anthropic.

## Licence

The firmware as a whole is [GPL-3.0-only](LICENSE). Parts keep their own licences: see [LICENSING.md](LICENSING.md) and
[LICENSES/](LICENSES/).
