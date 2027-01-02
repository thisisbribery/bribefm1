#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# Build BribeFM1, the Deluge satellite: build/BribeFM1.fwsc. What it needs is in BUILDING.md
set -e
cd "$(dirname "$0")"
export FELUCCA_CDC=1 FELUCCA_UAC_STEMS=1 BRIBE_ONLY=1 HWMATH=1
# Glass over Bluetooth (bribe/ble/ble_glass.c)
export BLE_TEST=1 GLASS=1
./build.sh "$@"
cp build/fmini-1-fm1-2.6.8.fwsc build/BribeFM1.fwsc
echo "build/BribeFM1.fwsc"
