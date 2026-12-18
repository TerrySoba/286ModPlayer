#!/bin/sh
# Play a MOD/WAV file in DOSBox-X on an emulated 4 MHz 8086 with a Sound Blaster Pro 2.
# Usage: ./play8086.sh [test/CRYSTAL.MOD] [/R:8000] [/M] [/L]
CONF=dosbox-8086.conf exec "$(dirname "$0")/play286.sh" "$@"
