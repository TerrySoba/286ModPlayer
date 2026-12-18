#!/bin/sh
# Play a MOD/WAV file in DOSBox-X on an emulated 386DX with a Sound Blaster 16,
# at the best quality: 16-bit mixer, 44100 Hz, 16-bit stereo.
# Usage: ./play386.sh [test/CRYSTAL.MOD] [more MODPLAY options, e.g. /L]
CONF=dosbox-386.conf OPTS="/Q /R:44100" exec "$(dirname "$0")/play286.sh" "$@"
