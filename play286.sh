#!/bin/sh
# Play a MOD/WAV file in DOSBox-X on an emulated 286 with a Sound Blaster Pro 2
# (play8086.sh and play386.sh use this script with other machines).
# Usage: ./play286.sh [test/CRYSTAL.MOD] [/R:16000] [/M] [/L] [/F|/Q]
# The file must be inside this folder and have a DOS 8.3 name.
cd "$(dirname "$0")"
[ -f build/MODPLAY.EXE ] || ./build.sh

ARGS="${OPTS:+ $OPTS}" # default options of the calling script (play386.sh)
FILE=""
for a in "$@"; do
    case "$a" in
        /*) ARGS="$ARGS $a" ;;                                    # option, e.g. /R:16000
        *)  FILE=" $(printf '%s' "$a" | tr '/' '\\')" ;;          # test/X.MOD -> test\X.MOD
    esac
done
[ -n "$FILE" ] || FILE=" TEST\CRYSTAL.MOD"
ARGS="$ARGS$FILE"
exec dosbox-x -conf "${CONF:-dosbox-286.conf}" -nopromptfolder -c "PLAYMOD$ARGS"
