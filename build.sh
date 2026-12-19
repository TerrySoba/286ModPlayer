#!/bin/sh
# Build MODPLAY.EXE, the game library MODPLAY.LIB and the example GAMEDEMO.EXE
# (16-bit DOS, large model) with the bundled Open Watcom.
set -e
cd "$(dirname "$0")"

if [ -z "$WATCOM" ]; then
    WATCOM="$PWD/tools/opt/opwatcom"
    if [ ! -x "$WATCOM/binl/wpp" ]; then
        echo "Extracting Open Watcom..."
        mkdir -p tools
        tar xzf open_watcom.tar.gz -C tools
    fi
fi
export WATCOM
export PATH="$WATCOM/binl:$PATH"
export INCLUDE="$WATCOM/h"

# -bt=dos  DOS target      -ml  large memory model   -0  8086 instructions
# -s       no stack checks (required: the IRQ handler runs on a foreign stack)
# -ox      optimise        -w4  all warnings          -zq quiet
# -zm      every function in a segment of its own, so that the linker
#          (option eliminate) leaves out the functions nobody calls
CFLAGS="-bt=dos -ml -0 -s -ox -oe=40 -w4 -zq -zm"
LFLAGS="option quiet option eliminate option stack=8192"

mkdir -p build
OBJS=""
for src in main sb wav mod; do
    wpp $CFLAGS -fo=build/$src.obj src/$src.cpp
    OBJS="$OBJS file build/$src.obj"
done
wasm -zq -0 -fo=build/mixfast.obj src/mixfast.asm
OBJS="$OBJS file build/mixfast.obj"
wlink system dos $LFLAGS option map=build/modplay.map name build/MODPLAY.EXE $OBJS
echo "Built build/MODPLAY.EXE"

# MODPLAY.LIB: the C interface for games (src/modplay.h), and an example game
wpp $CFLAGS -fo=build/mpapi.obj src/mpapi.cpp
rm -f build/MODPLAY.LIB
wlib -q -n build/MODPLAY.LIB +build/mpapi.obj +build/sb.obj +build/mod.obj +build/mixfast.obj
echo "Built build/MODPLAY.LIB"
wcc $CFLAGS -fo=build/gamedemo.obj src/gamedemo.c
wlink system dos $LFLAGS option map=build/gamedemo.map name build/GAMEDEMO.EXE file build/gamedemo.obj library build/MODPLAY.LIB
echo "Built build/GAMEDEMO.EXE"
