#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) DARKSOFT
# Build the decoder (and its .exe when the mingw-w64 compiler is present).
# usage: ./build.sh [output directory]   default: ./build
# The program name is read from the line "#define TOOL" of src/decoder.c.
set -e
cd "$(dirname "$0")"
[ -f LICENSE ] || { echo "build.sh: LICENSE is missing, not building" >&2; exit 1; }
out="${1:-build}"
name="$(sed -n 's/^#define TOOL "\([A-Za-z0-9_]*\)".*/\1/p' src/decoder.c)"
[ -n "$name" ] || { echo "build.sh: no program name in src/decoder.c" >&2; exit 1; }
mkdir -p "$out"
${CC:-gcc} -std=c99 -O2 -Wall -Wextra -pedantic -o "$out/$name" src/decoder.c
if command -v x86_64-w64-mingw32-gcc >/dev/null 2>&1; then
    x86_64-w64-mingw32-gcc -std=c99 -O2 -Wall -Wextra -static -Wl,--stack,33554432 -Wl,--no-insert-timestamp -s -o "$out/$name.exe" src/decoder.c
fi
echo "built in $out"
