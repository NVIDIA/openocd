#!/bin/bash
# SPDX-License-Identifier: GPL-2.0-or-later
# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

# Native, memory-only register-cache tests using a configured OpenOCD build.
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SOURCE_DIR="$(cd "$SCRIPT_DIR/../../.." && pwd)"
BUILD_DIR="${1:-$SOURCE_DIR/build}"
if [ "$#" -gt 0 ]; then
    shift
fi
BUILD_DIR="$(cd "$BUILD_DIR" && pwd)"

if [ ! -f "$BUILD_DIR/config.h" ] || [ ! -f "$BUILD_DIR/src/.libs/libopenocd.a" ]; then
    echo "Build OpenOCD first, then pass its configured build directory." >&2
    exit 1
fi

# Read each configured libusb flag as one argument. Avoid shell evaluation
# or selecting a different libusb installation.
libusb_flags=()
if [ "$#" -gt 0 ]; then
    if [ "$1" != --libusb ]; then
        echo "Usage: $0 [BUILD_DIR [--libusb FLAG...]]" >&2
        exit 1
    fi
    shift
    libusb_flags=("$@")
elif [ -f "$BUILD_DIR/arm-gdb-libusb-flags.txt" ]; then
    while IFS= read -r flag; do
        libusb_flags+=("$flag")
    done < "$BUILD_DIR/arm-gdb-libusb-flags.txt"
else
    echo "Pass matching libusb flags after --libusb, or provide arm-gdb-libusb-flags.txt." >&2
    exit 1
fi

umask 077
RUN_TMP="$(mktemp -d "${TMPDIR:-/tmp}/arm-gdb-cache-tests.XXXXXX")"
trap 'rm -rf "$RUN_TMP"' EXIT
cd "$RUN_TMP"

flags=(-DHAVE_CONFIG_H -UNDEBUG -std=gnu11 -O0 -g
       -ffunction-sections -fdata-sections -Wall -Wextra -Werror
       -Wno-unused-parameter -I"$BUILD_DIR" -I"$SOURCE_DIR/src"
       -I"$SOURCE_DIR/jimtcl" -I"$BUILD_DIR/jimtcl")
if [ "${SANITIZERS:-0}" = 1 ]; then
    flags+=(-fsanitize=address,undefined -fno-omit-frame-pointer)
fi

"${CC:-cc}" "${flags[@]}" "$SCRIPT_DIR/test_arm_gdb_register_cache.c" \
    "$BUILD_DIR/src/.libs/libopenocd.a" "$BUILD_DIR/jimtcl/libjim.a" \
    -Wl,--gc-sections "${libusb_flags[@]}" -lm -ldl -o "$RUN_TMP/test_arm_gdb_register_cache"
"$RUN_TMP/test_arm_gdb_register_cache"
