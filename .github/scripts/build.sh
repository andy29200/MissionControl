#!/bin/bash
# Builds the release zip. Runs inside the devkitpro/devkita64 container, from the root of the repository.
set -euo pipefail

git config --global --add safe.directory '*'

# The container is only refreshed now and then; carry on with what it has if the package server refuses us
dkp-pacman -Syu --noconfirm > /dev/null || echo "::warning::could not update the toolchain"
aarch64_gcc=$DEVKITPRO/devkitA64/bin/aarch64-none-elf-gcc
"$aarch64_gcc" --version | head -1

# Mission Control is built against the libnx revision it pins, not the one the container ships
make -C lib/libnx/nx -j"$(nproc)"
make -C lib/libnx/nx install > /dev/null

make mcmitm_version.cpp
make -C mc_mitm -j"$(nproc)"
make dist

# The official layout only has a config template; ship a config with Bluetooth LE support switched on
config=dist/config/MissionControl/missioncontrol.ini
tr -d '\r' < mc_mitm/config.ini | sed \
    -e 's/^;enable=false$/enable=true/' \
    -e 's/^;radio_cycle=false$/radio_cycle=true/' \
    -e 's/^;auto_connect=false$/auto_connect=true/' \
    -e 's/^;match_button_labels=false$/match_button_labels=true/' > "$config"
for option in enable radio_cycle auto_connect match_button_labels; do
    grep -qx "$option=true" "$config" || { echo "option $option not found in config.ini"; exit 1; }
done

test -s dist/atmosphere/contents/010000000000bd00/exefs.nsp

rm -f dist/*.zip
(cd dist && zip -q -r "../$OUTPUT_ZIP" atmosphere config)
unzip -l "$OUTPUT_ZIP" 2> /dev/null | tail -1 || true
