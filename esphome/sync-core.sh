#!/bin/sh
# Copies the shared arm code from src/ into the ESPHome component.
# ESPHome builds a component only from files inside its own folder, so the
# arm's motion, calibration and kinematics code lives in two places:
#   src/                          the original USB/serial firmware (PlatformIO)
#   esphome/components/desk_arm/  the same files, used by the ESPHome build
# Edit them in src/, then run this script (from anywhere) to copy them over.
# CI fails if the two copies differ.
set -e
here=$(cd "$(dirname "$0")" && pwd)
for f in arm.h arm.cpp config.h config.cpp kinematics.h kinematics.cpp storage.h storage.cpp; do
  cp "$here/../src/$f" "$here/components/desk_arm/$f"
done
echo "Copied src/ core files into esphome/components/desk_arm/"
