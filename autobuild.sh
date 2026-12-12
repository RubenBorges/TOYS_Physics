#!/bin/bash

# Exit immediately if a command exits with a non-zero status
set -e
INSTALL_DIR="bin"


echo "--- Cleaning old install ---"
rm -rf "$INSTALL_DIR" "build"

echo "--- Configuring, Building, and Installing (Ninja) ---"
cmake --workflow --preset dev
echo "--- Deleting Build Folder... ---"
rm -rf "build"
echo "--- Done! Executable is in bin/ ---"
