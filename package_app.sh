#!/bin/bash

# Nikam Engineering - CNC Controller Packaging Script
# This script bundles the Python application into a standalone macOS .app

echo "📦 Starting packaging process..."

# 1. Check/Install dependencies
echo "🔍 Checking dependencies..."
pip install pyserial PyQt5 pyinstaller

# 2. Build the app using PyInstaller
echo "🛠 Building .app bundle..."
pyinstaller --windowed \
            --onefile \
            --noconfirm \
            --clean \
            --name "NikamEngineering" \
            --add-data "Arduino.ino:." \
            main.py

# 3. Cleanup
echo "🧹 Cleaning up build artifacts..."
# rm -rf build
# rm NikamEngineering.spec

echo "✅ Done! You can find the app in the 'dist' folder."
echo "🚀 Path: $(pwd)/dist/NikamEngineering.app"
