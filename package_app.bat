@echo off
:: Nikam Engineering - CNC Controller Packaging Script (Windows)
:: This script bundles the Python application into a standalone Windows .exe

echo 📦 Starting packaging process for Windows...

:: 1. Check/Install dependencies
echo 🔍 Checking dependencies...
pip install pyserial PyQt5 pyinstaller

:: 2. Build the app using PyInstaller
echo 🛠 Building .exe file...
pyinstaller --windowed ^
            --onefile ^
            --noconfirm ^
            --clean ^
            --name "NikamEngineering" ^
            --add-data "Arduino.ino;." ^
            main.py

:: Note: On Windows, use a semicolon (;) to separate source and destination in --add-data
:: On Linux/Mac, use a colon (:).

echo ✅ Done! You can find the app in the 'dist' folder.
echo 🚀 Path: dist\NikamEngineering.exe
pause
