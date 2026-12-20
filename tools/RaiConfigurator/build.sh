#!/bin/sh
# Cross-compile RaiConfigurator.exe on Linux with MinGW-w64
#   (Debian/Ubuntu: apt install g++-mingw-w64-x86-64)
# Produces a single self-contained 64-bit Windows executable (no DLLs needed).
set -e
cd "$(dirname "$0")"
x86_64-w64-mingw32-windres app.rc -O coff -o app_res.o
x86_64-w64-mingw32-g++ -std=c++17 -O2 -Wall -Wextra -municode -mwindows \
  rai_configurator.cpp app_res.o -o RaiConfigurator.exe \
  -static -static-libgcc -static-libstdc++ \
  -lcomctl32 -lcomdlg32 -lsetupapi -lgdi32 -luser32 -ladvapi32
x86_64-w64-mingw32-strip RaiConfigurator.exe
rm -f app_res.o
ls -l RaiConfigurator.exe
