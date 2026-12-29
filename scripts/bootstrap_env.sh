#!/usr/bin/env bash
set -euo pipefail

# Idempotent, non-interactive environment setup for balance_bot (Pico W C++ + Pixel 4 Android)

if ! command -v arm-none-eabi-gcc >/dev/null 2>&1 || ! command -v ninja >/dev/null 2>&1 || \
   ! command -v clang-tidy >/dev/null 2>&1 || ! command -v clang-format >/dev/null 2>&1 || \
   ! command -v cppcheck >/dev/null 2>&1; then
  sudo DEBIAN_FRONTEND=noninteractive apt-get update -qq
  sudo DEBIAN_FRONTEND=noninteractive apt-get install -y -qq \
    cmake ninja-build gcc-arm-none-eabi libnewlib-arm-none-eabi \
    libstdc++-arm-none-eabi-newlib build-essential pkg-config python3 \
    clang-tidy clang-format cppcheck
fi

PICO_DIR="${PICO_SDK_PATH:-$HOME/.local/share/pico-sdk}"
if [ ! -d "$PICO_DIR/.git" ]; then
  mkdir -p "$(dirname "$PICO_DIR")"
  git clone --depth 1 --branch 2.3.1 https://github.com/raspberrypi/pico-sdk.git "$PICO_DIR"
  git -C "$PICO_DIR" submodule update --init --depth 1 lib/tinyusb lib/cyw43-driver
fi

sed -i '/case \$- in/,/esac/d' "$HOME/.bashrc" 2>/dev/null || true
grep -qxF 'export PICO_SDK_PATH="$HOME/.local/share/pico-sdk"' "$HOME/.bashrc" 2>/dev/null || \
  echo 'export PICO_SDK_PATH="$HOME/.local/share/pico-sdk"' >> "$HOME/.bashrc"

if [ -d "/opt/android-sdk" ]; then
  export ANDROID_HOME="/opt/android-sdk"
  grep -qxF 'export ANDROID_HOME="/opt/android-sdk"' "$HOME/.bashrc" 2>/dev/null || \
    echo 'export ANDROID_HOME="/opt/android-sdk"' >> "$HOME/.bashrc"
  if command -v sdkmanager >/dev/null 2>&1; then
    yes | sdkmanager --licenses >/dev/null 2>&1 || true
  fi
fi
