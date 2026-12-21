#!/usr/bin/env bash
set -euo pipefail

folder="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cli="${ARDUINO_CLI:-arduino-cli}"
if ! command -v "$cli" >/dev/null; then
  printf '%s\n' 'Arduino CLI를 설치하고 README의 ESP32 코어 준비 명령을 실행하세요.' >&2
  exit 1
fi

temporary="$(mktemp -d "$folder/.build.XXXXXX")"
trap 'rm -rf -- "$temporary"' EXIT
mkdir -p "$temporary/PinkyTrafficLights" "$temporary/firmware"
cp -- "$folder/PinkyTrafficLights/PinkyTrafficLights.ino" "$temporary/PinkyTrafficLights/"

build="$temporary/build"
"$cli" "$@" compile --fqbn esp32:esp32:esp32 --build-path "$build" "$temporary/PinkyTrafficLights"

install -m 0644 "$build/PinkyTrafficLights.ino.bootloader.bin" "$temporary/firmware/bootloader.bin"
install -m 0644 "$build/PinkyTrafficLights.ino.partitions.bin" "$temporary/firmware/partitions.bin"
install -m 0644 "$build/boot_app0.bin" "$temporary/firmware/boot_app0.bin"
install -m 0644 "$build/PinkyTrafficLights.ino.bin" "$temporary/firmware/traffic_lights.bin"
mkdir -p "$folder/firmware"
mv -f -- "$temporary/firmware/"*.bin "$folder/firmware/"
printf '%s\n' 'firmware/에 새 파일을 저장했습니다. bash flash.sh로 업로드하세요.'
