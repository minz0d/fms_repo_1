#!/usr/bin/env bash
set -euo pipefail

folder="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

if [[ "${1:-}" == '-h' || "${1:-}" == '--help' ]]; then
  printf '%s\n' 'Usage: bash flash.sh [/dev/ttyUSB0]' 'Board: ESP32 Dev Module (classic ESP32/WROOM-32).'
  exit 0
fi
if (( $# > 1 )); then
  printf '%s\n' 'USB 포트를 하나만 지정하세요.' >&2
  exit 2
fi

if (( $# == 1 )); then
  port="$1"
else
  shopt -s nullglob
  ports=(/dev/ttyUSB* /dev/ttyACM*)
  if (( ${#ports[@]} != 1 )); then
    printf '%s\n' 'ESP32를 USB 데이터 케이블로 연결하고 포트 하나를 지정하세요. 예: bash flash.sh /dev/ttyUSB0' >&2
    if (( ${#ports[@]} > 0 )); then
      printf '찾은 포트: %s\n' "${ports[@]}" >&2
    fi
    exit 2
  fi
  port="${ports[0]}"
fi
if [[ ! -c "$port" || ! -r "$port" || ! -w "$port" ]]; then
  printf 'USB 포트에 접근할 수 없습니다: %s\n' "$port" >&2
  exit 1
fi

flasher="${ESPTOOL:-$folder/.venv/bin/esptool}"
if [[ -z "${ESPTOOL:-}" && ! -x "$flasher" ]]; then
  flasher="$HOME/.arduino15/packages/esp32/tools/esptool_py/5.3.1/esptool"
fi
if [[ -z "${ESPTOOL:-}" && ! -x "$flasher" ]]; then
  flasher=esptool
fi
if ! command -v "$flasher" >/dev/null; then
  printf 'Espressif esptool이 필요합니다. 먼저 bash "%s/setup.sh"를 실행하세요.\n' "$folder" >&2
  exit 1
fi

firmware="$folder/firmware"
for image in bootloader.bin partitions.bin boot_app0.bin traffic_lights.bin; do
  if [[ ! -f "$firmware/$image" ]]; then
    printf '펌웨어 파일을 찾을 수 없습니다: %s\n' "$firmware/$image" >&2
    exit 1
  fi
done

exec "$flasher" --chip esp32 --port "$port" --baud 115200 \
  --before default-reset --after hard-reset write-flash -z \
  --flash-mode keep --flash-freq keep --flash-size keep \
  0x1000 "$firmware/bootloader.bin" \
  0x8000 "$firmware/partitions.bin" \
  0xe000 "$firmware/boot_app0.bin" \
  0x10000 "$firmware/traffic_lights.bin"
