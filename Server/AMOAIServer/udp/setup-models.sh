#!/usr/bin/env bash
set -euo pipefail

if [[ ${1:-} == --help || ${1:-} == -h ]]; then
  printf '%s\n' 'Usage: bash setup-models.sh [RELEASE_ASSETS_DIRECTORY]'
  exit 0
fi
if (( $# > 1 )); then
  printf '%s\n' 'Usage: bash setup-models.sh [RELEASE_ASSETS_DIRECTORY]' >&2
  exit 2
fi

assets_dir=
if (( $# == 1 )); then
  assets_dir=$(cd -- "$1" && pwd -P)
fi
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../Vision/traffic"

release_repo=sesac-robotics/fms_repo_1
release_tag=pinky-ai-interface-udp-v1.0.0
lane_image=amode-lane-v4:jazzy-cpu
lane_name=amode-lane-v4_jazzy-cpu_linux-amd64
lane_id=sha256:28c7e38227121d4be0f2edb0a08bd161013cbc599f450ce8661802eb51f6b2a9
lane_manifest=sha256:f07e88a012363e1f270cf57aa570b456e9798e1d2a44eab2bb236bea039a178d
lane_hash=2f2df3ed1517f167286f921f37ca1084122af4c708da67928f3b236ff11887ab
signal_hash=dc87376d773495a08f9607009ba5a84ef157e5a54e81cb6d3d932f229ec76949
sign_hash=c62e044a49bc095edb3644794c7194062ebbe64d398a8141e41f29be344ae721

docker_platform=$(docker info --format '{{.OSType}}/{{.Architecture}}')
if [[ $docker_platform != linux/x86_64 && $docker_platform != linux/amd64 ]]; then
  printf '%s\n' 'The lane V4 image requires an x86_64 Linux Docker engine.' >&2
  exit 1
fi

temporary=$(mktemp -d)
trap 'rm -rf -- "$temporary"' EXIT

verify() {
  printf '%s  %s\n' "$1" "$2" | sha256sum --check --status
}

fetch_asset() {
  local asset=$1 sha=$2
  if [[ -n $assets_dir ]]; then
    cp -- "$assets_dir/$asset" "$temporary/$asset"
  else
    gh release download "$release_tag" --repo "$release_repo" \
      --pattern "$asset" --dir "$temporary"
  fi
  if ! verify "$sha" "$temporary/$asset"; then
    printf 'SHA-256 mismatch for %s.\n' "$asset" >&2
    exit 1
  fi
}

install_weight() {
  local asset=$1 sha=$2
  if ! verify "$sha" "models/$asset" 2>/dev/null; then
    fetch_asset "$asset" "$sha"
    install -m 0644 -- "$temporary/$asset" "models/$asset"
  fi
  printf 'Verified %s\n' "$asset"
}

lane_is_installed() {
  local image_id
  image_id=$(docker image inspect "$lane_image" --format '{{.Id}}' 2>/dev/null) || return 1
  [[ $image_id == "$lane_id" || $image_id == "$lane_manifest" ]]
}

if [[ ! -r models/signal_thresholds.json ]]; then
  printf '%s\n' 'Missing models/signal_thresholds.json. Check the repository checkout.' >&2
  exit 1
fi

install_weight v2-best-epoch-010.pt "$signal_hash"
install_weight yolov8s-best.pt "$sign_hash"

if ! lane_is_installed; then
  fetch_asset "$lane_name.zip" "$lane_hash"
  unzip -q "$temporary/$lane_name.zip" -d "$temporary"
  tar -C "$temporary/$lane_name" -cf - manifest.json index.json oci-layout blobs \
    | docker load
fi
if ! lane_is_installed; then
  printf '%s\n' 'The loaded lane V4 image does not match this release.' >&2
  exit 1
fi
docker image inspect "$lane_image" --format 'Lane V4 ready: {{.Os}}/{{.Architecture}} {{.Id}}'
