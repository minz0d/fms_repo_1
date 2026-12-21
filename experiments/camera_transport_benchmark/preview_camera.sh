#!/usr/bin/env bash
set -euo pipefail

pinky_host="${1:-pinky@192.168.4.1}"

ssh -T "$pinky_host" 'rpicam-vid --nopreview --timeout 0 --width 640 --height 480 --rotation 180 --framerate 5 --codec mjpeg --flush --output -' |
  ffplay -loglevel warning -an -autoexit -window_title 'Pinky Camera' \
    -f mjpeg -framerate 5 -probesize 32 -analyzeduration 0 -i pipe:0
