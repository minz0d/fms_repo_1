#!/bin/sh
set -eu

case "${1:-}" in
    speed-signs)
        shift
        exec python /app/predict_speed_sign.py "$@"
        ;;
    traffic-lights)
        shift
        exec python /app/predict_traffic_lights.py "$@"
        ;;
    *)
        exec python /app/predict_traffic_light.py "$@"
        ;;
esac
