FROM python:3.12-slim

WORKDIR /app

RUN python -m pip install --no-cache-dir \
    --index-url https://download.pytorch.org/whl/cpu \
    'torch==2.15.0+cpu' 'torchvision==0.29.2+cpu'

RUN apt-get update \
    && apt-get install -y --no-install-recommends libgl1 libglib2.0-0t64 \
    && rm -rf /var/lib/apt/lists/*
RUN python -m pip install --no-cache-dir 'ultralytics==8.4.216'

ENV YOLO_CONFIG_DIR=/tmp/ultralytics

COPY annotated_video.py stabilized_video.py predict_traffic_light.py predict_traffic_lights.py predict_speed_sign.py entrypoint.sh /app/

ENTRYPOINT ["/bin/sh", "/app/entrypoint.sh"]
