FROM python:3.12-slim

ENV PYTHONUNBUFFERED=1 PYTHONDONTWRITEBYTECODE=1 YOLO_CONFIG_DIR=/tmp/ultralytics
WORKDIR /app
COPY Vision/traffic/requirements.txt ./
RUN apt-get update && apt-get install -y --no-install-recommends libgl1 libglib2.0-0 \
    && rm -rf /var/lib/apt/lists/* \
    && python -m pip install --no-cache-dir --index-url https://download.pytorch.org/whl/cpu \
       'torch==2.11.0+cpu' 'torchvision==0.26.0+cpu' \
    && python -m pip install --no-cache-dir -r requirements.txt \
    && python -m pip check

RUN useradd --uid 10001 --user-group --create-home --shell /usr/sbin/nologin vision
COPY udp/common/ common/
COPY Vision/traffic/ vision/traffic/
USER vision
CMD ["python", "-m", "vision.traffic.server"]
