FROM python:3.12-slim
WORKDIR /app
ENV PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1 OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1 PYTHONPATH=/app/vision/vehicle
COPY Vision/vehicle/upstream/requirements.txt /tmp/vehicle-requirements.txt
RUN pip install --no-cache-dir -r /tmp/vehicle-requirements.txt
COPY udp/common/ common/
COPY Vision/vehicle/ vision/vehicle/
USER 10001:10001
CMD ["python", "-m", "vision.vehicle.server"]
