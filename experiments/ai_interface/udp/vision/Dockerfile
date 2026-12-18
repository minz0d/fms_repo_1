FROM python:3.12-slim

WORKDIR /app
ENV PYTHONUNBUFFERED=1
COPY Server/AMOAIServer/udp/common/ common/
COPY experiments/ai_interface/udp/vision/ vision/
USER 10001:10001
CMD ["python3", "-m", "vision.mock_server"]
