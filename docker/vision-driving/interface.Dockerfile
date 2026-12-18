FROM python:3.12-slim

WORKDIR /app
ENV PYTHONUNBUFFERED=1
COPY udp/common/ common/
COPY udp/server/ server/
USER 10001:10001
CMD ["python3", "-m", "server.interface"]
