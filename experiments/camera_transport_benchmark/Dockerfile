FROM python:3.12-slim

WORKDIR /app
ENV PYTHONUNBUFFERED=1
COPY protocol.py interface.py preview_server.py vision.py ./
USER 10001:10001
