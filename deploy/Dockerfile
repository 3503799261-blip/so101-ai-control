FROM python:3.11-slim

WORKDIR /app
COPY app.py ai_control.py cloud_demo.py so101_serial.py ./
COPY static/ ./static/

ENV PYTHONUNBUFFERED=1
USER 10001:10001
EXPOSE 8765
ENTRYPOINT ["python", "-B", "cloud_demo.py", "--container"]
