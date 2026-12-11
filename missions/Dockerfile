FROM python:3.12-slim
RUN pip install --no-cache-dir pymavlink
WORKDIR /app
ENV PYTHONUNBUFFERED=1
CMD ["python", "delivery.py"]
