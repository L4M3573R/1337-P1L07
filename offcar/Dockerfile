FROM python:3.12-slim
RUN apt-get update && apt-get install -y --no-install-recommends openssh-client rsync \
 && rm -rf /var/lib/apt/lists/*
RUN pip install --no-cache-dir numpy==2.5.3 pycapnp==2.1.0 zstandard==0.25.0
COPY app /app
WORKDIR /app
ENV PYTHONUNBUFFERED=1
CMD ["python", "service.py"]
