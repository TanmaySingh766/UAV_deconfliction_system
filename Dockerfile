FROM python:3.11-slim

# Spatial libs (libspatialindex for rtree, libgeos for shapely, proj for pyproj)
RUN apt-get update && apt-get install -y --no-install-recommends \
        libspatialindex-dev \
        libgeos-dev \
        proj-bin \
        gcc \
        && rm -rf /var/lib/apt/lists/*

WORKDIR /app

COPY requirements.txt .
RUN pip install --no-cache-dir -r requirements.txt

COPY . .

ENV PYTHONUNBUFFERED=1
EXPOSE 8000

CMD ["uvicorn", "api:app", "--host", "0.0.0.0", "--port", "8000"]
