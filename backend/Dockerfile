# AutoPulse backend image.
#
# The backend imports the decoder package and reads the DBC file, so the build
# context is the repository root rather than the backend directory. See
# docker-compose.yml where that context is set. A single slim base is enough
# because FastAPI and uvicorn are pure Python wheels.

FROM python:3.12-slim AS runtime

# Faster, quieter, and no stale bytecode written into the read only layers.
ENV PYTHONUNBUFFERED=1 \
    PYTHONDONTWRITEBYTECODE=1 \
    PIP_NO_CACHE_DIR=1 \
    PIP_DISABLE_PIP_VERSION_CHECK=1

WORKDIR /app

# Install dependencies first so the layer caches until requirements change.
COPY backend/requirements.txt /app/backend/requirements.txt
RUN pip install --no-cache-dir -r /app/backend/requirements.txt

# Application code, the decoder package it imports, and the DBC it reads.
COPY backend/ /app/backend/
COPY decoder/ /app/decoder/
COPY dbc/ /app/dbc/

# The decoder package lives at the repo root, so put the root on the import path.
# The backend selects its frame source with CAN_SOURCE and finds the DBC through
# DBC_PATH.
ENV PYTHONPATH=/app \
    DBC_PATH=/app/dbc/autopulse_ev.dbc \
    CAN_SOURCE=gateway

# Run as an unprivileged account created at build time.
RUN useradd --system --create-home --uid 10001 autopulse
USER 10001

WORKDIR /app/backend
EXPOSE 8000

# Health means the HTTP surface answers. urllib avoids adding curl to the image.
HEALTHCHECK --interval=10s --timeout=3s --start-period=10s --retries=3 \
    CMD python -c "import urllib.request,sys; sys.exit(0 if urllib.request.urlopen('http://127.0.0.1:8000/api/health', timeout=2).status == 200 else 1)"

CMD ["uvicorn", "server:app", "--host", "0.0.0.0", "--port", "8000"]
