# UI with a "Run simulator" button. Build: docker build -t vde .
# Run:  docker run --rm -p 8050:8050 -v "$PWD/data:/app/data" vde   then open http://localhost:8050
FROM python:3.11-slim

WORKDIR /app
COPY requirements.txt requirements-dev.txt requirements-baseline.txt ./
RUN pip install --no-cache-dir -r requirements-baseline.txt

COPY . .

EXPOSE 8050
CMD ["python", "-m", "script.app", "--host", "0.0.0.0", "--port", "8050"]
