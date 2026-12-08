
FROM python:3.12.3-slim

WORKDIR /app

COPY replay.py .
COPY battery_telemetry.csv .
COPY fsm_events.csv .

CMD ["python3", "replay.py"]
