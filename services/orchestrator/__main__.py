"""Run orchestrator HTTP facade: `python -m services.orchestrator`."""

from __future__ import annotations

import logging

import uvicorn

from .http_server import app

logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s %(message)s")

if __name__ == "__main__":
    uvicorn.run(app, host="0.0.0.0", port=9000)
