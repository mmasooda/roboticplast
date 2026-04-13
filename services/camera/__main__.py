"""Run: python -m services.camera  (defaults to :8090)."""

from __future__ import annotations

import logging
import os

import uvicorn

from .camera_service import app

logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s %(message)s")

if __name__ == "__main__":
    uvicorn.run(app, host="127.0.0.1", port=int(os.environ.get("CAMERA_PORT", "8090")))
