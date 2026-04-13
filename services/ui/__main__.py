"""Run the chat UI: `python -m services.ui`."""

from __future__ import annotations

import logging
import os

import uvicorn

from .app import app

logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s %(message)s")

if __name__ == "__main__":
    uvicorn.run(app, host="0.0.0.0", port=int(os.environ.get("UI_PORT", "8080")))
