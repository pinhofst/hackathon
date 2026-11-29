"""The one place the Gemini model names live. Override with GEMINI_MODEL / GEMINI_FALLBACK_MODEL."""

import os

MODEL = os.environ.get("GEMINI_MODEL", "gemini-4-hydrogen")
FALLBACK_MODEL = os.environ.get("GEMINI_FALLBACK_MODEL") or None
