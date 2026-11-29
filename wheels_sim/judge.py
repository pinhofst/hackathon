"""Judge: ask Gemini whether a robot's claimed success is visible in before/after images.

    python judge.py BEFORE.jpg AFTER.jpg "claim text"

Prints the verdict JSON to stdout; exit code 0 if success, 1 if not, 2 on error.
"""

import asyncio
import json
import os
import sys
from pathlib import Path

from google import genai
from google.genai import errors, types

from gemini_config import FALLBACK_MODEL, MODEL

ENV_FILE = Path(__file__).resolve().parent.parent / ".env"
TIMEOUT_MS = 600_000  # image calls have taken over two minutes

PROMPT = """\
You are a strict judge of a robot's claimed result. You get two images:
the FIRST image is BEFORE the action, the SECOND image is AFTER the action.
Claim: {claim}

Judge only from what is visible in the two images; ignore the claim's wording
as evidence. Answer success=false when the images do not show the claimed
change (including when the images look the same). In evidence, write one
sentence naming what changed between the images (or that nothing changed)."""

SCHEMA = {
    "type": "object",
    "properties": {
        "success": {"type": "boolean"},
        "confidence": {"type": "string", "enum": ["low", "medium", "high"]},
        "evidence": {"type": "string"},
    },
    "required": ["success", "confidence", "evidence"],
}


class JudgeError(RuntimeError):
    pass


def api_key() -> str:
    key = os.environ.get("GEMINI_API_KEY", "").strip()
    if not key and ENV_FILE.exists():
        for line in ENV_FILE.read_text().splitlines():
            name, _, value = line.partition("=")
            if name.strip().removeprefix("export ").strip() == "GEMINI_API_KEY":
                key = value.strip().strip("'\"")
    if not key:
        raise JudgeError("GEMINI_API_KEY not set and not found in .env")
    return key


async def judge(before_jpeg: bytes, after_jpeg: bytes, claim: str, *, model: str = MODEL) -> dict:
    client = genai.Client(api_key=api_key(),
                          http_options=types.HttpOptions(timeout=TIMEOUT_MS))
    contents = [
        "BEFORE image:",
        types.Part.from_bytes(data=before_jpeg, mime_type="image/jpeg"),
        "AFTER image:",
        types.Part.from_bytes(data=after_jpeg, mime_type="image/jpeg"),
        PROMPT.format(claim=claim),
    ]
    config = types.GenerateContentConfig(
        response_mime_type="application/json", response_json_schema=SCHEMA)
    models = [model] + ([FALLBACK_MODEL] if FALLBACK_MODEL and FALLBACK_MODEL != model else [])
    for name in models:
        for attempt in range(3):
            try:
                response = await client.aio.models.generate_content(
                    model=name, contents=contents, config=config)
                return json.loads(response.text)
            except errors.APIError as error:
                if error.code == 429:
                    raise JudgeError("429 from Gemini - the account's spend cap is reached "
                                     f"(or rate limited). Stopping. {error.message}") from error
                if error.code != 503:
                    raise JudgeError(f"Gemini error {error.code}: {error.message}") from error
                print(f"judge: {name} overloaded (503), attempt {attempt + 1}", file=sys.stderr)
                if attempt < 2:
                    await asyncio.sleep(5)
    raise JudgeError("every model was overloaded (503); try again later")


def main() -> None:
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    before, after, claim = Path(sys.argv[1]), Path(sys.argv[2]), sys.argv[3]
    try:
        result = asyncio.run(judge(before.read_bytes(), after.read_bytes(), claim))
    except JudgeError as error:
        print(f"judge: {error}", file=sys.stderr)
        sys.exit(2)
    print(json.dumps(result, indent=2))
    sys.exit(0 if result.get("success") else 1)


if __name__ == "__main__":
    main()
