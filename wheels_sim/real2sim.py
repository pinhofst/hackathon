"""Real2sim: estimate the stand and desk geometry from a photo with Gemini.

    eval "$(python real2sim.py photo.jpg)"

Prints the model's JSON to stderr and `export WHEELS_*=...` lines to stdout.
Friction cannot be seen in a photo, so it is not estimated here.
"""

import argparse
import json
import mimetypes
import os
import sys
import time
from pathlib import Path

from google import genai
from google.genai import errors, types

from gemini_config import FALLBACK_MODEL, MODEL

ENV_FILE = Path(__file__).resolve().parent.parent / ".env"

# JSON key -> (WHEELS_ variable or None for report-only, plausible range).
FIELDS = {
    "top_height_m": ("TOP_HEIGHT", (0.5, 1.2)),
    "caster_radius_m": ("CASTER_RADIUS", (0.1, 0.5)),
    "arm_offset_m": ("ARM_OFFSET", (0.0, 0.4)),
    "desk_rise_m": ("DESK_RISE", (-0.3, 0.3)),
    "desk_height_m": (None, (0.5, 1.2)),
    "top_width_m": (None, (0.2, 1.2)),
    "top_depth_m": (None, (0.15, 0.9)),
    "foot_span_m": (None, (0.2, 1.0)),
    "estimated_mass_kg": (None, (2.0, 40.0)),
}

PROMPT = """\
The photo shows a height-adjustable laptop stand on casters next to a desk.
A small robot arm will be clamped at the front edge of the stand top. Estimate,
in metres (mass in kg):
- top_height_m: stand top surface above the floor.
- caster_radius_m: horizontal distance from the stand's centre post to the casters.
- arm_offset_m: how far ahead of the post an arm clamped at the front edge of the top would sit.
- desk_height_m: desk top above the floor.
- desk_rise_m: desk top height minus stand top height (negative if the desk is lower).
- top_width_m, top_depth_m: size of the stand top.
- foot_span_m: overall width of the wheeled base.
- estimated_mass_kg: mass of the stand and what is on it.
For scale: a standard desk is about 0.72-0.75 m tall. In scale_reference, say
what you used for scale, and say explicitly if you used that desk-height hint.
Give a confidence of low, medium or high for each number."""

_conf = {"type": "string", "enum": ["low", "medium", "high"]}
SCHEMA = {
    "type": "object",
    "properties": {
        **{k: {"type": "number"} for k in FIELDS},
        "scale_reference": {"type": "string"},
        "confidence": {
            "type": "object",
            "properties": {k: _conf for k in FIELDS},
            "required": list(FIELDS),
        },
    },
    "required": [*FIELDS, "scale_reference", "confidence"],
}


def api_key() -> str:
    key = os.environ.get("GEMINI_API_KEY", "").strip()
    if not key and ENV_FILE.exists():
        for line in ENV_FILE.read_text().splitlines():
            name, _, value = line.partition("=")
            if name.strip().removeprefix("export ").strip() == "GEMINI_API_KEY":
                key = value.strip().strip("'\"")
    if not key:
        sys.exit("real2sim: GEMINI_API_KEY not set and not found in .env")
    return key


def ask(client: genai.Client, model: str, photo: Path) -> dict:
    mime = mimetypes.guess_type(photo.name)[0] or "image/jpeg"
    response = client.models.generate_content(
        model=model,
        contents=[types.Part.from_bytes(data=photo.read_bytes(), mime_type=mime), PROMPT],
        config=types.GenerateContentConfig(
            response_mime_type="application/json", response_json_schema=SCHEMA),
    )
    return json.loads(response.text)


def estimate(client: genai.Client, models: list[str], photo: Path) -> dict:
    for model in models:
        for attempt in range(3):
            try:
                print(f"real2sim: asking {model}", file=sys.stderr)
                return ask(client, model, photo)
            except errors.APIError as error:
                if error.code == 429:
                    sys.exit("real2sim: 429 from Gemini - the account's spend cap is "
                             f"reached (or rate limited). Stopping. {error.message}")
                if error.code != 503:
                    sys.exit(f"real2sim: Gemini error {error.code}: {error.message}")
                print(f"real2sim: {model} overloaded (503), attempt {attempt + 1}",
                      file=sys.stderr)
                if attempt < 2:
                    time.sleep(5)
    sys.exit("real2sim: every model was overloaded (503); try again later")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("photo", type=Path)
    parser.add_argument("--model", default=MODEL)
    parser.add_argument("--fallback-model", default=FALLBACK_MODEL)
    args = parser.parse_args()

    client = genai.Client(api_key=api_key())
    models = [args.model] + ([args.fallback_model] if args.fallback_model else [])
    result = estimate(client, models, args.photo)
    print(json.dumps(result, indent=2), file=sys.stderr)

    for key, (env_name, (low, high)) in FIELDS.items():
        value = float(result[key])
        clamped = min(max(value, low), high)
        if clamped != value:
            print(f"real2sim: warning: {key}={value} outside [{low}, {high}], "
                  f"clamped to {clamped}", file=sys.stderr)
        if env_name:
            print(f"export WHEELS_{env_name}={clamped:.3f}")


if __name__ == "__main__":
    main()
