"""Make title/closing cards and caption overlays (PNG) for the rough cut."""
import os
from PIL import Image, ImageDraw, ImageFont

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "png")
os.makedirs(OUT, exist_ok=True)
FONT = "/System/Library/Fonts/Helvetica.ttc"
W, H = 1280, 720
BG = (18, 32, 56)
ACCENT = (255, 200, 40)
WHITE = (240, 240, 240)
GREY = (170, 180, 195)


def f(size, bold=False):
    return ImageFont.truetype(FONT, size, index=1 if bold else 0)


def centered(d, y, text, font, fill):
    w = d.textlength(text, font=font)
    d.text(((W - w) / 2, y), text, font=font, fill=fill)


def card(name, lines):
    im = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(im)
    for y, text, font, fill in lines:
        centered(d, y, text, font, fill)
    im.save(os.path.join(OUT, name))


card("title.png", [
    (200, "An arm that moves its own base", f(64, True), WHITE),
    (300, "One SO-101 on an unpowered wheeled base drags itself", f(34), WHITE),
    (348, "along fixed objects, then does what a fixed arm cannot.", f(34), WHITE),
    (450, "Gemini 4 chooses the skills.  Plain code does the strokes.", f(30), ACCENT),
    (600, "Simulation: MuJoCo + RUA station", f(26), GREY),
])

card("how.png", [
    (150, "How it works", f(56, True), WHITE),
    (270, "1.  Gemini 4 picks a coded skill and its numbers, e.g. relocate(90 mm)", f(32), WHITE),
    (330, "2.  Plain code does the strokes and checks progress from joint load", f(32), WHITE),
    (370, "     (no further model calls)", f(32), GREY),
    (430, "3.  A separate Gemini call judges success from before/after images", f(32), WHITE),
    (560, "About 7 model requests and 60,000 tokens per task", f(30), ACCENT),
])

im = Image.new("RGB", (W, H), BG)
d = ImageDraw.Draw(im)
centered(d, 60, "Everything shown is simulation (MuJoCo + RUA station)", f(40, True), WHITE)
rows = [
    "Pulls of 105-117 mm per stroke against up to 15 N of caster drag",
    "Gemini fetch: 2 of 2 on the stand, 1 of 1 on the box",
    "Sideways travel of 250 mm, within 2 mm of target",
    "Scripted carry: cube 5 mm from the basket centre",
    "We found no prior work on an arm propelling an unpowered wheeled base",
]
y = 160
for r in rows:
    d.text((150, y), "•  " + r, font=f(31), fill=WHITE)
    y += 60
centered(d, 490, "Next: the same skills on the real SO-101", f(40, True), ACCENT)
centered(d, 580, "github.com/pinhofst/hackathon  (branch wheels-sim)", f(34), WHITE)
im.save(os.path.join(OUT, "closing.png"))


def overlay(name, top, callout=None):
    """Transparent full-frame overlay: replaces the top-left caption bar."""
    im = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    d = ImageDraw.Draw(im)
    d.rectangle([10, 8, max(760, 22 + d.textlength(top, font=f(25)) + 14), 56], fill=(0, 0, 0, 255))
    d.text((22, 15), top, font=f(25), fill=(255, 255, 255, 255))
    if callout:
        font = f(40, True)
        widths = [d.textlength(t, font=font) for t in callout]
        bw = max(widths) + 60
        x0 = (W - bw) / 2
        d.rectangle([x0, 90, x0 + bw, 90 + 60 * len(callout) + 30], fill=(0, 0, 0, 200))
        for i, t in enumerate(callout):
            d.text(((W - widths[i]) / 2, 105 + 60 * i), t, font=font,
                   fill=ACCENT + (255,) if i == 0 else (255, 255, 255, 255))
    im.save(os.path.join(OUT, name))


overlay("ov_problem.png", "SIMULATION (MuJoCo + RUA station), first frame held",
        ["The cube is 75 mm out of reach.", "A fixed arm stops here."])
overlay("ov_grasp.png", "SIMULATION (MuJoCo + RUA station), 2.5x speed, pauses cut")
overlay("ov_fetch.png", "SIMULATION (MuJoCo + RUA station), 2.8x speed, pauses cut")
overlay("ov_carry.png", "SIMULATION (MuJoCo + RUA station), 12x speed, pauses cut")
print("ok")
