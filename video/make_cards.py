"""Make title/closing cards and caption overlays (PNG) for the cut. Output: video/png/."""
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
    (300, "One SO-101 on an unpowered wheeled box travels by pushing", f(34), WHITE),
    (348, "and pulling on the world, then does what a fixed arm cannot.", f(34), WHITE),
    (450, "Gemini 4 chooses the skills.  Plain code does the strokes.", f(30), ACCENT),
    (600, "Simulation: MuJoCo + RUA station", f(26), GREY),
])


def left_card(name, title, rows, foot=None, x=150, y0=260, step=62):
    im = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(im)
    centered(d, 140, title, f(56, True), WHITE)
    y = y0
    for text, colour in rows:
        d.text((x, y), text, font=f(32), fill=colour)
        y += step
    if foot:
        centered(d, 590, foot, f(30), ACCENT)
    im.save(os.path.join(OUT, name))


left_card("how.png", "How it works", [
    ("1.  Gemini 4 picks a coded skill and its target", WHITE),
    ("2.  Plain code does the strokes and checks progress from joint load", WHITE),
    ("      (no model calls during a stroke)", GREY),
    ("3.  A second Gemini call judges success from before/after images", WHITE),
])

im = Image.new("RGB", (W, H), BG)
d = ImageDraw.Draw(im)
centered(d, 50, "Everything shown is simulation (MuJoCo + RUA station)", f(40, True), WHITE)
rows = [
    "No anchor: paddled 697 mm along the bench in 4 strokes, 3.6° of yaw",
    "Collected 3 cubes, 2 out of reach at the start (14 requests, ~248k tokens)",
    "No coordinates given: gripped the leg first try, pulled 59 mm",
    "Gripping a table leg: 98 mm for 100 asked, no slip",
    "Gemini fetch: 2 of 2 on the stand, 2 of 2 on the box",
    "We found no prior work on an arm propelling an unpowered wheeled base",
]
y = 135
for r in rows:
    d.text((110, y), "•  " + r, font=f(29), fill=WHITE)
    y += 52
centered(d, 470, "Now: testing on the real SO-101", f(40, True), ACCENT)
centered(d, 525, "(first real attempts have not gripped yet)", f(28), GREY)
centered(d, 610, "github.com/pinhofst/hackathon  (branch wheels-sim)", f(34), WHITE)
im.save(os.path.join(OUT, "closing.png"))


def overlay(name, top, callout=None, cy=80):
    """Transparent full-frame overlay that replaces the top-left caption bar."""
    im = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    d = ImageDraw.Draw(im)
    d.rectangle([10, 8, max(760, 36 + d.textlength(top, font=f(25))), 56], fill=(0, 0, 0, 255))
    d.text((22, 15), top, font=f(25), fill=(255, 255, 255, 255))
    if callout:
        font = f(40, True)
        widths = [d.textlength(t, font=font) for t in callout]
        bw = max(widths) + 60
        x0 = (W - bw) / 2
        d.rectangle([x0, cy, x0 + bw, cy + 60 * len(callout) + 30], fill=(0, 0, 0, 200))
        for i, t in enumerate(callout):
            d.text(((W - widths[i]) / 2, cy + 15 + 60 * i), t, font=font,
                   fill=ACCENT + (255,) if i == 0 else (255, 255, 255, 255))
    im.save(os.path.join(OUT, name))


SIM = "SIMULATION (MuJoCo + RUA station), "
overlay("ov_problem.png", SIM + "first frame held",
        ["The bench is 1.5 m wide.", "A fixed arm covers about 0.6 m."], cy=70)
overlay("ov_bench.png", SIM + "6.2x speed, pauses cut")
overlay("ov_servo_fast.png", SIM + "5x speed, pauses cut")
overlay("ov_servo.png", SIM + "1.8x speed, pauses cut")
overlay("ov_grasp.png", SIM + "4.7x speed, pauses cut")
print("ok")
