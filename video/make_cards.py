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
    (300, "One SO-101 on an unpowered wheeled base travels by pushing", f(34), WHITE),
    (348, "and pulling on the world, then does what a fixed arm cannot.", f(34), WHITE),
    (450, "Gemini 4 chooses the skills.  Plain code does the strokes.", f(30), ACCENT),
    (600, "Simulation: MuJoCo + RUA station", f(26), GREY),
])

# How it works (wording kept from the second cut)
im = Image.new("RGB", (W, H), BG)
d = ImageDraw.Draw(im)
centered(d, 140, "How it works", f(56, True), WHITE)
y = 260
for text, colour in [
    ("1.  Gemini 4 picks a coded skill and its target", WHITE),
    ("2.  Plain code does the strokes and checks progress from joint load", WHITE),
    ("      (no model calls during a stroke)", GREY),
    ("3.  A second Gemini call judges success from before/after images", WHITE),
]:
    d.text((150, y), text, font=f(32), fill=colour)
    y += 62
im.save(os.path.join(OUT, "how.png"))

# Closing card
im = Image.new("RGB", (W, H), BG)
d = ImageDraw.Draw(im)
centered(d, 45, "Everything shown is simulation (MuJoCo + RUA station)", f(40, True), WHITE)
rows = [
    "No anchor: 697 mm along a bench, 3 cubes collected (Gemini, judge agreed)",
    "Raised stand over a desk: 236 mm in, 3 cubes, 267 mm back out (scripted)",
    "Two arms: base moved +449 mm, cube placed 18 mm from target (Gemini)",
    "Locking pair: 187 mm across open floor in 2 cycles (Gemini)",
]
y = 130
for r in rows:
    d.text((95, y), "•  " + r, font=f(30), fill=WHITE)
    y += 56
centered(d, 445, "Real SO-101: being tested", f(42, True), ACCENT)
centered(d, 505, "first attempts have not gripped yet", f(30), GREY)
centered(d, 600, "github.com/pinhofst/hackathon  (branch wheels-sim)", f(36), WHITE)
im.save(os.path.join(OUT, "closing.png"))


def overlay(name, top, callout=None, cy=70, size=38):
    """Transparent full-frame overlay: replaces the top-left caption bar, optional callout."""
    im = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    d = ImageDraw.Draw(im)
    d.rectangle([10, 8, max(760, 36 + d.textlength(top, font=f(25))), 56], fill=(0, 0, 0, 255))
    d.text((22, 15), top, font=f(25), fill=(255, 255, 255, 255))
    if callout:
        font = f(size, True)
        widths = [d.textlength(t, font=font) for t in callout]
        bw = max(widths) + 50
        x0 = (W - bw) / 2
        lh = size + 18
        d.rectangle([x0, cy, x0 + bw, cy + lh * len(callout) + 22], fill=(0, 0, 0, 205))
        for i, t in enumerate(callout):
            d.text(((W - widths[i]) / 2, cy + 12 + lh * i), t, font=font,
                   fill=ACCENT + (255,) if i == 0 else (255, 255, 255, 255))
    im.save(os.path.join(OUT, name))


SIM = "SIMULATION (MuJoCo + RUA station), "
overlay("ov_problem.png", SIM + "first frame held",
        ["The table is wider and deeper", "than the arm can reach."], cy=70, size=40)
overlay("ov_bench.png", SIM + "9.2x speed, pauses cut")
overlay("ov_desk2d.png", SIM + "20x speed, pauses cut",
        ["Along the table and into it, then back out"], cy=70)
overlay("ov_two_arms.png", SIM + "8.1x speed, pauses cut",
        ["A second arm holds the object", "while the first moves the base"], cy=70, size=34)
overlay("ov_pair.png", SIM + "8.4x speed, pauses cut",
        ["Two braked bases anchor each other:", "no fixtures needed"], cy=520, size=34)
overlay("ov_servo.png", SIM + "1.8x speed, pauses cut")
overlay("ov_two_arms_gemini.png", SIM + "9.2x speed, pauses cut",
        ["Gemini drives both arms: one holds the cube", "while the other moves the base"], cy=70, size=34)
overlay("ov_desk_over.png", SIM + "24.6x speed, pauses cut",
        ["Scripted: the raised stand top rides over the desk"], cy=70, size=34)
overlay("ov_gA.png", SIM + "12x speed, pauses cut",
        ["Gemini: slides sideways along the desk,", "then pushes the base into it"], cy=70, size=34)
overlay("ov_gB.png", SIM + "5x speed, pauses cut",
        ["Gemini: one arm holds the cube", "while the other moves the base"], cy=70, size=34)
overlay("ov_gC.png", SIM + "3.5x speed, pauses cut",
        ["Gemini: pulls the wheeled box to the table,", "then fetches the cube"], cy=70, size=34)
overlay("ov_gD.png", SIM + "4.6x speed, pauses cut",
        ["Scripted: two bases take turns:", "one locks, the arm moves the other"], cy=70, size=34)
overlay("ov_gE.png", SIM + "3.4x speed, pauses cut",
        ["Gemini: two bases take turns:", "one locks, the arm moves the other"], cy=70, size=34)
overlay("ov_gF.png", SIM + "10.8x speed, pauses cut",
        ["Scripted: the raised stand rides over the desk", "and collects three cubes"], cy=70, size=34)
print("ok")
