"""Write the re-aimed Scania S headlight defs into src/ from the stock copies in stock/.

Only the low- and high-beam rotations change: both lamps 3.0 deg down, no roll, and turned
in so their beams cross 70 m ahead (toe-in = atan(1.045 / 70) = 0.855 deg each). The game's
rot is (pitch, yaw, roll) in degrees, yaw + turning left. Front/roof beam modes stay stock.
Usage: python -I make_defs.py

stock/ is not included: extract def/vehicle/truck/scania.s_2016/head_light/*.sii from your own game's def.scs into it.
"""
import math, os, re

HERE = os.path.dirname(os.path.abspath(__file__))
MEET_M = 70.0
HALF_SPACING_M = 2.09 / 2          # reflectors_distance / 2
PITCH = -3.0
TOE = math.degrees(math.atan(HALF_SPACING_M / MEET_M))
NEW = {
    "low_beam_left_rot":  (PITCH, -TOE, 0.0),   # left lamp turns right
    "low_beam_right_rot": (PITCH, +TOE, 0.0),   # right lamp turns left
    "hi_beam_left_rot":   (PITCH, -TOE, 0.0),
    "hi_beam_right_rot":  (PITCH, +TOE, 0.0),
}
STOCK = {
    "low_beam_left_rot": "(-3.500000, 5.000000, 0.000000)", "low_beam_right_rot": "(-2.500000, -2.000000, 1.800000)",
    "hi_beam_left_rot": "(-3.500000, 5.000000, 0.000000)", "hi_beam_right_rot": "(-2.500000, -2.000000, 1.800000)",
}

def fmt(v):
    return "(" + ", ".join(f"{x:.6f}" for x in v) + ")"

for name in ("led.sii", "standard.sii"):
    text = open(os.path.join(HERE, "stock", name), "rb").read().decode("ascii")
    assert "accessory_head_lights_data" in text and "scania.s_2016.head_light" in text, name
    assert "reflectors_offset: (0.000000, 0.8223, -2.979)" in text and "reflectors_distance: 2.09" in text, name
    for key, value in NEW.items():
        pat = re.compile(r"(^\s*" + key + r":\s*)(\([^)]*\))", re.M)
        found = pat.findall(text)
        assert len(found) == 1 and found[0][1] == STOCK[key], (name, key, found)
        text = pat.sub(lambda m: m.group(1) + fmt(value), text)
    out = os.path.join(HERE, "src", "def", "vehicle", "truck", "scania.s_2016", "head_light", name)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    open(out, "wb").write(text.encode("ascii"))
    print(f"{name}: toe-in {TOE:.3f} deg, pitch {PITCH}, roll 0 -> {os.path.relpath(out, HERE)}")
