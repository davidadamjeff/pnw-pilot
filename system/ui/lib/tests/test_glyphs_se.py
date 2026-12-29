"""glyphs-se: no "?" on the screen for characters the prebaked fonts lack."""
import ast
from pathlib import Path

import pytest
from openpilot.system.ui.lib import glyphs_se as G

ROOT = Path(__file__).resolve().parents[4]
# what the device's own Inter-*.fnt held 2026-12-29, beyond ASCII (Latin and symbols)
BAKED = list(range(32, 127)) + [163, 165, 167, 171, 176, 187, 191, 192, 193, 195, 196, 199, 201, 202, 205, 209, 211, 212,
                                  214, 215, 220, 223, 224, 225, 226, 227, 228, 231, 232, 233, 234, 237, 238, 241, 243, 244,
                                  245, 246, 250, 251, 252, 286, 287, 304, 305, 339, 350, 351, 8209, 8211, 8220, 8222, 8226, 8364,
                                  8627, 8679, 9003, 9251, 9654, 9664, 9675, 9679, 9881, 10003, 10004, 10005]
FNT = "\n".join(f"char id={n:<4} x=1 y=1" for n in BAKED)
EMOJI = "⚡👮🛏"                       # only named in a comment about not using them
BAKED_TEXT = ("selfdrive/ui/onroad/ces_status.py", "selfdrive/ui/onroad/location_services_status.py", "selfdrive/ui/onroad/speed_limit.py",
              "selfdrive/ui/layouts/settings/toggles.py", "selfdrive/selfdrived/events.py", "system/ui/widgets/network.py")


@pytest.fixture(autouse=True)
def font():
  G._have.clear()
  G._cache.clear()
  G.register(7, FNT)


@pytest.mark.parametrize("text,want", [("Polis  ·  20 min", "Polis  •  20 min"), ("Karta  69  ·  100 m", "Karta  69  •  100 m"),
                                       ("Dashcam — av…", "Dashcam – av..."), ("Räksmörgås på Ågatan", "Räksmörgas pa Agatan"),
                                       ("120 km/h", "120 km/h"), ("a\nb·", "a\nb•")])
def test_swaps(text, want):
  assert G.fix(7, text) == want


def test_other_fonts_and_odd_input_untouched():
  assert G.fix(8, "å ·") == "å ·"                     # a TTF font with its own glyphs
  assert G.fix(7, "\u4e2d") == "\u4e2d"               # nothing to swap to
  assert G.fix(7, None) is None
  G.register(9, "no characters here")
  assert G.fix(9, "·") == "·"


@pytest.mark.parametrize("name", BAKED_TEXT)
def test_no_question_marks_in_the_screens_own_texts(name):
  have = G._have[7]
  tree = ast.parse((ROOT / name).read_text())
  bad = {c for n in ast.walk(tree) if isinstance(n, ast.Constant) and isinstance(n.value, str)
         for c in G.fix(7, n.value) if c not in have and c not in EMOJI}
  assert not bad
