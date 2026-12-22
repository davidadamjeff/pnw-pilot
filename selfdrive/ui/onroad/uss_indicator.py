"""ussview-se: the parking sensors' side distances on the onroad view, while something is within 2 m.

Left and right edge, middle height: one pill per side with the nearest distance (front or rear sensor).
White from 1.25 m (nothing happens), amber below 1.25 m (the car moves away), red below 0.8 m.
Reads the UltrasonicSides mem param (card, ~100 Hz) ten times a second; stale (> 0.5 s) = hidden.
"""
import time

import pyray as rl

from openpilot.common.params import Params
from openpilot.selfdrive.ui.onroad.nav_se_card import _load_ttf
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget

SHOW_M = 2.0
LEFT_INSET = 150          # px: the quick-bar icons (quick_bar.py) sit on the left edge
LEAN_M = 1.25
CLOSE_M = 0.8
_REFRESH_S = 0.1
_STALE_S = 0.5
_FONT = 56
_PAD_X, _PAD_Y = 26, 14
_EDGE = 30

BG = rl.Color(0, 0, 0, 160)
WHITE = rl.Color(255, 255, 255, 235)
AMBER = rl.Color(245, 185, 60, 255)
RED = rl.Color(235, 70, 60, 255)


class UssIndicator(Widget):
  def __init__(self):
    super().__init__()
    try:
      self._mem = Params("/dev/shm/params")
    except Exception:
      self._mem = None
    self._sides = None
    self._last = 0.0
    self._seen = 0.0
    self.font = _load_ttf("Inter-Bold.ttf", gui_app.font(FontWeight.BOLD))

  def _refresh(self):
    now = time.monotonic()
    if now - self._last < _REFRESH_S or self._mem is None:
      return
    self._last = now
    try:
      s = self._mem.get("UltrasonicSides")
      if isinstance(s, dict) and now - float(s.get("t", 0.0)) < _STALE_S:
        self._sides = s
        self._seen = now
      elif now - self._seen > _STALE_S:
        self._sides = None
    except Exception:
      self._sides = None

  @staticmethod
  def _color(d: float) -> rl.Color:
    return RED if d < CLOSE_M else AMBER if d < LEAN_M else WHITE

  def _pill(self, d: float, x_edge: float, cy: float, left: bool):
    txt = f"{d:.1f} m"
    ts = measure_text_cached(self.font, txt, _FONT)
    w, h = ts.x + 2 * _PAD_X, ts.y + 2 * _PAD_Y
    x = x_edge + _EDGE if left else x_edge - _EDGE - w
    r = rl.Rectangle(x, cy - h / 2, w, h)
    rl.draw_rectangle_rounded(r, 0.5, 12, BG)
    c = self._color(d)
    rl.draw_rectangle_rounded_lines_ex(r, 0.5, 12, 4, c)
    rl.draw_text_ex(self.font, txt, rl.Vector2(x + _PAD_X, r.y + _PAD_Y), _FONT, 0, c)

  def _render(self, rect: rl.Rectangle):
    self._refresh()
    s = self._sides
    if not s:
      return
    try:
      dl = min(float(s.get("lf", 5.0)), float(s.get("lr", 5.0)))
      dr = min(float(s.get("rf", 5.0)), float(s.get("rr", 5.0)))
    except (TypeError, ValueError):
      return
    cy = rect.y + rect.height * 0.55
    if dl < SHOW_M:
      self._pill(dl, rect.x + LEFT_INSET, cy, True)   # quickbar-se: right of the left icon column
    if dr < SHOW_M:
      self._pill(dr, rect.x + rect.width, cy, False)
