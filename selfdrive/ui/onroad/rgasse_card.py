"""rgasse-se: Rettungsgasse choice, bottom centre of the onroad view, while controlsd says the car is in a queue.

Reads RgState (controlsd, ~10 Hz) and writes RgChoice {"side": "L"|"R"|"X", "t": monotonic} on a tap. CLOCK_MONOTONIC
is shared by all processes on the device, so controlsd can tell a tap in this queue from one in an earlier queue.
"""
import time

import pyray as rl

from openpilot.common.params import Params
from openpilot.selfdrive.controls.lib.rgasse_pnw import step as rg_step, OFFSET_M
from openpilot.selfdrive.ui.onroad.nav_se_card import _load_ttf
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget

_REFRESH_S = 0.1
_STALE_S = 1.5
_BTN_W = 300
_BTN_H = 150
_X_W = 130
_GAP = 24
_PAD = 22
_TITLE = 48
_BOTTOM = 60

WHITE = rl.Color(255, 255, 255, 245)
DIM = rl.Color(170, 178, 174, 230)
BG = rl.Color(10, 30, 60, 215)
BTN = rl.Color(40, 60, 90, 235)
SUGGEST = rl.Color(150, 110, 20, 240)
ACTIVE = rl.Color(30, 140, 70, 245)


class RettungsgasseCard(Widget):
  def __init__(self):
    super().__init__()
    try:
      self._mem = Params("/dev/shm/params")
    except Exception:
      self._mem = None
    self._st = {}
    self._last = 0.0
    self._local = None            # (side, t): our own tap, shown at once before controlsd echoes it
    self._rects = {}
    try:
      self._params = Params()
    except Exception:
      self._params = None
    self._want = None             # our own +/- value, shown at once
    self.font = _load_ttf("Inter-Medium.ttf", gui_app.font(FontWeight.MEDIUM))
    self.font_bold = _load_ttf("Inter-Bold.ttf", gui_app.font(FontWeight.BOLD))

  def handle_tap(self, pos) -> bool:
    """True = the tap was ours (don't toggle the sidebar)."""
    for side, r in self._rects.items():
      hit = rl.Rectangle(r.x - 12, r.y - 12, r.width + 24, r.height + 24)
      if rl.check_collision_point_rec(pos, hit) and side in ("+", "-"):
        cur = self._want if self._want is not None else float(self._st.get("want") or OFFSET_M)
        self._want = rg_step(cur, side == "+")
        try:
          if self._params is not None:
            self._params.put_nonblocking("RgOffset", float(self._want))   # kept for the next queue
        except Exception:
          pass
        return True
      if rl.check_collision_point_rec(pos, hit):
        now = time.monotonic()
        self._local = (side, now)
        try:
          if self._mem is not None:
            self._mem.put_nonblocking("RgChoice", {"side": side, "t": now})
        except Exception:
          pass
        return True
    return False

  def _update_state(self):
    now = time.monotonic()
    if now - self._last < _REFRESH_S:
      return
    self._last = now
    try:
      st = self._mem.get("RgState", return_default=True) if self._mem is not None else None
      self._st = st if isinstance(st, dict) and now - float(st.get("t") or 0) < _STALE_S else {}
    except Exception:
      self._st = {}

  def _arrow(self, cx, cy, s, left, color):
    d = -1 if left else 1
    rl.draw_line_ex(rl.Vector2(cx - d * s, cy), rl.Vector2(cx + d * s * 0.3, cy), 12, color)
    tip = rl.Vector2(cx + d * s, cy)
    a = rl.Vector2(cx + d * s * 0.2, cy - s * 0.6)
    b = rl.Vector2(cx + d * s * 0.2, cy + s * 0.6)
    if left:
      rl.draw_triangle(tip, b, a, color)
    else:
      rl.draw_triangle(tip, a, b, color)

  def _button(self, key, x, y, w, label, fill):
    r = rl.Rectangle(x, y, w, _BTN_H)
    self._rects[key] = r
    rl.draw_rectangle_rounded(r, 0.3, 12, fill)
    if key in ("+", "-"):
      c, d = rl.Vector2(x + w / 2, y + _BTN_H / 2), 30
      rl.draw_line_ex(rl.Vector2(c.x - d, c.y), rl.Vector2(c.x + d, c.y), 12, WHITE)
      if key == "+":
        rl.draw_line_ex(rl.Vector2(c.x, c.y - d), rl.Vector2(c.x, c.y + d), 12, WHITE)
      return
    if key == "X":
      c, d = rl.Vector2(x + w / 2, y + _BTN_H / 2), 26
      rl.draw_line_ex(rl.Vector2(c.x - d, c.y - d), rl.Vector2(c.x + d, c.y + d), 10, WHITE)
      rl.draw_line_ex(rl.Vector2(c.x - d, c.y + d), rl.Vector2(c.x + d, c.y - d), 10, WHITE)
      return
    self._arrow(x + w / 2, y + 52, 50, key == "L", WHITE)
    tw = measure_text_cached(self.font_bold, label, 44).x
    rl.draw_text_ex(self.font_bold, label, rl.Vector2(x + (w - tw) / 2, y + _BTN_H - 58), 44, 0, WHITE)

  def _render(self, rect):
    st = self._st
    state = st.get("st")
    self._rects = {}
    if state not in ("suggest", "active"):
      return
    side = st.get("side")
    if self._local is not None and float(st.get("since") or 0) <= self._local[1] and side is None:
      side = self._local[0] if self._local[0] in ("L", "R") else None
    sug = st.get("sug")
    active = state == "active" and side is not None
    w = 2 * _BTN_W + _X_W + 2 * _GAP + 2 * _PAD
    h = _PAD + _TITLE + 16 + _BTN_H + _PAD + ((_GAP + _BTN_H) if active else 0)
    x = rect.x + (rect.width - w) / 2
    y = rect.y + rect.height - h - _BOTTOM
    rl.draw_rectangle_rounded(rl.Rectangle(x, y, w, h), 0.12, 10, BG)
    title = "Rettungsgasse"
    if state == "active" and side:
      title += "  ·  vänster" if side == "L" else "  ·  höger"
    elif st.get("auto") is not None and sug:
      title += f"  ·  {'vänster' if sug == 'L' else 'höger'} om {int(st['auto']) + 1} s"
    else:
      title += "  ·  välj sida"
    rl.draw_text_ex(self.font_bold, title, rl.Vector2(x + _PAD, y + _PAD), _TITLE, 0, WHITE)
    by = y + _PAD + _TITLE + 16
    bx = x + _PAD
    for key, label in (("L", "Vänster"), ("R", "Höger")):
      fill = ACTIVE if side == key else (SUGGEST if sug == key and side is None else BTN)
      self._button(key, bx, by, _BTN_W, label, fill)
      bx += _BTN_W + _GAP
    self._button("X", bx, by, _X_W, "", BTN)
    if active:
      # second row: - [distance] +   (the saved step; the car shows how far it really is out)
      by += _BTN_H + _GAP
      bx = x + _PAD
      self._button("-", bx, by, _X_W, "", BTN)
      self._button("+", x + w - _PAD - _X_W, by, _X_W, "", BTN)
      want = self._want if self._want is not None else float(st.get("want") or OFFSET_M)
      if self._want is not None and abs(float(st.get("want") or 0) - self._want) < 1e-3:
        self._want = None          # controlsd has it now
      lim = float(st.get("lim") or 0.0)
      now_cm = int(round(abs(float(st.get("off") or 0.0)) * 100))
      line1 = f"{now_cm} cm"
      line2 = f"mål {int(round(want * 100))} cm" + (f" · max {int(round(lim * 100))}" if 0.0 < lim < want else "")
      cx = x + w / 2
      t1 = measure_text_cached(self.font_bold, line1, 64).x
      rl.draw_text_ex(self.font_bold, line1, rl.Vector2(cx - t1 / 2, by + 14), 64, 0, WHITE)
      t2 = measure_text_cached(self.font, line2, 36).x
      rl.draw_text_ex(self.font, line2, rl.Vector2(cx - t2 / 2, by + 92), 36, 0, DIM)
