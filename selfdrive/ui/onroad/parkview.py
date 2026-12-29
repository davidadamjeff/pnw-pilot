"""parkview-se: the car from above with everything it senses around it, while reversing or parking (driver 2026-12-29).

Replaces the "Reverse Gear" screen. All twelve parking sensors are shown whichever way the car moves, one estimated line
runs around the car (solid = measured now, dim = remembered or bridged along the doors), and the radar adds blue rings
ahead. When it shows and how the line is made: controls/lib/parkview_se.py. Display only. Tap = away.
If the sensors go silent the view is not drawn and openpilot's own screen is back.
"""
import math
import time
from itertools import pairwise

import pyray as rl

from openpilot.common.params import Params
from openpilot.selfdrive.controls.lib.parkview_se import HALF_L, HALF_W, NOTHING_M, SENSORS, ParkMap, ParkViewState, spot
from openpilot.selfdrive.ui.onroad.nav_se_card import _load_ttf
from openpilot.selfdrive.ui.ui_state import ui_state, UIStatus
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget

_READ_S, _STALE_S = 0.1, 0.6
_VIEW_M = 13.6                   # metres from top to bottom of the screen
_CAR_AT = 0.57                   # the car's middle, share of the height
_SHOW_BACK_M = 2.4               # straight back there is room for this much; further away is drawn here

WHITE, AMBER, RED = rl.Color(232, 232, 232, 255), rl.Color(245, 185, 60, 255), rl.Color(235, 70, 60, 255)
GREY, DIM, BLUE = rl.Color(138, 143, 150, 255), rl.Color(187, 187, 187, 255), rl.Color(74, 168, 255, 255)
BODY, EDGE, GLASS = rl.Color(48, 52, 58, 255), rl.Color(154, 160, 168, 255), rl.Color(20, 23, 27, 255)
WHERE = ("fram till vänster", "fram till vänster", "fram", "fram", "fram till höger", "fram till höger",
         "bak till höger", "bak till höger", "bak", "bak", "bak till vänster", "bak till vänster")
NEAR_M, NEAR_TEXT = 0.10, "<15"     # the sensor says "closer than I can measure"; its lowest real readings are 14-15 cm


def color(d: float) -> rl.Color:
  return RED if d < 0.5 else AMBER if d < 1.0 else WHITE


def fade(c: rl.Color, a: float) -> rl.Color:
  return rl.Color(c.r, c.g, c.b, int(255 * a))


def text_of(d: float | None) -> str:
  if d is None:
    return "?"                   # that bumper is silent: unknown, not free
  if d >= NOTHING_M:
    return "inget"
  if d < NEAR_M:
    return NEAR_TEXT
  return f"{d * 100:.0f}" if d < 2.0 else f"{d:.1f} m".replace(".", ",")


class ParkView(Widget):
  def __init__(self):
    super().__init__()
    try:
      self._mem = Params("/dev/shm/params")
    except Exception:
      self._mem = None
    self._map, self._state = ParkMap(), ParkViewState()
    self._gear, self._data = "", None
    self._last = 0.0
    self.font = _load_ttf("Inter-Bold.ttf", gui_app.font(FontWeight.BOLD))

  @property
  def showing(self) -> bool:
    return self._state.active and self._data is not None

  def handle_tap(self, _pos) -> bool:
    if not self.showing:
      return False
    self._state.dismiss(self._gear)
    return True

  def refresh(self) -> bool:
    """Once per frame, before the overlays are drawn. True = the view covers the screen."""
    now = time.monotonic()
    if now - self._last < _READ_S or self._mem is None:
      return self.showing
    self._last = now
    try:
      sm = ui_state.sm
      cs = sm["carState"]
      self._gear = str(cs.gearShifter)
      raw = self._mem.get("ParkSensors") if cs.vEgo < 5.0 else None
      if not (isinstance(raw, dict) and -1.0 < now - float(raw["t"]) < _STALE_S and len(raw["d"]) == len(SENSORS)):
        raw = None
      self._data = raw
      if raw is None:
        self._map.reset()
      else:
        self._map.update(raw["d"], cs.vEgo, self._gear == "reverse", cs.steeringAngleDeg, now)
      busy = ui_state.status != UIStatus.DISENGAGED or cs.cruiseState.enabled
      motorway = sm.alive["mapdOut"] and str(sm["mapdOut"].highwayClass) == "motorway"
      self._state.update(self._gear, cs.vEgo, cs.steeringAngleDeg, raw["d"] if raw else (), busy, motorway, now)
    except Exception:
      self._data = None          # malformed or no data: openpilot's own screen
      self._map.reset()
    return self.showing

  def _text(self, txt: str, x: float, y: float, size: int, c: rl.Color, align: float = 0.0):
    w = measure_text_cached(self.font, txt, size).x
    rl.draw_text_ex(self.font, txt, rl.Vector2(x - align * w, y - size / 2), size, 0, c)
    return w

  def _render(self, rect: rl.Rectangle):
    data = self._data
    if data is None:
      return
    k = rect.height / _VIEW_M                  # px per metre
    u = rect.height / 1020.0                   # text scale
    cx, cy = rect.x + rect.width / 2, rect.y + rect.height * _CAR_AT

    def px(p):
      return rl.Vector2(cx + p[0] * k, cy - p[1] * k)

    rl.draw_rectangle_rec(rect, rl.BLACK)
    radar = data.get("r") or ()
    self._draw_sensors(data["d"], radar, px, k, u, rect)
    self._draw_line(px, u)
    self._draw_car(cx, cy, k)
    ahead = self._draw_radar(radar, px, u)

    left, right, mid = rect.x + 70 * u, rect.x + rect.width - 70 * u, rect.y + rect.height * 0.5
    d, i = min((d, i) for i, d in enumerate([NOTHING_M if d is None else d for d in data["d"]]))
    if d < NOTHING_M:
      big = NEAR_TEXT if d < NEAR_M else f"{d * 100:.0f}" if d < 2.0 else f"{d:.1f}".replace(".", ",")
      w = self._text(big, left, mid, int(170 * u), color(d))
      self._text("cm" if d < 2.0 else "m", left + w + 16 * u, mid + 38 * u, int(74 * u), color(d))
      self._text(WHERE[i], left, mid + 120 * u, int(50 * u), DIM)
    else:
      self._text("Inget inom 5 m", left, mid, int(60 * u), DIM)
    w = self._text("km/h", right, mid + 26 * u, int(54 * u), DIM, 1.0)
    self._text(f"{ui_state.sm['carState'].vEgo * 3.6:.0f}", right - w - 14 * u, mid, int(120 * u), WHITE, 1.0)
    if ahead is not None:
      self._text(f"Radar rakt fram {ahead:.1f} m".replace(".", ","), left, rect.y + rect.height - 50 * u, int(40 * u), BLUE)

  def _draw_sensors(self, dists, radar, px, k, u, rect):
    for i, (s, d) in enumerate(zip(SENSORS, dists, strict=True)):
      none = d is None or d >= NOTHING_M
      m = max(NOTHING_M if d is None else d, 0.12)
      if i in (7, 8, 9, 10):
        m = min(m, _SHOW_BACK_M)
      c = GREY if none else color(d)
      o, a = px(s), s[2] - 90.0                # raylib: degrees clockwise from the right
      rl.draw_circle_sector(o, m * k, a - 13, a + 13, 16, fade(c, 0.10 if none else 0.16))
      if none:
        for j in range(-12, 13, 6):            # dashed: nothing seen
          rl.draw_ring(o, m * k - 2 * u, m * k + 2 * u, a + j - 1.5, a + j + 1.5, 3, fade(c, 0.6))
      sn = math.sin(math.radians(s[2]))
      p = px(spot(s, m + (0.32 if abs(sn) > 0.3 else 0.5)))
      size, align = int((34 if none else 44) * u), 0.0 if sn > 0.3 else 1.0 if sn < -0.3 else 0.5
      if p.y > rect.y + rect.height - 24 * u or p.y < rect.y + 24 * u:
        p, align = px(spot(s, max(m - 0.5, 0.6))), 0.5
      if i in (2, 3) and any(abs(px((-y, HALF_L + a)).y - p.y) < 45 * u and abs(px((-y, 0.0)).x - p.x) < 80 * u for a, y in radar):
        p.y += 62 * u if m > 1.3 else -62 * u          # inside the arc (or further out), not under the radar ring
      self._text(text_of(d), p.x, p.y, size, c, align)

  def _draw_line(self, px, u):
    for pts, d, measured in self._map.line(back_max=_SHOW_BACK_M):
      c = color(d) if measured else fade(color(d), 0.45)
      w = (14 if d < 1.0 else 9) * u
      q = [px(p) for p in pts]
      for a, b in pairwise(q):
        rl.draw_line_ex(a, b, w, c)
        if measured:                           # round joints; on a see-through line they would show as dots
          rl.draw_circle_v(b, w / 2, c)
      if measured:
        rl.draw_circle_v(q[0], w / 2, c)

  @staticmethod
  def _draw_car(cx, cy, k):
    w, h = 2 * HALF_W * k, 2 * HALF_L * k
    r = rl.Rectangle(cx - w / 2, cy - h / 2, w, h)
    rl.draw_rectangle_rounded(r, 0.6, 16, BODY)
    rl.draw_rectangle_rounded_lines_ex(r, 0.6, 16, 4, EDGE)
    rl.draw_rectangle_rounded(rl.Rectangle(cx - 0.70 * k, cy - 1.15 * k, 1.40 * k, 0.70 * k), 0.4, 8, GLASS)
    rl.draw_rectangle_rounded(rl.Rectangle(cx - 0.62 * k, cy + 1.20 * k, 1.24 * k, 0.55 * k), 0.4, 8, GLASS)
    for x in (-0.80, 0.42):
      rl.draw_rectangle_rounded(rl.Rectangle(cx + x * k, cy + h / 2 - 0.14 * k, 0.38 * k, 0.10 * k), 1.0, 6, RED)

  @staticmethod
  def _draw_radar(points, px, u) -> float | None:
    ahead = None
    for d, y in points:
      p = px((-y, HALF_L + d))                 # yRel: left positive
      rl.draw_ring(p, 11 * u, 18 * u, 0, 360, 24, BLUE)
      if abs(y) < 1.2 and (ahead is None or d < ahead):
        ahead = d
    return ahead
