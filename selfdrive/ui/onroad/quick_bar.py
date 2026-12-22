"""quickbar-se: small icons down the left edge of the onroad view (driver 2026-12-22). Filled = on, outline = off.

  moon      blank the screen until the next tap (any openpilot alert wakes it too; ui_state)
  camera    Dashcam mode: openpilot does not drive (OpenpilotEnabledToggle off). Switching restarts openpilot's
            processes in a few seconds (OnroadCycleRequested), so it is only allowed with openpilot and the car's
            cruise control OFF -- otherwise a short note says so and nothing changes.
  map       curve slowdown from map curves (VtscMapCurves)
  eye       curve slowdown from the camera (not DisableVtscVision)
  radar     use the car's radar for the lead (TeslaRadarSE). Like Dashcam it takes effect through an onroad cycle, so it
            is only switched with openpilot and cruise off. Shown amber while radard runs on vision only (radar error).
The curve switches are read by the planner within a second; turning one on also clears the master opt-out
(DisableVtsc), turning both off leaves it as it is.
"""
import time

import pyray as rl

from openpilot.common.params import Params
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.selfdrive.ui.onroad.nav_se_card import _load_ttf
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget

SIZE = 84
GAP = 16
CONFIRM_S = 3.0           # s, confirmtap-se: second tap window for radar / dashcam
# quickbar2-se (driver 2026-12-22): the column started at 18 % of the height and the moon covered the lower part of
# the MAX box. It now hangs under the MAX box, left-aligned with it (hud_renderer: box at x+46 metric, y+45, 204 high).
COL_X = 46                # px from the content rect's left edge = the MAX box's left edge (metric)
COL_TOP = 45 + 204 + 28   # px from the content rect's top: under the MAX box with a 28 px gap
BG = rl.Color(25, 25, 25, 235)
ON = rl.Color(240, 240, 240, 245)
OFF = rl.Color(170, 170, 170, 200)
CAM_ON = rl.Color(230, 70, 60, 245)
NOTE_BG = rl.Color(20, 20, 20, 230)
KEYS = ("dark", "night", "dashcam", "radar", "side", "map", "vision")
REFRESH_S = 1.0
AMBER_SR = rl.Color(245, 185, 60, 255)   # sidemark-se
NOTE_S = 2.5


class QuickBar(Widget):
  def __init__(self):
    super().__init__()
    try:
      self._p = Params()
    except Exception:
      self._p = None
    self._rects: dict[str, rl.Rectangle] = {}
    self._st = {"dashcam": False, "map": False, "vision": True, "radar": False}
    self._last = 0.0
    self._note = ("", 0.0)
    self.font = _load_ttf("Inter-Medium.ttf", gui_app.font(FontWeight.MEDIUM))

  def _read(self, force=False):
    now = time.monotonic()
    if self._p is None or (not force and now - self._last < REFRESH_S):
      return
    self._last = now
    try:
      off = self._p.get("DisableVtsc") in (True, b"1", "1")
      self._st = {
        "dashcam": not self._p.get_bool("OpenpilotEnabledToggle"),
        "map": (not off) and self._p.get_bool("VtscMapCurves"),
        "vision": (not off) and not self._p.get_bool("DisableVtscVision"),
        "radar": self._p.get_bool("TeslaRadarSE"),
        "side": self._p.get_bool("SideRadarSE"),
        "night": self._p.get_bool("NightDimSE"),
      }
    except Exception:
      pass

  def handle_tap(self, pos) -> bool:
    for key, r in self._rects.items():
      hit = rl.Rectangle(r.x - 10, r.y - 8, r.width + 20, r.height + 16)
      if rl.check_collision_point_rec(pos, hit):
        self._tap(key)
        return True
    return False

  def _tap(self, key):
    if key == "dark":
      ui_state.screen_dark = True
      ui_state.screen_dark_since = time.monotonic()
      return
    if self._p is None:
      return
    try:
      if key in ("dashcam", "radar"):
        sm = ui_state.sm
        if sm["selfdriveState"].enabled or sm["carState"].cruiseState.enabled:
          self._note = ("Stäng av farthållaren först", time.monotonic())
          return
        # confirmtap-se (2026-12-22: the radar was switched off by a stray tap after the icons moved): these two
        # restart the drive, so they need a second tap on the same icon within CONFIRM_S.
        now = time.monotonic()
        armed_key, armed_t = getattr(self, "_armed", (None, 0.0))
        if armed_key != key or now - armed_t > CONFIRM_S:
          self._armed = (key, now)
          what = ("Radar " + ("av" if self._st["radar"] else "på")) if key == "radar" else \
                 ("openpilot på" if self._st["dashcam"] else "Dashcam")
          self._note = (f"{what}? Tryck igen", now)
          return
        self._armed = (None, 0.0)
      if key == "radar":
        on = not self._st["radar"]
        self._p.put_bool("TeslaRadarSE", on)
        self._p.put_bool("OnroadCycleRequested", True)
        self._note = ("Radar " + ("på" if on else "av") + " – startar om", time.monotonic())
      elif key == "dashcam":
        to_dashcam = not self._st["dashcam"]
        self._p.put_bool("OpenpilotEnabledToggle", not to_dashcam)
        self._p.put_bool("OnroadCycleRequested", True)
        self._note = ("Dashcam – openpilot kör inte" if to_dashcam else "openpilot på igen", time.monotonic())
      elif key == "side":                              # sideradar-se: no restart needed, planner reads it ~1 Hz
        on = not self._st.get("side", True)
        self._p.put_bool("SideRadarSE", on)
        self._note = ("Sidoradar " + ("på" if on else "av"), time.monotonic())
      elif key == "night":                             # nightdim-se: no restart needed, ui_state reads it ~2 Hz
        on = not self._st.get("night", False)
        self._p.put_bool("NightDimSE", on)
        self._note = ("Nattläge " + ("på" if on else "av"), time.monotonic())
      elif key == "map":
        on = not self._st["map"]
        self._p.put_bool("VtscMapCurves", on)
        if on:
          self._p.put_bool("DisableVtsc", False)
        self._note = ("Kurvor från karta " + ("på" if on else "av"), time.monotonic())
      elif key == "vision":
        on = not self._st["vision"]
        self._p.put_bool("DisableVtscVision", not on)
        if on:
          self._p.put_bool("DisableVtsc", False)
        self._note = ("Kurvor från kameran " + ("på" if on else "av"), time.monotonic())
    except Exception:
      pass
    self._read(force=True)

  # --- icons (centre c, filled = on) -------------------------------------------------------------------------
  def _moon(self, c):
    rl.draw_circle_v(c, 22, ON)
    rl.draw_circle_v(rl.Vector2(c.x + 11, c.y - 9), 20, BG)

  def _night(self, c, on):
    """nightdim-se: a sun; on = small dim sun with short rays, off = full sun."""
    import math
    col = ON if on else OFF
    r = 10 if on else 13
    rl.draw_circle_v(c, r, col)
    ray0, ray1 = r + 6, r + (11 if on else 17)
    for i in range(8):
      a = i * math.pi / 4
      rl.draw_line_ex(rl.Vector2(c.x + ray0 * math.cos(a), c.y + ray0 * math.sin(a)),
                      rl.Vector2(c.x + ray1 * math.cos(a), c.y + ray1 * math.sin(a)), 4, col)

  def _camera(self, c, on):
    body = rl.Rectangle(c.x - 24, c.y - 14, 34, 28)
    col = CAM_ON if on else OFF
    if on:
      rl.draw_rectangle_rounded(body, 0.3, 6, col)
      rl.draw_triangle(rl.Vector2(c.x + 24, c.y - 13), rl.Vector2(c.x + 12, c.y), rl.Vector2(c.x + 24, c.y + 13), col)
    else:
      rl.draw_rectangle_rounded_lines_ex(body, 0.3, 6, 3, col)
      rl.draw_line_ex(rl.Vector2(c.x + 12, c.y - 4), rl.Vector2(c.x + 24, c.y - 12), 3, col)
      rl.draw_line_ex(rl.Vector2(c.x + 12, c.y + 4), rl.Vector2(c.x + 24, c.y + 12), 3, col)
      rl.draw_line_ex(rl.Vector2(c.x + 24, c.y - 12), rl.Vector2(c.x + 24, c.y + 12), 3, col)

  def _map(self, c, on):
    col = ON if on else OFF
    xs = [c.x - 24, c.x - 8, c.x + 8, c.x + 24]
    ys = [c.y - 16, c.y - 20, c.y - 16, c.y - 20]
    pts = [rl.Vector2(xs[i], ys[i]) for i in range(4)] + [rl.Vector2(xs[i], ys[i] + 36) for i in range(3, -1, -1)]
    if on:
      for i in range(3):
        a, b, cc, d = pts[i], pts[i + 1], pts[6 - i], pts[7 - i]
        rl.draw_triangle(a, d, b, col)
        rl.draw_triangle(b, d, cc, col)
    else:
      for i in range(len(pts)):
        rl.draw_line_ex(pts[i], pts[(i + 1) % len(pts)], 3, col)
      for i in (1, 2):
        rl.draw_line_ex(pts[i], pts[7 - i], 3, col)
    # the curve on it
    road = BG if on else col
    prev = None
    for k in range(9):
      u = k / 8
      p = rl.Vector2(c.x - 16 + 32 * u, c.y + 8 - 22 * u * u)
      if prev is not None:
        rl.draw_line_ex(prev, p, 4, road)
      prev = p

  def _side_seen(self):
    """sidemark-se: (left, right) True while the side radar watches a car moving in / braking on that side."""
    now = time.monotonic()
    if now - getattr(self, "_sm_t", 0.0) > 0.1:
      self._sm_t, self._sm = now, (False, False)
      try:
        if not hasattr(self, "_mem"):
          self._mem = Params("/dev/shm/params")
        s = self._mem.get("SideRadar")
        if isinstance(s, dict) and now - float(s.get("t", -1e9)) < 0.5:
          sides = [int(x[2]) for x in (s.get("cut"), s.get("risk")) if x and len(x) > 2]
          self._sm = (0 in sides, 1 in sides)
      except Exception:
        pass
    return self._sm

  def _side(self, c, on):
    """sideradar-se: two lane lines with a car on each side; filled = on. sidemark-se: a car the side radar
    is watching (moving in / braking) turns its side amber with a ring."""
    col = ON if on else OFF
    seen = self._side_seen() if on else (False, False)
    if any(seen):
      rl.draw_ring(c, SIZE / 2 - 4, SIZE / 2, 0, 360, 36, AMBER_SR)
    for dx in (-9, 9):
      for k in range(3):
        y0 = c.y - 24 + k * 18
        rl.draw_line_ex(rl.Vector2(c.x + dx, y0), rl.Vector2(c.x + dx, y0 + 10), 3, col)
    for dx in (-24, 24):
      r = rl.Rectangle(c.x + dx - 8, c.y - 12 + (8 if dx > 0 else -4), 16, 24)
      if on:
        rl.draw_rectangle_rounded(r, 0.4, 6, AMBER_SR if seen[0 if dx < 0 else 1] else col)
      else:
        rl.draw_rectangle_rounded_lines_ex(r, 0.4, 6, 3, col)

  def _eye(self, c, on):
    col = ON if on else OFF
    if on:
      rl.draw_ellipse(int(c.x), int(c.y), 26, 15, col)
      rl.draw_circle_v(c, 9, BG)
      rl.draw_circle_v(c, 4, col)
    else:
      rl.draw_ellipse_lines(int(c.x), int(c.y), 26, 15, col)
      rl.draw_ellipse_lines(int(c.x), int(c.y), 25, 14, col)
      rl.draw_ring(c, 6, 9, 0, 360, 24, col)

  def _radar(self, c, on):
    col = OFF
    if on:
      col = ON
      try:
        rs = ui_state.sm["radarState"]
        if any(rs.radarErrors.to_dict().values()):
          col = rl.Color(245, 185, 60, 255)      # amber: radar error, vision-only leads
      except Exception:
        pass
    o = rl.Vector2(c.x, c.y + 16)
    if on:
      rl.draw_circle_sector(o, 40, -135, -45, 24, col)
      rl.draw_circle_sector(o, 31, -135, -45, 24, BG)
      rl.draw_circle_sector(o, 24, -135, -45, 24, col)
      rl.draw_circle_sector(o, 15, -135, -45, 24, BG)
      rl.draw_circle_v(o, 7, col)
    else:
      rl.draw_ring(o, 35, 39, -135, -45, 24, col)
      rl.draw_ring(o, 19, 23, -135, -45, 24, col)
      rl.draw_ring(o, 4, 7, 0, 360, 16, col)

  def _render(self, rect):
    self._read()
    self._rects = {}
    x = rect.x + COL_X
    y = rect.y + COL_TOP
    for key in KEYS:
      r = rl.Rectangle(x, y, SIZE, SIZE)
      self._rects[key] = r
      c = rl.Vector2(x + SIZE / 2, y + SIZE / 2)
      rl.draw_circle_v(c, SIZE / 2, BG)
      if key == "dark":
        self._moon(c)
      elif key == "night":
        self._night(c, self._st.get("night", False))
      elif key == "dashcam":
        self._camera(c, self._st["dashcam"])
      elif key == "radar":
        self._radar(c, self._st["radar"])
      elif key == "side":
        self._side(c, self._st.get("side", True))
      elif key == "map":
        self._map(c, self._st["map"])
      else:
        self._eye(c, self._st["vision"])
      y += SIZE + GAP
    text, t0 = self._note
    if text and time.monotonic() - t0 < NOTE_S:
      w = measure_text_cached(self.font, text, 36).x
      nx, ny = x + SIZE + 24, rect.y + COL_TOP + 14
      rl.draw_rectangle_rounded(rl.Rectangle(nx - 18, ny - 10, w + 36, 56), 0.4, 8, NOTE_BG)
      rl.draw_text_ex(self.font, text, rl.Vector2(nx, ny), 36, 0, ON)
