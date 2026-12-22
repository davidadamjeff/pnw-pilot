"""darkscreen-se: a small moon button on the left edge of the onroad view. A tap blanks the screen (backlight 0,
nothing drawn) until the next tap anywhere; any openpilot alert or leaving onroad wakes it by itself (ui_state)."""
import time

import pyray as rl

from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.widgets import Widget

SIZE = 96
BG = rl.Color(25, 25, 25, 235)
FG = rl.Color(235, 235, 235, 230)


class DarkButton(Widget):
  def __init__(self):
    super().__init__()
    self._r = rl.Rectangle(0, 0, 0, 0)

  def handle_tap(self, pos) -> bool:
    hit = rl.Rectangle(self._r.x - 16, self._r.y - 16, self._r.width + 32, self._r.height + 32)
    if self._r.width > 0 and rl.check_collision_point_rec(pos, hit):
      ui_state.screen_dark = True
      ui_state.screen_dark_since = time.monotonic()
      return True
    return False

  def _render(self, rect):
    x = rect.x + 30
    y = rect.y + rect.height * 0.36 - SIZE / 2
    self._r = rl.Rectangle(x, y, SIZE, SIZE)
    c = rl.Vector2(x + SIZE / 2, y + SIZE / 2)
    rl.draw_circle_v(c, SIZE / 2, BG)
    # crescent moon: a light disc with a background-coloured disc cut out of it
    rl.draw_circle_v(c, 26, FG)
    rl.draw_circle_v(rl.Vector2(c.x + 13, c.y - 10), 23, rl.Color(25, 25, 25, 255))
