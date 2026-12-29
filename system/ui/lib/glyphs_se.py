"""glyphs-se (driver 2026-12-29: "polis ? 20 km"): the prebaked UI fonts lack some characters and draw "?" for them.

Swaps a character the font does not have for one it does, when text is drawn or measured. Fonts loaded from TTF (the
Swedish cards) are not registered here and keep their own glyphs.
"""
import re
import unicodedata

SWAP = {"·": "•", "—": "–", "…": "...", "’": "'", "‘": "'", "→": ">", "←": "<", "≥": ">=", "≤": "<=", "≈": "~",
        "▸": "+", "▾": "–", "▴": "^", "\u00a0": " ", "\u202f": " ", "−": "-"}
_MAX_CACHE = 2000

_have: dict[int, frozenset] = {}              # texture id -> the characters that font has
_cache: dict[tuple[int, str], str] = {}


def register(texture_id: int, fnt_text: str) -> None:
  """fnt_text: the font's .fnt description. Nothing usable in it -> the font is left alone."""
  chars = frozenset(chr(int(n)) for n in re.findall(r"^char id=(\d+)", fnt_text, re.M))
  if chars:
    _have[texture_id] = chars | {"\n", "\t", "\r"}


def _one(c: str, have: frozenset) -> str:
  if c in have:
    return c
  s = SWAP.get(c) or "".join(x for x in unicodedata.normalize("NFKD", c) if not unicodedata.combining(x))
  return s if s and all(x in have for x in s) else c


def fix(texture_id: int, text):
  if not isinstance(text, str) or text.isascii():
    return text
  have = _have.get(texture_id)
  if have is None:
    return text
  key = (texture_id, text)
  out = _cache.get(key)
  if out is None:
    if len(_cache) > _MAX_CACHE:
      _cache.clear()
    out = _cache[key] = "".join(_one(c, have) for c in text)
  return out
