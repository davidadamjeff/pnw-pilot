"""websettings-se: the comma's Settings -> Toggles on the phone page, grouped.

The bool toggles, their titles and descriptions are read from the on-device settings screen
(selfdrive/ui/layouts/settings/toggles.py) with ast -- no UI import -- so a new toggle shows up here by itself
(in "Övrigt" until it is put in a group). The multi-button selectors are listed by hand and write the same
params the screen's callbacks write.
"""
import ast
import os

from openpilot.common.basedir import BASEDIR

TOGGLES_PY = os.path.join(BASEDIR, "selfdrive", "ui", "layouts", "settings", "toggles.py")

# never writable from the phone: the master switch (the screen asks for confirmation) and one-shot actions
HIDDEN = {"OpenpilotEnabledToggle", "RefreshLocationMap", "NoFordAngleSteering"}

GROUPS = [
  ("Körning", ["Personality", "DisengageOnBrake", "DisengageOnAccelerator", "NudgeForLaneChange", "DisableLaneCentering",
               "DmMode", "AlwaysOnDM", "IsLdwEnabled"]),
  ("Kurvor och placering", ["DisableVtsc", "VtscMapCurves", "DisableVtscVision", "DisableCurveLanePos", "UltrasonicAssist",
                            "RettungsgasseSE", "RgOffset"]),
  ("Fart, CES och gränser", ["CESMode", "HideCESDebug", "Ces2Core", "CESTurns", "AutoSpeedReduce", "RainMode",
                             "NoSpeedLimitDisplay"]),
  ("Navigering, kartor och varningar", ["NavigationSE", "NavSpeedControl", "NavTurnDesires", "DisableLocationServices",
                                        "PoliceReports", "AccidentReports", "HazardReports", "RoadClosureReports",
                                        "EvIncludeLevel2", "DisableEverDrive"]),
  ("Loggar och uppladdning", ["HaUploadSE", "HaUploadAnyNetwork", "HaUploadCamera", "DeferHDVideoUpload", "RecordFront",
                              "RecordAudio"]),
  ("Visning", ["IsMetric"]),
]

SELECTS = {
  "Personality": ("Körstil", "Xtra = Aggressive med 1,0 s lucka.", ["Xtra", "Aggressive", "Standard", "Relaxed"]),
  "CESMode": ("CES-läge", "Byter själv mellan vanligt läge och experimentläge. Av = kurvinbromsningen kör ändå, mjukare.",
              ["Av", "Light", "Standard"]),
  "AutoSpeedReduce": ("Sänk farten automatiskt", "", ["Av", "Polis", "Polis + gränser"]),
  "RainMode": ("Regn", "Lägre kurvfart i regn.", ["Inget", "Lätt", "Kraftigt"]),
  "DmMode": ("Förarövervakning", "", ["Default", "Highway", "Relaxed"]),
  "RgOffset": ("Rettungsgasse-avstånd", "Hur långt åt sidan i kö (cm). Samma som − / + på skärmen.",
               ["30", "40", "50", "60", "70", "80", "90", "100"]),
}


def _const_str(node) -> str | None:
  """Evaluate "a" + "b" + ... (optionally inside tr_noop(...)/tr(...)) to a str."""
  if isinstance(node, ast.Call) and node.args:
    return _const_str(node.args[0])
  if isinstance(node, ast.Constant) and isinstance(node.value, str):
    return node.value
  if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Add):
    a, b = _const_str(node.left), _const_str(node.right)
    return None if a is None or b is None else a + b
  if isinstance(node, ast.JoinedStr):
    return None
  return None


def parse_toggles(path: str = TOGGLES_PY) -> dict:
  """{key: (title, description)} for every bool toggle on the settings screen, in screen order."""
  tree = ast.parse(open(path, encoding="utf-8").read())
  descs: dict = {}
  out: dict = {}
  for node in ast.walk(tree):
    if isinstance(node, ast.Assign) and any(isinstance(t, ast.Name) and t.id == "DESCRIPTIONS" for t in node.targets) \
       and isinstance(node.value, ast.Dict):
      for k, v in zip(node.value.keys, node.value.values):
        if isinstance(k, ast.Constant):
          descs[k.value] = _const_str(v) or ""
  for node in ast.walk(tree):
    if not isinstance(node, ast.Dict):
      continue
    for k, v in zip(node.keys, node.values):
      if not (isinstance(k, ast.Constant) and isinstance(k.value, str) and isinstance(v, ast.Tuple) and len(v.elts) >= 2):
        continue
      lam = v.elts[0]
      if not isinstance(lam, ast.Lambda):
        continue
      title = _const_str(lam.body)
      if title is None:
        continue
      d = v.elts[1]
      desc = descs.get(k.value, "")
      if isinstance(d, ast.Subscript) and isinstance(d.slice, ast.Constant):
        desc = descs.get(d.slice.value, desc)
      out[k.value] = (title, desc)
  return out


def _int(params, key, default=0) -> int:
  try:
    v = params.get(key, return_default=True)
    return default if v is None or v == "" else int(v)
  except (TypeError, ValueError):
    return default


def _select_value(params, key) -> int:
  if key == "Personality":
    p = _int(params, "LongitudinalPersonality", 1)
    return 0 if (params.get_bool("XtraFollow") and p == 0) else p + 1
  if key == "RgOffset":
    try:
      cm = int(round(float(params.get("RgOffset", return_default=True) or 0.6) * 100))
    except (TypeError, ValueError):
      cm = 60
    return min(range(8), key=lambda i: abs(30 + 10 * i - cm))
  return _int(params, key)


def list_settings(params, toggles: dict | None = None) -> list:
  toggles = parse_toggles() if toggles is None else toggles
  placed: set = set()
  groups = []
  for name, keys in GROUPS + [("Övrigt", [k for k in toggles if k not in {x for _, ks in GROUPS for x in ks}])]:
    items = []
    for k in keys:
      if k in HIDDEN or k in placed:
        continue
      if k in SELECTS:
        title, desc, opts = SELECTS[k]
        items.append({"key": k, "type": "select", "title": title, "desc": desc, "options": opts,
                      "value": _select_value(params, k)})
      elif k in toggles:
        try:
          val = bool(params.get_bool(k))
        except Exception:
          continue
        items.append({"key": k, "type": "bool", "title": toggles[k][0], "desc": toggles[k][1], "value": val})
      else:
        continue
      placed.add(k)
    if items:
      groups.append({"name": name, "items": items})
  return groups


def set_setting(params, key: str, value, toggles: dict | None = None) -> None:
  """Write one setting the way the settings screen does. Raises ValueError on anything not offered."""
  toggles = parse_toggles() if toggles is None else toggles
  if key in HIDDEN:
    raise ValueError("not settable")
  if key in SELECTS:
    i = int(value)
    n = len(SELECTS[key][2])
    if not 0 <= i < n:
      raise ValueError("out of range")
    if key == "Personality":
      params.put_bool("XtraFollow", i == 0)
      params.put("LongitudinalPersonality", max(i - 1, 0))
    elif key == "CESMode":
      params.put("CESMode", i)
      params.put_bool("ConditionalExperimentalSwitching", i > 0)
    elif key == "RgOffset":
      params.put("RgOffset", round(0.3 + 0.1 * i, 2))
    else:
      params.put(key, i)
    return
  if key in toggles:
    params.put_bool(key, bool(value))
    return
  raise ValueError("unknown setting")
