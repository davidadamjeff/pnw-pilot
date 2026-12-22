"""status-se: what the phone status page shows. Reads params, mem params and small state files only;
every section is guarded so one broken source never blanks the page."""
import json
import os
import shutil
import time

from openpilot.common.params import Params


def _mem():
  try:
    return Params("/dev/shm/params")
  except Exception:
    return None


def _get(store, key):
  try:
    v = store.get(key)
  except Exception:
    return None
  if isinstance(v, bytes):
    v = v.decode(errors="replace")
  if isinstance(v, str):
    try:
      return json.loads(v)
    except ValueError:
      return v
  return v


def _file(path):
  try:
    with open(path) as f:
      return json.load(f)
  except (OSError, ValueError):
    return None


def _ago(t):
  if not t:
    return None
  return int(max(0, time.time() - float(t)))


def position(p, mem):
  pos = None
  for store in (mem, p):
    if store is None:
      continue
    v = _get(store, "LastGPSPosition")
    if isinstance(v, dict) and "latitude" in v:
      pos = v
      break
  out = {"has_fix": pos is not None}
  if pos is None:
    c = _file("/data/pnw/haupload/country.json")   # last known country (the uploader keeps it across reboots)
    if isinstance(c, dict) and c.get("sweden") is not None:
      out["last_sweden"] = bool(c["sweden"])
      out["last_region"] = c.get("region")
      out["last_ago_s"] = _ago(c.get("seen") or c.get("t"))
    return out
  lat, lon = float(pos["latitude"]), float(pos["longitude"])
  out.update(lat=round(lat, 5), lon=round(lon, 5), speed_kmh=round(float(pos.get("speed") or 0) * 3.6),
             bearing=round(float(pos.get("bearing") or 0)))
  try:
    from openpilot.selfdrive.haupload_se.sweden import in_sweden
    out["sweden"] = in_sweden(lat, lon)
  except Exception:
    pass
  try:
    from openpilot.system.mapd import coverage
    code = coverage.region_for_gps(lat, lon)
    out["region"] = coverage.region_full_name(code) or code
  except Exception:
    pass
  return out


def waze():
  out = {}
  try:
    from openpilot.system.location_services import police_budget
    used, cap = police_budget.usage_summary()
    out.update(used=used, cap=cap)
  except Exception:
    pass
  st = _file("/data/pnw/location/police_status.json") or {}
  out["state"] = st.get("reason") or st.get("state")
  lp = st.get("last_poll") or {}
  if lp:
    out["last_poll_ago_s"] = _ago(lp.get("t"))
    out["last_poll"] = {k: lp[k] for k in ("result", "police", "other") if k in lp}
  return out


def happening(mem):
  ls = _get(mem, "LocationServices") if mem is not None else None
  if not isinstance(ls, dict):
    return {}
  out = {}
  for k in ("police", "waze", "camera", "ev", "rest"):
    v = ls.get(k)
    if isinstance(v, dict) and v.get("state") not in (None, "nodata", "off"):
      out[k] = {kk: vv for kk, vv in v.items() if isinstance(vv, (int, float, str)) and kk not in ("id",)}
  return out


def mapinfo(mem):
  if mem is None:
    return {}
  out = {"download": _get(mem, "MapDownloadStatus")}
  ts = _get(mem, "MapHighwayClassTs")
  try:
    fresh = time.monotonic() - float(ts) < 10.0
  except (TypeError, ValueError):
    fresh = False
  if fresh:
    out.update(road=_get(mem, "MapHighwayClass"), lanes=_get(mem, "MapLanes"), oneway=_get(mem, "MapOneWay"))
    try:
      sl = float(_get(mem, "MapSpeedLimit") or 0)
      out["limit_kmh"] = round(sl * 3.6) if sl > 0 else None
    except (TypeError, ValueError):
      pass
  vt = _get(mem, "VTSCStatus")
  if isinstance(vt, dict):
    out["vtsc"] = {k: v for k, v in vt.items() if isinstance(v, (int, float, str, bool))}
  return out


def upload():
  st = _file("/data/pnw/haupload/status.json") or {}
  out = {k: st[k] for k in ("state", "pending_files", "uploaded_session", "network", "error") if k in st}
  out["ago_s"] = _ago(st.get("t"))
  c = _file("/data/pnw/haupload/country.json")
  if c:
    out["country_sweden"] = c.get("sweden")
  return out


def software(p):
  out = {}
  for k, name in (("UpdaterCurrentDescription", "current"), ("UpdaterNewDescription", "new"),
                  ("UpdaterState", "updater"), ("UpdateAvailable", "update_ready")):
    v = _get(p, k)
    if v not in (None, ""):
      out[name] = v
  return out


def device(p, mem):
  out = {}
  try:
    out["onroad"] = bool(p.get_bool("IsOnroad"))
  except Exception:
    pass
  try:
    with open("/proc/uptime") as f:
      out["uptime_min"] = int(float(f.read().split()[0]) // 60)
  except (OSError, ValueError):
    pass
  try:
    du = shutil.disk_usage("/data")
    out["disk_free_gb"] = round(du.free / 1e9, 1)
  except OSError:
    pass
  try:
    with open("/sys/class/thermal/thermal_zone0/temp") as f:
      out["temp_c"] = round(int(f.read().strip()) / 1000)
  except (OSError, ValueError):
    pass
  if mem is not None:
    us = _get(mem, "UltrasonicSides")
    if isinstance(us, dict):
      out["ultrasonic"] = {k: v for k, v in us.items() if isinstance(v, (int, float)) and k in ("lf", "lr", "rf", "rr")}
    rg = _get(mem, "RgState")
    if isinstance(rg, dict):
      out["rettungsgasse"] = rg.get("st")
  return out


def collect() -> dict:
  p = Params()
  mem = _mem()
  out = {"t": time.time()}
  for name, fn in (("position", lambda: position(p, mem)), ("waze", waze), ("ahead", lambda: happening(mem)),
                   ("map", lambda: mapinfo(mem)), ("upload", upload), ("software", lambda: software(p)),
                   ("device", lambda: device(p, mem))):
    try:
      out[name] = fn()
    except Exception as e:
      out[name] = {"error": type(e).__name__}
  try:
    out["nav"] = (_get(mem, "NavStateSE") or {}).get("state") if mem is not None else None
  except Exception:
    pass
  return out
