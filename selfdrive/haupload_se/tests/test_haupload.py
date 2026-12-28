import os
import time
import types

from openpilot.selfdrive.haupload_se import hauploadd as hu


def _seg(root, name, files, age=1000):
  d = root / name
  d.mkdir()
  for f, n in files.items():
    p = d / f
    p.write_bytes(b"x" * n)
    t = time.time() - age
    os.utime(p, (t, t))


def test_network_gate():
  # any network (default): Wi-Fi, metered, hotspot all fine; no link / no IP never
  assert hu.network_ok(hu.WIFI, True, "172.20.10.3")
  assert hu.network_ok(hu.WIFI, False, "192.168.0.162")
  assert not hu.network_ok(hu.NONE, False, "192.168.0.162")
  assert not hu.network_ok(hu.WIFI, False, None)
  # strict: unmetered Wi-Fi only, never the iPhone hotspot
  assert hu.network_ok(hu.WIFI, False, "192.168.0.162", False)
  assert not hu.network_ok(hu.WIFI, True, "192.168.0.162", False)
  assert not hu.network_ok(hu.WIFI, False, "172.20.10.3", False)
  assert not hu.network_ok(hu.WIFI + 1, False, "192.168.0.162", False)


def test_any_network_param_missing_defaults_on():
  class P:
    def get_bool(self, k):
      raise KeyError(k)
  assert hu.any_network(P())
  assert hu.net_name(hu.WIFI, "172.20.10.3") == "hotspot"
  assert hu.net_name(hu.WIFI, "192.168.0.162") == "wifi"
  assert hu.net_name(types.SimpleNamespace(raw=int(hu.WIFI)), "192.168.0.162") == "wifi"      # as in deviceState


def test_candidates_order_settle_lock_done(tmp_path):
  _seg(tmp_path, "00000001--aaaa--0", {"qlog.zst": 10, "rlog.zst": 100, "qcamera.ts": 50})
  _seg(tmp_path, "00000001--aaaa--1", {"qlog.zst": 11, "rlog.zst": 101})
  _seg(tmp_path, "00000002--bbbb--0", {"qlog.zst": 5}, age=10)            # still settling
  _seg(tmp_path, "00000003--cccc--0", {"qlog.zst": 5, "rlog.zst.lock": 0})  # being written
  _seg(tmp_path, "boot", {"qlog.zst": 5})                                  # not a segment
  _seg(tmp_path, "00000000--zzzz--0", {"qlog.zst": 0, "rlog.zst": 0})      # empty: aborted segment
  done = {"00000001--aaaa--0/qlog.zst": 10, "00000001--aaaa--1/rlog.zst": 999}  # wrong size -> redo
  c = [r for r, _, _ in hu.candidates(str(tmp_path), ["qlog.zst", "rlog.zst"], done)]
  assert c == ["00000001--aaaa--1/qlog.zst", "00000001--aaaa--1/rlog.zst", "00000001--aaaa--0/rlog.zst"]
  c2 = [r for r, _, _ in hu.candidates(str(tmp_path), ["qlog.zst", "rlog.zst", "qcamera.ts"], done)]
  assert c2[-1] == "00000001--aaaa--0/qcamera.ts"


def test_segment_key_sorts_numerically():
  names = ["00000001--a--10", "00000001--a--9", "00000002--b--0"]
  assert sorted(names, key=hu.segment_key, reverse=True) == ["00000002--b--0", "00000001--a--10", "00000001--a--9"]


def test_upload_sends_bytes_with_length(tmp_path, monkeypatch):
  monkeypatch.setattr(hu, "STATE_FILE", str(tmp_path / "state.json"))
  sent = {}

  class R:
    status_code = 200
    text = ""

  class S:
    def put(self, url, params, data, headers, timeout):
      sent.update(data=data, headers=headers, params=params)
      return R()

  for size in (0, 5):
    p = tmp_path / f"f{size}"
    p.write_bytes(b"y" * size)
    u = hu.Uploader(params=object(), session=S())
    u.base = "http://ha"
    u.upload({"webhook_id": "w"}, f"00000001--a--{size}/qlog.zst", str(p), size)
    assert isinstance(sent["data"], bytes) and len(sent["data"]) == size
    assert "Content-Length" not in sent["headers"] and sent["headers"]["X-Size"] == str(size)
    assert u.done[f"00000001--a--{size}/qlog.zst"] == size


def test_sweden_border():
  from openpilot.selfdrive.haupload_se.sweden import in_sweden
  for lat, lon in [(59.33, 18.07), (55.6, 13.0), (67.86, 20.23), (57.64, 18.3), (56.05, 12.69), (55.43, 13.82)]:
    assert in_sweden(lat, lon)
  for lat, lon in [(59.91, 10.75), (55.68, 12.57), (65.85, 24.18), (60.1, 19.94), (51.3, 9.5), (59.12, 11.39)]:
    assert not in_sweden(lat, lon)


class _Resp:
  def __init__(self, code=200, js=None):
    self.status_code, self._js, self.text = code, js or {}, ""

  def json(self):
    return self._js


class _Net:
  """Records every address asked."""
  def __init__(self, answers):
    self.answers, self.urls = answers, []

  def get(self, url, timeout=None):
    self.urls.append(url)
    for part, r in self.answers.items():
      if part in url:
        return r
    raise hu.requests.ConnectionError(f"HTTPConnectionPool: Max retries exceeded with url: {url}")


CFG = {"webhook_id": "hemligt123", "urls": ["http://192.168.0.199:8123", "https://ha.example"]}


def _up(tmp_path, monkeypatch, net):
  monkeypatch.setattr(hu, "STATE_FILE", str(tmp_path / "state.json"))
  monkeypatch.setattr(hu, "HOME_FILE", str(tmp_path / "home_net.json"))
  return hu.Uploader(params=object(), session=net)


def test_webhook_id_only_goes_to_the_home_address_at_home(tmp_path, monkeypatch):
  ha = {"192.168.0.199:8123/manifest.json": _Resp(js={"name": "Home Assistant"}),
        "/api/webhook/": _Resp(js={"files": {}})}
  net = _Net(ha)
  assert _up(tmp_path, monkeypatch, net).pick_base(CFG, "hemma") == CFG["urls"][0]       # learns home
  assert hu.load_json(hu.HOME_FILE, {}) == {"net": "hemma"}
  net = _Net(ha)
  assert _up(tmp_path, monkeypatch, net).pick_base(CFG, "hotell") == CFG["urls"][1]
  assert not [u for u in net.urls if "192.168" in u]
  net = _Net(ha)
  assert _up(tmp_path, monkeypatch, net).pick_base(CFG, "hemma") == CFG["urls"][0]


def test_unknown_box_at_the_home_address_never_sees_the_id(tmp_path, monkeypatch):
  net = _Net({"manifest.json": _Resp(js={"name": "Router"}), "ha.example": _Resp(js={"files": {}})})
  assert _up(tmp_path, monkeypatch, net).pick_base(CFG, "hotell") == CFG["urls"][1]
  assert not [u for u in net.urls if "192.168" in u and "hemligt123" in u]
  assert hu.load_json(hu.HOME_FILE, {}) == {}


def test_errors_never_carry_the_webhook_id():
  e = hu.requests.ConnectionError("Max retries exceeded with url: /api/webhook/hemligt123?path=x")
  assert hu.safe_error(e, CFG) == "ConnectionError"
  assert "hemligt123" not in hu.safe_error(RuntimeError("HTTP 500 hemligt123"), CFG)
  assert hu.safe_error(RuntimeError("HTTP 500 full"), CFG) == "HTTP 500 full"


def test_failed_files_rest_and_come_back(tmp_path, monkeypatch):
  up = _up(tmp_path, monkeypatch, _Net({}))
  up.failures["a"] = (hu.MAX_FAILS - 1, 100.0)
  assert not up.waiting("a", 101.0)
  up.failures["a"] = (hu.MAX_FAILS, 100.0)
  assert up.waiting("a", 101.0)
  assert not up.waiting("a", 101.0 + hu.RETRY_FAILED_S)


# countryage-se: the phone hotspot counts as "at home" only on a position or a fresh note
def test_hotspot_abroad_does_not_trust_an_old_note(tmp_path, monkeypatch):
  import json
  from openpilot.system.loggerd import uploader
  f = tmp_path / "country.json"
  monkeypatch.setattr(uploader, "HA_COUNTRY_FILE", str(f))
  monkeypatch.setattr(uploader, "_get_local_ip", lambda: "172.20.10.4")
  off = types.SimpleNamespace(get_bool=lambda k: False)
  pos = {"p": None}
  monkeypatch.setattr(hu, "last_position", lambda: pos["p"])
  assert uploader.hotspot_abroad(off) is True                      # nothing known
  f.write_text(json.dumps({"sweden": True, "seen": time.time() - 600}))
  assert uploader.hotspot_abroad(off) is False
  f.write_text(json.dumps({"sweden": True, "seen": time.time() - 3 * 86400}))
  assert uploader.hotspot_abroad(off) is True                      # three days old: we may be in Germany
  pos["p"] = (59.33, 18.06)                                        # Stockholm
  assert uploader.hotspot_abroad(off) is False
  pos["p"] = (53.55, 9.99)                                         # Hamburg, whatever the note says
  f.write_text(json.dumps({"sweden": True, "seen": time.time()}))
  assert uploader.hotspot_abroad(off) is True
