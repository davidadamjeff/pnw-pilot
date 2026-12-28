#!/usr/bin/env python3
# ruff: noqa: E501  (the embedded HTML/JS page)
"""navse: phone page for choosing a destination. http://<hostname>.local/<key>  (port 80 is redirected to 8088
by launch_chffrplus.sh; http://<ip>:8088/?k=<key> always works too)

Stdlib only. The token (store.web_token, shown in Settings -> Toggles -> Navigation) is required on
every request (query ?k= once, then a cookie), so other people on the same Wi-Fi/hotspot cannot set a
destination. Mapbox is only called from here (search + route choices) and from navd (the route itself)."""
import hmac
import json
import threading
import time
import urllib.parse
import uuid
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.navse import hostname, mapbox, store, settings_web, status_web
from openpilot.selfdrive.navse.route import Route

PORT = 8088
CHOICES_TTL_S = 15 * 60
GUESS_MAX = 10                      # keyguess-se: this many different wrong keys from one address ...
GUESS_BLOCK_S = 600.0               # ... and it is shut out for this long
OPEN_PATHS = ("", "favicon.ico", "robots.txt", "status", "settings")   # not a guess at the key
_choices = {}                       # id -> (t, origin, response) for the route alternatives shown on the page
_lock = threading.Lock()


class GuessGuard:
  """keyguess-se: the key may be short (the owner chose it), so nobody gets to try many. Different wrong keys are
  counted, not requests: a phone with an old cookie asks every few seconds with the same one."""
  def __init__(self) -> None:
    self._bad: dict = {}            # address -> (set of wrong keys, time of the last new one)
    self._lock = threading.Lock()

  def blocked(self, ip, now) -> bool:
    with self._lock:
      keys, t = self._bad.get(ip, ((), 0.0))
      if keys and now - t > GUESS_BLOCK_S:
        del self._bad[ip]
        return False
      return len(keys) >= GUESS_MAX

  def wrong(self, ip, key, now) -> None:
    with self._lock:
      if len(self._bad) > 1000:     # bounded memory
        self._bad = {k: v for k, v in self._bad.items() if now - v[1] <= GUESS_BLOCK_S}
      keys, t = self._bad.get(ip, (set(), now))
      if key not in keys and len(keys) < GUESS_MAX:
        keys.add(key)
        t = now
      self._bad[ip] = (keys, t)


_guard = GuessGuard()


def _same(a, b) -> bool:
  return hmac.compare_digest(a.encode("utf-8", "replace"), b.encode("utf-8", "replace"))


def _mem_get(key):
  try:
    v = Params("/dev/shm/params").get(key, return_default=True)
    if isinstance(v, (bytes, str)):
      v = json.loads(v)
    return v
  except Exception:
    return None


def _position():
  g = _mem_get("LastGPSPosition")
  if isinstance(g, dict) and time.monotonic() - float(g.get("ts") or 0) < 10:
    return float(g["latitude"]), float(g["longitude"]), g.get("bearing"), True
  p = store.read_json(store.POS_FILE)
  if isinstance(p, dict) and "lat" in p:
    return float(p["lat"]), float(p["lon"]), None, False
  home = next((f for f in store.places()["favorites"] if f.get("slot") == "home"), None)
  if home is not None:                       # never driven yet: plan from the saved Home
    return float(home["lat"]), float(home["lon"]), None, False
  return None


def _route_choices(dest):
  key = store.mapbox_key()
  pos = _position()
  if not key:
    raise mapbox.MapboxError("no Mapbox key")
  if pos is None:
    raise mapbox.MapboxError("no position yet")
  data = mapbox.directions(key, pos[:2], dest, bearing=pos[2] if pos[3] else None, alternatives=True)
  cid = uuid.uuid4().hex[:12]
  with _lock:
    now = time.time()  # noqa: TID251 -- wall clock on purpose (ETA / destination age)
    for k in [k for k, v in _choices.items() if now - v[0] > CHOICES_TTL_S]:
      _choices.pop(k, None)
    _choices[cid] = (now, pos[:2], data)
  out = []
  for i in range(len(data["routes"])):
    r = Route(data, i)
    out.append({"idx": i, "km": round(r.length / 1000, 1), "min": round(r.duration / 60),
                "typical_min": round(r.duration_typical / 60), "via": r.summary})
  return {"id": cid, "routes": out, "live_gps": pos[3]}


class Handler(BaseHTTPRequestHandler):
  server_version = "navse"

  def log_message(self, fmt, *args):
    pass

  # ---- helpers ---------------------------------------------------------------------------------
  def _authed(self):
    """(allowed, the key was in the address: remember it). The key may be ?k=, the cookie or the whole path."""
    ip, now = self.client_address[0], time.monotonic()
    if _guard.blocked(ip, now):
      return False, False
    tok = store.web_token()
    url = urllib.parse.urlparse(self.path)
    tried = []
    k = urllib.parse.parse_qs(url.query).get("k", [""])[0]
    if k:
      tried.append((k, True))
    for part in (self.headers.get("Cookie") or "").split(";"):
      name, _, v = part.strip().partition("=")
      if name == "navk" and v:
        tried.append((v, False))
    seg = url.path.strip("/")
    if seg not in OPEN_PATHS and not seg.startswith(("api/", "apple-touch-icon")):
      tried.append((seg, True))
    for key, in_address in tried:
      if _same(key, tok):
        return True, in_address
    for key, _ in tried:
      _guard.wrong(ip, key, now)
    return False, False

  def _send(self, code, body, ctype="application/json", cookie=False):
    data = body if isinstance(body, bytes) else (json.dumps(body) if ctype == "application/json" else body).encode()
    self.send_response(code)
    self.send_header("Content-Type", ctype + "; charset=utf-8")
    self.send_header("Content-Length", str(len(data)))
    self.send_header("Cache-Control", "no-store")
    if cookie:
      self.send_header("Set-Cookie", f"navk={store.web_token()}; Max-Age=31536000; Path=/; SameSite=Strict; HttpOnly")
    self.end_headers()
    self.wfile.write(data)

  def _body(self):
    n = min(int(self.headers.get("Content-Length") or 0), 65536)
    try:
      return json.loads(self.rfile.read(n) or b"{}")
    except ValueError:
      return {}

  # ---- routes ----------------------------------------------------------------------------------
  def do_GET(self):
    ok, set_cookie = self._authed()
    url = urllib.parse.urlparse(self.path)
    if ok and _same(url.path.strip("/"), store.web_token()):   # http://<name>.local/<key> -> remember it, then the page
      self.send_response(302)
      self.send_header("Location", "/")
      self.send_header("Set-Cookie", f"navk={store.web_token()}; Max-Age=31536000; Path=/; SameSite=Strict; HttpOnly")
      self.send_header("Content-Length", "0")
      self.end_headers()
      return
    if not ok:
      return self._send(403, "<meta name=viewport content='width=device-width'><h2>Skriv adressen med nyckeln, " +
                        "t.ex. http://namn.local/nyckel (se comma: Settings → Toggles → Navigation)</h2>", "text/html")
    if url.path == "/":
      return self._send(200, PAGE, "text/html", cookie=set_cookie)
    if url.path == "/api/state":
      return self._send(200, {"nav": _mem_get("NavStateSE"), "dest": store.read_json(store.DEST_FILE, None) and
                              {k: v for k, v in store.read_json(store.DEST_FILE, {}).items() if k != "route"},
                              "places": store.places(), "has_key": bool(store.mapbox_key()),
                              "enabled": Params().get_bool("NavigationSE"),
                              "hostname": hostname.current(), "hostname_custom": hostname.saved() is not None})
    if url.path == "/status":
      return self._send(200, STATUS_PAGE, "text/html", cookie=set_cookie)
    if url.path == "/api/status":
      return self._send(200, status_web.collect())
    if url.path == "/settings":
      return self._send(200, SETTINGS_PAGE, "text/html", cookie=set_cookie)
    if url.path == "/api/settings":
      return self._send(200, {"groups": settings_web.list_settings(Params())})
    if url.path == "/api/search":
      q = urllib.parse.parse_qs(url.query).get("q", [""])[0].strip()
      if len(q) < 2:
        return self._send(200, {"results": []})
      pos = _position()
      try:
        return self._send(200, {"results": mapbox.search(store.mapbox_key(), q, near=pos[:2] if pos else None)})
      except mapbox.MapboxError as e:
        return self._send(502, {"error": str(e)})
    return self._send(404, {"error": "not found"})

  def do_POST(self):
    ok, _ = self._authed()
    if not ok:
      return self._send(403, {"error": "token"})
    path = urllib.parse.urlparse(self.path).path
    b = self._body()
    try:
      if path == "/api/routes":
        return self._send(200, _route_choices((float(b["lat"]), float(b["lon"]))))
      if path == "/api/go":
        place = store.clean_place(b)
        route, frm = None, None
        cid, idx = b.get("choice"), b.get("idx")
        with _lock:
          ch = _choices.get(cid) if cid else None
        if ch is not None and idx is not None and 0 <= int(idx) < len(ch[2]["routes"]):
          route, frm = mapbox.only_route(ch[2], int(idx)), ch[1]
        store.set_destination(place, route, frm)
        cloudlog.event("navse_web_go", name=place.get("name"), prechosen=route is not None)
        return self._send(200, {"ok": True})
      if path == "/api/cancel":
        store.clear_destination()
        return self._send(200, {"ok": True})
      if path == "/api/fav":
        return self._send(200, {"places": store.save_favorite(b, b.get("slot"))})
      if path == "/api/hostname":
        name = hostname.reset() if b.get("reset") else hostname.set_name(b.get("name"))
        cloudlog.event("navse_hostname", name=name, reset=bool(b.get("reset")))
        return self._send(200, {"hostname": name, "url": f"http://{name}.local/{store.web_token()}"})
      if path == "/api/waze_now":
        import os as _os
        _os.makedirs("/data/pnw/location", exist_ok=True)
        with open("/data/pnw/location/police_force", "w") as f:
          f.write("1")
        cloudlog.event("websettings_waze_now")
        return self._send(200, {"ok": True})
      if path == "/api/settings":
        settings_web.set_setting(Params(), str(b.get("key", "")), b.get("value"))
        cloudlog.event("websettings_set", key=b.get("key"), value=b.get("value"))
        return self._send(200, {"groups": settings_web.list_settings(Params())})
      if path == "/api/fav/delete":
        return self._send(200, {"places": store.delete_favorite(int(b.get("index", -1)))})
    except mapbox.MapboxError as e:
      return self._send(502, {"error": str(e)})
    except (RuntimeError, ValueError) as e:
      if path == "/api/hostname":
        return self._send(400, {"error": str(e)})
      return self._send(400, {"error": type(e).__name__})
    except (KeyError, TypeError) as e:
      return self._send(400, {"error": type(e).__name__})
    return self._send(404, {"error": "not found"})


PAGE = r"""<!doctype html><html lang="sv"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover">
<meta name="apple-mobile-web-app-capable" content="yes"><meta name="theme-color" content="#111">
<title>comma nav</title><style>
:root{--bg:#111;--card:#1d1f22;--fg:#eee;--dim:#9aa;--acc:#3ba55d;--warn:#e0a030;--bad:#e05050;--sel:#24402e}
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
body{margin:0;background:var(--bg);color:var(--fg);font:16px -apple-system,system-ui,sans-serif;padding:12px 14px 90px}
h1{font-size:20px;margin:4px 0 12px}h2{font-size:14px;color:var(--dim);text-transform:uppercase;letter-spacing:.06em;margin:18px 0 6px}
.card{background:var(--card);border-radius:12px;padding:12px;margin:8px 0;transition:box-shadow .3s,background .3s}
.card.flash{animation:flash 1.6s ease-out}@keyframes flash{0%{box-shadow:0 0 0 3px var(--acc);background:#20352a}100%{box-shadow:0 0 0 0 transparent}}
input{width:100%;font-size:18px;padding:12px;border-radius:10px;border:1px solid #333;background:#000;color:var(--fg)}
input:focus{outline:2px solid var(--acc)}
button{font-size:16px;padding:10px 14px;border-radius:10px;border:0;background:#2c3035;color:var(--fg);margin:4px 6px 0 0;
 transition:transform .08s,filter .15s,opacity .2s}
button:active{transform:scale(.94);filter:brightness(1.35)}button[disabled]{opacity:.65}
button.go{background:var(--acc);color:#000;font-weight:600}button.bad{background:var(--bad);color:#000}
button.done{background:#1f5f35;color:#fff}
.row{display:flex;justify-content:space-between;align-items:center;gap:8px}.sub{color:var(--dim);font-size:14px}
.item{padding:10px 8px;border-bottom:1px solid #2a2a2a;border-radius:8px;cursor:pointer;transition:background .15s}
.item:last-child{border-bottom:0}.item:active{background:#2a2f33}
.item.sel{background:var(--sel);box-shadow:inset 3px 0 0 var(--acc)}
.big{font-size:22px;font-weight:600}.err{color:var(--bad)}.ok{color:var(--acc)}
.spin{display:inline-block;width:15px;height:15px;border:2px solid currentColor;border-right-color:transparent;border-radius:50%;
 animation:r .7s linear infinite;vertical-align:-2px;margin-right:7px}@keyframes r{to{transform:rotate(360deg)}}
.dot{display:inline-block;width:10px;height:10px;border-radius:50%;margin-right:7px;background:var(--dim)}
.dot.on{background:var(--acc);animation:pulse 1.4s infinite}@keyframes pulse{50%{opacity:.35}}
#toast{position:fixed;left:12px;right:12px;bottom:calc(16px + env(safe-area-inset-bottom));padding:14px 16px;border-radius:12px;
 font-size:17px;font-weight:600;background:var(--acc);color:#000;box-shadow:0 6px 24px #000a;transform:translateY(160%);
 transition:transform .25s ease-out;z-index:9}#toast.show{transform:none}#toast.bad{background:var(--bad)}#toast.info{background:#3a4a5a;color:#fff}
</style></head><body>
<div class="row"><h1>🧭 Navigering</h1><span><a href="/status" style="color:var(--acc);font-size:17px;text-decoration:none;margin-right:14px">📊 Status</a><a href="/settings" style="color:var(--acc);font-size:17px;text-decoration:none">⚙️ Inställningar</a></span></div>
<div id="status" class="card">…</div>
<input id="q" placeholder="Sök adress eller plats" autocomplete="off" enterkeyhint="search">
<div id="results"></div><div id="choice"></div>
<h2>Favoriter</h2><div id="favs" class="card"></div>
<h2>Senaste</h2><div id="recents" class="card"></div>
<h2>Enhet</h2><div id="dev" class="card"><div class="sub">Nätverksnamn (adressen till den här sidan)</div>
<div class="row" style="margin-top:6px"><input id="hn" autocapitalize="off" autocorrect="off" spellcheck="false" placeholder="t.ex. almis-comma"
 style="flex:1;font-size:17px"><span class="sub">.local</span></div>
<div id="hnlink" class="sub" style="margin-top:6px"></div>
<button class="go" onclick="saveHost(this)">Spara namn</button><button onclick="resetHost(this)">Återställ</button></div>
<div id="toast"></div>
<script>
const $=s=>document.querySelector(s);let picked=null,places={favorites:[],recents:[]},C=[],lastState=null;
const reg=o=>(C.push(o),C.length-1);
const esc=s=>String(s??"").replace(/[&<>"]/g,c=>({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;"}[c]));
const SPIN='<span class="spin"></span>';
async function api(p,b){const r=await fetch(p,b?{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify(b)}:{});
 const j=await r.json().catch(()=>({error:"HTTP "+r.status}));if(!r.ok)throw new Error(j.error||r.status);return j}
let tt=null;function toast(msg,kind){const t=$("#toast");t.className=kind||"";t.textContent=msg;
 requestAnimationFrame(()=>t.classList.add("show"));clearTimeout(tt);tt=setTimeout(()=>t.classList.remove("show"),2600);
 if(navigator.vibrate)navigator.vibrate(kind==="bad"?[60,40,60]:30)}
function busy(btn,text){if(!btn)return()=>{};const old=btn.innerHTML;btn.disabled=true;btn.innerHTML=SPIN+text;
 return(ok,doneText)=>{if(ok&&doneText){btn.classList.add("done");btn.innerHTML="✓ "+doneText}else{btn.disabled=false;btn.innerHTML=old}}}
function mark(el){if(!el)return;document.querySelectorAll(".item.sel").forEach(x=>x.classList.remove("sel"));el.classList.add("sel")}
function flash(sel){const e=$(sel);e.classList.remove("flash");void e.offsetWidth;e.classList.add("flash")}
function fmtDist(m){return m>=1000?(m/1000).toFixed(m>=10000?0:1)+" km":Math.round(m/10)*10+" m"}
function fmtTime(s){s=Math.round(s/60);return s>=60?Math.floor(s/60)+" h "+(s%60)+" min":s+" min"}
const ST={active:"Navigerar",routing:"Hämtar rutt…",rerouting:"Räknar om…",waiting_gps:"Väntar på GPS (starta bilen)",
 arrived:"Framme!",error:"Fel",off:"Avstängd",idle:""};
async function refresh(){try{const j=await api("/api/state");places=j.places;drawPlaces();showHost(j);
 const n=j.nav||{},d=j.dest;let h="";
 if(!j.has_key)h+='<div class="err">Ingen Mapbox-nyckel på enheten.</div>';
 if(!j.enabled)h+='<div class="err">Navigation är avstängd i Settings → Toggles.</div>';
 if(!d){h+='<div class="sub">Ingen destination. Sök nedan eller välj en favorit.</div>'}else{
  const live=n.state==="active",work=["routing","rerouting","waiting_gps"].includes(n.state);
  h+=`<div class="big">${esc(d.name||d.address)}</div><div class="sub">${esc(d.address||"")}</div>`;
  h+=`<div class="${n.state==="error"?"err":"ok"}" style="margin-top:6px">${work?SPIN:`<span class="dot ${live?"on":""}"></span>`}${esc(ST[n.state]??n.state??"")} ${esc(n.err||"")}</div>`;
  if(n.dist_remaining!=null)h+=`<div>${fmtDist(n.dist_remaining)} · ${fmtTime(n.time_remaining)} · framme ${new Date(n.eta*1000).toLocaleTimeString("sv",{hour:"2-digit",minute:"2-digit"})}</div>`;
  const m=(n.maneuvers||[])[0];if(m)h+=`<div class="sub">Nästa: ${esc(m.instruction||m.text)} om ${fmtDist(m.dist_m)}</div>`;
  h+='<button class="bad" onclick="cancelNav(this)">Avbryt</button>'}
 if(n.state!==lastState){if(lastState&&n.state==="active")toast("🧭 Rutten är klar");if(n.state==="arrived")toast("🏁 Framme!");lastState=n.state}
 $("#status").innerHTML=h}catch(e){$("#status").innerHTML='<span class="err">Ingen kontakt med comma: '+esc(e.message)+'</span>'}}
function placeRow(p,i,kind){const lbl=p.slot==="home"?"🏠 Hem":p.slot==="work"?"💼 Jobb":"★ "+esc(p.name||p.address);
 return `<div class="item row"><div onclick="choose(C[${reg(p)}],this.parentNode)" style="flex:1"><div>${kind==="fav"?lbl:esc(p.name||p.address)}</div><div class="sub">${esc(p.address)}</div></div>`+
 (kind==="fav"?`<button onclick="delFav(${i},this)" aria-label="Ta bort">✕</button>`:"")+`</div>`}
function drawPlaces(){const f=places.favorites.map((p,i)=>placeRow(p,i,"fav")).join("")||'<div class="sub">Välj en plats och tryck ★ för att spara.</div>';
 const r=places.recents.map((p,i)=>placeRow(p,i,"rec")).join("")||'<div class="sub">–</div>';
 if($("#favs").dataset.h!==f){$("#favs").innerHTML=f;$("#favs").dataset.h=f}
 if($("#recents").dataset.h!==r){$("#recents").innerHTML=r;$("#recents").dataset.h=r}}
let t=null,seq=0;$("#q").addEventListener("input",e=>{clearTimeout(t);const q=e.target.value;
 if(q.trim().length>=2)$("#results").innerHTML='<div class="card sub">'+SPIN+'Söker…</div>';t=setTimeout(()=>search(q),350)});
$("#q").addEventListener("keydown",e=>{if(e.key==="Enter"){clearTimeout(t);search(e.target.value);e.target.blur()}});
async function search(q){const my=++seq;if(q.trim().length<2){$("#results").innerHTML="";return}
 try{const j=await api("/api/search?q="+encodeURIComponent(q));if(my!==seq)return;
  $("#results").innerHTML='<div class="card">'+(j.results.map(r=>`<div class="item" onclick="choose(C[${reg(r)}],this)"><div>${esc(r.name)}</div><div class="sub">${esc(r.address)}</div></div>`).join("")||'<div class="sub">Inga träffar</div>')+'</div>'}
 catch(e){$("#results").innerHTML='<div class="card err">Sökningen misslyckades: '+esc(e.message)+'</div>'}}
async function choose(p,el){picked=p;mark(el);
 let h=`<div class="card" id="ch"><div class="big">${esc(p.name||p.address)}</div><div class="sub">${esc(p.address||"")}</div>`;
 $("#choice").innerHTML=h+`<div class="sub" style="margin-top:8px">${SPIN}Hämtar rutter med trafik…</div></div>`;
 $("#ch").scrollIntoView({behavior:"smooth",block:"start"});
 try{const j=await api("/api/routes",{lat:p.lat,lon:p.lon});if(picked!==p)return;
  h+='<div class="sub" style="margin-top:8px">Välj rutt:</div>';
  j.routes.forEach((r,k)=>{const late=r.min-r.typical_min;h+=`<div class="item row"><div><b>${fmtTime(r.min*60)}</b> · ${r.km} km`+
   (k===0?' <span class="ok">snabbast</span>':"")+(late>=3?` <span style="color:var(--warn)">+${late} min kö</span>`:"")+
   `<div class="sub">via ${esc(r.via)}</div></div><button class="go" onclick="go(C[${reg(p)}],'${esc(j.id)}',${Number(r.idx)},this)">Kör</button></div>`});
  if(!j.live_gps)h+='<div class="sub">Startpunkt = senaste kända position eller Hem (bilen är avstängd).</div>'}
 catch(e){if(picked!==p)return;h+=`<div class="err" style="margin-top:8px">Kunde inte hämta rutter: ${esc(e.message)}</div><button class="go" onclick="go(C[${reg(p)}],null,null,this)">Kör ändå</button>`}
 h+=`<div style="margin-top:6px"><button onclick="fav('home',this)">🏠 Spara som Hem</button><button onclick="fav('work',this)">💼 Jobb</button><button onclick="fav('fav',this)">★ Favorit</button><button onclick="closeChoice()">Stäng</button></div></div>`;
 $("#choice").innerHTML=h}
function closeChoice(){picked=null;$("#choice").innerHTML="";document.querySelectorAll(".item.sel").forEach(x=>x.classList.remove("sel"))}
async function go(p,cid,idx,btn){const done=busy(btn,"Startar…");
 try{await api("/api/go",{...p,choice:cid,idx});done(true,"Startad");toast("✅ Navigering startad: "+(p.name||p.address));
  setTimeout(()=>{closeChoice();$("#results").innerHTML="";$("#q").value="";window.scrollTo({top:0,behavior:"smooth"});flash("#status")},700);refresh()}
 catch(e){done(false);toast("Kunde inte starta: "+e.message,"bad")}}
async function cancelNav(btn){if(!confirm("Avbryta navigeringen?"))return;const done=busy(btn,"Avbryter…");
 try{await api("/api/cancel",{});toast("Navigering avbruten","info");refresh()}catch(e){done(false);toast(e.message,"bad")}}
async function fav(slot,btn){const done=busy(btn,"Sparar…");
 try{const j=await api("/api/fav",{...picked,slot});places=j.places;drawPlaces();
  done(true,{home:"Hem sparat",work:"Jobb sparat",fav:"Sparad"}[slot]);toast({home:"🏠 Sparad som Hem",work:"💼 Sparad som Jobb",fav:"★ Sparad som favorit"}[slot]);flash("#favs")}
 catch(e){done(false);toast(e.message,"bad")}}
async function delFav(i,btn){if(!confirm("Ta bort favoriten?"))return;const done=busy(btn,"");
 try{const j=await api("/api/fav/delete",{index:i});places=j.places;drawPlaces();toast("Favorit borttagen","info")}catch(e){done(false);toast(e.message,"bad")}}
let hnEdited=false;$("#hn").addEventListener("input",()=>{hnEdited=true;$("#hn").value=$("#hn").value.toLowerCase().replace(/[^a-z0-9-]/g,"")});
function showHost(j){if(!hnEdited&&document.activeElement!==$("#hn"))$("#hn").value=j.hostname||"";
 $("#hnlink").innerHTML=`Nu: <b>${esc(j.hostname)}.local</b>`+(j.hostname_custom?" (eget namn)":" (standard)")}
async function saveHost(btn){const n=$("#hn").value.trim();if(!/^[a-z0-9]([a-z0-9-]{0,30}[a-z0-9])?$/.test(n)){toast("1–32 tecken: a-z, 0-9, bindestreck","bad");return}
 if(!confirm(`Byta nätverksnamn till ${n}.local? Sidan öppnas på den nya adressen.`))return;const done=busy(btn,"Byter…");
 try{const j=await api("/api/hostname",{name:n});done(true,"Bytt");hnEdited=false;toast("✅ Nytt namn: "+j.hostname+".local");
  $("#hnlink").innerHTML=`Ny adress: <a style="color:var(--acc)" href="${esc(j.url)}">${esc(j.url)}</a><br>Spara den som bokmärke.`;
  setTimeout(()=>{location.href=j.url},3500)}catch(e){done(false);toast(e.message,"bad")}}
async function resetHost(btn){if(!confirm("Återställa till standardnamnet (comma-…)?"))return;const done=busy(btn,"Återställer…");
 try{const j=await api("/api/hostname",{reset:true});done(true,"Återställt");hnEdited=false;toast("Namn: "+j.hostname+".local","info");
  setTimeout(()=>{location.href=j.url},3500)}catch(e){done(false);toast(e.message,"bad")}}
refresh();setInterval(refresh,3000);
</script></body></html>"""


SETTINGS_PAGE = r"""<!doctype html><html lang="sv"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover">
<meta name="apple-mobile-web-app-capable" content="yes"><meta name="theme-color" content="#111">
<title>comma inställningar</title><style>
:root{--bg:#111;--card:#1d1f22;--fg:#eee;--dim:#9aa;--acc:#3ba55d;--bad:#e05050}
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
body{margin:0;background:var(--bg);color:var(--fg);font:16px -apple-system,system-ui,sans-serif;padding:12px 14px 60px}
a{color:var(--acc);text-decoration:none}h1{font-size:20px;margin:4px 0 12px}
details{background:var(--card);border-radius:12px;margin:10px 0;overflow:hidden}
summary{padding:14px;font-size:17px;font-weight:600;cursor:pointer;list-style:none;display:flex;justify-content:space-between}
summary::after{content:"›";transition:transform .2s;color:var(--dim)}details[open] summary::after{transform:rotate(90deg)}
.it{padding:12px 14px;border-top:1px solid #2a2a2a}.row{display:flex;justify-content:space-between;align-items:center;gap:12px}
.t{font-size:16px}.d{color:var(--dim);font-size:13px;margin-top:4px;display:none}.it.open .d{display:block}
.sw{position:relative;width:52px;height:30px;flex:none}.sw input{display:none}
.sw span{position:absolute;inset:0;background:#3a3d42;border-radius:15px;transition:background .2s}
.sw span::after{content:"";position:absolute;left:3px;top:3px;width:24px;height:24px;background:#fff;border-radius:50%;transition:transform .2s}
.sw input:checked+span{background:var(--acc)}.sw input:checked+span::after{transform:translateX(22px)}
.seg{display:flex;flex-wrap:wrap;gap:4px;margin-top:8px}.seg button{flex:1;min-width:44px;padding:9px 4px;border:0;border-radius:8px;
 background:#2c3035;color:var(--fg);font-size:14px}.seg button.on{background:var(--acc);color:#000;font-weight:600}
.od{color:#cfd;font-size:14px;margin-top:6px}
.cnt{color:var(--dim);font-weight:400;font-size:14px;margin-left:auto;margin-right:10px}
#toast{position:fixed;left:12px;right:12px;bottom:16px;padding:12px;border-radius:10px;background:var(--acc);color:#000;font-weight:600;
 transform:translateY(160%);transition:transform .25s}#toast.show{transform:none}#toast.bad{background:var(--bad)}
</style></head><body>
<div class="row"><h1>⚙️ Inställningar</h1><span><a href="/status" style="margin-right:14px">📊 Status</a><a href="/">🧭 Navigering</a></span></div>
<div class="d" style="display:block;margin:-6px 0 8px">Samma som Settings → Toggles på comman. Tryck på en rad för förklaring
 (PÅ = grön). Under varje flerval står vad det valda alternativet gör.
 En del ändringar gäller först efter omstart.</div>
<div id="g">Laddar…</div><div id="toast"></div>
<script>
const $=s=>document.querySelector(s);const esc=s=>String(s??"").replace(/[&<>"]/g,c=>({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;"}[c]));
const open=new Set(JSON.parse(localStorage.getItem("wsopen")||"[]"));let tt;
function toast(m,b){const t=$("#toast");t.textContent=m;t.className=b?"bad":"";requestAnimationFrame(()=>t.classList.add("show"));
 clearTimeout(tt);tt=setTimeout(()=>t.classList.remove("show"),1800)}
function draw(groups){$("#g").innerHTML=groups.map((g,gi)=>{const on=g.items.filter(i=>i.type==="bool"&&i.value).length,nb=g.items.filter(i=>i.type==="bool").length;
 return `<details data-n="${esc(g.name)}" ${open.has(g.name)?"open":""}><summary>${esc(g.name)}<span class="cnt">${nb?on+"/"+nb+" på":""}</span></summary>`+
 g.items.map(i=>`<div class="it" onclick="if(!event.target.closest('label,button'))this.classList.toggle('open')">`+(i.type==="bool"?
  `<div class="row"><div class="t">${esc(i.title)}</div><label class="sw"><input type="checkbox" ${i.value?"checked":""} onchange="set('${i.key}',this.checked,this)"><span></span></label></div>`:
  `<div class="t">${esc(i.title)}</div><div class="seg">${i.options.map((o,k)=>`<button class="${k===i.value?"on":""}" onclick="set('${i.key}',${k},this)">${esc(o)}</button>`).join("")}</div>`+
  (i.opt_desc&&i.opt_desc[i.value]?`<div class="od">→ ${esc(i.opt_desc[i.value])}</div>`:""))+
  (i.desc||(i.opt_desc||[]).length?`<div class="d">${esc(i.desc)}${(i.opt_desc||[]).map((d,k)=>`<br>• <b>${esc(i.options[k])}</b>: ${esc(d)}`).join("")}</div>`:"")+`</div>`).join("")+`</details>`}).join("");
 document.querySelectorAll("details").forEach(d=>d.addEventListener("toggle",()=>{d.open?open.add(d.dataset.n):open.delete(d.dataset.n);
  localStorage.setItem("wsopen",JSON.stringify([...open]))}))}
async function load(){try{const r=await fetch("/api/settings");if(!r.ok)throw new Error(r.status);draw((await r.json()).groups)}
 catch(e){$("#g").innerHTML='<div style="color:var(--bad)">Ingen kontakt med comma: '+esc(e.message)+'</div>'}}
async function set(key,value,el){try{const r=await fetch("/api/settings",{method:"POST",headers:{"Content-Type":"application/json"},
 body:JSON.stringify({key,value})});const j=await r.json();if(!r.ok)throw new Error(j.error||r.status);draw(j.groups);toast("✓ Sparat")}
 catch(e){toast("Kunde inte spara: "+e.message,true);load()}}
load();
</script></body></html>"""


STATUS_PAGE = r"""<!doctype html><html lang="sv"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover">
<meta name="apple-mobile-web-app-capable" content="yes"><meta name="theme-color" content="#111">
<title>comma status</title><style>
:root{--bg:#111;--card:#1d1f22;--fg:#eee;--dim:#9aa;--acc:#3ba55d;--warn:#e0a030;--bad:#e05050}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--fg);font:16px -apple-system,system-ui,sans-serif;padding:12px 14px 40px}
a{color:var(--acc);text-decoration:none}h1{font-size:20px;margin:4px 0 12px}
.row{display:flex;justify-content:space-between;align-items:center;gap:10px}
.card{background:var(--card);border-radius:12px;padding:12px 14px;margin:10px 0}
.card h2{font-size:13px;color:var(--dim);text-transform:uppercase;letter-spacing:.06em;margin:0 0 8px}
.kv{display:flex;justify-content:space-between;gap:12px;padding:4px 0;border-top:1px solid #2a2a2a}.kv:first-of-type{border-top:0}
.k{color:var(--dim)}.v{text-align:right}.ok{color:var(--acc)}.warn{color:var(--warn)}.bad{color:var(--bad)}
.sub{color:var(--dim);font-size:13px}
</style></head><body>
<div class="row"><h1>📊 Status</h1><span><a href="/settings" style="margin-right:14px">⚙️ Inställningar</a><a href="/">🧭 Nav</a></span></div>
<div id="g">Laddar…</div><div class="sub" id="ts"></div>
<script>
const $=s=>document.querySelector(s);const esc=s=>String(s??"").replace(/[&<>"]/g,c=>({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;"}[c]));
const ago=s=>s==null?"–":s<90?s+" s sedan":s<5400?Math.round(s/60)+" min sedan":(s/3600).toFixed(1)+" h sedan";
const kv=(k,v,c)=>v==null||v===""?"":`<div class="kv"><span class="k">${esc(k)}</span><span class="v ${c||""}">${v}</span></div>`;
const card=(t,b)=>b.trim()?`<div class="card"><h2>${t}</h2>${b}</div>`:"";
const WZ=s=>String(s||"").replace("own key: next in","nästa om").replace("own key: waiting (30 min / 10 min ≥80)","väntar på lång körning (30 min, eller 10 min över 80)")
 .replace("own key: parked","parkerad").replace("own key: stopped (window kept 60 min)","stopp, fortsätter om du kör inom 60 min")
 .replace("own key: month quota used","månadskvoten är slut").replace("own key: forced, waiting for GPS","tvingad hämtning väntar på GPS (starta bilen)");
async function wazeNow(b){if(!confirm("Hämta Waze nu? Det kostar ett av månadens uppslag. Kräver GPS, alltså att bilen är igång."))return;
 b.disabled=true;b.textContent="Begärd…";try{await fetch("/api/waze_now",{method:"POST",headers:{"Content-Type":"application/json"},body:"{}"});setTimeout(load,3000)}catch(e){b.textContent="Fel: "+e.message}}
const ROAD={motorway:"motorväg",trunk:"motortrafikled",primary:"huvudväg",secondary:"landsväg",tertiary:"mindre väg",residential:"bostadsgata"};
function draw(j){const p=j.position||{},w=j.waze||{},m=j.map||{},u=j.upload||{},s=j.software||{},d=j.device||{},a=j.ahead||{};let h="";
 h+=card("Plats",p.has_fix?kv("Land",p.sweden?"🇸🇪 Sverige":"Utomlands",p.sweden?"ok":"warn")+kv("Kartregion",esc(p.region))+
  kv("Fart",p.speed_kmh+" km/h")+kv("Position",`<a href="https://maps.apple.com/?q=${p.lat},${p.lon}">${p.lat}, ${p.lon}</a>`):kv("GPS","ingen position än","warn")+(p.last_sweden!=null?kv("Senast kända land",(p.last_sweden?"🇸🇪 Sverige":esc(p.last_region||"Utomlands"))+
   (p.last_ago_s!=null?` · ${ago(p.last_ago_s)}`:"")):kv("Senast kända land","okänt än (sparas från nästa GPS-fix)")));
 h+=card("Waze",kv("Uppslag denna månad",w.used==null?"?":`${w.used} / ${w.cap}`,w.used>=w.cap?"bad":"")+kv("Senaste hämtning",w.last_poll_ago_s==null?"ingen":ago(w.last_poll_ago_s)+
  (w.last_poll&&w.last_poll.police!=null?` · ${w.last_poll.police} polis, ${w.last_poll.other} övrigt`:"")+(w.last_poll&&w.last_poll.result&&w.last_poll.result!=="ok"?` · ${esc(w.last_poll.result)}`:""))+kv("Läge",esc(WZ(w.state)))+
  `<button onclick="wazeNow(this)" style="margin-top:8px;font-size:15px;padding:9px 14px;border:0;border-radius:9px;background:#2c3035;color:#eee">Hämta Waze nu (1 uppslag)</button>`);
 const ah=Object.entries(a).map(([k,v])=>kv({police:"Polis",waze:"Waze",camera:"Fartkamera",ev:"Laddare",rest:"Rastplats"}[k]||k,
  esc([v.label||v.type||v.name||"",v.dist_m!=null?(v.dist_m>=1000?(v.dist_m/1000).toFixed(1)+" km":v.dist_m+" m"):"",v.road||""].filter(Boolean).join(" · ")||v.state))).join("");
 h+=card("Framåt",ah);
 h+=card("Karta",kv("Kartdata",esc(m.download),m.download==="OK"?"ok":"warn")+kv("Väg",m.road?esc(ROAD[m.road]||m.road)+(m.oneway==="1"?" (enkelriktad)":m.oneway==="0"?" (dubbelriktad)":""):null)+
  kv("Filer",m.lanes&&m.lanes!=="0"?esc(m.lanes):null)+kv("Hastighetsgräns",m.limit_kmh?m.limit_kmh+" km/h":null)+
  (m.vtsc?kv("Kurvinbromsning",esc(m.vtsc.state||m.vtsc.st||JSON.stringify(m.vtsc).slice(0,60))):""));
 const us=d.ultrasonic||{};const usv=["lf","lr","rf","rr"].filter(k=>us[k]!=null&&us[k]<4.9).map(k=>`${{lf:"V fram",lr:"V bak",rf:"H fram",rr:"H bak"}[k]} ${us[k].toFixed(2)} m`).join(", ");
 h+=card("Bil och comma",kv("Läge",d.onroad?"kör":"parkerad")+kv("Navigering",esc(j.nav))+kv("Ultraljud",usv||(d.ultrasonic?"inget nära":null))+
  kv("Räddningsgata",d.rettungsgasse&&d.rettungsgasse!=="idle"?esc(d.rettungsgasse):null)+kv("Temperatur",d.temp_c!=null?d.temp_c+" °C":null,d.temp_c>75?"warn":"")+
  kv("Ledigt minne",d.disk_free_gb!=null?d.disk_free_gb+" GB":null)+kv("Igång sedan",d.uptime_min!=null?(d.uptime_min>=90?(d.uptime_min/60).toFixed(1)+" h":d.uptime_min+" min"):null));
 h+=card("Uppladdning till Home Assistant",kv("Läge",esc(u.state),/error|unreach|paused/.test(u.state||"")?"warn":"ok")+kv("Väntar",u.pending_files)+kv("Misslyckade",u.failed_files?u.failed_files+" st, nytt försök inom en timme":null,"bad")+
  kv("Skickat sedan start",u.uploaded_session)+kv("Nät",esc(u.network))+kv("Fel",u.error?esc(u.error):null,"bad"));
 h+=card("Mjukvara",kv("Version",esc(s.current))+kv("Uppdatering",s.update_ready==1||s.update_ready===true?"✓ klar, installeras vid omstart: "+esc(s.new):esc(s.updater),s.update_ready?"ok":""));
 $("#g").innerHTML=h;$("#ts").textContent="Uppdaterad "+new Date(j.t*1000).toLocaleTimeString("sv")}
async function load(){try{const r=await fetch("/api/status");if(!r.ok)throw new Error(r.status);draw(await r.json())}
 catch(e){$("#ts").innerHTML='<span class="bad">Ingen kontakt med comma: '+esc(e.message)+'</span>'}}
load();setInterval(load,5000);
</script></body></html>"""


def main():
  store.web_token()
  srv = ThreadingHTTPServer(("0.0.0.0", PORT), Handler)
  srv.daemon_threads = True
  cloudlog.info("navse web on :%d", PORT)
  srv.serve_forever()


if __name__ == "__main__":
  main()
