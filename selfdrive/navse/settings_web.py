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
HIDDEN = {"OpenpilotEnabledToggle", "RefreshLocationMap", "NoFordAngleSteering",
          "DisableEverDrive", "DisengageOnBrake", "Ces2Core", "CESTurns"}   # last four: nothing on this Tesla

GROUPS = [
  ("Körning", ["Personality", "DisengageOnBrake", "DisengageOnAccelerator", "NudgeForLaneChange", "DisableLaneCentering",
               "DmMode", "AlwaysOnDM", "IsLdwEnabled", "SoftChimes"]),
  ("Kurvor och placering", ["DisableVtsc", "VtscMapCurves", "DisableVtscVision", "DisableCurveLanePos", "UltrasonicAssist",
                            "RettungsgasseSE", "RgPos"]),
  ("Fart, CES och gränser", ["CESMode", "HideCESDebug", "Ces2Core", "CESTurns", "AutoSpeedReduce", "RainMode",
                             "NoSpeedLimitDisplay"]),
  ("Navigering, kartor och varningar", ["NavigationSE", "NavSpeedControl", "NavTurnDesires", "DisableLocationServices",
                                        "PoliceReports", "AccidentReports", "HazardReports", "RoadClosureReports",
                                        "EvIncludeLevel2", "DisableEverDrive"]),
  ("Loggar och uppladdning", ["HaUploadSE", "HaUploadAnyNetwork", "HaUploadAbroad", "HaUploadCamera", "DeferHDVideoUpload", "RecordFront",
                              "RecordAudio"]),
  ("Visning", ["IsMetric"]),
]

SELECTS = {
  "Personality": ("Körstil", "Avstånd och hur snabbt den gasar och bromsar efter bilen framför. Kan också bytas med "
                  "avståndsknappen på ratten.", ["Xtra", "Aggressiv", "Standard", "Avslappnad"]),
  "CESMode": ("CES-läge", "CES växlar själv mellan lugnt läge (vit ratt) och experimentläge, som kör mer själv: bromsar för "
              "rödljus, längre avstånd i låg fart. Påverkar bara fart och broms, aldrig styrning.", ["Av", "Lätt", "Standard"]),
  "AutoSpeedReduce": ("Sänk farten automatiskt", "Sänker farthållarens fart själv och höjer tillbaka till din inställda fart "
                      "efteråt. Höjer aldrig över din inställda fart.", ["Av", "Polis", "Polis + gränser"]),
  "RainMode": ("Regn", "Extra långsamt i kurvor när det regnar. Ställ tillbaka när vägen är torr.", ["Inget", "Lätt", "Kraftigt"]),
  "DmMode": ("Förarövervakning", "Hur länge du får titta bort innan den varnar. Stängs aldrig av helt.",
             ["Vanlig", "Motorväg", "Avslappnad"]),
  "RgPos": ("Rettungsgasse-placering", "Var hjulen på gassesidan hamnar mot linjen i kö. Avståndet räknas ut från filens "
            "bredd när du väljer och hålls sedan fast (följer inte linjen). Samma som knapparna på skärmen.",
            ["Innanför", "På linjen", "Utanför"]),
}

# Swedish texts for the phone page: (title, description). A key missing here falls back to the screen's English text.
SV = {
  "HideCESDebug": ("Dölj CES-rutan", "Döljer informationsrutan nere till höger under körning (läge, kurvor, kurvinbromsning, "
                   "kartstatus). PÅ = rutan syns inte. AV = den syns (även kurvrutan när CES är av; den visas bara när en kurva sänker farten)."),
  "DisableVtsc": ("Stäng av kurvinbromsning", "PÅ = bilen saktar INTE in själv före kurvor, du bromsar själv. "
                  "AV (normalt) = den saktar in mjukt före kurvor med hjälp av kameran och kartan. Fungerar även med CES av."),
  "VtscMapCurves": ("Kurvor från kartan", "PÅ = kurvinbromsningen använder också kurvor ur kartan (OpenStreetMap), så den kan "
                    "börja sakta in innan kameran ser kurvan. Stäng AV om den bromsar för kurvor som inte finns eller för tidigt."),
  "DisableVtscVision": ("Stäng av kamerans kurvinbromsning", "PÅ = bara kartans kurvor används, kameran bromsar inte för kurvor. "
                        "Använd om den bromsar för kurvor som inte finns. Är både detta och kartkurvor avstängda bromsar inget för kurvor."),
  "DisableCurveLanePos": ("Stäng av placering i kurvor", "Gäller bara vägar med en fil åt vardera hållet (enligt kartan; utan karta "
                          "under 105 km/h). AV (normalt) = i vänsterkurvor håller bilen upp till 20 cm åt höger, bort från mittlinjen; "
                          "i högerkurvor upp till 15 cm åt vänster, bort från vägkanten. PÅ = bilen ligger där modellen vill."),
  "Ces2Core": ("CES2 (test)", "Ny beslutsmotor för CES. AV (normalt) = gamla CES bestämmer och CES2 körs bara i bakgrunden för "
               "jämförelse i loggen. PÅ = CES2 bestämmer. Låt vara AV."),
  "CESTurns": ("CES2: blinkers vid sväng", "Bara för CES2: under ca 90 km/h byter blinkers (utan filbyte) till experimentläge "
               "under svängen. Ingen effekt med CES av."),
  "NudgeForLaneChange": ("Kräv ratt-tryck vid filbyte", "AV (normalt) = på motorväg / över ca 70 km/h byter bilen fil på bara "
                         "blinkers (håll ca 0,75 s; spärras om döda vinkeln ser en bil). I lägre fart krävs alltid ett lätt tryck på "
                         "ratten. PÅ = kräv ratt-tryck överallt."),
  "DisengageOnBrake": ("Släpp styrningen vid broms", "PÅ (vanligt openpilot) = när du bromsar slutar openpilot även styra. "
                       "AV = den fortsätter styra medan du bromsar och farthållaren återupptas själv efteråt. "
                       "Gäller egentligen Ford Lightning; på Teslan styr bilens egen logik detta."),
  "DisableLaneCentering": ("Stäng av filcentrering", "Filcentreringen puttar försiktigt bilen mot mitten av filen när båda "
                           "linjerna syns tydligt. PÅ = stäng av den (nödutgång om styrningen känns fel)."),
  "DisengageOnAccelerator": ("Koppla ur vid gaspådrag", "PÅ = trycker du på gasen kopplas openpilot ur helt. "
                             "AV = den fortsätter styra och tar tillbaka farten när du släpper gasen."),
  "IsLdwEnabled": ("Varna vid filavvikelse", "Varnar om bilen glider över en linje utan blinkers, över 50 km/h, när openpilot "
                   "inte är inkopplat."),
  "AlwaysOnDM": ("Förarövervakning alltid", "Övervaka föraren (blick/telefon) även när openpilot inte är inkopplat."),
  "RecordFront": ("Spela in och ladda upp förarkameran", "Laddar upp video från förarkameran till comma för att förbättra "
                  "förarövervakningen. AV = ingen förarvideo sparas för uppladdning."),
  "RecordAudio": ("Spela in ljud", "Spelar in mikrofonljud under körning; ljudet följer med i dashcam-videon i comma connect."),
  "IsMetric": ("Metriska enheter", "PÅ = km/h och meter. AV = mph."),
  "NoSpeedLimitDisplay": ("Dölj hastighetsgräns", "PÅ = ingen hastighetsskylt eller varning på skärmen. AV = gränsen från "
                          "kartan visas och blinkar när den sänks (kräver GPS och nedladdad karta)."),
  "DisableLocationServices": ("Dölj 'händer framåt'", "Rutan nere till vänster på motorväg med närmaste polis (Waze), rastplats "
                              "och snabbladdare. Bara visning, påverkar aldrig körningen. PÅ = dölj den."),
  "PoliceReports": ("Polis (Waze)", "Visar polisrapporter från Waze framåt. Kollar bara på längre körningar (efter 30 min, "
                    "eller 10 min över 80 km/h) och sedan en gång i timmen, så gratiskvoten räcker. Kräver internet i bilen. "
                    "AV = inga uppslag alls (då fungerar inte heller olyckor/hinder/avstängningar nedan)."),
  "AccidentReports": ("Olyckor (Waze)", "Visar olyckor framåt. Samma uppslag som polis, kostar ingen extra kvot. Bara visning."),
  "HazardReports": ("Hinder (Waze)", "Visar stillastående bilar, föremål, potthål, vägarbeten, avstängda filer och väder framåt. "
                    "Samma uppslag som polis. Bara visning."),
  "RoadClosureReports": ("Avstängda vägar (Waze)", "Visar avstängda vägar framåt. Samma uppslag som polis. Bara visning."),
  "EvIncludeLevel2": ("Visa långsamma laddare", "Visa även vanliga AC-laddare (typ 2) i laddraden, inte bara snabbladdare."),
  "DisableEverDrive": ("Dölj EverDrive", "Gäller en extra laddare på Ford-truckar; syns aldrig på Teslan. Spelar ingen roll."),
  "HaUploadSE": ("Ladda upp loggar till Home Assistant", "Kopierar körloggarna till din Home Assistant när comman har nät. "
                 "Håller koll på vad som redan skickats."),
  "HaUploadAnyNetwork": ("Ladda upp på alla nät", "PÅ = ladda upp även via mobilens hotspot (ca 10 MB per körminut). "
                         "AV = bara på vanligt wifi."),
  "HaUploadAbroad": ("Ladda upp utomlands via hotspot", "PÅ = ladda upp via mobildata (hotspot) även utanför Sverige. "
                     "AV = via mobildata bara när GPS:en säger Sverige; vanligt wifi utomlands (hotell) laddar ändå upp. "
                     "Utan GPS används senast kända land."),
  "HaUploadCamera": ("Ta med lågupplöst video", "Kopierar även den lågupplösta vägvideon (ca 2 MB per minut) till Home Assistant."),
  "DeferHDVideoUpload": ("Vänta med HD-video", "PÅ = de stora HD-videofilerna laddas inte upp; loggar och lågupplöst video "
                         "laddas upp som vanligt. Stäng AV så skickas de sparade filerna (om de inte hunnit raderas)."),
  "SoftChimes": ("Mjuka ljud på/av", "När openpilot slås på eller av hörs två mjuka, låga toner i stället för de vanliga "
                 "pipen (tystare, inga skarpa höga toner). Alla varningar låter som förut."),
  "RettungsgasseSE": ("Räddningsgata i kö", "I stillastående kö på väg med flera filer visas knappar Vänster / Höger / X. Den "
                      "föreslår sida enligt tysk regel (vänstra filen åt vänster, alla andra åt höger) och väntar på ditt tryck: "
                      "utan tryck ligger bilen kvar. Efter trycket flyttar den sig åt den sidan (avståndet nedan, högst 15 cm över linjen, stannar 30 cm från det "
                      "parkeringssensorerna ser) och glider tillbaka över 40 km/h."),
  "UltrasonicAssist": ("Ultraljud vid sidan", "Använder parkeringssensorerna i fart: flyttar sig lite i filen bort från bilar "
                       "och räcken närmare än 1,25 m och glider sakta tillbaka, och spärrar filbyte mot en sida där något är "
                       "bredvid. AV = inget av det."),
  "NavigationSE": ("Navigering", "Sväng-för-sväng-navigering (Mapbox, svensk text, trafikläge). Välj mål på telefonen "
                   "(fliken Navigering). Rutten syns uppe till vänster under körning."),
  "NavSpeedControl": ("Sakta in för svängar i rutten", "Saktar in före svängar (ca 25 km/h), rondeller (ca 30) och U-svängar "
                      "på rutten. Bara sänkning; kräver att 'Sänk farten automatiskt' inte är Av. Gasen vinner alltid."),
  "NavTurnDesires": ("Ruttens svängar till modellen (test)", "Berättar nästa manöver för körmodellen: sväng (under 50 km/h, bara "
                     "när DINA blinkers visar samma håll) och håll vänster/höger vid avfarter (bara medan du puttar ratten dit). "
                     "Experimentellt, modellen kan strunta i det."),
}

# per option: what each button does
SV_OPTS = {
  "Personality": ["Ditt eget avstånd: 1,5 s i fart, stannar 3 m bakom, mjukt som Standard",
                  "Kortare avstånd, snabbare med gas och broms",
                  "Rekommenderat, normalt avstånd",
                  "Längre avstånd till bilen framför"],
  "CESMode": ["Ingen automatisk växling; kurvinbromsningen körs ändå (mjuk inställning). Vit ratt.",
              "Växlar mjukt till experimentläge bara när det behövs mest",
              "Växlar till experimentläge för snäva kurvor, stadskörning, rödljus och långsammare bil framför. Gul ikon = växlat."],
  "AutoSpeedReduce": ["Ändrar aldrig farten själv",
                      "Polis ca 30 s framåt: sänk till gränsen + 8 km/h, tillbaka efteråt. Fasta fartkameror: sänk till gränsen ca 20 s före.",
                      "Som Polis, och följer dessutom sänkta hastighetsgränser med samma andel (och höjer igen när gränsen höjs)"],
  "RainMode": ["Ingen ändring", "Ca 5 km/h långsammare genom kurvor", "Ca 8 km/h långsammare genom kurvor"],
  "DmMode": ["Vanlig förarövervakning överallt",
             "Lite mer tid på motorväg (30 s blick, 60 s telefon), annars vanlig",
             "Mest tid överallt (bara om aktiverat i inställningsfilen)"],
  "RgPos": ["Hjulen precis innanför linjen (bilen stannar i sitt körfält)",
            "Hjulen på linjen",
            "Hjulen precis över linjen (mest plats i gassen)"],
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
                      "opt_desc": SV_OPTS.get(k) or [], "value": _select_value(params, k)})
      elif k in toggles:
        try:
          val = bool(params.get_bool(k))
        except Exception:
          continue
        title, desc = SV.get(k, toggles[k])
        items.append({"key": k, "type": "bool", "title": title, "desc": desc, "value": val})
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
    else:
      params.put(key, i)
    return
  if key in toggles:
    params.put_bool(key, bool(value))
    return
  raise ValueError("unknown setting")
