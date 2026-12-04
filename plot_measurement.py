
import csv
import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".pylib"))
import math
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

DATA_DIR = Path(__file__).resolve().parent / "data"
TRACK_DIR = Path(__file__).resolve().parent / "palyak"
DEFAULT_TRACK = "1_folyoso.csv"   
OUT_DIR = DATA_DIR / "abrak"

RNG = 150          
SCAN_STEP = 10     
WHEEL = 6.0 * math.pi   
SCAN_SCALE = 0.7       
KT_DEFAULT = 5.0        
SHOW_COMPASS = False    
HEADING = "cmd"         
                       
TIME_DIST_SCALE = {"TB": 12 / 20}
COLORS = ["#2e6fbd", "#d1495b", "#2a9d8f", "#e8a33d", "#7b5ea7", "#555555"]
NAMES = {"FTG": "Follow the Gap", "TB": "TangentBug", "WF": "Wall Follower"}


def load_run(path, h0=0.0):
    run = {"name": path.stem, "alg": "", "path": [], "points": [], "stops": [],
           "reverses": [], "goal": None, "result": "-", "time": 0, "scans": 0, "length": 0,
           "cpath": [], "wheel": False, "kt": None}
    with open(path, encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    run["wheel"] = any(r["ev"] == "K" for r in rows)   
    for i, r in enumerate(rows):
        if r["ev"] == "K":
            nxt = rows[i + 1]["ev"] if i + 1 < len(rows) else ""
            r["_move"] = nxt in ("M", "R", "W")
            r["_follow"] = nxt == "W"     

  
    kt = KT_DEFAULT
    if run["wheel"]:
        ratios, last_d = [], None
        for r in rows:
            if r["ev"] == "D":
                last_d = float(r["a"] or 0)
            elif r["ev"] == "K" and last_d is not None:
                a, b = float(r["a"]), float(r["b"])
                if not r["_move"] and abs(last_d) >= 20:
                    ratios.append(-(a + b) / last_d)
                last_d = None
            elif r["ev"] == "M":
                last_d = None
        ratios = [q for q in ratios if abs(q) > 0.5]
        if ratios:
            ratios.sort()
            kt = ratios[len(ratios) // 2]
        run["kt"] = (kt, len(ratios))

  
    wx = wy = wh = 0.0                      
    th = 0.0                               
    last_d = 0.0                          
    h_before = None                         
    pending = False                         
    for r in rows:
        ev = r["ev"]
        cx, cy, ch = int(r["x"]), int(r["y"]), int(r["h"])
        run["alg"] = r["alg"]
        run["time"] = int(r["t"])
        if not run["cpath"] or run["cpath"][-1] != (cx, cy):
            run["cpath"].append((cx, cy))
        if run["wheel"] and r["ev"] == "S":
            h_before = ch
        if r["ev"] == "D":
            last_d = float(r["a"] or 0)
        if run["wheel"]:
            x, y, h = wx, wy, {"compass": ch, "turns": th, "cmd": th}.get(HEADING, wh)
        elif HEADING == "cmd":
           
            sc = TIME_DIST_SCALE.get(r["alg"], 1.0)
            if r["ev"] == "M":
                th += last_d
                last_d = 0.0
                dm = float(r["a"] or 0) * sc
                wx += dm * math.cos(math.radians(th))
                wy += dm * math.sin(math.radians(th))
                run["length"] += dm
            elif r["ev"] == "R":
                last_d = 0.0
                db = (float(r["a"] or 0) / 1000 * 20 if r["alg"] == "TB" else 0) * sc
                wx -= db * math.cos(math.radians(th))
                wy -= db * math.sin(math.radians(th))
            x, y, h = wx, wy, th
            if not run["path"] or run["path"][-1] != (x, y):
                run["path"].append((x, y))
        else:
            x, y, h = cx, cy, ch
            if not run["path"] or run["path"][-1] != (x, y):
                run["path"].append((x, y))
        if ev == "START":
            if r["alg"] == "WF" and r["a"]:
                run["side"] = 1 if float(r["a"]) >= 0 else -1
            if run["wheel"]:
                run["path"].append((0.0, 0.0))
            if r["alg"] == "TB" and r["a"]:
                d, a = float(r["a"]), math.radians(float(r["b"] or 0))
                run["goal"] = (d * math.cos(a), d * math.sin(a))
        elif ev == "K" and run["wheel"]:
            a, b = float(r["a"]), float(r["b"])
            fwd = (a - b) / 2 / 360 * WHEEL
            rot = -(a + b) / kt
            if HEADING == "cmd":
                if not r["_move"]:
                    th += last_d                
                    last_d = 0.0
                else:
                    if r.get("_follow"):
                        th += rot / 2             
                    w = math.radians(th)
                    wx += fwd * math.cos(w)
                    wy += fwd * math.sin(w)
                    run["length"] += abs(fwd)
                    if r.get("_follow"):
                        th += rot / 2
            elif HEADING == "turns":
                if not r["_move"]:                
                    pending = True
                else:
                    if pending and h_before is not None:
                        th += (ch - h_before + 540) % 360 - 180  
                    pending = False
                    w = math.radians(th)
                    wx += fwd * math.cos(w)
                    wy += fwd * math.sin(w)
                    run["length"] += abs(fwd)
            elif HEADING == "compass":
                if r["_move"]:
                    w = math.radians(ch)         
                    wx += fwd * math.cos(w)
                    wy += fwd * math.sin(w)
                    run["length"] += abs(fwd)
            else:
                if r["_move"]:
                    w = math.radians(wh + rot / 2)
                    wx += fwd * math.cos(w)
                    wy += fwd * math.sin(w)
                    run["length"] += abs(fwd)
                wh += rot
            if run["path"][-1] != (wx, wy):
                run["path"].append((wx, wy))
        elif ev == "Q" and r["a"]:
          
            for k, v in enumerate(r["a"].split(";")):
                dist = float(v or 0)
                if 0 < dist < RNG:
                    dist *= SCAN_SCALE
                    w = math.radians(h + k * 45 * run.get("side", 1))
                    run["points"].append((x + dist * math.cos(w), y + dist * math.sin(w)))
        elif ev == "P":
            run["scans"] += 1
            for i, v in enumerate(r["a"].split(";")):
                dist = float(v)
                if 0 < dist < RNG:
                    dist *= SCAN_SCALE
                    w = math.radians(h + i * SCAN_STEP - 180)
                    run["points"].append((x + dist * math.cos(w), y + dist * math.sin(w)))
        elif ev == "M":
            if not run["wheel"] and HEADING != "cmd":
                run["length"] += int(r["a"] or 0)
            if r["b"] == "O":
                run["stops"].append((x, y))
        elif ev == "R":
            run["reverses"].append((x, y))
        elif ev == "E":
            run["result"] = r["a"]
    if not run["path"]:
        run["path"].append((0, 0))
    run["h0"] = h0
    if h0:
        c, s_ = math.cos(math.radians(h0)), math.sin(math.radians(h0))
        rot = lambda p: (p[0] * c - p[1] * s_, p[0] * s_ + p[1] * c)
        for k in ("path", "points", "stops", "reverses", "cpath"):
            run[k] = [rot(p) for p in run[k]]
        if run["goal"]:
            run["goal"] = rot(run["goal"])
    return run


def load_track(path):
    rects = []
    with open(path, encoding="utf-8") as f:
        for row in csv.reader(f):
            try:
                rects.append([float(v) for v in row[:4]])
            except (ValueError, IndexError):
                continue          # fejléc vagy üres sor
    return rects


def choose(files, prompt, allow_many=False, allow_empty=False, allow_zero=False):
    for i, f in enumerate(files, start=1):
        print("  %d. %s" % (i, f.name))
    while True:
        s = input(prompt).strip()
        if not s and allow_empty:
            return []
        if s == "0" and allow_zero:
            return "none"
        try:
            idx = [int(k) - 1 for k in s.replace(" ", "").split(",")]
            if all(0 <= k < len(files) for k in idx) and (allow_many or len(idx) == 1):
                return [files[k] for k in idx]
        except ValueError:
            pass
        print("  Érvénytelen választás, próbáld újra.")


def draw(runs, track, title):
    fig, ax = plt.subplots(figsize=(8, 7.6))

   
    for e1, o1, e2, o2 in track:
        ax.add_patch(Rectangle((min(o1, o2), min(e1, e2)), abs(o2 - o1), abs(e2 - e1),
                               facecolor="#c8c8c8", edgecolor="#9a9a9a", zorder=1))
    if track:
        ax.plot([], [], "s", color="#c8c8c8", ms=10, label="valódi akadályok (felmérve)")

    for k, run in enumerate(runs):
        c = COLORS[k % len(COLORS)]
        label = "%s – %s" % (NAMES.get(run["alg"], run["alg"]), run["name"]) if len(runs) > 1 \
            else "robot útvonala"
        if run["points"]:
            ax.scatter([p[1] for p in run["points"]], [p[0] for p in run["points"]], s=7,
                       color=c if len(runs) > 1 else "#d1495b", alpha=0.45, zorder=2,
                       label=None if len(runs) > 1 else "mért akadálypontok")
        if run["wheel"] and SHOW_COMPASS and len(run["cpath"]) > 1:
            ax.plot([p[1] for p in run["cpath"]], [p[0] for p in run["cpath"]], "--", color="#9aa4b2",
                    lw=1.1, zorder=2, label="iránytűs becslés" if k == 0 else None)
        if run["wheel"] and len(runs) == 1:
            label = {"turns": "robot útvonala (táv: kerék, fordulás: iránytű)",
                     "cmd": "robot útvonala (táv: kerék, fordulás: kért szög)",
                     "compass": "robot útvonala (táv: kerék, irány: iránytű)"}.get(
                         HEADING, "robot útvonala (kerék-jeladó)")
        ax.plot([p[1] for p in run["path"]], [p[0] for p in run["path"]], "-o", color=c,
                ms=3.5, lw=1.8, zorder=3, label=label)
        if run["stops"]:
            ax.plot([p[1] for p in run["stops"]], [p[0] for p in run["stops"]], "x", color=c,
                    ms=9, mew=2, zorder=4, label="akadály miatti megállás" if k == 0 else None)
        if run["reverses"]:
            ax.plot([p[1] for p in run["reverses"]], [p[0] for p in run["reverses"]], "v",
                    color=c, ms=7, zorder=4, label="tolatás" if k == 0 else None)
        end = run["path"][-1]
        ax.plot(end[1], end[0], "o", color=c, ms=9, mfc="white", mew=2, zorder=5)
        if run["goal"]:
            gx, gy = run["goal"]
            ax.plot(gy, gx, "*", color="#e8a33d", ms=17, mec="black", mew=0.6, zorder=5)
            ax.annotate("Cél", (gy, gx), (10, 4), textcoords="offset points")

    ax.plot(0, 0, "s", color="black", ms=8, zorder=6)
    ax.annotate("Start", (0, 0), (8, -16), textcoords="offset points")

    # rövid összefoglaló a sarokban
    lines = ["%s: %s, %.0f s, %d szkennelés, %d cm%s" %
             (NAMES.get(r["alg"], r["alg"]), r["result"], r["time"] / 1000, r["scans"], r["length"],
              (" (kerék)" if r["wheel"] else "") + (", kezdőirány %g°" % r["h0"] if r.get("h0") else ""))
             for r in runs]
    ax.text(0.01, 0.99, "\n".join(lines), transform=ax.transAxes, va="top", fontsize=8,
            bbox=dict(boxstyle="round", fc="white", ec="#cccccc", alpha=0.9), zorder=7)

    ax.set_aspect("equal", adjustable="datalim")
    ax.set_xlabel("oldalirány (cm, + jobbra)")
    ax.set_ylabel("előre (cm)")
    ax.set_title(title, fontsize=11)
    ax.grid(alpha=0.25)
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.09), ncol=2, fontsize=8, frameon=False)
    fig.tight_layout()
    return fig


def is_run(path):
  
    try:
        with open(path, encoding="utf-8") as f:
            return f.readline().strip().startswith("alg,t,ev")
    except (OSError, UnicodeDecodeError):
        return False


def guess_track(chosen, tracks):
 
    for f in chosen:
        name = f.stem.lower().replace("-", "_")
        for t in tracks:
            if t.stem.lower().replace("-", "_") in name:
                return t
    return None


def main():
    files = [f for f in sorted(DATA_DIR.glob("*.csv")) if is_run(f)]
    if not files:
        print("Nincs mérés a %s mappában. Előbb futtasd a read_microbit_file.py-t." % DATA_DIR)
        return
    print("Elérhető mérések:")
    chosen = choose(files, "\nMelyik(ek)et rajzoljam? (pl. 2 vagy 1,3) ", allow_many=True)

    track = []
    tracks = sorted(TRACK_DIR.glob("*.csv")) if TRACK_DIR.exists() else []
    if tracks:
        default = guess_track(chosen, tracks)
        if default is None and (TRACK_DIR / DEFAULT_TRACK).exists():
            default = TRACK_DIR / DEFAULT_TRACK
        print("\nValódi pálya (felmért akadályok):")
        hint = default.name if default else "egyik sem"
        t = choose(tracks, "Melyik pályát rajzoljam alá? (Enter = %s, 0 = egyik sem) " % hint,
                   allow_empty=True, allow_zero=True)
        if t == "none":
            track = []
        elif t:
            track = load_track(t[0])
        elif default:
            track = load_track(default)
            print("  Pálya: %s" % default.name)

    s = input("\nKezdőirány a pályához képest, fokban (Enter = 0, pl. 180 ha fordítva állt, 90 ha jobbra nézett): ").strip()
    try:
        h0 = float(s.replace(",", ".")) if s else 0.0
    except ValueError:
        h0 = 0.0
    runs = [load_run(f, h0) for f in chosen]
    for r in runs:
        if r["wheel"]:
            kt, n = r["kt"]
            print("  %s: kerék-jeladós útvonal, KT = %.2f (%s)" %
                  (r["name"], kt, "%d fordulásból becsülve" % n if n else "alapérték, nem volt fordulás")
                  if HEADING == "wheel" else
                  "  %s: út a kerekekből, irány az iránytűből (%s)" %
                  (r["name"], {"turns": "fordulás alatti változás", "cmd": "kért fordulási szögek"}.get(HEADING, "közvetlen")))
    title = runs[0]["name"] if len(runs) == 1 else "Útvonalak összehasonlítása"
    fig = draw(runs, track, title)

    OUT_DIR.mkdir(parents=True, exist_ok=True)
    out = OUT_DIR / ("%s.png" % (runs[0]["name"] if len(runs) == 1 else
                                 "osszehasonlitas_" + "_".join(r["alg"] for r in runs)))
    fig.savefig(out, dpi=150)
    print("\nÁbra mentve: %s" % out)
    plt.show()


if __name__ == "__main__":
    main()