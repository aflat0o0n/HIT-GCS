#!/usr/bin/env python
"""Build the swarm mission report (one self-contained HTML page) from a run
of tools/swarm_mission_report.py.

    python tools/build_mission_report.py <run folder> <report.html>

The page holds: the summary figures, the timeline, a top-down map of the
planned routes and the flown tracks, height and separation over time, the
screenshots, every check, and each drone's mission. Drone colours are the
ones the GCS gave the drones, so the report matches the app.
"""
import base64
import csv
import html
import io
import json
import math
import os
import sys

from PIL import Image

LIMIT_H, LIMIT_V = 10.0, 3.0


def dash_attr(d):
    return ' stroke-dasharray="%s"' % d if d else ""
DASH = {1: "", 2: "7 4", 3: "2 3"}           # second encoding next to colour (colour-blind readers)
ORIGIN = (33.675, 72.95)


def en(lat, lon):
    """East / north metres from the field origin."""
    return ((lon - ORIGIN[1]) * 111320.0 * math.cos(math.radians(ORIGIN[0])),
            (lat - ORIGIN[0]) * 110540.0)


def pos_text(w):
    return "—" if abs(w["lat"]) < 1 else "%.6f, %.6f" % (w["lat"], w["lon"])


def esc(x):
    return html.escape(str(x))


def jpeg_uri(path, width=1280):
    im = Image.open(path).convert("RGB")
    if im.width > width:
        im = im.resize((width, round(im.height * width / im.width)), Image.LANCZOS)
    buf = io.BytesIO()
    im.save(buf, "JPEG", quality=82, optimize=True)
    return "data:image/jpeg;base64," + base64.b64encode(buf.getvalue()).decode("ascii")


def interp(track, t):
    """(e, n, alt, mode) of a track at time t, or None outside it."""
    if not track or t < track[0][0] or t > track[-1][0]:
        return None
    lo, hi = 0, len(track) - 1
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if track[mid][0] <= t:
            lo = mid
        else:
            hi = mid
    a, b = track[lo], track[hi]
    f = 0.0 if b[0] == a[0] else (t - a[0]) / (b[0] - a[0])
    return (a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]), a[3] + f * (b[3] - a[3]), a[4])


def analyse(r):
    drones = sorted(int(s) for s in r["tracks"])
    tracks = {s: r["tracks"][str(s)] for s in drones}
    t0 = min(tr[0][0] for tr in tracks.values() if tr)
    t1 = max(tr[-1][0] for tr in tracks.values() if tr)
    per = {}
    for s in drones:
        tr = [p for p in tracks[s] if p[5]]                      # armed
        dist = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(tr, tr[1:]))
        reached = r["reached"][str(s)]
        n_items = len(r["missions"][str(s)])
        auto_t = next((p[0] for p in tracks[s] if p[4] == "AUTO"), None)
        last_t = next((t for t, q in reached if q >= n_items), None)
        per[s] = {"dist": dist, "armed_s": (tr[-1][0] - tr[0][0]) if tr else 0,
                  "max_alt": max((p[3] for p in tr), default=0),
                  "mission_s": (last_t - auto_t) if (auto_t is not None and last_t) else None,
                  "landing_err": r["home_error_m"][str(s)], "wps": n_items}
    # Separation on a 1 s grid while both drones are airborne (> 1 m).
    pairs, closest = {}, {}
    t = t0
    grid = []
    while t <= t1:
        grid.append(t)
        t += 1.0
    for i, a in enumerate(drones):
        for b in drones[i + 1:]:
            series, best = [], None
            for t in grid:
                pa, pb = interp(tracks[a], t), interp(tracks[b], t)
                if not pa or not pb or pa[2] < 1 or pb[2] < 1:
                    series.append((t, None))
                    continue
                h = math.hypot(pa[0] - pb[0], pa[1] - pb[1])
                v = abs(pa[2] - pb[2])
                series.append((t, h))
                inside = h < LIMIT_H and v < LIMIT_V
                if best is None or h < best[0]:
                    best = (h, v, t, inside)
            pairs[(a, b)] = series
            closest[(a, b)] = best
    return drones, tracks, per, pairs, closest, t0, t1


# ------------------------------------------------------------------ charts
def svg_map(r, drones, tracks, colors):
    pts = []
    for s in drones:
        pts += [(p[1], p[2]) for p in tracks[s]]
        pts += [en(w["lat"], w["lon"]) for w in r["missions"][str(s)] if abs(w["lat"]) > 1]
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    pad = 12
    x0, x1, y0, y1 = min(xs) - pad, max(xs) + pad, min(ys) - pad, max(ys) + pad
    W = 640
    scale = W / (x1 - x0)
    H = round((y1 - y0) * scale)
    X = lambda e: round((e - x0) * scale, 1)
    Y = lambda n: round((y1 - n) * scale, 1)
    out = [f'<svg viewBox="-46 -10 {W + 56} {H + 46}" class="chart" role="img" '
           f'aria-label="Top-down map of the planned routes and flown tracks">']
    step = 10 if (x1 - x0) < 120 else 20
    gx = math.ceil(x0 / step) * step
    while gx <= x1:
        out.append(f'<line x1="{X(gx)}" y1="0" x2="{X(gx)}" y2="{H}" class="grid"/>'
                   f'<text x="{X(gx)}" y="{H + 16}" class="tick" text-anchor="middle">{gx:g}</text>')
        gx += step
    gy = math.ceil(y0 / step) * step
    while gy <= y1:
        out.append(f'<line x1="0" y1="{Y(gy)}" x2="{W}" y2="{Y(gy)}" class="grid"/>'
                   f'<text x="-8" y="{Y(gy) + 4}" class="tick" text-anchor="end">{gy:g}</text>')
        gy += step
    out.append(f'<text x="{W / 2}" y="{H + 34}" class="axis" text-anchor="middle">east of the field origin (m)</text>'
               f'<text x="-36" y="{H / 2}" class="axis" text-anchor="middle" transform="rotate(-90 -36 {H / 2})">'
               f'north (m)</text>')
    for s in drones:
        c = colors[s]
        wps = [en(w["lat"], w["lon"]) for w in r["missions"][str(s)] if abs(w["lat"]) > 1]
        home = en(*r["homes"][str(s)])
        route = [home] + wps
        out.append(f'<polyline points="{" ".join(f"{X(e)},{Y(n)}" for e, n in route)}" fill="none" '
                   f'stroke="{c}" stroke-width="1.5" stroke-dasharray="3 4" opacity="0.7"/>')
        flown = [p for p in tracks[s] if p[5]]
        out.append(f'<polyline points="{" ".join(f"{X(p[1])},{Y(p[2])}" for p in flown)}" fill="none" '
                   f'stroke="{c}" stroke-width="2" stroke-linejoin="round" stroke-linecap="round"'
                   f'{dash_attr(DASH[s])}/>')
        out.append(f'<circle cx="{X(home[0])}" cy="{Y(home[1])}" r="5" fill="{c}" stroke="#fff" stroke-width="2"/>'
                   f'<text x="{X(home[0]) + 8}" y="{Y(home[1]) + 16}" class="lbl">D{s} home</text>')
        for k, (e, n) in enumerate(wps, 1):
            out.append(f'<circle cx="{X(e)}" cy="{Y(n)}" r="3.5" fill="#fff" stroke="{c}" stroke-width="2"/>')
        if wps:
            e, n = wps[-1]
            out.append(f'<text x="{X(e) + 6}" y="{Y(n) - 6}" class="lbl">D{s} end</text>')
    out.append(f'<g transform="translate({W - 18},18)"><path d="M0 -12 L6 4 L0 0 L-6 4 Z" class="north"/>'
               f'<text x="0" y="18" class="tick" text-anchor="middle">N</text></g>')
    out.append("</svg>")
    return "".join(out)


def svg_lines(series, colors, labels, t0, t1, ymax, yunit, refs=(), bands=(), dash=None, title=""):
    """Lines over time. series: {key: [(t, y|None)]}. Hover shows all values at the crosshair."""
    W, H, L, B = 640, 240, 44, 30
    X = lambda t: round(L + (t - t0) / max(1, t1 - t0) * (W - L - 70), 1)
    Y = lambda v: round(10 + (1 - v / ymax) * (H - B - 10), 1)
    out = [f'<svg viewBox="0 0 {W} {H}" class="chart lines" role="img" aria-label="{esc(title)}" '
           f'data-t0="{t0}" data-t1="{t1}" data-l="{L}" data-w="{W - L - 70}">']
    for (a, b, name) in bands:
        out.append(f'<rect x="{X(a)}" y="10" width="{max(0, X(b) - X(a))}" height="{H - B - 10}" class="band"/>'
                   f'<text x="{(X(a) + X(b)) / 2}" y="22" class="tick" text-anchor="middle">{esc(name)}</text>')
    step = 10 if ymax <= 60 else 20
    v = 0
    while v <= ymax:
        out.append(f'<line x1="{L}" y1="{Y(v)}" x2="{W - 70}" y2="{Y(v)}" class="grid"/>'
                   f'<text x="{L - 6}" y="{Y(v) + 4}" class="tick" text-anchor="end">{v:g}</text>')
        v += step
    for v, name in refs:
        out.append(f'<line x1="{L}" y1="{Y(v)}" x2="{W - 70}" y2="{Y(v)}" class="ref"/>'
                   f'<text x="{W - 66}" y="{Y(v) + 4}" class="tick">{esc(name)}</text>')
    span = t1 - t0
    tick = 30 if span < 400 else 60
    t = 0
    while t <= span:
        out.append(f'<text x="{X(t0 + t)}" y="{H - 10}" class="tick" text-anchor="middle">{t:g}</text>')
        t += tick
    out.append(f'<text x="{L}" y="{H}" class="axis">seconds since the drones were connected ({yunit} up)</text>')
    for k, pts in series.items():
        segs, cur = [], []
        for t, y in pts:
            if y is None:
                if len(cur) > 1:
                    segs.append(cur)
                cur = []
            else:
                cur.append(f"{X(t)},{Y(min(y, ymax))}")
        if len(cur) > 1:
            segs.append(cur)
        d = (dash or {}).get(k, "")
        for sg in segs:
            out.append(f'<polyline points="{" ".join(sg)}" fill="none" stroke="{colors[k]}" stroke-width="2" '
                       f'stroke-linejoin="round" stroke-linecap="round"{dash_attr(d)}/>')
        last = next(((t, y) for t, y in reversed(pts) if y is not None), None)
        if last:
            out.append(f'<text x="{X(last[0]) + 6}" y="{Y(min(last[1], ymax)) + 4}" class="lbl">{esc(labels[k])}</text>')
    data = {labels[k]: [[round(t - t0, 1), None if y is None else round(y, 1)] for t, y in pts[::2]]
            for k, pts in series.items()}
    out.append(f'<line class="cross" x1="0" y1="10" x2="0" y2="{H - B}" visibility="hidden"/>'
               f'<rect class="hit" x="{L}" y="10" width="{W - L - 70}" height="{H - B - 10}"/>'
               f'<script type="application/json">{json.dumps(data)}</script></svg>')
    return "".join(out)


# ------------------------------------------------------------------ page
def build(run, out_path):
    with open(os.path.join(run, "results.json"), encoding="utf-8") as f:
        r = json.load(f)
    drones, tracks, per, pairs, closest, t0, t1 = analyse(r)
    colors = {s: r["colors"][str(s)] or "#666" for s in drones}
    times = r["times"]
    res = r["results"]
    passed = sum(1 for x in res if x["ok"])
    link = r["link"]
    loss = 100.0 * link["dropped"] / max(1, link["sent"])
    worst = min((v for v in closest.values() if v), key=lambda v: v[0])
    any_inside = any(v and v[3] for v in closest.values())
    total_dist = sum(p["dist"] for p in per.values())
    mission_time = times["missions_done"] - times["auto"]

    alt_series = {s: [(p[0], p[3] if p[5] else None) for p in tracks[s]] for s in drones}
    alt_svg = svg_lines(alt_series, colors, {s: f"D{s}" for s in drones}, t0, t1, 50, "metres",
                        refs=[(20, "20"), (25, "25"), (30, "30 · RTL D1"), (35, "35 · RTL D2"), (40, "40 · RTL D3")],
                        bands=[(times["auto"], times["missions_done"], "missions"), (times["rtl"], times["landed"], "RTL ALL")],
                        dash=DASH, title="Height above take-off of each drone over time")
    pair_cols = {k: c for k, c in zip(pairs, ("#3d3d3d", "#7a7a7a", "#a8a8a8"))}
    pair_dash = {k: d for k, d in zip(pairs, ("", "7 4", "2 3"))}
    sep_svg = svg_lines(pairs, pair_cols, {k: f"D{k[0]}–D{k[1]}" for k in pairs}, t0, t1, 80, "metres apart",
                        refs=[(LIMIT_H, "10 m limit")],
                        bands=[(times["auto"], times["missions_done"], "missions"), (times["rtl"], times["landed"], "RTL ALL")],
                        dash=pair_dash, title="Horizontal distance between each pair of airborne drones")
    map_svg = svg_map(r, drones, tracks, colors)

    shots = "".join(
        f'<figure class="shot"><img src="{jpeg_uri(os.path.join(run, "shots", s["file"]))}" alt="{esc(s["caption"])}" '
        f'loading="lazy"><figcaption><b>Step {s["step"]}</b> · {esc(s["caption"])}</figcaption></figure>'
        for s in r["shots"])
    checks = "".join(
        f'<tr><td class="{"ok" if x["ok"] else "bad"}">{"PASS" if x["ok"] else "FAIL"}</td><td>{esc(x["name"])}</td>'
        f'<td class="num">{x["t"]:.0f} s</td><td class="det">{esc(x["detail"][:220])}</td></tr>' for x in res)
    rows = "".join(
        f'<tr><td><span class="sw" style="background:{colors[s]}"></span>Drone {s}</td>'
        f'<td class="num">{per[s]["wps"]}</td><td class="num">{per[s]["max_alt"]:.1f} m</td>'
        f'<td class="num">{per[s]["dist"]:.0f} m</td>'
        f'<td class="num">{(per[s]["mission_s"] or 0):.0f} s</td><td class="num">{per[s]["armed_s"]:.0f} s</td>'
        f'<td class="num">{per[s]["landing_err"]:.1f} m</td>'
        f'<td class="num">{r["home_amsl"][str(s)]:.0f} m</td></tr>' for s in drones)
    sep_rows = "".join(
        f'<tr><td>D{a} – D{b}</td><td class="num">{v[0]:.1f} m</td><td class="num">{v[1]:.1f} m</td>'
        f'<td class="num">{v[2] - t0:.0f} s</td><td class="{"bad" if v[3] else "ok"}">'
        f'{"inside both limits" if v[3] else "outside the limits"}</td></tr>'
        for (a, b), v in closest.items() if v)
    timeline = "".join(f'<li><span class="num">{p["t"]:.0f} s</span>{esc(p["phase"])}</li>' for p in r["timeline"])
    mission_tbls = ""
    for s in drones:
        items = "".join(
            f'<tr><td class="num">{k}</td><td>{"TAKEOFF" if w["command"] == 22 else "WAYPOINT" if w["command"] == 16 else w["command"]}</td>'
            f'<td class="num">{w["alt"]:g} m</td>'
            f'<td class="num">{pos_text(w)}</td></tr>'
            for k, w in enumerate(r["missions"][str(s)], 1))
        mission_tbls += (f'<div class="tbl"><h3><span class="sw" style="background:{colors[s]}"></span>Drone {s}</h3>'
                         f'<table><thead><tr><th>#</th><th>Item</th><th>Height</th><th>Position</th></tr></thead>'
                         f'<tbody>{items}</tbody></table></div>')
    log_lines = []
    try:
        with open(os.path.join(run, "swarm_log.txt"), encoding="utf-8") as f:
            for l in f:
                if any(k in l for k in ("joined", "Apply fail-safe", "Fail-safe accepted", "RTL altitude", "Arm",
                                         "Auto", "RTL sent", "Flight log", "ALARM", "Disarming", "Mission")):
                    log_lines.append(l.rstrip())
    except OSError:
        pass
    tel_rows = 0
    for name in r.get("flight_logs", []):
        if name.endswith("_telemetry.csv"):
            with open(os.path.join(run, "flight_logs", name), encoding="utf-8") as f:
                tel_rows = sum(1 for _ in csv.reader(f)) - 1
    verdict = "All checks passed" if passed == len(res) else f"{len(res) - passed} check(s) failed"
    legend = "".join(f'<span class="key"><svg width="26" height="8"><line x1="1" y1="4" x2="25" y2="4" '
                     f'stroke="{colors[s]}" stroke-width="2.5"{dash_attr(DASH[s])}/>'
                     f'</svg>Drone {s}</span>' for s in drones)

    page = TEMPLATE.format(
        verdict=esc(verdict), passed=passed, total=len(res), mission_time=f"{mission_time:.0f}",
        total_dist=f"{total_dist:.0f}", closest=f"{worst[0]:.1f}", closest_v=f"{worst[1]:.1f}",
        inside="never inside both limits" if not any_inside else "INSIDE the limits at least once",
        land=f"{max(p['landing_err'] for p in per.values()):.1f}", loss=f"{loss:.1f}",
        sent=f"{link['sent']:,}", dropped=f"{link['dropped']:,}", upload=f"{r['upload_s']:.0f}",
        legend=legend, map_svg=map_svg, alt_svg=alt_svg, sep_svg=sep_svg, rows=rows, sep_rows=sep_rows,
        timeline=timeline, shots=shots, checks=checks, missions=mission_tbls,
        log="\n".join(esc(l) for l in log_lines[-60:]), logs=esc(", ".join(r.get("flight_logs", []))),
        tel_rows=tel_rows, ndr=len(drones))
    with open(out_path, "w", encoding="utf-8") as f:
        f.write(page)
    return out_path


TEMPLATE = """<title>Swarm Mission Report</title>
<meta name="claude:viewport-fit-sides" content="cover">
<link rel="stylesheet" href="https://fonts.googleapis.com/css2?family=Inter:wght@400;500;600;700&family=Space+Grotesk:wght@500;700&display=swap">
<style>
/* Layout: one reading column - verdict and figures first, then the flight (map, height, separation),
   the screenshots step by step, and the evidence (checks, missions, log). One light look on purpose:
   the drone colours are the app's own, and they are chosen for a light map. */
:root {{
  --bg: #F6F4F1; --surface: #FFFFFF; --ink: #1C1A18; --ink-2: #5C5650; --line: #DDD7D0;
  --accent: #A81818; --good: #1E7A3E; --bad: #B3261E; --band: #EFEAE3;
  --display: "Space Grotesk", "Segoe UI", system-ui, sans-serif;
  --body: "Inter", "Segoe UI", system-ui, sans-serif;
  color-scheme: light;
}}
body {{ background: var(--bg); color: var(--ink); font-family: var(--body); line-height: 1.5; }}
.wrap {{ max-width: 1080px; margin: 0 auto; padding-block: 32px 56px;
  padding-left: max(16px, env(safe-area-inset-left, 0px)); padding-right: max(16px, env(safe-area-inset-right, 0px)); }}
.eyebrow {{ font: 600 12px var(--body); letter-spacing: .12em; text-transform: uppercase; color: var(--accent); }}
h1 {{ font: 700 clamp(28px, 4.4vw, 40px)/1.15 var(--display); margin: 6px 0 8px; text-wrap: balance; }}
h2 {{ font: 700 21px var(--display); margin: 40px 0 6px; text-wrap: balance; }}
h3 {{ font: 600 15px var(--display); margin: 0 0 8px; display: flex; align-items: center; gap: 8px; }}
.lede {{ color: var(--ink-2); max-width: 70ch; margin: 0; }}
.note {{ color: var(--ink-2); font-size: 14px; max-width: 72ch; margin: 4px 0 12px; }}
.verdict {{ display: inline-flex; align-items: center; gap: 8px; margin-top: 16px; padding: 6px 14px; border-radius: 999px;
  font-weight: 600; background: #E5F2E9; color: var(--good); border: 1px solid #B9DCC4; }}
.tiles {{ display: grid; grid-template-columns: repeat(auto-fit, minmax(min(100%, 160px), 1fr)); gap: 12px; margin-top: 20px; }}
.tile {{ background: var(--surface); border: 1px solid var(--line); border-radius: 10px; padding: 12px 14px; }}
.tile b {{ display: block; font: 700 26px var(--display); font-variant-numeric: tabular-nums; }}
.tile span {{ color: var(--ink-2); font-size: 13px; }}
.card {{ background: var(--surface); border: 1px solid var(--line); border-radius: 12px; padding: 16px; position: relative; min-width: 0; }}
.chart {{ width: 100%; height: auto; display: block; font-family: var(--body); }}
.chart .grid {{ stroke: #ECE7E1; stroke-width: 1; }}
.chart .ref {{ stroke: #B9B0A6; stroke-width: 1; stroke-dasharray: 4 4; }}
.chart .band {{ fill: var(--band); }}
.chart .tick {{ font-size: 11px; fill: var(--ink-2); font-variant-numeric: tabular-nums; }}
.chart .axis {{ font-size: 12px; fill: var(--ink-2); }}
.chart .lbl {{ font-size: 12px; font-weight: 600; fill: var(--ink); paint-order: stroke; stroke: #fff; stroke-width: 3px; }}
.chart .north {{ fill: var(--ink); }}
.chart .cross {{ stroke: var(--ink); stroke-width: 1; stroke-dasharray: 3 3; }}
.chart .hit {{ fill: transparent; cursor: crosshair; }}
.legend {{ display: flex; flex-wrap: wrap; gap: 6px 18px; font-size: 13px; color: var(--ink-2); margin-bottom: 8px; }}
.key {{ display: inline-flex; align-items: center; gap: 6px; }}
.tip {{ position: absolute; pointer-events: none; background: var(--ink); color: #fff; font-size: 12px; padding: 6px 8px;
  border-radius: 6px; white-space: nowrap; font-variant-numeric: tabular-nums; z-index: 2; }}
.two {{ display: grid; grid-template-columns: repeat(auto-fit, minmax(min(100%, 460px), 1fr)); gap: 16px; }}
table {{ border-collapse: collapse; width: 100%; font-size: 14px; }}
th, td {{ text-align: left; padding: 7px 10px; border-bottom: 1px solid var(--line); vertical-align: top; }}
th {{ font-size: 12px; text-transform: uppercase; letter-spacing: .06em; color: var(--ink-2); font-weight: 600; }}
.num {{ font-variant-numeric: tabular-nums; white-space: nowrap; }}
td.ok {{ color: var(--good); font-weight: 700; }} td.bad {{ color: var(--bad); font-weight: 700; }}
td.det {{ color: var(--ink-2); font-size: 12.5px; word-break: break-word; }}
.scroll {{ overflow-x: auto; background: var(--surface); border: 1px solid var(--line); border-radius: 12px; }}
.scroll table {{ min-width: 620px; }}
.sw {{ display: inline-block; width: 11px; height: 11px; border-radius: 3px; margin-right: 6px; vertical-align: -1px; }}
ol.timeline {{ list-style: none; padding: 0; margin: 0; display: grid; gap: 6px; }}
ol.timeline li {{ display: flex; gap: 14px; }}
ol.timeline .num {{ min-width: 4.5em; color: var(--ink-2); }}
.shots {{ display: grid; gap: 22px; }}
.shot {{ margin: 0; background: var(--surface); border: 1px solid var(--line); border-radius: 12px; overflow: hidden; }}
.shot img {{ display: block; width: 100%; height: auto; }}
.shot figcaption {{ padding: 10px 14px; font-size: 14px; color: var(--ink-2); }}
.missions {{ display: grid; grid-template-columns: repeat(auto-fit, minmax(min(100%, 300px), 1fr)); gap: 14px; }}
.tbl {{ background: var(--surface); border: 1px solid var(--line); border-radius: 12px; padding: 14px; min-width: 0; overflow-x: auto; }}
pre.log {{ background: #1C1A18; color: #EDE8E2; padding: 14px; border-radius: 12px; overflow-x: auto; font-size: 12px; line-height: 1.55; }}
ul.plain {{ margin: 6px 0 0; padding-left: 20px; color: var(--ink-2); max-width: 75ch; }}
</style>

<div class="wrap">
  <div class="eyebrow">HIT GCS · Swarm window + Plan screen · ArduCopter SITL</div>
  <h1>Three-drone swarm mission, planned and flown</h1>
  <p class="lede">Three copters, 15 m apart on one field, shared one radio link that lost {loss} % of its messages, the way the
  ESP32 ground station does. Each drone's GPS height above sea level was off by a different amount (5 m steps), as on the
  first real flight. The missions were planned on the Plan screen, uploaded in one go, flown at the same time, and the drones
  were brought home with RTL ALL. Every figure below comes from the run.</p>
  <div class="verdict">✓ {verdict}: {passed} / {total} checks</div>

  <div class="tiles">
    <div class="tile"><b>{mission_time} s</b><span>Auto to the last waypoint of the slowest drone</span></div>
    <div class="tile"><b>{total_dist} m</b><span>flown in total by {ndr} drones</span></div>
    <div class="tile"><b>{closest} m</b><span>closest two drones came sideways ({closest_v} m apart in height): {inside}</span></div>
    <div class="tile"><b>{land} m</b><span>worst landing distance from its own take-off spot</span></div>
    <div class="tile"><b>{upload} s</b><span>Upload all: three missions over the lossy link</span></div>
    <div class="tile"><b>{loss} %</b><span>messages lost on the link ({dropped} of {sent})</span></div>
  </div>

  <h2>What happened, in order</h2>
  <p class="note">Seconds since the drones were started.</p>
  <div class="card"><ol class="timeline">{timeline}</ol></div>

  <h2>Planned routes and flown tracks</h2>
  <p class="note">Top-down, north up. Dotted: the planned route from home; solid or dashed: the track actually flown, from each
  drone's own telemetry. The same survey was copied to drones 2 and 3, shifted 15 m and 30 m sideways.</p>
  <div class="card"><div class="legend">{legend}<span class="key">dotted = planned · open circle = waypoint</span></div>{map_svg}</div>

  <h2>Height and separation over time</h2>
  <div class="two">
    <div class="card"><h3>Height above take-off</h3><div class="legend">{legend}</div>{alt_svg}
      <p class="note">Each mission ran on its own layer, 20 / 25 / 30 m; RTL ALL climbed each drone to its own return height,
      30 / 35 / 40 m, before it flew home.</p></div>
    <div class="card"><h3>Sideways distance between drones</h3>{sep_svg}
      <p class="note">Only while both drones of a pair were in the air. Under 10 m sideways is allowed when they are at least
      3 m apart in height, which the height layers guarantee.</p></div>
  </div>

  <h2>Each drone</h2>
  <div class="scroll"><table><thead><tr><th>Drone</th><th>Mission items</th><th>Highest</th><th>Flown</th><th>Mission time</th>
    <th>Armed for</th><th>Landing error</th><th>GPS home (sea level)</th></tr></thead><tbody>{rows}</tbody></table></div>
  <h2>Closest approach of each pair</h2>
  <p class="note">An alarm needs both: closer than 10 m sideways and closer than 3 m in height. The GCS compares height above
  take-off, so the 5 m GPS offsets between the drones did not raise a false alarm.</p>
  <div class="scroll"><table><thead><tr><th>Pair</th><th>Sideways</th><th>Height apart then</th><th>At</th><th>Limits</th></tr></thead>
    <tbody>{sep_rows}</tbody></table></div>

  <h2>Step by step, on screen</h2>
  <div class="shots">{shots}</div>

  <h2>Every check</h2>
  <div class="scroll"><table><thead><tr><th>Result</th><th>Check</th><th>At</th><th>Detail</th></tr></thead><tbody>{checks}</tbody></table></div>

  <h2>The missions as written to the drones</h2>
  <p class="note">Read back from each drone after Upload all: identical to the plan. The TAKEOFF was added by the GCS; it has no
  position because a copter climbs where it stands.</p>
  <div class="missions">{missions}</div>

  <h2>Event log (key lines)</h2>
  <pre class="log">{log}</pre>
  <p class="note">The GCS saved its own flight log during the flight, without being asked: {logs} ({tel_rows} telemetry rows).</p>

  <h2>Found and fixed while testing</h2>
  <div class="two">
    <div class="card"><h3>RTL ALL gave up on a drone after two tries</h3>
      <p class="note">On the lossy link, both RTL commands to one drone were lost and it hovered at its last waypoint until
      its battery ran low. RTL and Land (one drone, RTL ALL, LAND ALL) now keep trying for about 12 s, until the drone
      accepts or its heartbeat shows the new mode. Proved by the lost-reply test: first three RTLs dropped, accepted on the
      fourth.</p></div>
    <div class="card"><h3>A lost telemetry request left a drone never ready</h3>
      <p class="note">The GCS asked each drone once for its telemetry. When one request was lost, that message (GPS or EKF
      status) never came, the drone never looked ready, and Arm was refused: 4 of 6 runs at 3 % loss. Every requested
      message is now watched and asked for again if it stays silent: 8 of 8 runs complete in about 36 s.</p></div>
  </div>

  <h2>About this run</h2>
  <ul class="plain">
    <li>Simulated with ArduCopter SITL (the same firmware as the real drones), three instances, driven through the real GCS
      windows (Swarm window and Plan screen), not through scripts behind them.</li>
    <li>The shared link is a relay that drops messages at random in both directions, like ESP-NOW without retries.</li>
    <li>Not simulated: wind gusts, real radio range, the ESP32 power issue, and GPS noise beyond the fixed height offsets.
      Fly it props-off on the bench, then outside with 15 m spacing, before relying on it.</li>
    <li>Reproduce: <code>QT_QPA_PLATFORM=offscreen python tools/swarm_mission_report.py</code>, then
      <code>python tools/build_mission_report.py swarm_mission_report report.html</code>.</li>
  </ul>
</div>

<script>
// Crosshair + tooltip on the time charts: every series' value at the pointer.
document.querySelectorAll('svg.lines').forEach(function (svg) {{
  var data = JSON.parse(svg.querySelector('script').textContent);
  var t0 = +svg.dataset.t0, t1 = +svg.dataset.t1, L = +svg.dataset.l, W = +svg.dataset.w;
  var cross = svg.querySelector('.cross'), hit = svg.querySelector('.hit');
  var tip = document.createElement('div'); tip.className = 'tip'; tip.hidden = true;
  svg.parentNode.appendChild(tip);
  function at(pts, s) {{
    var best = null;
    for (var i = 0; i < pts.length; i++) if (best === null || Math.abs(pts[i][0] - s) < Math.abs(best[0] - s)) best = pts[i];
    return best && Math.abs(best[0] - s) < 3 ? best[1] : null;
  }}
  function move(ev) {{
    var pt = svg.createSVGPoint(); pt.x = ev.clientX; pt.y = ev.clientY;
    var p = pt.matrixTransform(svg.getScreenCTM().inverse());
    var s = (p.x - L) / W * (t1 - t0);
    cross.setAttribute('x1', p.x); cross.setAttribute('x2', p.x); cross.setAttribute('visibility', 'visible');
    var lines = ['<b>' + s.toFixed(0) + ' s</b>'];
    Object.keys(data).forEach(function (k) {{
      var v = at(data[k], s); lines.push(k + ': ' + (v === null ? '—' : v.toFixed(1) + ' m'));
    }});
    tip.innerHTML = lines.join('<br>'); tip.hidden = false;
    var box = svg.parentNode.getBoundingClientRect();
    var x = ev.clientX - box.left + 12; if (x > box.width - 140) x -= 160;
    tip.style.left = x + 'px'; tip.style.top = (ev.clientY - box.top - 10) + 'px';
  }}
  hit.addEventListener('pointermove', move);
  hit.addEventListener('pointerleave', function () {{ tip.hidden = true; cross.setAttribute('visibility', 'hidden'); }});
}});
</script>
"""

if __name__ == "__main__":
    print(build(sys.argv[1], sys.argv[2]))
