#!/usr/bin/env python3
"""Build README diagrams from the measurements in RESULTS{,_ROS2}.md."""
import os
import random

OUT = os.path.dirname(os.path.abspath(__file__))

SANS = ("'Inter','SF Pro Display',-apple-system,BlinkMacSystemFont,'Segoe UI',"
        "'PingFang SC','Hiragino Sans GB','Microsoft YaHei','Noto Sans CJK SC',"
        "'Noto Sans SC',Helvetica,Arial,sans-serif")
MONO = "ui-monospace,SFMono-Regular,'SF Mono',Menlo,Consolas,'Liberation Mono',monospace"

# ---------------------------------------------------------------- palettes
STAGE = dict(bg0="#04060c", bg1="#0a0f1e", text="#f5f7fb", sub="#a3acbf", faint="#a3acbf",
             line="#1c2233", blue="#4ea1ff", cyan="#38d3f5", violet="#9b8cff", orange="#ff7a45")

def esc(s):
    return str(s).replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


def T(x, y, s, size, fill, weight=400, anchor="start", family=SANS, extra=""):
    return (f'<text x="{x:.1f}" y="{y:.1f}" font-family="{family}" font-size="{size}" '
            f'font-weight="{weight}" fill="{fill}" text-anchor="{anchor}" {extra}>{esc(s)}</text>')


def svg_open(w, h, label):
    return (f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" '
            f'viewBox="0 0 {w} {h}" role="img" aria-label="{esc(label)}">')


def timing():
    W, H = 1280, 290
    CYCLE = 7.0                # seconds per loop
    SWEEP = 5.0                # playhead sweep duration
    x0, x1 = 330, 1190         # timeline
    n_win = 5
    px = lambda ms: x0 + (x1 - x0) * ms / n_win
    frac = lambda ms: (ms / n_win) * (SWEEP / CYCLE)       # time fraction in the loop

    rng = random.Random(11)
    pts = []
    for w in range(n_win):
        for _ in range(10 + rng.randint(-1, 2)):
            pts.append(round(w + rng.uniform(0.05, 0.95), 3))
    pts.sort()
    stamps = sorted(set(round(p, 2) for p in pts))

    s = [svg_open(W, H, "Batch-LIO: LiDAR-inertial odometry, one millisecond at a time"), "<defs>",
         f'<linearGradient id="bg" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="{STAGE["bg1"]}"/>'
         f'<stop offset="1" stop-color="{STAGE["bg0"]}"/></linearGradient>',
         '<radialGradient id="glow" cx="0.5" cy="0" r="0.75"><stop offset="0" stop-color="#2b5cff" stop-opacity="0.45"/>'
         '<stop offset="0.55" stop-color="#2b5cff" stop-opacity="0.06"/><stop offset="1" stop-color="#2b5cff" stop-opacity="0"/></radialGradient>',
         '<linearGradient id="head" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="#ffffff" stop-opacity="0"/>'
         '<stop offset="0.5" stop-color="#ffffff" stop-opacity="0.9"/><stop offset="1" stop-color="#ffffff" stop-opacity="0"/></linearGradient>',
         '<pattern id="dots" width="28" height="28" patternUnits="userSpaceOnUse">'
         '<circle cx="1.5" cy="1.5" r="1.1" fill="#ffffff" fill-opacity="0.05"/></pattern>',
         '<filter id="soft" x="-50%" y="-50%" width="200%" height="200%"><feGaussianBlur stdDeviation="6"/></filter>',
         "</defs>",
         f'<rect width="{W}" height="{H}" rx="24" fill="url(#bg)"/>',
         f'<rect width="{W}" height="{H}" rx="24" fill="url(#dots)"/>',
         f'<rect width="{W}" height="{H}" rx="24" fill="url(#glow)"/>']

    # stage panel
    py0 = 14
    s.append(f'<rect x="60" y="{py0}" width="{W - 120}" height="262" rx="18" fill="#ffffff" fill-opacity="0.025" '
             f'stroke="#ffffff" stroke-opacity="0.08"/>')

    def appear(ms, lo=0.18):
        f = frac(ms)
        return (f'<animate attributeName="opacity" dur="{CYCLE}s" repeatCount="indefinite" '
                f'values="{lo};{lo};1;1;{lo}" keyTimes="0;{f:.4f};{f + 0.004:.4f};0.94;1"/>')

    # lane A: Point-LIO
    ya = py0 + 82
    s.append(T(96, ya - 6, "Point‑LIO", 27, STAGE["text"], 700))
    s.append(T(96, ya + 22, f"{len(stamps)} updates / 5 ms", 18, STAGE["sub"], 500))
    s.append(f'<line x1="{x0}" y1="{ya}" x2="{x1}" y2="{ya}" stroke="#ffffff" stroke-opacity="0.12" stroke-width="1.5"/>')
    for u in stamps:
        f = frac(u)
        s.append(f'<rect x="{px(u) - 1.2:.1f}" y="{ya - 30}" width="2.4" height="16" rx="1.2" fill="{STAGE["orange"]}" opacity="0.6">'
                 f'<animate attributeName="opacity" dur="{CYCLE}s" repeatCount="indefinite" '
                 f'values="0.15;0.15;1;0.45;0.45;0.15" keyTimes="0;{f:.4f};{f + 0.004:.4f};{f + 0.05:.4f};0.94;1"/></rect>')
    for p in pts:
        s.append(f'<circle cx="{px(p):.1f}" cy="{ya}" r="4" fill="#c7cede" opacity="0.6">{appear(p)}</circle>')

    # lane B: Batch-LIO
    yb = py0 + 196
    s.append(T(96, yb - 6, "Batch‑LIO", 27, STAGE["text"], 700))
    s.append(T(96, yb + 22, f"{n_win} updates / 5 ms", 18, STAGE["sub"], 500))
    for w in range(n_win):
        a, b = px(w) + 5, px(w + 1) - 5
        fe = frac(w + 1)
        fs = frac(w)
        s.append(f'<rect x="{a:.1f}" y="{yb - 24}" width="{b - a:.1f}" height="48" rx="24" fill="{STAGE["blue"]}" '
                 f'fill-opacity="0.04" stroke="{STAGE["blue"]}" stroke-opacity="0.35" stroke-width="1.2">'
                 f'<animate attributeName="fill-opacity" dur="{CYCLE}s" repeatCount="indefinite" '
                 f'values="0.04;0.04;0.10;0.26;0.14;0.14;0.04" '
                 f'keyTimes="0;{fs:.4f};{fs + 0.004:.4f};{fe:.4f};{fe + 0.06:.4f};0.94;1"/>'
                 f'<animate attributeName="stroke-opacity" dur="{CYCLE}s" repeatCount="indefinite" '
                 f'values="0.35;0.35;1;0.6;0.6;0.35" keyTimes="0;{fe:.4f};{fe + 0.004:.4f};{fe + 0.06:.4f};0.94;1"/></rect>')
        # one update per window: a pulse at the window end
        cx = b
        s.append(f'<circle cx="{cx:.1f}" cy="{yb - 38}" r="6" fill="none" stroke="{STAGE["cyan"]}" stroke-width="2" opacity="0">'
                 f'<animate attributeName="r" dur="{CYCLE}s" repeatCount="indefinite" values="6;6;22;22" '
                 f'keyTimes="0;{fe:.4f};{fe + 0.07:.4f};1"/>'
                 f'<animate attributeName="opacity" dur="{CYCLE}s" repeatCount="indefinite" values="0;0;0.9;0;0" '
                 f'keyTimes="0;{fe:.4f};{fe + 0.004:.4f};{fe + 0.07:.4f};1"/></circle>')
        s.append(f'<path d="M{cx - 7:.1f},{yb - 44} L{cx + 7:.1f},{yb - 44} L{cx:.1f},{yb - 32} Z" fill="{STAGE["cyan"]}" opacity="0.6">'
                 f'<animate attributeName="opacity" dur="{CYCLE}s" repeatCount="indefinite" values="0.2;0.2;1;1;0.2" '
                 f'keyTimes="0;{fe:.4f};{fe + 0.004:.4f};0.94;1"/></path>')
    for p in pts:
        s.append(f'<circle cx="{px(p):.1f}" cy="{yb}" r="4" fill="{STAGE["blue"]}" opacity="0.6">{appear(p, 0.2)}</circle>')

    # time axis
    yt = py0 + 244
    for w in range(n_win + 1):
        s.append(T(px(w), yt, f"{w} ms", 16, STAGE["faint"], 500, "middle"))

    # playhead
    fend = SWEEP / CYCLE
    s.append(f'<g opacity="0"><rect x="-1" y="{py0 + 34}" width="2" height="196" fill="url(#head)"/>'
             f'<rect x="-6" y="{py0 + 34}" width="12" height="196" fill="url(#head)" opacity="0.35" filter="url(#soft)"/>'
             f'<animateTransform attributeName="transform" type="translate" dur="{CYCLE}s" repeatCount="indefinite" '
             f'values="{x0} 0;{x1} 0;{x1} 0" keyTimes="0;{fend:.4f};1"/>'
             f'<animate attributeName="opacity" dur="{CYCLE}s" repeatCount="indefinite" values="0;1;1;0;0" '
             f'keyTimes="0;0.02;{fend:.4f};{fend + 0.04:.4f};1"/></g>')
    s.append("</svg>")
    return "\n".join(s)


def speedup(lang):
    """Each pair uses its own point-wise baseline as 100%."""
    zh = lang == "zh"
    s = [svg_open(1100, 350, "Point-LIO / Batch-LIO"),
         '<rect width="1100" height="350" rx="18" fill="#081426"/>']
    s.append(T(38, 53, "每帧平均耗时" if zh else "Mean time per frame", 27, "#edf6ff", 700))
    for x, title, color in [(620, "Point-LIO", "#83a1c9"), (840, "Batch-LIO", "#51edd0")]:
        s.append(f'<circle cx="{x}" cy="45" r="7" fill="{color}"/>')
        s.append(T(x+17, 53, title, 22, color, 700))
    for i, (name, ros, base, batch) in enumerate([
        ("outdoor_run", "ROS 2", 2.56, 0.54),
        ("quick-shack", "ROS 2", 12.42, 3.51),
        ("HKU_MB", "ROS 1", 16.21, 4.56),
    ]):
        y = 89 + i * 85
        s.append(T(38, y+19, name, 24, "#e6f3ff", 700))
        s.append(T(38, y+45, ros, 17, "#9bb0c9", family=MONO))
        for dy, value, color in [(0, base, "#83a1c9"), (29, batch, "#51edd0")]:
            length = 520 * value / base
            s.append(f'<rect x="248" y="{y+dy}" width="{length:.2f}" height="16" rx="4" fill="{color}"/>')
            s.append(T(264+length, y+dy+15, f"{value:.2f} ms", 19, color, 500, family=MONO))
        s.append(T(1058, y+37, f"{base/batch:.1f}×", 43, "#ffffff", 800, "end"))
    return "\n".join(s + ["</svg>"])


FONT = "-apple-system,BlinkMacSystemFont,'Segoe UI','Noto Sans',Helvetica,Arial,sans-serif"
MONO = "ui-monospace,SFMono-Regular,'SF Mono',Menlo,Consolas,monospace"

THEMES = {
    "light": dict(bg0="#ffffff", bg1="#f3f6fa", text="#1f2328", muted="#59636e",
                  line="#d0d7de", grid="#e6eaef", base="#8c959f", accent="#0969da",
                  accent_fill="#ddf4ff", update="#bc4c00", box="#ffffff", box_line="#d0d7de"),
    "dark": dict(bg0="#0d1117", bg1="#161b22", text="#e6edf3", muted="#9198a1",
                 line="#30363d", grid="#21262d", base="#6e7681", accent="#4493f8",
                 accent_fill="#102a52", update="#f0883e", box="#161b22", box_line="#3d444d"),
}


def text(x, y, s, size, fill, weight=400, anchor="start", family=FONT, extra=""):
    return (f'<text x="{x}" y="{y}" font-family="{family}" font-size="{size}" '
            f'font-weight="{weight}" fill="{fill}" text-anchor="{anchor}" {extra}>{esc(s)}</text>')


# -------------------------------------------------------------- pipeline
def pipeline(t):
    W, H = 1280, 330
    s = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" '
         f'role="img" aria-label="Batch-LIO per-window pipeline">',
         '<defs>'
         f'<marker id="ar" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="8" markerHeight="8" orient="auto-start-reverse">'
         f'<path d="M0,0 L10,5 L0,10 Z" fill="{t["muted"]}"/></marker>'
         f'<marker id="ara" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="8" markerHeight="8" orient="auto-start-reverse">'
         f'<path d="M0,0 L10,5 L0,10 Z" fill="{t["accent"]}"/></marker>'
         '</defs>',
         f'<rect width="{W}" height="{H}" rx="18" fill="{t["bg0"]}" stroke="{t["line"]}"/>']

    by, bh, bw, gap = 150, 104, 180, 36
    x = 40
    boxes = [
        ("LiDAR scan", "irregular per‑point", "timestamps", False),
        ("1 ms windows", "group points in", "short intervals", True),
        ("In‑window de‑skew", "p′ = Exp(ωΔt)·p", "+ R_Iᵀ·v·Δt", True),
        ("KNN + plane fit", "per point, OpenMP", "(batch_omp)", True),
        ("One IEKF update", "row‑stacked residuals", "per window", True),
    ]
    centers = []
    for title, l1, l2, new in boxes:
        stroke = t["accent"] if new else t["box_line"]
        fill = t["accent_fill"] if new else t["box"]
        s.append(f'<rect x="{x}" y="{by}" width="{bw}" height="{bh}" rx="12" fill="{fill}" stroke="{stroke}" stroke-width="1.5"/>')
        s.append(text(x + bw / 2, by + 36, title, 17, t["text"], 700, "middle"))
        fam = MONO if "=" in l1 else FONT
        s.append(text(x + bw / 2, by + 64, l1, 14, t["muted"], 500, "middle", fam))
        s.append(text(x + bw / 2, by + 85, l2, 14, t["muted"], 500, "middle", MONO if "(" in l2 or "·" in l2 else FONT))
        centers.append(x + bw / 2)
        x += bw + gap
    # arrows between boxes
    for i in range(len(boxes) - 1):
        xa = 40 + (i + 1) * bw + i * gap + 4
        s.append(f'<line x1="{xa}" y1="{by + bh / 2}" x2="{xa + gap - 8}" y2="{by + bh / 2}" '
                 f'stroke="{t["muted"]}" stroke-width="1.8" marker-end="url(#ar)"/>')
    # map box (right end)
    mx = 40 + 5 * (bw + gap) - gap + 30
    xu = 40 + 5 * bw + 4 * gap + 4
    s.append(f'<line x1="{xu}" y1="{by + bh / 2}" x2="{mx - 4}" y2="{by + bh / 2}" '
             f'stroke="{t["muted"]}" stroke-width="1.8" marker-end="url(#ar)"/>')
    s.append(f'<rect x="{mx}" y="{by}" width="{W - 40 - mx}" height="{bh}" rx="12" fill="{t["box"]}" stroke="{t["box_line"]}" stroke-width="1.5"/>')
    s.append(text((mx + W - 40) / 2, by + 44, "iVox map", 17, t["text"], 700, "middle"))
    s.append(text((mx + W - 40) / 2, by + 70, "insert", 14, t["muted"], 500, "middle"))
    # state box on top feeding de-skew
    sx, sy, sw, sh = centers[2] - 150, 30, 300, 62
    s.append(f'<rect x="{sx}" y="{sy}" width="{sw}" height="{sh}" rx="12" fill="{t["box"]}" stroke="{t["box_line"]}" stroke-width="1.5"/>')
    s.append(text(sx + sw / 2, sy + 27, "EKF state (IMU‑propagated)", 16, t["text"], 700, "middle"))
    s.append(text(sx + sw / 2, sy + 49, "ω, v, R_I at window end", 14, t["muted"], 500, "middle", MONO))
    s.append(f'<line x1="{centers[2]}" y1="{sy + sh}" x2="{centers[2]}" y2="{by - 4}" stroke="{t["accent"]}" '
             f'stroke-width="1.8" stroke-dasharray="5 4" marker-end="url(#ara)"/>')
    # update -> state feedback
    s.append(f'<path d="M{centers[4]},{by} L{centers[4]},{sy + sh / 2} L{sx + sw + 4},{sy + sh / 2}" fill="none" '
             f'stroke="{t["muted"]}" stroke-width="1.6" marker-end="url(#ar)"/>')
    # map -> KNN feedback (below)
    yb = by + bh + 34
    s.append(f'<path d="M{(mx + W - 40) / 2},{by + bh} L{(mx + W - 40) / 2},{yb} L{centers[3]},{yb} L{centers[3]},{by + bh + 4}" '
             f'fill="none" stroke="{t["muted"]}" stroke-width="1.6" marker-end="url(#ar)"/>')
    s.append(text((centers[3] + (mx + W - 40) / 2) / 2, yb + 22, "nearest neighbours", 13, t["muted"], 500, "middle"))
    # legend
    s.append(f'<rect x="40" y="{H - 34}" width="16" height="16" rx="4" fill="{t["accent_fill"]}" stroke="{t["accent"]}"/>')
    s.append(text(64, H - 21, "changed or added vs Point‑LIO", 13, t["muted"]))
    s.append("</svg>")
    return "\n".join(s)


if __name__ == "__main__":
    for name, theme in THEMES.items():
        with open(os.path.join(OUT, f"pipeline-{name}.svg"), "w", encoding="utf-8") as f:
            f.write(pipeline(theme) + "\n")
    for name, markup in [("timing", timing()), ("speed-zh", speedup("zh")), ("speed-en", speedup("en"))]:
        with open(os.path.join(OUT, name + ".svg"), "w", encoding="utf-8") as f:
            f.write(markup + "\n")
