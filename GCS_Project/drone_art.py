"""The team's quadcopter artwork in a swarm drone's own colour.

assets/copter_spin.svg is the team's drawing: a body group (598 shaded grey
shapes and a blue status light) and four propeller groups, each spun by an
SVG animateTransform. For the swarm maps every drone is drawn in the colour
the GCS gave it (its card, trail and label colour):

  * the body and arms are re-shaded in that colour - each grey keeps its
    lightness, so the drawing keeps its shading - and the blue light and
    the dark propellers are left as drawn;
  * "spin": the drawing as given, propellers turning (used while flying);
  * "still": the same without the animation and the motion-blur discs.

The result is an image data URI, made once per colour and cached: the swarm
pages keep one copy per colour and every marker in that colour uses it.
"""
import base64
import functools
import os
import re

ASSETS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "assets")
_NUM = re.compile(r"-?\d+\.\d+")
_FILL = re.compile(r'fill="#([0-9A-Fa-f]{6})"')


def _hex(c):
    c = c.lstrip("#")
    return [int(c[i:i + 2], 16) for i in (0, 2, 4)]


@functools.lru_cache(maxsize=1)
def _source():
    """copter_spin.svg, with the path data rounded to whole units.

    The view box is 1660 units wide and the marker about 46 px, so a unit is
    under 0.03 px: rounding is invisible and halves the size of what each
    swarm page has to hold. Only path data is rounded (not opacities or
    gradient stops)."""
    with open(os.path.join(ASSETS, "copter_spin.svg"), encoding="utf-8") as f:
        svg = f.read()
    svg = re.sub(r'\s*role="img"|\s*aria-label="[^"]*"|<title>.*?</title>', "", svg, flags=re.S)
    return re.sub(r'd="([^"]*)"', lambda m: 'd="' + _NUM.sub(
        lambda n: str(round(float(n.group()))), m.group(1)) + '"', svg)


def _tint(svg, color):
    """Re-shade the body's greys in `color`, keeping each grey's lightness."""
    start, end = svg.index('<g id="body">'), svg.index('<g id="prop-TL">')
    body = svg[start:end]
    rgb = _hex(color)
    greys = [int(h[:2], 16) for h in _FILL.findall(body) if _is_grey(h)]
    lo, hi = min(greys), max(greys)

    def shade(m):
        h = m.group(1)
        if not _is_grey(h):
            return m.group(0)                   # the blue status light
        t = (int(h[:2], 16) - lo) / max(1, hi - lo)
        k = 0.35 + 0.85 * t                     # darkest outline -> dark shade, highlights -> bright
        return 'fill="#%02X%02X%02X"' % tuple(min(255, round(c * k)) for c in rgb)
    return svg[:start] + _FILL.sub(shade, body) + svg[end:]


def _is_grey(h):
    r, g, b = _hex(h)
    return max(r, g, b) - min(r, g, b) <= 20


def _still(svg):
    svg = re.sub(r"<animateTransform\b[^>]*/>", "", svg)
    svg = re.sub(r'<circle\b[^>]*fill="url\(#blur\)"[^>]*/>', "", svg)
    return re.sub(r"<defs>.*?</defs>", "", svg, flags=re.S)


def _uri(svg):
    return "data:image/svg+xml;base64," + base64.b64encode(svg.encode("utf-8")).decode("ascii")


@functools.lru_cache(maxsize=32)
def art_uris(color):
    """(still, spinning) data URIs of the drone drawn in `color` ('#RRGGBB')."""
    spin = _tint(_source(), color)
    return _uri(_still(spin)), _uri(spin)
