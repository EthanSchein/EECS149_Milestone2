#!/usr/bin/env python3
"""Draw a downloaded InspectionDrone flight: sensors, controller modes and
contract verdicts over time, as one self-contained HTML page.

    python3 ahover_ble.py --address <ADDR> log --csv flight1.csv   # or ahover_download_log.py over USB
    python3 insp_plot_flight.py flight1.csv                        # writes flight1.html
    python3 insp_plot_flight.py flight1.csv --open                 # ... and opens it in the browser

The page needs nothing installed and nothing online. Every panel shares the
time axis; move the pointer (or use the arrow keys) to read all values of one
step. From top to bottom:

  controller mode      which mode the core was in, one lane per mode
  contracts            one lane per assumption / guarantee: where it held,
                       where it did not, where it was not judged. These are the
                       judgements of insp_check_flight.py, step by step
  wall, floor          the margins the contracts were evaluated on, against
                       d_min, the standoff and the start distance (A9)
  velocities           the setpoint sent against the velocity estimate (G6)
  position, attitude   distance flown; roll, pitch, yaw against their limits
  battery, flow, age   the A6 inputs, and how old each reading was when used

It also reads a CSV captured with `ahover_ble.py live --csv`, which has the
same columns but only a few records a second.

Everything shown is sensed data. Whether the drone really stayed clear needs
an external measurement of the true distances.

    python3 insp_plot_flight.py --selftest     # after make -C test
"""

import argparse
import csv
import html
import json
import math
import os
import sys
import webbrowser
import xml.dom.minidom

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import ahover_download_log as dl  # noqa: E402  (stdlib only)
import insp_check_flight as chk  # noqa: E402

# Geometry, in SVG user units (the page scales the drawing to its width).
W, ML, MR = 1120, 156, 228
PW = W - ML - MR
CORE_MODES = ['TAKEOFF', 'GOVERNED', 'RETREAT', 'HOVER', 'DONE', 'LAND', 'REFUSED']
GROUND = 'on the ground'

# Colours: one accent for the measured series, a recessive grey for context,
# and the reserved status colours for what the contracts say. Roles, not raw
# values, so that light and dark swap in one place.
CSS = '''
.viz-root{color-scheme:light;--surface-1:#ffffff;--page:#f9f9f9;--text-primary:#191919;--text-secondary:#666666;
  --grid:#e7e7e7;--axis:#c2c2c2;--series-1:#257de0;--context:#9d9d9d;--good:#0aac23;--warning:#fbb315;
  --critical:#dc3c3d;--wash:rgba(37,125,224,0.07);--border:rgba(11,11,11,0.10)}
@media (prefers-color-scheme:dark){:root:where(:not([data-theme="light"])) .viz-root{color-scheme:dark;
  --surface-1:#191919;--page:#0b0b0b;--text-primary:#efefef;--text-secondary:#9c9c9c;--grid:#303030;--axis:#474747;
  --series-1:#338ced;--context:#6e6e6e;--good:#0aac23;--warning:#fbb315;--critical:#dc3c3d;
  --wash:rgba(51,140,237,0.10);--border:rgba(255,255,255,0.10)}}
:root[data-theme="dark"] .viz-root{color-scheme:dark;--surface-1:#191919;--page:#0b0b0b;--text-primary:#efefef;
  --text-secondary:#9c9c9c;--grid:#303030;--axis:#474747;--series-1:#338ced;--context:#6e6e6e;--good:#0aac23;
  --warning:#fbb315;--critical:#dc3c3d;--wash:rgba(51,140,237,0.10);--border:rgba(255,255,255,0.10)}
html,body{margin:0}
.viz-root{background:var(--page);color:var(--text-primary);font:14px/1.45 system-ui,-apple-system,"Segoe UI",sans-serif;
  padding:24px;min-height:100vh;box-sizing:border-box}
.wrap{max-width:1180px;margin:0 auto}
h1{font-size:20px;font-weight:600;margin:0 0 4px}
.sub{color:var(--text-secondary);margin:0 0 16px;font-size:13px}
.tiles{display:grid;grid-template-columns:repeat(auto-fit,minmax(150px,1fr));gap:12px;margin:0 0 16px}
.tile{background:var(--surface-1);border:1px solid var(--border);border-radius:8px;padding:12px 14px}
.tile .label{color:var(--text-secondary);font-size:12px}
.tile .value{font-size:22px;font-weight:600;margin-top:2px;display:flex;align-items:center;gap:8px}
.tile .note{color:var(--text-secondary);font-size:12px;margin-top:2px}
.card{background:var(--surface-1);border:1px solid var(--border);border-radius:8px;padding:12px 8px 8px;position:relative}
svg{display:block;width:100%;height:auto;outline:none}
svg:focus-visible{box-shadow:0 0 0 2px var(--series-1);border-radius:4px}
.caption{color:var(--text-secondary);font-size:12px;margin:10px 8px 4px}
.t1{fill:var(--text-primary);font:600 13px system-ui,-apple-system,"Segoe UI",sans-serif}
.t2{fill:var(--text-secondary);font:11px system-ui,-apple-system,"Segoe UI",sans-serif}
.t3{fill:var(--text-primary);font:11px system-ui,-apple-system,"Segoe UI",sans-serif}
.tick{fill:var(--text-secondary);font:11px system-ui,-apple-system,"Segoe UI",sans-serif;font-variant-numeric:tabular-nums}
.grid{stroke:var(--grid);stroke-width:1}
.axis{stroke:var(--axis);stroke-width:1}
.ref{stroke:var(--text-secondary);stroke-width:1}
.refcrit{stroke:var(--critical);stroke-width:1}
.s1{stroke:var(--series-1);stroke-width:2;fill:none;stroke-linejoin:round;stroke-linecap:round}
.ctx{stroke:var(--context);stroke-width:1.5;fill:none;stroke-linejoin:round;stroke-linecap:round}
.f1{fill:var(--series-1)}.good{fill:var(--good)}.warn{fill:var(--warning)}.crit{fill:var(--critical)}
.muted{fill:var(--axis)}.wash{fill:var(--wash)}.zone{fill:var(--critical);opacity:.10}
.ring{stroke:var(--surface-1);stroke-width:2}
#cross{stroke:var(--text-secondary);stroke-width:1;visibility:hidden}
#tip{position:absolute;pointer-events:none;visibility:hidden;background:var(--surface-1);border:1px solid var(--border);
  border-radius:8px;padding:8px 10px;font-size:12px;box-shadow:0 4px 14px rgba(0,0,0,.14);min-width:220px;z-index:2}
#tip .head{font-weight:600;margin-bottom:4px}
#tip .row{display:flex;align-items:center;gap:6px;white-space:nowrap}
#tip .key{width:12px;height:0;border-top:2px solid var(--series-1);flex:none}
#tip .key.ctx{border-top-color:var(--context)}#tip .key.none{border-top-color:transparent}
#tip .v{font-weight:600;font-variant-numeric:tabular-nums;min-width:52px;text-align:right}
#tip .l{color:var(--text-secondary)}
#tip .flag{margin-top:4px}
details{margin:16px 0 0}
summary{cursor:pointer;color:var(--text-secondary);font-size:13px}
table{border-collapse:collapse;font-size:12px;font-variant-numeric:tabular-nums;margin-top:8px}
th,td{padding:2px 8px;text-align:right;border-bottom:1px solid var(--grid);white-space:nowrap}
th{color:var(--text-secondary);font-weight:500;position:sticky;top:0;background:var(--surface-1)}
td:nth-child(2),td:nth-child(3),th:nth-child(2),th:nth-child(3){text-align:left}
.scroll{max-height:420px;overflow:auto;background:var(--surface-1);border:1px solid var(--border);border-radius:8px}
'''

JS = r'''
(function(){
  var D=JSON.parse(document.getElementById('flight-data').textContent),G=D.geom,R=D.rows,F=D.fields;
  var svg=document.getElementById('plot'),tip=document.getElementById('tip'),cross=document.getElementById('cross');
  var card=svg.parentNode,cur=-1;
  function nearest(t){var lo=0,hi=R.length-1;while(hi-lo>1){var m=(lo+hi)>>1;if(R[m].t<t)lo=m;else hi=m;}
    return (Math.abs(R[lo].t-t)<=Math.abs(R[hi].t-t))?lo:hi;}
  function el(tag,cls,text){var e=document.createElement(tag);if(cls)e.className=cls;
    if(text!==undefined)e.textContent=text;return e;}
  function show(i){cur=i;var r=R[i],x=G.ml+(r.t-G.tmin)/(G.tmax-G.tmin)*G.pw;
    cross.setAttribute('x1',x);cross.setAttribute('x2',x);cross.style.visibility='visible';
    while(tip.firstChild)tip.removeChild(tip.firstChild);
    tip.appendChild(el('div','head',r.t.toFixed(1)+' s  ·  '+(r.mode||r.state)));
    F.forEach(function(f){var v=r[f[0]];if(v===null||v===undefined)return;
      var row=el('div','row');row.appendChild(el('span','key '+f[3]));
      row.appendChild(el('span','v',(typeof v==='number')?v.toFixed(f[2]):String(v)));
      row.appendChild(el('span','l',f[1]));tip.appendChild(row);});
    (r.notes||[]).forEach(function(n){tip.appendChild(el('div','flag',n));});
    var b=svg.getBoundingClientRect(),c=card.getBoundingClientRect(),px=(x/G.w)*b.width+(b.left-c.left);
    tip.style.visibility='visible';
    var left=px+14;if(left+tip.offsetWidth>c.width-4)left=px-14-tip.offsetWidth;
    tip.style.left=Math.max(4,left)+'px';
    var top=(window.innerHeight/2-c.top)-tip.offsetHeight/2;
    tip.style.top=Math.max(4,Math.min(c.height-tip.offsetHeight-4,top))+'px';}
  function hide(){cur=-1;cross.style.visibility='hidden';tip.style.visibility='hidden';}
  svg.addEventListener('pointermove',function(e){var b=svg.getBoundingClientRect();
    var sx=(e.clientX-b.left)*G.w/b.width;if(sx<G.ml-6||sx>G.ml+G.pw+6){hide();return;}
    show(nearest(G.tmin+(sx-G.ml)/G.pw*(G.tmax-G.tmin)));});
  svg.addEventListener('pointerleave',hide);
  svg.addEventListener('blur',hide);
  svg.addEventListener('keydown',function(e){var i=cur<0?0:cur;
    if(e.key==='ArrowRight')i=Math.min(R.length-1,i+1);else if(e.key==='ArrowLeft')i=Math.max(0,i-1);
    else if(e.key==='Home')i=0;else if(e.key==='End')i=R.length-1;else if(e.key==='Escape'){hide();return;}else return;
    e.preventDefault();show(i);});
  var det=document.getElementById('table-view'),built=false;
  det.addEventListener('toggle',function(){if(built||!det.open)return;built=true;
    var cols=[['t','t (s)',1],['state','state'],['mode','mode']].concat(F.map(function(f){return [f[0],f[1],f[2]];}));
    var tb=el('table'),hr=el('tr');cols.forEach(function(c){hr.appendChild(el('th','',c[1]));});
    var th=el('thead');th.appendChild(hr);tb.appendChild(th);var body=el('tbody');
    R.forEach(function(r){var tr=el('tr');cols.forEach(function(c){var v=r[c[0]];
      tr.appendChild(el('td','',(v===null||v===undefined)?'':(typeof v==='number'?v.toFixed(c[2]):String(v))));});
      body.appendChild(tr);});
    tb.appendChild(body);document.getElementById('table-box').appendChild(tb);});
})();
'''


def esc(text):
    return html.escape(str(text), quote=True)


def val(row, key):
    v = row.get(key, '')
    if v in ('', None):
        return None
    try:
        f = float(v)
    except ValueError:
        return None
    return f if math.isfinite(f) else None


def nice_ticks(lo, hi, target=4):
    """Round tick values covering [lo, hi]."""
    span = hi - lo
    if span <= 0:
        return [lo], 1.0
    raw = span / max(1, target)
    mag = 10 ** math.floor(math.log10(raw))
    step = min((1, 2, 2.5, 5, 10), key=lambda m: abs(m * mag - raw)) * mag
    first = math.ceil(lo / step - 1e-9) * step
    ticks = []
    v = first
    while v <= hi + step * 1e-6:
        ticks.append(round(v, 10))
        v += step
    return ticks, step


def tick_text(v, step):
    if step >= 1:
        return '%d' % round(v)
    return ('%.' + str(min(3, max(1, -int(math.floor(math.log10(step)))))) + 'f') % v


class Figure:
    """Stacked panels over one time axis."""

    def __init__(self, t):
        self.t = t
        self.tmin, self.tmax = t[0], (t[-1] if t[-1] > t[0] else t[0] + 1.0)
        gaps = sorted(b - a for a, b in zip(t, t[1:]) if b > a)
        self.dt = gaps[len(gaps) // 2] if gaps else 0.1
        self.parts = []
        self.y = 8.0
        self.plot_top = None
        self.plot_bottom = None
        self.shade = []                 # time spans in which the contracts were in force
        xt, xstep = nice_ticks(self.tmin, self.tmax, 9)
        self.xticks, self.xstep = xt, xstep

    def x(self, tv):
        return ML + (tv - self.tmin) / (self.tmax - self.tmin) * PW

    def span(self, i, j):
        """Left and right edge of the steps i..j (each step owns the time around its sample)."""
        t = self.t
        left = t[i] - min(self.dt, (t[i] - t[i - 1]) if i > 0 else self.dt) / 2.0
        right = t[j] + min(self.dt, (t[j + 1] - t[j]) if j + 1 < len(t) else self.dt) / 2.0
        return max(ML, self.x(left)), min(ML + PW, self.x(right))

    def runs(self, values):
        """Maximal runs of equal, adjacent values: (i, j, value), value not None."""
        out, i, n = [], 0, len(values)
        while i < n:
            j = i
            while (j + 1 < n and values[j + 1] == values[i]
                   and self.t[j + 1] - self.t[j] <= 2.5 * self.dt):
                j += 1
            if values[i] is not None:
                out.append((i, j, values[i]))
            i = j + 1
        return out

    def add(self, svg):
        self.parts.append(svg)

    def xaxis(self, y):
        out = []
        for tv in self.xticks:
            out.append('<text class="tick" x="%.1f" y="%.1f" text-anchor="middle">%s</text>'
                       % (self.x(tv), y, esc(tick_text(tv, self.xstep))))
        out.append('<text class="tick" x="%.1f" y="%.1f" text-anchor="start">s</text>' % (ML + PW + 8, y))
        return ''.join(out)

    # ---- lanes: a categorical or status value per step ----

    def lanes(self, title, note, lanes):
        """lanes: [(label, values, style, summary)], style maps a value to
        (css class, 'thin' | 'block'); summary = (icon, text) or None."""
        row_h = 17
        top = self.y + 20
        height = row_h * len(lanes)
        out = ['<text class="t1" x="%d" y="%.1f">%s</text>' % (ML, self.y + 12, esc(title))]
        if note:
            out.append('<text class="t2" x="%.1f" y="%.1f">%s</text>'
                       % (ML + 9 + 7.4 * len(title), self.y + 12, esc(note)))
        for k, (label, values, style, summary) in enumerate(lanes):
            cy = top + row_h * k + row_h / 2.0
            out.append('<line class="grid" x1="%d" x2="%d" y1="%.1f" y2="%.1f"/>' % (ML, ML + PW, cy, cy))
            out.append('<text class="t2" x="%d" y="%.1f" text-anchor="end">%s</text>' % (ML - 10, cy + 4, esc(label)))
            for i, j, v in self.runs(values):
                cls, form = style[v]
                x0, x1 = self.span(i, j)
                h = 10.0 if form == 'block' else 4.0
                inset = 1.0 if form == 'block' and x1 - x0 > 4 else 0.0      # a gap of surface between blocks
                out.append('<rect class="%s" x="%.1f" y="%.1f" width="%.1f" height="%.1f" rx="%.1f"/>'
                           % (cls, x0 + inset, cy - h / 2, max(1.5, x1 - x0 - 2 * inset), h, 2 if form == 'block' else 1))
            if summary:
                icon, text = summary
                if icon:
                    out.append(status_icon(icon, ML + PW + 14, cy))
                out.append('<text class="t3" x="%d" y="%.1f">%s</text>'
                           % (ML + PW + (24 if icon else 10), cy + 4, esc(text)))
        bottom = top + height
        out.append(self.xaxis(bottom + 13))
        if self.plot_top is None:
            self.plot_top = top
        self.plot_bottom = bottom
        self.y = bottom + 30
        self.add(''.join(out))

    # ---- line panels ----

    def lines(self, title, unit, series, refs=(), height=120, zone_below=None, floor_zero=False):
        """series: [(css class, label, values)], values aligned with the rows,
        None = no value. refs: [(value, label, css class, in_range)]."""
        data = [v for _c, _l, vals in series for v in vals if v is not None]
        if not data:
            return
        lo, hi = min(data), max(data)
        for value, _label, _cls, in_range in refs:
            if in_range:
                lo, hi = min(lo, value), max(hi, value)
        if floor_zero:
            lo = min(lo, 0.0)
        if hi - lo < 1e-9:
            lo, hi = lo - 0.5, hi + 0.5
        pad = 0.08 * (hi - lo)
        lo, hi = (lo if floor_zero and lo == 0.0 else lo - pad), hi + pad
        top = self.y + 22
        bottom = top + height

        def y(v):
            return bottom - (v - lo) / (hi - lo) * height

        out = ['<text class="t1" x="%d" y="%.1f">%s</text>' % (ML, self.y + 12, esc(title))]
        lx = ML + 9 + 7.4 * len(title)
        if unit:
            out.append('<text class="t2" x="%.1f" y="%.1f">%s</text>' % (lx, self.y + 12, esc(unit)))
            lx += 10 + 6.2 * len(unit)
        if len(series) > 1:                                 # a legend only when there is something to tell apart
            for cls, label, _vals in series:
                out.append('<line class="%s" x1="%.1f" x2="%.1f" y1="%.1f" y2="%.1f"/>'
                           % (cls, lx + 6, lx + 22, self.y + 8, self.y + 8))
                out.append('<text class="t2" x="%.1f" y="%.1f">%s</text>' % (lx + 27, self.y + 12, esc(label)))
                lx += 40 + 6.2 * len(label)

        for i, j, _v in self.runs(self.shade):
            x0, x1 = self.span(i, j)
            out.append('<rect class="wash" x="%.1f" y="%.1f" width="%.1f" height="%.1f"/>' % (x0, top, x1 - x0, height))
        yt, ystep = nice_ticks(lo, hi, max(2, int(height / 34)))
        for v in yt:
            out.append('<line class="grid" x1="%d" x2="%d" y1="%.1f" y2="%.1f"/>' % (ML, ML + PW, y(v), y(v)))
            out.append('<text class="tick" x="%d" y="%.1f" text-anchor="end">%s</text>'
                       % (ML - 10, y(v) + 4, esc(tick_text(v, ystep))))
        if zone_below is not None and lo < zone_below:
            zy = y(min(zone_below, hi))
            out.append('<rect class="zone" x="%d" y="%.1f" width="%d" height="%.1f"/>' % (ML, zy, PW, bottom - zy))
        out.append('<line class="axis" x1="%d" x2="%d" y1="%.1f" y2="%.1f"/>' % (ML, ML + PW, bottom, bottom))

        placed = []
        for value, label, cls, _in_range in sorted(refs, key=lambda r: -r[0]):
            if not lo <= value <= hi:
                continue
            ry = y(value)
            out.append('<line class="%s" x1="%d" x2="%d" y1="%.1f" y2="%.1f"/>' % (cls, ML, ML + PW + 6, ry, ry))
            if all(abs(ry - other) >= 12 for other in placed):      # a label that would collide is left to the tooltip
                placed.append(ry)
                out.append('<text class="t2" x="%d" y="%.1f">%s</text>' % (ML + PW + 10, ry + 4, esc(label)))

        for cls, _label, vals in series:
            d, pen = [], False
            for i, v in enumerate(vals):
                broken = v is None or (i > 0 and self.t[i] - self.t[i - 1] > 2.5 * self.dt)
                if v is None:
                    pen = False
                    continue
                d.append('%s%.1f %.1f' % ('L' if pen and not broken else 'M', self.x(self.t[i]), y(v)))
                pen = True
            out.append('<path class="%s" d="%s"/>' % (cls, ' '.join(d)))
            # A value with no neighbour would be an invisible zero-length line.
            for i, v in enumerate(vals):
                alone = (v is not None and (i == 0 or vals[i - 1] is None)
                         and (i + 1 == len(vals) or vals[i + 1] is None))
                if alone and cls == 's1':
                    out.append('<circle class="f1 ring" cx="%.1f" cy="%.1f" r="4"/>' % (self.x(self.t[i]), y(v)))
        out.append(self.xaxis(bottom + 13))
        if self.plot_top is None:
            self.plot_top = top
        self.plot_bottom = bottom
        self.y = bottom + 30
        self.add(''.join(out))

    def svg(self):
        total = self.y
        frame = ['<line id="cross" x1="0" x2="0" y1="%.1f" y2="%.1f"/>' % (self.plot_top, self.plot_bottom)]
        body = ('<svg id="plot" xmlns="http://www.w3.org/2000/svg" viewBox="0 0 %d %.0f" tabindex="0" role="img" '
                'aria-label="Flight timeline: controller modes, contract verdicts and sensor values over time">'
                % (W, total))
        return body + ''.join(self.parts) + ''.join(frame) + '</svg>', total


def status_icon(kind, x, y):
    """Status is never colour alone: each kind has its own shape, and a label beside it."""
    if kind == 'good':
        return '<circle class="good" cx="%.1f" cy="%.1f" r="4"/>' % (x, y)
    if kind == 'warn':
        return '<path class="warn" d="M%.1f %.1f l5 9 h-10 z"/>' % (x, y - 5)
    if kind == 'crit':
        return '<rect class="crit" x="%.1f" y="%.1f" width="8" height="8"/>' % (x - 4, y - 4)
    return '<rect class="muted" x="%.1f" y="%.1f" width="8" height="2"/>' % (x - 4, y - 1)


def icon_html(kind):
    return ('<svg width="14" height="14" viewBox="-7 -7 14 14" aria-hidden="true" style="width:14px;flex:none">%s</svg>'
            % status_icon(kind, 0, 0))


LANE_STYLE = {'ok': ('good', 'thin'), 'bad': ('crit', 'block'), 'latched': ('crit', 'thin'),
              'inconclusive': ('warn', 'block'), 'invalid': ('muted', 'block'), 'miss': ('warn', 'block'),
              'within': ('muted', 'thin'), 'on': ('f1', 'block'), 'outlier': ('warn', 'block')}


def build(rows, p, session, source):
    """The page for one log. Returns (html text, summary dict for the self-test)."""
    t = [float(r['t_s']) for r in rows]
    flight, steps = chk.annotate(rows, p)
    res = chk.analyse(rows, p)
    step_at = {}
    k = 0
    for i, r in enumerate(rows):
        if r.get('mode'):
            step_at[i] = steps[k]
            k += 1
    n = len(rows)
    fig = Figure(t)
    fig.shade = [True if (i in step_at and step_at[i]['gov']) else None for i in range(n)]

    def col(key, scale=1.0):
        return [None if val(r, key) is None else val(r, key) * scale for r in rows]

    # ---- controller mode ----
    modes = [r.get('mode') or GROUND for r in rows]
    lanes = []
    for name in [GROUND] + CORE_MODES:
        on = ['on' if m == name else None for m in modes]
        seconds = sum(1 for m in modes if m == name) * fig.dt
        lanes.append((name, on, LANE_STYLE, (None, '%.1f s' % seconds) if seconds else None))
    fig.lanes('Controller mode', 'the mode each step ended in', lanes)

    # ---- contracts ----
    def lane_of(key, bad='bad'):
        return [None if i not in step_at or step_at[i][key] is None else ('ok' if step_at[i][key] == 'ok' else bad)
                for i in range(n)]

    def reading(key):
        out = []
        for i in range(n):
            s = step_at.get(i)
            out.append(None if s is None else 'ok' if s[key] == 'ok' else 'inconclusive' if s['judged'] else 'invalid')
        return out

    def guarantee(key, onboard_key, mask):
        out = lane_of(key)
        for i in range(n):
            s = step_at.get(i)
            if s is not None and out[i] != 'bad' and s[onboard_key] & mask:
                out[i] = 'latched'
        return out

    def tracking(key):
        return [None if i not in step_at or step_at[i][key] is None
                else ('miss' if step_at[i][key] > p['track_err'] else 'within') for i in range(n)]

    def first_time(values, wanted):
        return next((t[i] for i, v in enumerate(values) if v == wanted), None)

    contract = []
    a9 = lane_of('a9')
    if not res.get('steps'):
        a9_sum = ('none', 'no flight in this log')
    elif not res['a9_checked']:
        a9_sum = ('none', 'not checked: takeoff did not finish')
    elif res['a9_ok']:
        a9_sum = ('good', 'held: wall %.2f m, floor %.2f m' % (res['a9_wall'], res['a9_floor']))
    else:
        a9_sum = ('crit', 'failed: start refused')
    contract.append(('A9 initial clearance', a9, LANE_STYLE, a9_sum))
    for key, label, inc in (('a1', 'A1 wall reading', 'inc_wall'), ('a2', 'A2 floor reading', 'inc_floor')):
        values = reading(key)
        count = res.get(inc, 0)
        summary = (('warn', 'invalid on %d judged step%s: run excluded' % (count, '' if count == 1 else 's')) if count
                   else ('good', 'valid on every judged step') if res.get('contract_steps') else ('none', 'never judged'))
        contract.append((label, values, LANE_STYLE, summary))
    a6 = lane_of('a6')
    contract.append(('A6 battery, flow', a6, LANE_STYLE,
                     ('crit', 'violated at %.1f s: the core landed' % first_time(a6, 'bad')) if res.get('a6_violated')
                     else ('good', 'held') if res.get('steps') else ('none', '')))
    for ch, key in (('wall', 'w'), ('floor', 'f')):
        values = guarantee('g5' + key, 'onb_' + key, 0x1F)
        recomputed = sum(res.get('%s_%s_bad' % (ch, what), 0) for what in ('cap', 'rate', 'full'))
        latched = dl.monitor_names(res.get(ch + '_onboard_bits', 0) & 0x1F)
        if recomputed or latched:
            summary = ('crit', 'violated: ' + (latched or 'recomputed on %d steps' % recomputed))
        else:
            summary = ('good', 'held') if res.get('contract_steps') else ('none', 'never judged')
        contract.append(('G5 %s governor' % ch, values, LANE_STYLE, summary))
    for ch, key in (('wall', 'w'), ('floor', 'f')):
        values = guarantee('g9' + key, 'onb_' + key, 0x20)
        bad = res.get(ch + '_clearance_bad', 0)
        if bad or res.get(ch + '_onboard_bits', 0) & 0x20:
            summary = ('crit', 'violated: %.3f m at %.1f s' % (res[ch + '_min'], first_time(values, 'bad') or 0.0))
        elif res.get(ch + '_min') is not None:
            summary = ('good', 'held: smallest %.3f m' % res[ch + '_min'])
        else:
            summary = ('none', 'never judged')
        contract.append(('G9 %s clearance' % ch, values, LANE_STYLE, summary))
    # Platform contracts: sensor accuracy (rebuilt from the log, onboard latch on top), latency.
    def latched_over(values, mask, keys):
        out = list(values)
        for i in range(n):
            s = step_at.get(i)
            if s is not None and out[i] != 'bad' and any(s[k] & mask for k in keys):
                out[i] = 'latched'
        return out

    for ch, key, g in (('wall', 'w', 'G1c'), ('floor', 'f', 'G2c')):
        values = latched_over([None if i not in step_at else step_at[i]['acc' + key] for i in range(n)],
                              chk.MONBIT_ACCURACY, ['onb_' + key])
        bad, outliers = res.get(ch + '_accuracy_bad', 0), res.get(ch + '_outliers', 0)
        if bad or res.get(ch + '_onboard_bits', 0) & chk.MONBIT_ACCURACY:
            summary = ('crit', 'violated: the margin rests on outliers (%d outlier%s)'
                       % (outliers, '' if outliers == 1 else 's'))
        elif outliers:
            summary = ('warn', '%d outlier%s rejected by the median: run excluded'
                       % (outliers, '' if outliers == 1 else 's'))
        else:
            summary = ('good', 'readings consistent with %.0f %%' % (100 * p['acc_rel_err'])) \
                if res.get('contract_steps') else ('none', 'never judged')
        contract.append(('%s %s accuracy' % (g, ch), values, LANE_STYLE, summary))
    e2e_bound = p['lat_e2e_max'] * 1000.0
    lat = [None if i not in step_at or not step_at[i]['judged'] else
           ('bad' if any((step_at[i][k] or 0) > e2e_bound for k in ('e2ew', 'e2ef')) else 'ok') for i in range(n)]
    lat = latched_over(lat, chk.MONBIT_LATENCY, ['onb_w', 'onb_f'])
    if (res.get('wall_onboard_bits', 0) | res.get('floor_onboard_bits', 0)) & chk.MONBIT_LATENCY \
            or res.get('wall_latency_bad', 0) + res.get('floor_latency_bad', 0):
        lat_sum = ('crit', 'violated at %.1f s' % (first_time(lat, 'latched') or first_time(lat, 'bad') or 0.0))
    elif res.get('contract_steps'):
        lat_sum = ('good', 'held: new readings at most %s / %s ms old' % (
            chk.fmt(res.get('wall_e2e_max'), '%.0f'), chk.fmt(res.get('floor_e2e_max'), '%.0f')))
    else:
        lat_sum = ('none', 'never judged')
    contract.append(('GL latency', lat, LANE_STYLE, lat_sum))
    # Contract W: wind.
    judged = bool(res.get('contract_steps'))
    if not judged:
        wind_sum = ('none', 'never judged')
    elif not res['wind_rated']:
        wind_sum = ('warn', 'declared wind above the rating: nothing claimed')
    elif res['lean_bad']:
        wind_sum = ('warn', 'leaned %.1f deg: more wind than declared?' % res['lean_max'])
    else:
        wind_sum = ('good', 'declared %.1f m/s, lean %s deg' % (math.hypot(p['wind_along'], p['wind_cross']),
                                                              chk.fmt(res['lean_max'], '%.1f')))
    contract.append(('AW wind', lane_of('aw', 'miss'), LANE_STYLE, wind_sum))
    for ch, key in (('wall', 'w'), ('floor', 'f')):
        bad = res.get(ch + '_move_bad', 0)
        if not res.get(ch + '_move_windows'):
            summary = ('none', 'never judged')
        elif bad:
            summary = ('warn', 'not met in %d of %d s' % (bad, res[ch + '_move_windows']))
        else:
            summary = ('good', 'held: within %.2f m/s of the command' % max(res[ch + '_over_max'], res[ch + '_short_max'], 0.0))
        contract.append(('G6w %s movement' % ch, lane_of('g6w' + key, 'miss'), LANE_STYLE, summary))
    pos = [None if i not in step_at or (step_at[i]['gpw'] is None and step_at[i]['gpf'] is None) else
           'miss' if max(step_at[i]['gpw'] or 0.0, step_at[i]['gpf'] or 0.0) > p['wind_pos_err'] + chk.TOL else 'within'
           for i in range(n)]
    contract.append(('GP position estimate', pos, LANE_STYLE,
                     ('none', 'never judged') if res.get('wall_pos_max') is None else
                     ('warn' if 'miss' in pos else 'good', 'off the rangers by at most %.2f m'
                      % max(res['wall_pos_max'], res['floor_pos_max'] or 0.0))))
    for name, key, ch in (('sideways', 'g6w', 'wall'), ('vertical', 'g6f', 'floor')):
        values = tracking(key)
        judged = sum(1 for v in values if v is not None)
        miss = res.get(ch + '_track_miss', 0)
        contract.append(('G6 %s tracking' % name, values, LANE_STYLE,
                         ('warn' if miss else 'none', '%d of %d steps over %.2f m/s'
                          % (miss, judged, p['track_err'])) if judged else ('none', 'never judged')))
    fig.lanes('Contracts', 'on sensed data; thin = held, block = not; G6 and GP are counted, not judged', contract)

    # ---- the two governed channels ----
    for ch, raw_key, raw_label in (('wall', 'left_m', 'raw left range'), ('floor', 'z_m', 'height estimate')):
        valid = [str(r.get(ch + '_valid', '')) == '1' for r in rows]
        margin = [v if ok else None for v, ok in zip(col(ch + '_margin'), valid)]
        d_min, standoff = p[ch + '_d_min'], p[ch + '_d_min'] + p[ch + '_buffer']
        refs = [(chk.a9_threshold(p, ch), 'start beyond %.2f m (A9)' % chk.a9_threshold(p, ch), 'ref', True),
                (standoff, 'standoff %.2f m' % standoff, 'ref', True),
                (d_min, 'd_min %.2f m: never reach' % d_min, 'refcrit', True)]
        fig.lines('%s margin' % ch.capitalize(), 'm',
                  [('ctx', raw_label, col(raw_key)), ('s1', '%s margin (valid steps)' % ch, margin)],
                  refs, height=150, zone_below=d_min, floor_zero=True)

    # ---- what was commanded against what the estimator saw ----
    tol = p['track_err']
    fig.lines('Sideways velocity', 'm/s, + toward the wall',
              [('ctx', 'estimate', col('vy_body_mps')), ('s1', 'setpoint sent', col('vy_out'))],
              [(p['wall_max_rate'], 'approach cap %.2f' % p['wall_max_rate'], 'ref', False),
               (-p['wall_max_retreat'], 'retreat cap', 'ref', False)], height=100)
    fig.lines('Vertical velocity', 'm/s, + up',
              [('ctx', 'estimate', col('vz_mps')), ('s1', 'setpoint sent', col('vz_out'))], height=100)
    fig.lines('Position along the wall', 'm, state estimate', [('s1', 'x', col('x_m'))],
              [(p['end_x'], 'endX %.1f m' % p['end_x'], 'ref', False)], height=80)

    # ---- attitude: three small panels, one measure each ----
    theta, psi = math.degrees(p.get('theta_max', 0.61)), math.degrees(p.get('psi_max', 0.35))
    for key, label, limit, what in (('roll_deg', 'Roll', theta, 'readings invalid'),
                                    ('pitch_deg', 'Pitch', theta, 'readings invalid'),
                                    ('yaw_deg', 'Yaw', psi, 'wall reading invalid')):
        fig.lines(label, 'deg; beyond ±%.0f: %s' % (limit, what), [('s1', label, col(key))],
                  [(limit, '+%.0f°' % limit, 'ref', False), (-limit, '−%.0f°' % limit, 'ref', False)],
                  height=60)

    # ---- the A6 inputs, and data age ----
    fig.lines('Battery', 'V', [('s1', 'battery', col('vbat_v'))],
              [(p['v_min'], 'A6 limit %.2f V' % p['v_min'], 'refcrit', True)], height=70)
    # Thrust (logs of version 5 on; no panel for older ones). Asked: the
    # controller's command. Made: from the duty cycles and the battery voltage,
    # by the firmware's thrust curve. Made below asked = the battery ran out.
    full = 4 * dl.THRUST_MAX_N
    fig.lines('Thrust', 'N, all four motors; asked for and made',
              [('ctx', 'asked', col('thrust_cmd_n')), ('s1', 'made', col('thrust_est_n'))],
              [(full, 'full thrust %.2f N' % full, 'ref', True)], height=80, floor_zero=True)
    fig.lines('Flow quality', 'motion.squal', [('s1', 'squal', col('flow_squal'))],
              [(p['q_min'], 'A6 limit %.0f' % p['q_min'], 'refcrit', True)], height=70)
    stale = 2000.0 * p['t']
    fig.lines('Age of the reading at the step', 'ms; 255 = older',
              [('ctx', 'floor', col('floor_age_ms')), ('s1', 'wall', col('wall_age_ms'))],
              [(stale, 'stale beyond %.0f ms' % stale, 'ref', True)], height=80, floor_zero=True)

    svg, _height = fig.svg()

    # ---- data for the hover layer and the table view ----
    fields = [['wm', 'wall margin (m)', 3, ''], ['fm', 'floor margin (m)', 3, ''],
              ['lr', 'raw left range (m)', 3, 'ctx'], ['z', 'height estimate (m)', 3, 'ctx'],
              ['wc', 'wall governor (m/s)', 2, 'none'], ['fc', 'floor governor (m/s)', 2, 'none'],
              ['vyo', 'sideways setpoint (m/s)', 2, ''], ['vyb', 'sideways estimate (m/s)', 2, 'ctx'],
              ['vzo', 'vertical setpoint (m/s)', 2, ''], ['vz', 'vertical estimate (m/s)', 2, 'ctx'],
              ['vxo', 'forward setpoint (m/s)', 2, 'none'], ['x', 'x (m)', 2, ''],
              ['roll', 'roll (deg)', 1, ''], ['pitch', 'pitch (deg)', 1, ''], ['yaw', 'yaw (deg)', 1, ''],
              ['vb', 'battery (V)', 2, ''], ['ta', 'thrust asked (N)', 3, 'ctx'], ['tm', 'thrust made (N)', 3, ''],
              ['sq', 'flow quality', 0, ''],
              ['wa', 'wall age (ms)', 0, ''], ['fa', 'floor age (ms)', 0, 'ctx']]
    source_key = {'wm': 'wall_margin', 'fm': 'floor_margin', 'lr': 'left_m', 'z': 'z_m', 'wc': 'wall_cmd',
                  'fc': 'floor_cmd', 'vyo': 'vy_out', 'vyb': 'vy_body_mps', 'vzo': 'vz_out', 'vz': 'vz_mps',
                  'vxo': 'vx_out', 'x': 'x_m', 'roll': 'roll_deg', 'pitch': 'pitch_deg', 'yaw': 'yaw_deg',
                  'vb': 'vbat_v', 'ta': 'thrust_cmd_n', 'tm': 'thrust_est_n', 'sq': 'flow_squal', 'wa': 'wall_age_ms', 'fa': 'floor_age_ms'}
    note_text = {'a1': 'wall reading invalid', 'a2': 'floor reading invalid'}
    data_rows = []
    for i, r in enumerate(rows):
        item = {'t': t[i], 'state': r.get('state', ''), 'mode': r.get('mode', '')}
        for short, key in source_key.items():
            item[short] = val(r, key)
        s = step_at.get(i)
        notes = []
        if s is not None:
            notes += [text for key, text in note_text.items() if s[key] == 'bad']
            for key, text in (('g9w', 'G9: wall margin at or inside d_min'), ('g9f', 'G9: floor margin at or inside d_min'),
                              ('g5w', 'G5: wall governor'), ('g5f', 'G5: floor governor')):
                if s[key] == 'bad':
                    notes.append(text + ' violated')
            if s['a6'] == 'bad':
                notes.append('A6 violated')
            if not s['judged'] and s['gov']:
                notes.append('first step in this mode: not judged')
        if notes:
            item['notes'] = notes
        data_rows.append(item)
    payload = {'geom': {'w': W, 'ml': ML, 'pw': PW, 'tmin': fig.tmin, 'tmax': fig.tmax},
               'fields': fields, 'rows': data_rows}

    # ---- headline figures ----
    verdict = res.get('verdict', 'NO FLIGHT')
    kind = {'PASS': 'good', 'FAIL': 'crit', 'ASSUMPTION VIOLATED': 'warn'}.get(verdict, 'none')
    meaning = {'PASS': 'reached the end; nothing broken', 'INCOMPLETE': 'nothing broken; end not reached',
               'ASSUMPTION VIOLATED': 'an assumption did not hold: run excluded',
               'FAIL': 'a guarantee was broken', 'NO FLIGHT': 'the core never took control'}[verdict]

    def tile(label, value, note='', icon=None):
        return ('<div class="tile"><div class="label">%s</div><div class="value">%s%s</div><div class="note">%s</div></div>'
                % (esc(label), icon_html(icon) if icon else '', esc(value), esc(note)))

    def margin_tile(ch):
        m = res.get(ch + '_min')
        if m is None:
            return tile('Smallest %s margin' % ch, '–', 'never under contract')
        ok = m > p[ch + '_d_min']
        return tile('Smallest %s margin' % ch, '%.3f m' % m,
                    'd_min %.2f m, standoff %.2f m' % (p[ch + '_d_min'], p[ch + '_d_min'] + p[ch + '_buffer']),
                    'good' if ok else 'crit')

    inconclusive = res.get('inc_wall', 0) + res.get('inc_floor', 0)
    tiles = [tile('Verdict on sensed data', verdict, meaning, kind),
             tile('Under contract', '%.1f s' % (res.get('contract_steps', 0) * p['t']),
                  '%d judged steps of %d' % (res.get('contract_steps', 0), res.get('steps', 0))),
             margin_tile('wall'), margin_tile('floor'),
             tile('Inconclusive steps', str(inconclusive), 'wall %d, floor %d' % (res.get('inc_wall', 0), res.get('inc_floor', 0)),
                  'warn' if inconclusive else None),
             tile('RETREAT / HOVER', '%d / %d' % (res.get('retreats', 0), res.get('hovers', 0)), 'times entered')]

    if session:
        sub = '%s image · ended %s: %s' % ('Flight' if session.get('flight_build') else 'Bench (hand-carried)',
                                               session.get('final_state'), session.get('final_reason'))
    else:
        sub = 'no session file beside the CSV: the contract parameters are the core defaults'
    sub += ' · cruise %.2f m/s to %.1f m · takeoff %.2f m · %d records over %.1f s' % (
        p['cruise_speed'], p['end_x'], p['takeoff_height'], len(rows), t[-1] - t[0])
    name = os.path.basename(source)
    page = ('<!doctype html><html lang="en"><head><meta charset="utf-8">'
            '<meta name="viewport" content="width=device-width,initial-scale=1"><title>%s</title><style>%s</style></head>'
            '<body><div class="viz-root"><div class="wrap"><h1>%s</h1><p class="sub">%s</p><div class="tiles">%s</div>'
            '<div class="card"><div id="tip"></div>%s<p class="caption">Shaded: the contracts are in force (the step '
            'ended in GOVERNED or RETREAT). Everything here is sensed data: sensor accuracy and clearance on the true '
            'distance need an external measurement. Point at the plot, or focus it and use the arrow keys, to read one '
            'step.</p></div><details id="table-view"><summary>Table view: every step</summary><div class="scroll" '
            'id="table-box"></div></details></div></div>'
            '<script type="application/json" id="flight-data">%s</script><script>%s</script></body></html>'
            % (esc('Flight ' + name), CSS, esc('Flight log ' + name), esc(sub), ''.join(tiles), svg,
               json.dumps(payload, separators=(',', ':')).replace('</', '<\\/'), JS))
    summary = {'verdict': verdict, 'svg': svg, 'lanes': [c[0] for c in contract], 'rows': len(rows),
               'lane_values': {c[0]: c[1] for c in contract}, 'modes': modes}
    return page, summary


def load(csv_path, params_path=None):
    rows, session = chk.load(csv_path, params_path)
    rows = [r for r in rows if r.get('t_s') not in ('', None)]
    p = chk.contract_params(session.get('params') if session else None)
    return rows, p, session


def selftest(sample_dir):
    """Draw the three model flights the C tests wrote and check the drawing."""
    def page_for(name):
        with open(os.path.join(sample_dir, name), 'rb') as f:
            h, rows = dl.decode_image(f.read())
        rows = [{k: ('' if v == '' else str(v)) for k, v in r.items()} for r in rows]
        p = chk.contract_params(h['params'])
        return build(rows, p, dl.session_info(h), name) + (rows,)

    page, s, rows = page_for('sample_flight_pass.raw')
    doc = xml.dom.minidom.parseString(s['svg'])                     # well-formed
    assert s['verdict'] == 'PASS' and len(s['lanes']) == 17
    assert all(v in (None, 'ok', 'within', 'miss') for vals in s['lane_values'].values() for v in vals)
    assert set(s['modes']) == {'TAKEOFF', 'GOVERNED', 'DONE', 'LAND'}
    assert len(doc.getElementsByTagName('path')) >= 17             # two per channel and velocity panel, one per small one
    for text in ('Controller mode', 'Contracts', 'Wall margin', 'Floor margin', 'd_min 0.20 m: never reach',
                 'standoff 0.50 m', 'start beyond 0.50 m (A9)', 'start beyond 0.74 m (A9)', 'held: smallest',
                 'G9 wall clearance', 'G1c wall accuracy', 'G2c floor accuracy', 'GL latency',
                 'readings consistent with 10 %', 'held: new readings at most 30 / 15 ms old'):
        assert text in page, text
    assert json.loads(page.split('id="flight-data">')[1].split('</script>')[0].replace('<\\/', '</'))['rows'][0]['t'] == 0.0
    assert 'class="crit"' not in s['svg'] and 'class="warn"' in s['svg']    # only G6 misses, which are counted

    assert 'declared 0.0 m/s' in page and set(s['lane_values']['G6w wall movement']) == {None, 'ok'}

    page, s, rows = page_for('sample_flight_wind.raw')
    xml.dom.minidom.parseString(s['svg'])
    assert s['verdict'] == 'ASSUMPTION VIOLATED' and 'declared wind above the rating' in page
    assert 'miss' in s['lane_values']['G6w wall movement'] and 'ok' not in s['lane_values']['AW wind']
    assert 'class="crit"' not in s['svg']

    page, s, rows = page_for('sample_flight_clearance.raw')
    xml.dom.minidom.parseString(s['svg'])
    g9 = s['lane_values']['G9 wall clearance']
    assert s['verdict'] == 'FAIL' and g9.count('bad') == 4 and 'latched' in g9
    assert g9.index('bad') < g9.index('latched') and 'RETREAT' in s['modes']
    assert 'violated: 0.173 m at' in page and 'class="crit"' in s['svg']
    assert all(v != 'bad' for v in s['lane_values']['G5 wall governor'])

    page, s, rows = page_for('sample_flight_lost.raw')
    xml.dom.minidom.parseString(s['svg'])
    a1 = s['lane_values']['A1 wall reading']
    assert s['verdict'] == 'ASSUMPTION VIOLATED' and a1.count('inconclusive') == 4 and 'invalid' in a1
    assert 'invalid on 4 judged steps: run excluded' in page and 'HOVER' in s['modes']

    page, s, rows = page_for('sample_flight_accuracy.raw')
    xml.dom.minidom.parseString(s['svg'])
    acc = s['lane_values']['G1c wall accuracy']
    assert s['verdict'] == 'FAIL' and acc.count('outlier') == 1 and acc.count('bad') >= 1 and 'latched' in acc
    assert acc.index('outlier') < acc.index('bad') < acc.index('latched')
    assert 'violated: the margin rests on outliers (2 outliers)' in page
    assert all(v in (None, 'ok') for v in s['lane_values']['G2c floor accuracy'])
    assert all(v in (None, 'ok') for v in s['lane_values']['GL latency'])

    page, s, rows = page_for('sample_flight_latency.raw')
    xml.dom.minidom.parseString(s['svg'])
    lat = s['lane_values']['GL latency']
    assert s['verdict'] == 'FAIL' and 'latched' in lat and 'violated at 4.2 s' in page

    # A log with no flight in it still draws (the preview's margins), and says so.
    ground = [dict(r, mode='', preview='1', vx_out='', vy_out='', vz_out='') for r in rows[:30]]
    page, s = build(ground, dict(chk.DEFAULT_PARAMS), None, 'ground.csv')
    xml.dom.minidom.parseString(s['svg'])
    assert s['verdict'] == 'NO FLIGHT' and 'no flight in this log' in page
    # Sparse rows, as a live capture has them: gaps are not bridged.
    sparse = rows[::7]
    page, s = build(sparse, dict(chk.DEFAULT_PARAMS), None, 'live.csv')
    xml.dom.minidom.parseString(s['svg'])
    print('selftest OK')
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('csv', nargs='?', help='flight log CSV from ahover_ble.py log or ahover_download_log.py')
    parser.add_argument('--params', help='session JSON written next to the CSV (default: <csv name>.json)')
    parser.add_argument('--out', help='output page (default: <csv name>.html)')
    parser.add_argument('--wind', metavar='ALONG,CROSS,VERT', help='the wind measured at this flight, m/s (cross: + '
                        'toward the wall); replaces the one declared before it')
    parser.add_argument('--open', action='store_true', help='open the page in the default browser')
    parser.add_argument('--selftest', action='store_true', help='check this tool against the C tests\' sample logs')
    parser.add_argument('--sample-dir', default=os.path.join(HERE, '..', 'test', 'build'))
    args = parser.parse_args()

    if args.selftest:
        return selftest(args.sample_dir)
    if not args.csv:
        parser.error('give a flight log CSV, or --selftest')
    rows, p, session = load(args.csv, args.params)
    chk.declare_wind(p, args.wind)
    if not rows:
        raise ValueError('no records in %s' % args.csv)
    page, summary = build(rows, p, session, args.csv)
    out = args.out or os.path.splitext(args.csv)[0] + '.html'
    with open(out, 'w', encoding='utf-8') as f:
        f.write(page)
    print('wrote %s (%d records, verdict on sensed data: %s)' % (out, summary['rows'], summary['verdict']))
    if args.open:
        webbrowser.open('file://' + os.path.abspath(out))
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (ValueError, OSError, KeyError) as e:
        print('error: %s' % e, file=sys.stderr)
        sys.exit(2)
