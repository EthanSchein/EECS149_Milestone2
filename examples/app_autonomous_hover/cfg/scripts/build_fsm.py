#!/usr/bin/env python3
"""Two-level finite state machine of the InspectionDrone flight image.

Outer machine (platform, ahover_flight.c):  INIT IDLE PREFLIGHT FLIGHT TOUCHDOWN DONE FAULT
Inner machine (core, the refinement of FLIGHT, inspection_drone_reallife.c):
                                            TAKEOFF GOVERNED RETREAT HOVER DONE LAND REFUSED

Every edge is a group of transition ids from cfg/layer3/transitions.csv (which build_cfg.py
re-anchors to the source on every run). Coverage and source lines come from that table, so an
edge turns red here exactly when its transitions are untested there. Edge labels follow the
Lee & Seshia convention "guard / action".

Run after build_cfg.py:  python3 cfg/scripts/build_fsm.py
Writes cfg/fsm/{drone_fsm,outer_fsm,inner_fsm}.dot (and .svg when Graphviz `dot` is on PATH)
and cfg/fsm/edges.csv.
"""
import csv
import os
import shutil
import subprocess
import sys

CFG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(CFG, "fsm")

# ---------------------------------------------------------------- the two machines
OUTER_STATES = [
    ("INIT", "INIT", "checks decks, estimator,<br/>controller; waits for Kalman"),
    ("IDLE", "IDLE", "on the ground, disarmed;<br/>answers START"),
    ("PREFLIGHT", "PREFLIGHT", "countdown 5 s → Kalman reset →<br/>converge + final checks → arm"),
    ("TOUCHDOWN", "TOUCHDOWN", "null setpoints until<br/>the supervisor sees landed"),
    ("ODONE", "DONE", "verdict, log tail 2 s"),
    ("FAULT", "FAULT", "latched until reboot"),
]
INNER_STATES = [
    ("TAKEOFF", "TAKEOFF", "climb at takeoff_rate"),
    ("GOVERNED", "GOVERNED", "cruise 0.2 m/s along the wall;<br/>governors hold 0.5 m standoff"),
    ("RETREAT", "RETREAT", "back away on the<br/>too-close channel"),
    ("HOVER", "HOVER", "blind: hold, back off<br/>a surface last seen close"),
    ("IDONE", "DONE", "hold at x = end_x"),
    ("LAND", "LAND", "slow descent;<br/>motors_off when down"),
    ("REFUSED", "REFUSED", "A9 failed: descends<br/>like LAND"),
]
AIRBORNE = ["TAKEOFF", "GOVERNED", "RETREAT", "HOVER", "IDONE"]

# (from, to, ids, guard, action, layer, kind)
#   kind: "" normal, "reset" = enters FLIGHT and resets the refinement to TAKEOFF,
#         "preempt" = leaves FLIGHT whatever the inner mode, "group" = from every airborne mode.
EDGES = [
    # ---- outer
    ("INIT", "IDLE", ["T8"], "Kalman converged ∨ 10 s after calibration", "new start token", "outer", ""),
    ("INIT", "FAULT", ["T1", "T2", "T3", "T4", "T5", "T6", "T7"],
     "deck missing ∨ estimator ≠ Kalman ∨ controller ≠ PID<br/>∨ log/param IDs missing ∨ not calibrated ∨ t > 30 s",
     "reason", "outer", ""),
    ("IDLE", "PREFLIGHT", ["T9"], "START (current token, fresh nonce, age ≤ 0.5 s)<br/>∧ every start gate passes",
     "latch params and plan, open log session", "outer", ""),
    ("PREFLIGHT", "IDLE", ["T10", "T11", "T12", "T13", "T14", "T16", "T18", "T19", "T20", "T22", "T24"],
     "land ∨ up sensor covered ∨ USB ∨ tumble/lock ∨ t > 25 s<br/>∨ Kalman reset/convergence fails ∨ a final check fails<br/>∨ arming refused or not canFly within 2 s",
     "disarm, new token", "outer", ""),
    ("PREFLIGHT", "FLIGHT", ["T23"], "phase ARM ∧ supervisor canFly",
     "freeze params; inner ← TAKEOFF", "outer", "reset"),
    ("FLIGHT", "TOUCHDOWN", ["T27"], "motors_off (inner LAND/REFUSED is down,<br/>or the 14 s landing backstop)",
     "null setpoint, verdict", "outer", "preempt"),
    ("FLIGHT", "TOUCHDOWN", ["T25"], "watchdog tripped (this task stalled > 0.35 s)",
     "SENS task flies the failsafe descent", "outer", "preempt"),
    ("FLIGHT", "FAULT", ["T26"], "tumbled ∨ locked ∨ crashed ∨ ¬canFly",
     "no further commands (motors already cut)", "outer", "preempt"),
    ("TOUCHDOWN", "ODONE", ["T29"], "supervisor not flying",
     "disarm, schedule log freeze", "outer", ""),
    ("TOUCHDOWN", "FAULT", ["T28", "T30"], "tumbled ∨ locked ∨ crashed<br/>∨ still flying after 6 s", "", "outer", ""),
    ("ODONE", "IDLE", ["T31"], "log frozen", "reset mission, new start token", "outer", ""),
    # ---- inner
    ("TAKEOFF", "GOVERNED", ["C3"], "floor ≥ 0.8 m ∧ A9 ok<br/>(wall ≥ 0.5 m, floor ≥ D_free)", "a9_checked", "inner", ""),
    ("TAKEOFF", "REFUSED", ["C4"], "floor ≥ 0.8 m ∧ ¬A9", "a9_checked", "inner", ""),
    ("TAKEOFF", "LAND", ["C2", "P5"], "floor invalid > 3 steps<br/>∨ takeoff > 5.7 s", "", "inner", ""),
    ("GOVERNED", "HOVER", ["C5"], "1: a channel invalid > 3 steps", "", "inner", ""),
    ("GOVERNED", "RETREAT", ["C6"], "2: margin ≤ d_min + ε", "", "inner", ""),
    ("GOVERNED", "IDONE", ["C7"], "3: x ≥ end_x (1.5 m)", "done_x := x", "inner", ""),
    ("GOVERNED", "LAND", ["P7", "P9", "P10"], "G5 ∨ G1c/G2c ∨ GL1 > 50 ms ∨ GL2 > 150 ms",
     "hold zero velocity this step", "inner", ""),
    ("RETREAT", "HOVER", ["C8"], "1: a channel invalid > 3 steps", "", "inner", ""),
    ("RETREAT", "GOVERNED", ["C9"], "2: both margins ≥ 0.4 m", "", "inner", ""),
    ("RETREAT", "LAND", ["P8"], "retreat > 3 s ∨ clearance<br/>broken while not retreating", "", "inner", ""),
    ("HOVER", "GOVERNED", ["C10"], "1: both channels valid", "", "inner", ""),
    ("HOVER", "LAND", ["C11"], "2: blind > 2 s", "", "inner", ""),
    ("IDONE", "HOVER", ["C12"], "a channel invalid > 3 steps", "", "inner", ""),
    ("IDONE", "LAND", ["P11"], "held 2 s", "", "inner", ""),
    ("AIRBORNE", "LAND", ["C1", "P1", "P2", "P3", "P4", "P6", "P12", "P13"],
     "A6 (vbat < 3.2 V ∨ flow quality low) ∨ envelope trip<br/>∨ operator LAND ∨ estimator/controller switched<br/>∨ mission 25 s ∨ 60 s cap ∨ output not finite",
     "", "inner", "group"),
]


def load_table():
    path = os.path.join(CFG, "layer3", "transitions.csv")
    if not os.path.exists(path):
        sys.exit("run build_cfg.py first: %s is missing" % path)
    rows = {r["id"]: r for r in csv.DictReader(open(path))}
    used = {i for e in EDGES for i in e[2]}
    # Transitions this machine does not draw as edges, and why.
    drawn_elsewhere = {
        "T15": "inside PREFLIGHT (phase COUNTDOWN → EST_RESET)",
        "T17": "inside PREFLIGHT (phase EST_RESET → CONVERGE)",
        "T21": "inside PREFLIGHT (phase CONVERGE → ARM)",
        "C13": "the inner LAND/REFUSED output motors_off, read by T27",
        "P14": "the 14 s landing backstop, also raises motors_off for T27",
        "A1": "input: operator LAND (read as T10 / P2)",
        "A2": "input: START (read as T9)",
        "A3": "the watchdog in the SENS task (read as T25)",
        "A4": "firmware supervisor cuts motors (read as T26 / T28)",
        "A5": "an ASSERT reboots: any state → INIT",
    }
    missing = set(rows) - used - set(drawn_elsewhere)
    unknown = used - set(rows)
    if missing or unknown:
        sys.exit("transition table and FSM disagree: not drawn %s, not in table %s"
                 % (sorted(missing), sorted(unknown)))
    return rows, drawn_elsewhere


def tested(row):
    return not row["covered_by_test"].startswith("NO")


def ids_html(ids, rows):
    out = []
    for i in ids:
        if tested(rows[i]) or rows[i]["covered_by_test"].startswith("n/a"):
            out.append('<font color="#6b7280">%s</font>' % i)
        else:
            out.append('<font color="#c0262d"><b>%s</b></font>' % i)
    return " ".join(out)


def label(e, rows):
    _, _, ids, guard, action, _, _ = e
    def esc(s):
        s = s.replace("&", "&amp;").replace("<br/>", "\0")
        return s.replace("<", "&lt;").replace(">", "&gt;").replace("\0", "<br/>")
    g, a = esc(guard), esc(action)
    txt = '<font point-size="9">%s</font><br/>%s' % (ids_html(ids, rows), g)
    if a:
        txt += "<br/><i>/ %s</i>" % a
    return "<" + txt + ">"


def edge_color(ids, rows):
    untested = [i for i in ids if rows[i]["covered_by_test"].startswith("NO")]
    if not untested:
        return "#1f2937", "solid"
    if len(untested) == len(ids):
        return "#c0262d", "solid"
    return "#c0262d", "dashed"   # some of the grouped transitions untested


def node(nid, name, desc, fill, extra=""):
    return ('  %s [label=<<b>%s</b><br/><font point-size="9">%s</font>>, fillcolor="%s"%s];'
            % (nid, name, desc, fill, extra))


HEAD = """digraph %s {
  graph [fontname="Helvetica", fontsize=11, rankdir=%s, compound=true, nodesep=0.45, ranksep=0.7,
         newrank=true, labelloc=t, label=<%s>];
  node  [fontname="Helvetica", fontsize=12, shape=box, style="rounded,filled", color="#374151",
         penwidth=1.2, margin="0.15,0.06"];
  edge  [fontname="Helvetica", fontsize=10, color="#1f2937", arrowsize=0.8];
"""

TITLE = ('<b>%s</b><br/><font point-size="10">flight image · one reaction every 100 ms · edges: guard / action · '
         'ids from layer3/transitions.csv · <font color="#c0262d">red: no host test runs it</font> '
         '(dashed red: some of the grouped ids)</font>')


def inner_body(rows, indent="  "):
    L = []
    L.append(indent + 'inner_init [shape=point, width=0.12, color="#111827"];')
    for nid, name, desc in INNER_STATES:
        fill = "#fde8e8" if nid in ("LAND", "REFUSED") else "#ecfdf5"
        extra = ', peripheries=2' if nid in ("LAND", "REFUSED") else ""
        L.append(indent + node(nid, name, desc, fill, extra).strip())
    L.append(indent + 'subgraph cluster_airborne {')
    L.append(indent + '  label=<<font point-size="10"><i>airborne modes</i></font>>; style="dashed,rounded"; '
             'color="#9ca3af"; labeljust=l;')
    L.append(indent + "  " + "; ".join(AIRBORNE) + ";")
    L.append(indent + "}")
    L.append(indent + "inner_init -> TAKEOFF;")
    for e in EDGES:
        if e[5] != "inner":
            continue
        col, sty = edge_color(e[2], rows)
        if e[6] == "group":
            L.append(indent + 'GOVERNED -> LAND [ltail=cluster_airborne, label=%s, color="%s", fontcolor="#1f2937", '
                     'style=%s, penwidth=1.6];' % (label(e, rows), col, sty))
        else:
            L.append(indent + '%s -> %s [label=%s, color="%s", style=%s];' % (e[0], e[1], label(e, rows), col, sty))
    L.append(indent + "{rank=same; LAND; REFUSED;}")
    return L


def outer_nodes(L, with_flight_node):
    L.append('  outer_init [shape=point, width=0.12, color="#111827"];')
    for nid, name, desc in OUTER_STATES:
        fill = {"FAULT": "#fde2e2", "PREFLIGHT": "#eef2ff"}.get(nid, "#eff6ff")
        extra = ', peripheries=2' if nid == "FAULT" else ""
        L.append(node(nid, name, desc, fill, extra))
    if with_flight_node:
        L.append(node("FLIGHT", "FLIGHT", "the core flies:<br/>insp_step every cycle", "#ecfdf5"))
    L.append('  outer_init -> INIT [label=<<font point-size="9">boot, or any ASSERT (A5) reboots</font>>];')


def outer_edges(L, rows, hierarchical):
    for e in EDGES:
        if e[5] != "outer":
            continue
        col, sty = edge_color(e[2], rows)
        a, b, extra = e[0], e[1], ""
        if hierarchical and b == "FLIGHT":
            b, extra = "TAKEOFF", ", lhead=cluster_flight"   # reset transition into the refinement
        if hierarchical and a == "FLIGHT":
            a = "LAND" if e[2] == ["T27"] else "GOVERNED"
            extra = ", ltail=cluster_flight"
        if (e[0], e[1]) in (("PREFLIGHT", "IDLE"), ("ODONE", "IDLE"), ("INIT", "FAULT")):
            extra += ", constraint=false"
        L.append('  %s -> %s [label=%s, color="%s", style=%s%s];' % (a, b, label(e, rows), col, sty, extra))


def hierarchical(rows):
    L = [HEAD % ("drone_fsm", "TB", TITLE % "InspectionDrone: platform state machine, with FLIGHT refined by the core's modes")]
    outer_nodes(L, with_flight_node=False)
    L.append('  subgraph cluster_flight {')
    L.append('    label=<<b>FLIGHT</b> <font point-size="10">(refinement: the core, insp_step; entered by reset → TAKEOFF)</font>>;')
    L.append('    style="rounded,filled"; fillcolor="#f7fdf9"; color="#15803d"; penwidth=1.6; labeljust=l; fontsize=13;')
    L += inner_body(rows, "    ")
    L.append("  }")
    outer_edges(L, rows, hierarchical=True)
    L.append("  {rank=same; TOUCHDOWN; ODONE;}")
    L.append("}")
    return "\n".join(L) + "\n"


def outer_only(rows):
    L = [HEAD % ("outer_fsm", "LR", TITLE % "Outer machine: platform states (ahover_flight.c)")]
    outer_nodes(L, with_flight_node=True)
    outer_edges(L, rows, hierarchical=False)
    L.append("}")
    return "\n".join(L) + "\n"


def inner_only(rows):
    L = [HEAD % ("inner_fsm", "TB", TITLE % "Inner machine: the core's modes during FLIGHT (inspection_drone_reallife.c)")]
    L += inner_body(rows)
    L.append('  exit [shape=plaintext, label=<<font point-size="10">motors_off → outer FLIGHT → TOUCHDOWN (T27)</font>>];')
    L.append('  LAND -> exit [style=dotted, arrowhead=none]; REFUSED -> exit [style=dotted, arrowhead=none];')
    L.append("}")
    return "\n".join(L) + "\n"


def write_edges(rows, notes):
    with open(os.path.join(OUT, "edges.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["machine", "from", "to", "ids", "guard", "action", "kind", "untested_ids", "sources"])
        name = {k: v for k, v, _ in OUTER_STATES + INNER_STATES}
        name.update({"FLIGHT": "FLIGHT", "AIRBORNE": "any airborne mode"})
        for e in EDGES:
            strip = lambda s: s.replace("<br/>", " ")
            w.writerow([e[5], name[e[0]], name[e[1]], " ".join(e[2]), strip(e[3]), strip(e[4]), e[6],
                        " ".join(i for i in e[2] if rows[i]["covered_by_test"].startswith("NO")),
                        " ".join(rows[i]["source_file:line"].split("/")[-1] for i in e[2])])
        for i, why in notes.items():
            w.writerow(["not an edge", rows[i]["from"], rows[i]["to"], i, rows[i]["guard"], why, "",
                        i if rows[i]["covered_by_test"].startswith("NO") else "",
                        rows[i]["source_file:line"].split("/")[-1]])


def main():
    rows, notes = load_table()
    os.makedirs(OUT, exist_ok=True)
    files = {"drone_fsm.dot": hierarchical(rows), "outer_fsm.dot": outer_only(rows), "inner_fsm.dot": inner_only(rows)}
    for fn, text in files.items():
        open(os.path.join(OUT, fn), "w").write(text)
    write_edges(rows, notes)
    dot = shutil.which("dot") or ("/opt/homebrew/bin/dot" if os.path.exists("/opt/homebrew/bin/dot") else None)
    for fn in files:
        if dot:
            subprocess.run([dot, "-Tsvg", fn, "-o", fn[:-4] + ".svg"], cwd=OUT, check=True)
    n_out = sum(1 for e in EDGES if e[5] == "outer")
    n_in = sum(1 for e in EDGES if e[5] == "inner")
    print("fsm: %d outer edges, %d inner edges, covering %d transition ids; svg: %s"
          % (n_out, n_in, sum(len(e[2]) for e in EDGES), "rendered" if dot else "skipped (no dot)"))


if __name__ == "__main__":
    main()
