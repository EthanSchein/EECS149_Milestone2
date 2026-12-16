#!/usr/bin/env python3
"""Build the four CFG layers of the InspectionDrone app from the compiler's own dumps.

Inputs (made by the two shell scripts next to this file):
  cfg/gcc/*.cfg.dot, *.opt.dot  GCC 14.2.1 GIMPLE CFGs (-fdump-tree-{cfg,optimized}-graph-lineno),
                                same flags as the flight image (from the Kbuild .o.cmd files)
  cfg/gcc/obj/*.ci, *.su        GCC -fcallgraph-info=su, -fstack-usage
  cfg/gcc/cf2.elf.dis           arm-none-eabi-objdump -d of build/cf2.elf (the image that flies)
  cfg/coverage/*.lcov           clang source-based coverage of the host tests, one per test binary
  cfg/transitions_spec.py       the state-level transitions (hand-derived, each anchored to a
                                unique piece of source text, resolved here to a line number)

Outputs:
  cfg/layer1/*.dot, functions.csv          per-function CFGs and metrics
  cfg/layer2/callgraph.dot, core_boundary.txt, indirect_calls.txt
  cfg/layer3/platform_fsm.dot, core_fsm.dot, transitions.csv
  cfg/layer4/tasks.dot, stack.csv, timing_measured.txt
  If Graphviz `dot` is on PATH, an .svg next to every .dot.

Usage: python3 cfg/scripts/build_cfg.py      (from the app directory or anywhere)
"""
import collections
import csv
import glob
import importlib.util
import os
import re
import shutil
import subprocess
import sys

APP = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
CFG = os.path.join(APP, "cfg")
GCC = os.path.join(CFG, "gcc")
FW = os.path.abspath(os.path.join(APP, "..", ".."))


def out(*parts):
    p = os.path.join(CFG, *parts)
    os.makedirs(os.path.dirname(p), exist_ok=True)
    return p


def rel(path):
    """Container path /module/... -> path relative to the firmware root."""
    return path.replace("/module/", "")


# --------------------------------------------------------------------------- layer 2 inputs
def module_of(src):
    b = os.path.basename(src)
    if "/inspection/" in src:
        return "core"
    if b in ("ahover_hal.c", "ahover_contracts.c", "ahover_safety.c", "ahover_start.c", "ahover_trigger.c",
             "ahover_ringlog.c", "ahover_proto.c", "ahover_rangestats.c"):
        return "pure"
    if b.startswith("ahover_"):
        return "glue"
    return "firmware"


def read_ci():
    """GCC call graph: defined functions (with stack) and edges with call-site lines."""
    defs, edges, decl = {}, [], {}
    node_re = re.compile(r'node: \{ title: "([^"]+)" label: "[^\\]*\\n([^:]+):(\d+):\d+(?:\\n(\d+) bytes \((\w+)\))?')
    edge_re = re.compile(r'edge: \{ sourcename: "([^"]+)" targetname: "([^"]+)" label: "([^:]+):(\d+):\d+"')
    for f in sorted(glob.glob(os.path.join(GCC, "obj", "*.ci"))):
        if "actuator_bench" in f:
            continue  # flight image: the bench actuator is not linked
        for line in open(f):
            # static functions are titled "<path>:name": keep "file.c:name"
            line = re.sub(r'"/module/[^"]*/([^/"]+\.c):', r'"\1:', line)
            m = node_re.search(line)
            if m:
                name, src, ln, size, kind = m.groups()
                if size is not None:
                    defs[name] = dict(src=rel(src), line=int(ln), stack=int(size), kind=kind, module=module_of(src))
                else:
                    decl.setdefault(name, rel(src))
                continue
            if 'title: "__indirect_call"' in line:
                continue
            m = edge_re.search(line)
            if m:
                a, b, src, ln = m.groups()
                edges.append((a, b, rel(src), int(ln)))
    return defs, edges, decl


LIBC = {"memset", "memcpy", "memcmp", "sqrtf", "cosf", "sinf", "atan2f", "fabsf", "isfinite", "__builtin_isfinite",
        "expf", "logf", "powf", "floorf", "roundf", "strlen", "strcmp", "strncpy", "snprintf", "__aeabi_memclr",
        "__aeabi_memcpy", "__aeabi_memset", "__aeabi_memclr4", "__aeabi_memcpy4", "__aeabi_memset4"}


# --------------------------------------------------------------------------- ELF / stack
def read_elf():
    """Per-function frame size from the prologue, direct calls/tail calls, indirect call sites."""
    funcs, cur = {}, None
    head = re.compile(r"^([0-9a-f]{8}) <([^>]+)>:$")
    ins = re.compile(r"^\s*([0-9a-f]+):\s+(?:[0-9a-f]{4}(?: [0-9a-f]{4})?)\s+(\S+)\s*(.*)$")
    for line in open(os.path.join(GCC, "cf2.elf.dis")):
        line = line.rstrip("\n")
        m = head.match(line)
        if m:
            cur = m.group(2)
            funcs[cur] = dict(addr=int(m.group(1), 16), frame=0, calls=set(), tail=set(), indirect=[], n=0,
                              prologue=True, dynamic=False)
            continue
        if cur is None:
            continue
        m = ins.match(line)
        if not m:
            continue
        f = funcs[cur]
        addr, op, args = m.group(1), m.group(2), m.group(3)
        f["n"] += 1
        if f["prologue"] and f["n"] <= 14:
            if op in ("push", "push.w") or (op.startswith("stmdb") and args.startswith("sp!")):
                f["frame"] += 4 * count_regs(args)
            elif op.startswith("vpush"):
                regs = count_regs(args)
                f["frame"] += (8 if "d" in args.split("{")[1][:2] else 4) * regs
            elif op.startswith("sub") and re.match(r"sp,\s*(sp,\s*)?#(\d+)", args):
                f["frame"] += int(re.match(r"sp,\s*(?:sp,\s*)?#(\d+)", args).group(1))
            elif op.startswith("sub") and re.match(r"sp,\s*(sp,\s*)?r\d", args):
                f["dynamic"] = True
            elif op.startswith("b") and not op.startswith("bic"):
                f["prologue"] = False
        if op.startswith("bl") and not op.startswith("blx"):
            t = re.search(r"<([^>+]+)>", args)
            if t:
                f["calls"].add(t.group(1))
        elif op.startswith("blx"):
            f["indirect"].append(addr)
        elif re.match(r"^b(\.w|\.n)?$", op) or re.match(r"^b(eq|ne|cs|cc|mi|pl|hi|ls|ge|lt|gt|le)(\.w|\.n)?$", op):
            t = re.search(r"<([^>+]+)>", args)
            if t and t.group(1) != cur:
                f["tail"].add(t.group(1))
        elif op.startswith("mov") and args.startswith("sp,"):
            f["dynamic"] = True
    return funcs


def count_regs(args):
    inside = args[args.find("{") + 1:args.find("}")]
    n = 0
    for part in inside.split(","):
        part = part.strip()
        if "-" in part:
            a, b = part.split("-")
            n += int(re.sub(r"\D", "", b)) - int(re.sub(r"\D", "", a)) + 1
        elif part:
            n += 1
    return n


# Indirect call targets resolved by reading the source (cited). Everything else reachable is reported.
INDIRECT_RESOLVED = {
    # eprintf(putc, fmt, ...) / evprintf: DEBUG_PRINT -> consolePrintf passes consolePutchar
    "evprintf": ["consolePutchar"],
    "eprintf": ["consolePutchar"],
    "itoa10": ["consolePutchar"], "itoa10Unsigned": ["consolePutchar"], "itoa16": ["consolePutchar"],
    # app: ext->clockMs, set to nowMs in stepFlight (ahover_flight.c)
    "ahoverHalFlightCycle": ["nowMs"],
    # kve->read/write/flush: src/hal/src/storage.c `static kveMemory_t kve` (EEPROM summary, on the ground)
    **{k: ["readEeprom", "writeEeprom", "flushEeprom"] for k in (
        "kveStorageFindEnd", "kveStorageFindHole", "kveStorageFindItemByKey", "kveStorageFindNextItem",
        "kveStorageGetBuffer", "kveStorageGetItemInfo", "kveStorageMoveMemory", "kveStorageWriteEnd",
        "kveStorageWriteHole", "kveStorageWriteItem")},
    # motorMap[id]->setCompare: TIM_SetCompare1..4 (src/drivers/src/motors.c, motors_def.c)
    "motorsSetRatio": ["TIM_SetCompare1", "TIM_SetCompare2", "TIM_SetCompare3", "TIM_SetCompare4"],
}

# FreeRTOS Cortex-M4F port, worst case context on the task's own stack (PSP):
#   hardware frame with lazy FP state (8 + 18 words) + software-saved r4-r11, r14 (9) + s16-s31 (16).
CONTEXT_BYTES = (8 + 18 + 9 + 16) * 4


def worst_stack(funcs, entry, exclude=frozenset()):
    """Longest-stack path from entry over direct calls and tail calls (tail calls reuse the frame)."""
    # Longest *simple* path: a call back into a function already on the path (recursion; here only
    # assertFail -> printf -> queue -> configASSERT -> assertFail, a double fault) is counted once.
    # A result computed while such a cycle was cut depends on the path above it, so it is not cached
    # (otherwise the answer would depend on traversal order).
    memo, onstack, unresolved, cycles = {}, [], set(), set()

    def go(fn):
        if fn in memo:
            return memo[fn] + (frozenset(),)
        if fn in exclude:
            return (0, [], frozenset())
        if fn not in funcs:
            unresolved.add(fn)
            return (0, [fn], frozenset())
        if fn in onstack:
            cycles.add(fn)
            return (0, [fn + " (recursion, counted once)"], frozenset([fn]))
        onstack.append(fn)
        f = funcs[fn]
        best, cut = (0, []), set()
        for c in sorted(f["calls"] | set(INDIRECT_RESOLVED.get(fn, []))):
            d, p, t = go(c)
            cut |= t
            if d > best[0]:
                best = (d, p)
        own = f["frame"]
        res = (own + best[0], [f"{fn}({own})"] + best[1])
        for c in sorted(f["tail"]):
            if c in funcs and funcs[c]["addr"] != f["addr"]:
                d, p, t = go(c)
                cut |= t
                if d > res[0]:
                    res = (d, [f"{fn}->tail"] + p)
        onstack.pop()
        cut.discard(fn)
        if not cut:
            memo[fn] = res
        return res + (frozenset(cut),)

    total, path, _ = go(entry)
    reach = set()

    def walk(fn):
        if fn in reach or fn not in funcs:
            return
        reach.add(fn)
        for c in funcs[fn]["calls"] | funcs[fn]["tail"] | set(INDIRECT_RESOLVED.get(fn, [])):
            walk(c)

    walk(entry)
    ind = sorted((fn, len(funcs[fn]["indirect"])) for fn in reach if funcs[fn]["indirect"] and fn not in INDIRECT_RESOLVED)
    dyn = sorted(fn for fn in reach if funcs[fn]["dynamic"])
    return total, path, ind, dyn, cycles, len(reach)


# --------------------------------------------------------------------------- layer 1
def parse_dot(path):
    """Split a GCC -graph dump into functions: blocks (id -> label) and edges."""
    text = open(path).read()
    fns = {}
    for m in re.finditer(r'subgraph "cluster_([^"]+)" \{(.*?)\n\}\n', text, re.S):
        name, body = m.group(1), m.group(2)
        blocks = dict(re.findall(r'\t(fn_\d+_basic_block_\d+) \[[^\n]*?label="(.*?)"\];', body, re.S))
        edges = re.findall(r'\t(fn_\d+_basic_block_\d+):s -> (fn_\d+_basic_block_\d+):n \[([^\]]*)\]', body)
        fns[name] = dict(blocks=blocks, edges=edges, body=body)
    return fns


def back_edges(blocks, edges):
    succ = collections.defaultdict(list)
    for a, b, _ in edges:
        succ[a].append(b)
    entry = next((k for k in blocks if k.endswith("_basic_block_0")), None)
    color, back = {}, []
    stack = [(entry, iter(succ[entry]))] if entry else []
    color[entry] = 1
    while stack:
        n, it = stack[-1]
        nxt = next(it, None)
        if nxt is None:
            color[n] = 2
            stack.pop()
            continue
        c = color.get(nxt, 0)
        if c == 1:
            back.append((n, nxt))
        elif c == 0:
            color[nxt] = 1
            stack.append((nxt, iter(succ[nxt])))
    return back


LINE_RE = re.compile(r"\[/module/([^:\]]+):(\d+):\d+\]")


def block_lines(label):
    return sorted({int(l) for _, l in LINE_RE.findall(label)})


LAYER1 = ["flightTaskCycle", "stepInit", "stepIdle", "stepPreflight", "stepFlight", "stepTouchdown",
          "serviceStartRequest", "insp_step", "insp_ranger_step", "insp_margin_step", "insp_governor_step",
          "insp_monitor_step", "insp_monitor_track", "insp_velocity_action", "ahoverHalFlightCycle",
          "ahoverHalAfterStep", "ahoverHalRequestLand", "ahoverHalFillInput", "ahoverHalConvertOutput",
          "ahoverMonitorUpdate", "ahoverFailsafeStep", "ahoverFailsafeStart", "ahoverWatchdogCheck",
          "ahoverSensorTask", "ahoverFlightTask", "ahoverLinkTask", "handleStart", "ahoverStarterDecide",
          "ahoverPreflightEvaluate", "ahoverContractsStep"]

# Loop bounds, from reading the loop header (file:line is the header's source line).
LOOP_BOUNDS = {
    "ahoverSensorTask": "for(;;) task loop, one pass per vTaskDelayUntil(100 ms); inner `for i<4` motorReq: 4",
    "ahoverFlightTask": "for(;;) task loop, one pass per notify or 150 ms timeout",
    "ahoverLinkTask": "for(;;) task loop, one pass per packet or 1000 ms receive timeout",
    "handleStart": "waited < AHOVER_START_REPLY_WAIT_MS (650) step 10 -> <= 65 iterations, each vTaskDelay(10 ms)",
    "ahoverStarterDecide": "i < AHOVER_START_HISTORY (constant)",
    "ahoverMonitorUpdate": "i FRONT..UP: 5; i < AHOVER_MON_COUNT (14)",
    "flightTaskCycle": "none of its own (callees: printBlockedSensors i<=RIGHT: 4)",
    "ahoverPreflightEvaluate": "constant range-sensor loops (<= 6)",
    "ahoverContractsStep": "per channel (2) and fixed-size windows",
    "insp_step": "none",
}

FIRMWARE_CALL = re.compile(r"\b(commanderSetSetpoint|commanderRelaxPriority|supervisor\w+|paramGet\w+|paramSet\w+|"
                           r"crtpSendPacket|appchannel\w+|xSemaphore\w+|xTask\w+|ulTask\w+|vTask\w+|"
                           r"taskENTER_CRITICAL|vPortEnterCritical|vPortExitCritical|eprintf|consolePrintf|logGet\w+|"
                           r"usecTimestamp|sensorsAreCalibrated|stateEstimatorGetType|controllerGetType|"
                           r"commanderGet\w+|ledseq\w+|eeprom\w+|i2c\w+)\s*\(")


APP_NAMES = set()


def layer1(dl):
    APP_NAMES.update(k.split(":")[-1] for k in dl)
    for f in glob.glob(os.path.join(GCC, "*.cfg.dot")):
        APP_NAMES.update(re.findall(r'subgraph "cluster_(\w+)', open(f).read()))
    rows = []
    rendered = []
    for f in sorted(glob.glob(os.path.join(GCC, "*.cfg.dot"))):
        tag = os.path.basename(f)[:-len(".cfg.dot")]
        if tag == "ahover_actuator_bench":
            continue
        fns = parse_dot(f)
        opt = parse_dot(f.replace(".cfg.dot", ".opt.dot"))
        for name, g in fns.items():
            fname = name.split(" ")[0]
            blocks, edges = g["blocks"], g["edges"]
            n, e = len(blocks), len(edges)
            conds = sum(1 for lab in blocks.values() if re.search(r"(\\l|\|)if\\ \(|switch\\ \(", lab))
            be = back_edges(blocks, edges)
            fw = sorted({m.group(1) for lab in blocks.values() for m in FIRMWARE_CALL.finditer(lab.replace("\\ ", " "))}
                        - APP_NAMES)
            nan_guards = sum(len(re.findall(r"(?:<=|>=|<|>)\\ [^\\]*?(?:\\l|$)", lab)) for lab in blocks.values()
                             if re.search(r"if\\ \([^)]*(?:float|_\d+\\ [<>]=?\\ [0-9.]+e)", lab))
            lines = sorted({l for lab in blocks.values() for l in block_lines(lab)})
            src = next((p for lab in blocks.values() for p, _ in LINE_RE.findall(lab)), tag)
            o = opt.get(name) or next((v for k, v in opt.items() if k.split(" ")[0] == fname), None)
            rows.append(dict(function=fname, file=rel("/module/" + src) if not src.startswith("examples") else src,
                             first_line=lines[0] if lines else "", blocks=n, edges=e,
                             cyclomatic=e - n + 2, decisions=conds, loops=len(be),
                             loop_bound=LOOP_BOUNDS.get(fname, "" if not be else "see header"),
                             opt_blocks=len(o["blocks"]) if o else "inlined/removed",
                             firmware_calls=" ".join(fw)))
            if fname in LAYER1:
                rendered.append(write_fn_dot(fname, g, be, fw))
    rows.sort(key=lambda r: (r["file"], r["function"]))
    with open(out("layer1", "functions.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    return rows, rendered


def write_fn_dot(fname, g, back, fw):
    """A standalone, annotated CFG for one function: back edges red, firmware calls orange,
    exits double-circled, each block labelled with its source lines."""
    path = out("layer1", f"{fname}.dot")
    bset = set(back)
    with open(path, "w") as fh:
        fh.write(f'digraph "{fname}" {{\n  label="{fname}  (GCC 14.2.1 GIMPLE CFG, flight-image flags)\\n'
                 f'red: loop back edge   orange: block calls the firmware   dashed: exceptional/abnormal";\n'
                 f'  labelloc=t; node [shape=box, fontname="Helvetica", fontsize=9];\n')
        for bid, lab in g["blocks"].items():
            plain = lab.replace("\\ ", " ").replace("\\l", "\n")
            ln = block_lines(lab)
            short = bid.split("_")[-1]
            calls = sorted({m.group(1) for m in FIRMWARE_CALL.finditer(plain)} - APP_NAMES)
            kind = "ENTRY" if "ENTRY" in plain else ("EXIT" if "EXIT" in plain else "")
            text = kind or f"bb {short}" + (f"\\nL{ln[0]}-{ln[-1]}" if len(ln) > 1 else (f"\\nL{ln[0]}" if ln else ""))
            if re.search(r"\bif \(|switch \(", plain):
                cond = re.search(r"(if \([^\n]*\)|switch \([^\n]*\))", plain)
                text += "\\n" + re.sub(r"\[/module/[^\]]+\]\s*", "", cond.group(1))[:60].replace('"', "'")
            if calls:
                text += "\\ncalls: " + ", ".join(calls)[:60]
            if "return" in plain and kind == "":
                text += "\\nreturn"
            attrs = []
            if calls:
                attrs.append('style=filled, fillcolor="#fbd7a8"')
            if kind:
                attrs.append("shape=doublecircle" if kind == "EXIT" else "shape=Mdiamond")
            fh.write(f'  {bid} [label="{text}"{", " if attrs else ""}{", ".join(attrs)}];\n')
        for a, b, attr in g["edges"]:
            style = ', color=red, penwidth=2' if (a, b) in bset else ""
            if "dotted" in attr or "dashed" in attr:
                style += ", style=dashed"
            fh.write(f"  {a} -> {b} [{style.lstrip(', ')}];\n")
        fh.write("}\n")
    return path


# --------------------------------------------------------------------------- layer 2
def layer2(defs, edges, decl):
    mods = {k: v["module"] for k, v in defs.items()}
    colors = {"core": "#cfe8cf", "pure": "#d6e4f5", "glue": "#f5e3c3", "firmware": "#eeeeee"}
    ext = sorted({b for _, b, _, _ in edges if b not in defs})
    seen = set()
    with open(out("layer2", "callgraph.dot"), "w") as fh:
        fh.write('digraph callgraph {\n  rankdir=LR; node [shape=box, style=filled, fontname="Helvetica", fontsize=9];\n'
                 '  label="Static call graph, flight image (GCC -fcallgraph-info). Green: core (src/inspection), '
                 'blue: pure platform, tan: firmware glue, grey: firmware/libc.\\nThe edge set core -> firmware must be '
                 'empty (README section 1): see core_boundary.txt."; labelloc=t;\n')
        for mod in ("core", "pure", "glue"):
            fh.write(f'  subgraph "cluster_{mod}" {{ label="{mod}"; style=rounded;\n')
            for k, v in defs.items():
                if v["module"] == mod:
                    fh.write(f'    "{k}" [fillcolor="{colors[mod]}", tooltip="{v["src"]}:{v["line"]}, {v["stack"]} B"];\n')
            fh.write("  }\n")
        fh.write('  subgraph "cluster_fw" { label="firmware / libc (called, not analysed here)"; style=rounded;\n')
        for k in ext:
            fh.write(f'    "{k}" [fillcolor="{colors["firmware"]}"];\n')
        fh.write('  }\n  "ahoverHalFlightCycle" -> "nowMs" [style=dashed, label="indirect: ext->clockMs (hal.c:442)"];\n')
        for a, b, src, ln in edges:
            if (a, b) in seen:
                continue
            seen.add((a, b))
            fh.write(f'  "{a}" -> "{b}" [tooltip="{src}:{ln}"];\n')
        fh.write('  "ahoverFlightTask" [shape=octagon]; "ahoverSensorTask" [shape=octagon]; "ahoverLinkTask" [shape=octagon];\n')
        fh.write('  "appInit" [shape=octagon, xlabel="entry: overrides weak appInit (app_api)"];\n}\n')

    # Boundary check: every callee of a core function must itself be core, or libc/libm.
    bad, libc_used = [], set()
    for a, b, src, ln in edges:
        if mods.get(a) == "core" and mods.get(b) != "core":
            if b in LIBC or b.startswith("__builtin"):
                libc_used.add(b)
            else:
                bad.append(f"{a} -> {b}  ({src}:{ln})")
    und = open(os.path.join(GCC, "undefined_symbols.txt")).read()
    core_und = []
    for block in und.split("## ")[1:]:
        head, *syms = block.strip().split("\n")
        if "/inspection/" in head:
            core_und += [s.split()[-1] for s in syms if s.strip()]
    with open(out("layer2", "core_boundary.txt"), "w") as fh:
        fh.write("Claim (README section 1): the core never calls a firmware function.\n\n")
        fh.write(f"GCC call graph, core -> non-core edges other than libc/libm: {len(bad)}\n")
        for b in bad:
            fh.write("  " + b + "\n")
        fh.write(f"libc/libm used by the core: {', '.join(sorted(libc_used)) or 'none'}\n\n")
        fh.write("Cross-check on the linked objects (arm-none-eabi-nm -u src/inspection/*.o):\n")
        fh.write("  undefined symbols: " + (", ".join(sorted(set(core_und))) or "none") + "\n")
        fw_like = sorted({s for s in core_und if s not in LIBC and not s.startswith("__aeabi") and
                          not any(s.startswith(p) for p in ("insp_",))})
        fh.write("  of which neither core, libc/libm nor compiler runtime: " + (", ".join(fw_like) or "none") + "\n")
        fh.write("\nVERDICT: " + ("HOLDS" if not bad and not fw_like else "VIOLATED") + "\n")
    with open(out("layer2", "indirect_calls.txt"), "w") as fh:
        fh.write("Indirect calls in the app (GCC -fcallgraph-info: __indirect_call):\n")
        for f in sorted(glob.glob(os.path.join(GCC, "obj", "*.ci"))):
            for line in open(f):
                if 'targetname: "__indirect_call"' in line:
                    m = re.search(r'sourcename: "([^"]+)".*label: "([^"]+)"', line)
                    fh.write(f"  {m.group(1)} at {rel(m.group(2))}\n")
        fh.write("  resolved: ext->clockMs is set once, to nowMs (src/ahover_flight.c, stepFlight .clockMs = nowMs);\n"
                 "  ahoverHalFlightCycle falls back to the cycle's nowMs if it is NULL (hal.c:442).\n"
                 "Weak-symbol overrides: appInit (ahover_main.c) replaces the firmware's weak appInit, so appMain()\n"
                 "  is never called (dead code by design: ahover_main.c:78-81).\n")
    return bad, sorted(set(core_und)), libc_used


# --------------------------------------------------------------------------- layer 3
def load_spec():
    spec = importlib.util.spec_from_file_location("ts", os.path.join(CFG, "transitions_spec.py"))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def resolve(file, anchor, nth=1, within=None):
    """Line number of the nth occurrence of `anchor` in `file` (inside function `within`, if given)."""
    lines = open(os.path.join(FW, file)).read().split("\n")
    lo, hi = 0, len(lines)
    if within:
        pat = re.compile(r"^[a-zA-Z].*\b" + re.escape(within) + r"\s*\([^;]*$")
        lo = next(i for i, l in enumerate(lines) if pat.match(l))
        hi = next((i for i in range(lo + 1, len(lines)) if lines[i].startswith("}")), len(lines))
    hits = [i + 1 for i in range(lo, hi) if anchor in lines[i]]
    if len(hits) < nth:
        raise SystemExit(f"anchor not found: {file}:{within}: {anchor!r} #{nth}")
    return hits[nth - 1]


def read_lcov():
    """Union over the test binaries: (file basename-path, line) -> count; branches (file,line) -> [counts]."""
    lines, br = collections.Counter(), collections.defaultdict(list)
    per_test = collections.defaultdict(set)
    for f in sorted(glob.glob(os.path.join(CFG, "coverage", "*.lcov"))):
        test = os.path.basename(f)[:-5]
        cur = None
        for l in open(f):
            if l.startswith("SF:"):
                p = os.path.realpath(l[3:].strip())
                cur = os.path.relpath(p, FW)
            elif l.startswith("DA:") and cur:
                ln, c = l[3:].strip().split(",")[:2]
                lines[(cur, int(ln))] += int(c)
                if int(c):
                    per_test[(cur, int(ln))].add(test)
            elif l.startswith("BRDA:") and cur:
                ln, blk, b, c = l[5:].strip().split(",")
                br[(cur, int(ln), int(b))].append(0 if c == "-" else int(c))
    return lines, br, per_test


def layer3(spec):
    cov, br, per_test = read_lcov()
    rows = []
    for t in spec.TRANSITIONS:
        ln = resolve(t["file"], t["anchor"], t.get("nth", 1), t.get("within"))
        key = (t["file"], ln)
        if "branch" in t:
            counts = br.get((t["file"], ln, t["branch"]), [0])
            hit = sum(counts)
        else:
            hit = cov.get(key, None)
        tests = sorted(per_test.get(key, []))
        covered = "n/a (firmware)" if hit is None else (f"yes ({hit}x: {', '.join(tests)})" if hit else "NO")
        rows.append(dict(id=t["id"], layer=t["layer"], frm=t["from"], to=t["to"], guard=t["guard"], action=t.get("action", ""),
                         source=f'{t["file"]}:{ln}', timing_bound=t.get("bound", ""), covered_by_test=covered,
                         async_src=t.get("async", "")))
    with open(out("layer3", "transitions.csv"), "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["id", "layer", "from", "to", "guard", "action", "source_file:line", "timing_bound",
                    "covered_by_test", "async_source"])
        for r in rows:
            w.writerow([r["id"], r["layer"], r["frm"], r["to"], r["guard"], r["action"], r["source"], r["timing_bound"],
                        r["covered_by_test"], r["async_src"]])

    def fsm_dot(name, layer, states, title, extra=""):
        with open(out("layer3", name), "w") as fh:
            fh.write(f'digraph "{name}" {{\n  label="{title}\\nsolid: synchronous (in a switch of the cycle)  '
                     f'dashed: asynchronous source  red label: transition no host test executes";\n'
                     '  labelloc=t; rankdir=LR; node [shape=box, style="rounded,filled", fillcolor="#eef3fb", '
                     'fontname="Helvetica"]; edge [fontname="Helvetica", fontsize=8];\n')
            fh.write(extra)
            for s in states:
                fh.write(f'  "{s}";\n')
            for r in rows:
                if r["layer"] != layer:
                    continue
                lab = f'{r["id"]}: {r["guard"]}\\n{r["source"].split("/")[-1]}'
                if r["timing_bound"]:
                    lab += f'\\n[{r["timing_bound"]}]'
                col = ', fontcolor=red, color=red' if r["covered_by_test"] == "NO" else ""
                sty = ", style=dashed" if r["async_src"] else ""
                fh.write(f'  "{r["frm"]}" -> "{r["to"]}" [label="{lab}"{col}{sty}];\n')
            fh.write("}\n")

    fsm_dot("platform_fsm.dot", "platform",
            ["INIT", "IDLE", "PF_COUNTDOWN", "PF_EST_RESET", "PF_CONVERGE", "PF_ARM", "FLIGHT", "TOUCHDOWN", "DONE",
             "FAULT", "any PREFLIGHT phase", "LINK task", "SENS task", "firmware supervisor"],
            "Platform state machine (ahover_flight.c flightTaskCycle), flight image",
            '  subgraph cluster_pf { label="PREFLIGHT"; style=rounded; "PF_COUNTDOWN"; "PF_EST_RESET"; "PF_CONVERGE"; '
            '"PF_ARM"; "any PREFLIGHT phase"; }\n  "FAULT" [fillcolor="#f6c9c9", xlabel="latched until reboot"];\n'
            '  "LINK task" [shape=cds, fillcolor="#fff2b3"]; "SENS task" [shape=cds, fillcolor="#fff2b3"]; '
            '"firmware supervisor" [shape=cds, fillcolor="#fff2b3"];\n')
    fsm_dot("core_fsm.dot", "core",
            ["TAKEOFF", "GOVERNED", "RETREAT", "HOVER", "DONE", "LAND", "REFUSED", "motors off -> platform TOUCHDOWN",
             "any airborne mode", "platform (ahover_hal.c)"],
            "Core mode machine inside platform FLIGHT (insp_step) plus the platform's requests to land",
            '  "platform (ahover_hal.c)" [shape=cds, fillcolor="#fff2b3"];\n')
    return rows


# --------------------------------------------------------------------------- layer 4
def layer4(funcs, su_defs):
    rows = []
    budgets = {"ahoverFlightTask": 800 * 4, "ahoverSensorTask": 400 * 4, "ahoverLinkTask": 300 * 4}
    report = []
    # assertFail never returns (motorsStop, print, NVIC_SystemReset). Its own depth, one pass, with any
    # re-entry into assertFail cut: a configASSERT failing *inside* assertFail would recurse.
    a_total, a_path, _, _, a_cycles, _ = worst_stack(funcs, "assertFail")
    for entry, budget in budgets.items():
        total, path, ind, dyn, cycles, nreach = worst_stack(funcs, entry, exclude=frozenset({"assertFail"}))
        need = total + CONTEXT_BYTES
        bound = need + a_total   # an assert at the deepest point of the deepest path: conservative
        rows.append(dict(task=entry, budget_bytes=budget, worst_path_bytes=total, context_bytes=CONTEXT_BYTES,
                         worst_total=need, margin_bytes=budget - need, margin_pct=round(100 * (budget - need) / budget, 1),
                         assert_handler_bytes=a_total, bound_with_assert=bound,
                         margin_pct_with_assert=round(100 * (budget - bound) / budget, 1),
                         functions_reached=nreach, unresolved_indirect=" ".join(f"{f}({n})" for f, n in ind),
                         dynamic_sp=" ".join(dyn), recursion=" ".join(sorted(cycles)), worst_path=" > ".join(path),
                         assert_path=" > ".join(a_path)))
    with open(out("layer4", "stack.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    # .su vs ELF prologue for the app's own functions
    diffs = []
    for k, v in su_defs.items():
        if k in funcs and funcs[k]["frame"] != v["stack"]:
            diffs.append((k, v["stack"], funcs[k]["frame"]))
    with open(out("layer4", "stack_crosscheck.txt"), "w") as fh:
        fh.write("Frame size of every app function: GCC -fstack-usage (.su) vs the prologue in cf2.elf.\n")
        fh.write(f"functions compared: {sum(1 for k in su_defs if k in funcs)}, differing: {len(diffs)}\n")
        for k, a, b in sorted(diffs):
            fh.write(f"  {k}: .su {a} B, ELF prologue {b} B\n")
        fh.write("(.su counts the frame after the prologue the same way; a function inlined everywhere has no ELF "
                 "symbol and is not compared.)\n")

    # measured timing from the onboard logs
    gaps, ages_w, ages_f, nflt, nlog = collections.Counter(), [], [], 0, 0
    for f in sorted(set(glob.glob(os.path.join(APP, "insp_log_*.csv")) + glob.glob(os.path.join(APP, "flights_*", "*.csv")) +
                        glob.glob(os.path.join(APP, "*mission*.csv")))):
        r = list(csv.DictReader(open(f)))
        if not r or "time_ms" not in r[0]:
            continue
        nlog += 1
        t = [int(x["time_ms"]) for x in r]
        for a, b in zip(t, t[1:]):
            gaps[b - a] += 1
        for x in r:
            if x["state"] == "FLIGHT":
                nflt += 1
                if x["wall_age_ms"]:
                    ages_w.append(int(x["wall_age_ms"]))
                if x["floor_age_ms"]:
                    ages_f.append(int(x["floor_age_ms"]))
    with open(out("layer4", "timing_measured.txt"), "w") as fh:
        fh.write(f"Onboard logs read: {nlog} (files may repeat a flight under two names), FLIGHT records: {nflt}\n")
        fh.write(f"Cycle-to-cycle interval of AHV-FLT (record timeMs = the cycle's tick time): {dict(gaps)}\n")
        fh.write(f"Wall data age at the step, max {max(ages_w)} ms; floor, max {max(ages_f)} ms "
                 f"(GL2 bound 150 ms; a lower bound of publication->decision, README 4.2)\n")
    return rows


def task_dot():
    with open(out("layer4", "tasks.dot"), "w") as fh:
        fh.write(r'''digraph tasks {
  label="Inter-task and timing graph, flight image (FreeRTOS 1 kHz tick, preemptive, time-sliced)\nPriorities from src/config/config.h and src/ahover_config.h. Plain arrows: data or wake-ups. Bold: the control path.";
  labelloc=t; rankdir=LR; fontname="Helvetica"; node [fontname="Helvetica", fontsize=10]; edge [fontname="Helvetica", fontsize=8];
  subgraph cluster_app { label="App Layer (this app)"; style=rounded;
    SENS [shape=box, style=filled, fillcolor="#fde2c4", label="AHV-SENS  prio 2, stack 400 w\nvTaskDelayUntil 100 ms\nacquire() -> snapshot\nnotify FLT; watchdog + failsafe lander"];
    FLT  [shape=box, style=filled, fillcolor="#fde2c4", label="AHV-FLT  prio 2, stack 800 w\nulTaskNotifyTake(150 ms)\nflightTaskCycle: envelope -> insp_step -> responses -> setpoint"];
    LINK [shape=box, style=filled, fillcolor="#fff2b3", label="AHV-LINK  prio 1, stack 300 w\nappchannelReceive(1000 ms)\nSTATUS INSP LIVE RANGES LAND START"];
    snap [shape=cylinder, label="latest snapshot\nsnapLock (mutex, prio inheritance)\nheld: one struct copy + rangestats update"];
    dlog [shape=cylinder, label="datalog ring\nmutex: one 72-B record copy"];
    startslot [shape=cylinder, label="START slot\ntaskENTER_CRITICAL"];
    landp [shape=cylinder, label="ahoverParams.land\n(uint8, no lock)"];
    hb [shape=cylinder, label="heartbeat\n(volatile u32)"];
  }
  subgraph cluster_fw { label="firmware"; style=rounded;
    STAB [shape=box, style=filled, fillcolor="#dde8f7", label="stabilizer  prio 5, 1 kHz\nKalman state -> commander -> supervisor -> PID 500/100 Hz -> motors"];
    KAL [shape=box, style=filled, fillcolor="#dde8f7", label="Kalman task  prio 2\n(time-sliced with SENS, FLT)"];
    CMD [shape=cylinder, label="commander setpoint\n(queue overwrite, priority EXTRX)"];
    SUP [shape=box, style=filled, fillcolor="#dde8f7", label="supervisor\ntumble; setpoint age > 0.5 s warn, > 2 s shutdown;\nCRTP e-stop; assertFail -> motorsStop, reset"];
    DRV [shape=box, style=filled, fillcolor="#dde8f7", label="multiranger / flow / ToF drivers  prio 2-3\npublish ranges + timestamps"];
    PARAM [shape=box, style=filled, fillcolor="#dde8f7", label="CRTP rx prio 2, param/mem tasks prio 1\nsyslink prio 3 (BLE via nRF51)"];
  }
  DRV -> SENS [label="log vars, 25-100 ms"];
  SENS -> snap [label="write, every 100 ms"];
  snap -> FLT [label="copy at cycle start"];
  SENS -> FLT [label="xTaskNotifyGive\n(GL1: acquisition -> decision <= 50 ms)", style=bold];
  FLT -> hb [label="++ per cycle"];
  hb -> SENS [label="watchdog: no change > 350 ms in FLIGHT\n-> failsafe descent from SENS"];
  SENS -> CMD [label="failsafe only:\nSetVelocity / MotorsOff", style=dashed, color=red];
  FLT -> CMD [label="one setpoint per cycle\n(GL2: publication -> decision <= 150 ms)", style=bold];
  CMD -> STAB [style=bold];
  STAB -> SUP; SUP -> FLT [label="canFly/tumbled/locked\nread each cycle", style=dashed];
  KAL -> STAB [label="state"];
  KAL -> SENS [label="estimate via log vars"];
  FLT -> dlog [label="1 record / cycle"]; dlog -> LINK [label="LIVE / download"];
  snap -> LINK [label="RANGES (copy)"];
  PARAM -> LINK [label="app channel packets"];
  LINK -> startslot [label="post START"]; startslot -> FLT [label="decided next cycle\n(expires after 500 ms)"];
  LINK -> landp [label="LAND: land = 1"]; PARAM -> landp [label="param write ahover.land"]; landp -> FLT [label="read + cleared in the cycle"];
}
''')


def clang_crosscheck(defs, edges):
    """GCC's call graph is taken after optimisation (-Os inlines static helpers); Clang's is the source's.
    Every GCC edge must also be a Clang edge (else one of the two tools is wrong); Clang edges GCC lacks
    should all be calls GCC inlined or replaced by a builtin."""
    cdir = os.path.join(CFG, "clang")
    if not os.path.isdir(cdir):
        return None
    cl = set()
    for f in glob.glob(os.path.join(cdir, "*.callgraph")):
        for line in open(f):
            m = re.match(r"\s*Function: (\S+) calls: (.*)$", line)
            if m and m.group(1) != "<":
                for c in m.group(2).split():
                    cl.add((m.group(1), c))
    tus = {os.path.basename(f)[:-len(".callgraph")] for f in glob.glob(os.path.join(cdir, "*.callgraph"))}
    bare = lambda n: re.sub(r"\.(constprop|isra|part|cold)\.\d+", "", n.split(":")[-1])
    skip = lambda n: n.startswith("__") or n in LIBC
    gcc = {(bare(a), bare(b)) for a, b, src, _ in edges if os.path.basename(src)[:-2] in tus}
    def closure(es):
        succ = collections.defaultdict(set)
        for a, b in es:
            succ[a].add(b)
        memo = {}
        def reach(n, seen=None):
            if n in memo:
                return memo[n]
            seen = seen or set()
            out_ = set()
            stack = [n]
            while stack:
                x = stack.pop()
                for y in succ.get(x, ()):
                    if y not in out_:
                        out_.add(y)
                        stack.append(y)
            memo[n] = out_
            return out_
        return reach
    rc, rg = closure(cl), closure(gcc)
    # GCC (after inlining) a -> b is sound iff Clang (source) has a path a ->* b.
    # Firmware API that is a macro over a different function: in the firmware headers the macro
    # expands to the right-hand side; the host stubs (test/stubs) define the left-hand name instead.
    STUB = {"eprintf": "stubDebugPrint", "xTaskGenericNotify": "xTaskNotifyGive",
            "ulTaskGenericNotifyTake": "ulTaskNotifyTake"}
    STUB_MACRO_NOOP = {"xQueueSemaphoreTake", "xQueueGenericSend", "vPortEnterCritical", "vPortExitCritical",
                       "xQueueCreateMutexStatic"}   # stubs: xSemaphoreTake/Give, taskENTER/EXIT_CRITICAL -> no call
    raw_only = sorted(e for e in gcc if not skip(e[1]) and e[0] in {x for x, _ in cl} and e[1] not in rc(e[0]))
    only_gcc, by_stub = [], []
    for a, b in raw_only:
        if b in STUB_MACRO_NOOP or (b in STUB and STUB[b] in rc(a)) or (b in STUB and b == "eprintf"):
            by_stub.append((a, b))
        elif b in {bare(x) for x in defs} and b in rc(a):
            continue
        else:
            only_gcc.append((a, b))
    # Clang a -> b missing in GCC: fine if GCC still reaches b from a (b inlined into a), or a itself
    # has no out-of-line copy (inlined into its callers).
    gcc_defined = {bare(k) for k in defs}
    only_clang = sorted(e for e in cl if not skip(e[1]) and e[0] in gcc_defined and e not in gcc
                        and e[1] not in rg(e[0]) and e[1] in gcc_defined)
    with open(out("layer2", "gcc_vs_clang.txt"), "w") as fh:
        fh.write(f"TUs compared: {len(tus)}; GCC edges {len(gcc)}, Clang edges {len(cl)}\n")
        fh.write(f"GCC edges with no Clang path, explained by the host stubs (a firmware macro the stub defines "
                 f"differently): {len(by_stub)}\n")
        for a, b in by_stub:
            fh.write(f"  {a} -> {b}\n")
        fh.write(f"GCC edges with no Clang path, unexplained (must be 0): {len(only_gcc)}\n")
        for a, b in only_gcc:
            fh.write(f"  {a} -> {b}\n")
        fh.write("(a GCC edge is checked against the transitive Clang graph: -Os inlining hoists callees' calls)\n")
        fh.write(f"Clang edges GCC replaced by inlining at that call site although the callee also has an "
                 f"out-of-line copy (used elsewhere, e.g. nowMs as ext->clockMs): {len(only_clang)}\n")
        for a, b in only_clang:
            fh.write(f"  {a} -> {b}\n")
    return len(only_gcc), len(only_clang)


def render_all():
    dot = shutil.which("dot")
    if not dot:
        return False
    for f in glob.glob(os.path.join(CFG, "layer*", "*.dot")):
        subprocess.run([dot, "-Tsvg", f, "-o", f[:-4] + ".svg"], check=False,
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    return True


def main():
    for d in ("layer1", "layer2", "layer3", "layer4"):
        shutil.rmtree(os.path.join(CFG, d), ignore_errors=True)
    defs, edges, decl = read_ci()
    rows1, rendered = layer1(defs)
    bad, core_und, libc = layer2(defs, edges, decl)
    spec = load_spec()
    rows3 = layer3(spec)
    funcs = read_elf()
    rows4 = layer4(funcs, defs)
    task_dot()
    cc = clang_crosscheck(defs, edges)
    rendered_svg = render_all()
    print(f"layer1: {len(rows1)} functions, {len(rendered)} annotated CFGs")
    print(f"layer2: {len(defs)} app functions, {len(edges)} call sites; core->firmware edges: {len(bad)}; "
          f"core undefined symbols: {', '.join(core_und)}")
    print(f"layer3: {len(rows3)} transitions, not executed by any host test: "
          f"{sum(1 for r in rows3 if r['covered_by_test'] == 'NO')}")
    for r in rows4:
        print(f"layer4 stack {r['task']}: {r['worst_total']} / {r['budget_bytes']} B (margin {r['margin_pct']} %), "
              f"unresolved indirect: {r['unresolved_indirect'] or 'none'}")
    print(f"layer2 cross-check: GCC-only edges {cc[0]}, Clang-only (inlined) {cc[1]}" if cc else "clang: not run")
    print("svg: " + ("rendered" if rendered_svg else "skipped (Graphviz `dot` not on PATH)"))


if __name__ == "__main__":
    main()
