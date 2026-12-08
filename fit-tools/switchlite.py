#!/usr/bin/env python3
"""switchlite.py: autolite.py for a switch position the document does not ship with (Red channel, Lead input, Turbo II ...).
The document is read from the ref as autolite reads it, with the named switch groups moved; pool (repo gen_pool.py, the moved
throws applied to its document and named in the pool README), candidates, plugin scoring and lites.sqlite3 rows are autolite's.
Only the sections that hold a moved switch are fitted, starting where the normal lane starts (a power section finetunes the shipped
profile); the shipped Lite of the drawn throws is scored on the moved throws beside the candidates but never picked (an unfitted position
plays Full), and the profile is named <device>-<label>-<pos>[-preamp].json. Pools are <device>/pool-<section>-<LABEL=POS> (POOL-SPEC
rules 10, 17) with the moved switches as constant columns in controls.json (rule 16; the fitter view leaves them out of amp sections).
Results under $SWITCHLITE_OUT (default switch-coverage-2026-12-04/fits).
  switchlite.py '<document path in the repo>' LABEL=POS [LABEL=POS ...]
  SWITCHLITE_SECTIONS=preamp        fit only these section ids (default: every section holding a moved switch)
  SWITCHLITE_CANDS=all              candidates; all (default, since 12-07) = every candidate autolite gives the section's kind (a drive's K, KB2, KgM on the
                                    FZR2 fitter, or gM on it without a gain knob, m90 after the recipe; a power section's finetune) plus brief; or a list such as brief,recipe,finetune:
                                    brief = default-first with 50 L-BFGS on 256 pieces then 200 Adam on batches of 16;
                                    <name>-s1 = that candidate with seed 1; any other name is autolite's own candidate of that name; none left is an error before any render
  SWITCHLITE_DRY=1                  plan only: runs the real path (al.section) up to its first pool render or fit and prints the plan there (the preamp tone knobs
                                    take autolite's short effect probe); takes no lock
Run it with PATH=fit-queue-2026-12-05/bin first so each local job takes the shared fit token; never wrap the whole run in that lock."""
import contextlib, json, os, subprocess, sys, time
import numpy as np

DATA = os.environ.get("LIVEWDF_FIT_DATA", os.path.expanduser("~/Documents/livewdf-power-profile-data"))
os.environ.setdefault("AUTOLITE_SCRATCH", f"{DATA}/switch-coverage-2026-12-04/scratch")
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import autolite as al  # noqa: E402

al.OUT = os.environ.get("SWITCHLITE_OUT", f"{DATA}/switch-coverage-2026-12-04/fits")
BRIEF = dict(POOL_DEFAULT_FIRST="0.15", POOL_PICK="256", POOL_ITERS="50", ADAM_STEPS="200", ADAM_BATCH="16")
BRIEF_OPT = "50 L-BFGS iterations on 256 pieces, then Adam 200 steps, batch 16, lr 0.01 (default-first)"


def moved_doc(doc, moved):
    for c in doc["components"]:
        label = c.get("properties", {}).get("label") or c["id"]
        if c["type"] == "switch_res" and label in moved:
            c["properties"]["select"] = str(moved[label])
    return doc


def main(path, moved):
    tag = al.slugify("-".join(f"{k}-{v}" for k, v in moved.items()))
    pos = "+".join(f"{k}={v}" for k, v in moved.items()).replace(" ", "-").replace("/", "-")
    raw_git, pp, ships = al.git, f"{al.REF}:schematics/power-profiles/", {}

    def git(*a):  # every read of the document, here and in autolite's pool check, sees the moved throws
        if a[0] == "show" and a[1].startswith(pp) and a[1][len(pp):] in ships:  # this position's profile name reads as the shipped file
            a = ("show", pp + ships[a[1][len(pp):]])
        out = raw_git(*a)
        return json.dumps(moved_doc(json.loads(out), moved)).encode() if a[0] == "show" and a[1].endswith(":" + path) else out
    al.git = git
    raw_db = al.litesdb

    def db(*a):
        if a[0] == "add-fit":
            brief = any(x.startswith("note=autolite candidate brief") for x in a)
            a = tuple(f"optimizer={BRIEF_OPT}" if brief and x.startswith("optimizer=") else
                      x + f"; switch position {json.dumps(moved)} (switchlite.py)" if x.startswith("note=") else
                      x[:30] + ships.get(x[30:], x[30:]) if x.startswith("started_from=previous profile ") else x for x in a)
        return raw_db(*a)
    al.litesdb = db
    raw_cands = al.candidates
    want = os.environ.get("SWITCHLITE_CANDS", "all").split(",")
    dry = os.environ.get("SWITCHLITE_DRY")

    class Planned(Exception):
        """A dry run stops the section here, where the real run starts rendering or fitting."""

    def candidates(kind, ctl, start):  # ctl None = the check before any render (every name the kind can give); section's own call logs the plan
        probes = [ctl] if ctl is not None else [[dict(name="Gain", default=0.5)], [dict(name="Tone", default=0.5), dict(name="Mid", default=0.5)]]  # with and without a gain knob
        got = {c[0]: c for p in probes for c in raw_cands(kind, p, start)}
        if "recipe" in got:
            n, e, d, s, sh = got["recipe"]
            got["brief"] = ("brief", dict(e, **BRIEF), d, s, sh)
        got.update({f"{n}-s1": (f"{n}-s1", dict(e, SEED="1"), d, s, sh) for n, e, d, s, sh in list(got.values())})
        out = [c for n, c in got.items() if not n.endswith("-s1")] if want == ["all"] else [got[n] for n in want if n in got]
        if not out:
            raise RuntimeError(f"{kind}: none of SWITCHLITE_CANDS {want} is a candidate here (there are {sorted(got)})")
        if ctl is not None:
            tone = sorted({ctl[int(j)]["name"] for c in out for j in c[1].get("KFIR_KNOBS", "").split(",") if j})
            log(f"  plan {kind}: candidates {[c[0] for c in out]}" + (f"; knob FIR on {tone}" if tone else "") + (" + shipped" if start else ""))
            if dry:
                raise Planned
        return out
    al.candidates = candidates
    raw_pick, raw_view = al.pick, al.view
    al.pick = lambda scored: raw_pick({n: v for n, v in scored.items() if n != "shipped"})

    def view(pool, kind, work):
        ctl = raw_view(pool, kind, work)
        keep = [j for j, c in enumerate(ctl) if kind == "drive" or not c.get("switch")]  # a device pool's switch columns are gen_pool's own
        json.dump([ctl[j] for j in keep], open(f"{work}/pool/controls.json", "w"), indent=1)
        np.save(f"{work}/pool/positions.npy", np.load(f"{work}/pool/positions.npy")[:, keep])
        return [ctl[j] for j in keep]
    al.view = view

    al.tools()
    gen = f"{al.tools()}/gen_pool.py"
    src = open(gen).read()
    if "POOL_SWITCHES" not in src:
        src = (src.replace('doc.pop("powerAmpProfile", None);',
                           'moved = json.loads(os.environ.get("POOL_SWITCHES", "{}"))\n'
                           '    [c["properties"].__setitem__("select", str(moved[c["properties"].get("label", c["id"])])) for c in doc["components"]\n'
                           '     if c["type"] == "switch_res" and c["properties"].get("label", c["id"]) in moved]\n'
                           '    doc.pop("powerAmpProfile", None);')
               .replace('f"No effect in this section:', 'f"Switches moved from the drawn throw: {os.environ.get(\'POOL_SWITCHES\') or \'none\'}\\n"\n              f"No effect in this section:'))
        assert "POOL_SWITCHES" in src and "Switches moved" in src, "gen_pool.py changed: patch points not found"
        open(gen, "w").write(src)
    os.environ["POOL_SWITCHES"] = json.dumps(moved)
    if dry:  # no fit token, no autolite slot: the plan's only local work is the pool check and the effect probe
        os.environ["FITQ_HELD"] = "1"
        al.Slots = lambda *a: contextlib.nullcontext()
    entries = lambda doc: [dict(name=k, members=[c["id"] for c in doc["components"] if c["type"] == "switch_res" and (c["properties"].get("label") or c["id"]) == k],
                                default=float(v), switch=True) for k, v in moved.items()]

    def stamp(pool, doc):  # the moved switches as constant columns (rule 10, 16), once
        ctl = json.load(open(f"{pool}/controls.json"))
        new = [e for e in entries(doc) if e["name"] not in {c["name"] for c in ctl}]
        if new:
            p = np.load(f"{pool}/positions.npy")
            np.save(f"{pool}/positions.npy", np.hstack([p, np.full((len(p), len(new)), [e["default"] for e in new], np.float32)]))
            json.dump(ctl + new, open(f"{pool}/controls.json", "w"), indent=1)

    def pool_for(_, section, doc, log):
        out = f"{DATA}/{al.slugify(stem)}/pool-{section}-{pos}"
        pool, t, note = out + ("-nonsilent" if section == "power" else ""), time.monotonic(), f"reused {out}"
        ok, why = al.pool_ok(pool, doc) if os.path.exists(f"{pool}/README.txt") else (False, "not rendered")
        log(f"  pool {pool}: {why}")
        if not ok and dry:
            log(f"  plan: would render {out}")
            raise Planned
        if not ok:
            with al.Slots("local", 1):
                r = subprocess.run([al.PY, gen, section, path, al.bench(al.REF), out], capture_output=True, text=True)
            open(f"{out}.log", "w").write(r.stdout + r.stderr)
            if r.returncode:
                raise RuntimeError(f"gen_pool {section}: {r.stderr[-300:]}")
            note = f"rendered {out}"
        for d in {out, pool}:
            stamp(d, doc)
        return pool, (time.monotonic() - t) if not ok else 0.0, note
    al.pool_for = pool_for

    al.DOCPATH = path
    doc = json.loads(al.git("show", f"{al.REF}:{path}"))
    stem = os.path.basename(path)[:-8]
    slug = f"{al.slugify(stem)}-{tag}"
    os.makedirs(f"{al.OUT}/{slug}", exist_ok=True); os.makedirs(al.SCR, exist_ok=True)
    logf = open(f"{al.OUT}/{slug}/switchlite.log", "a")

    def log(s):
        print(s, flush=True); logf.write(s + "\n"); logf.flush()
    t0 = time.monotonic()
    only = os.environ.get("SWITCHLITE_SECTIONS")
    sw = [c for c in doc["components"] if c["type"] == "switch_res" and (c["properties"].get("label") or c["id"]) in moved]
    power = {c["properties"].get("powerAmp") == "1" for c in sw}
    holds = lambda kind: kind not in ("power", "preamp") or (kind == "power") in power  # a device's section is the whole sheet
    declared = [s for s in doc.get("profileSections") or [] if not s.get("detected")]  # al.parts' declared rows, in its order
    when = [{k: int(v) for k, v in (s.get("when") or {}).items()} for s in declared]
    own = {s["id"] for s, w in zip(declared, when) if w == moved}  # a section declared per throw: the row for these throws, else the plain one
    fits_here = [w == moved if s["id"] in own else not w for s, w in zip(declared, when)]
    P = [(sid, kind, f"{slug}{'-preamp' if kind == 'preamp' else ''}.json", ship) for i, (sid, kind, ship) in enumerate(al.parts(doc, stem)[0])
         if (not declared or fits_here[i]) and holds(kind) and (not only or sid in only.split(","))]
    ships.update({name: ship for _, _, name, ship in P if ship})
    P = [(sid, kind, name if ship else None) for sid, kind, name, ship in P]
    log(f"== {path} {moved} ({al.REF[:8]}): sections {[p[0] for p in P]}, candidates {want}" + (" (dry run)" if dry else ""))
    for sid, kind, name in P:  # section reads the shipped file under the position's name (git above); an empty list stops here
        cands = candidates(kind, None, al.git("show", pp + name).decode() if name and kind == "power" else None)
        log(f"[{sid}] {kind}: candidates up to {[c[0] for c in cands]} (the pool's knobs decide)" + (f" + shipped {ships[name]} (scored, never picked)" if name else ""))
    timings, res = {}, []
    for sid, kind, name in P:
        try:
            res.append(al.section(slug, slug, doc, sid, kind, name, log, timings.setdefault(sid, {})))
        except Planned:
            pass
    if dry:
        return
    log(f"== time: total {round(time.monotonic() - t0)} s; {timings}")
    json.dump(dict(slug=slug, doc=path, moved=moved, sections=res, timing=timings), open(f"{al.OUT}/{slug}/RESULT.json", "w"), indent=1, default=str)


if __name__ == "__main__":
    main(sys.argv[1], {k: int(v) for k, v in (a.rsplit("=", 1) for a in sys.argv[2:])})
