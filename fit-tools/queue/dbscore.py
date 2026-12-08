#!/usr/bin/env python3
"""Plugin-check results (<queue dir>/scores/*.jsonl, candcheck.py) into lites.sqlite3 for the candidate's fit row; idempotent.
  dbscore.py <queue dir> '<measured_by, e.g. overnight plugin check (candcheck3, bench fb75b965, Preview, two inputs)>'"""
import glob, json, os, sqlite3, subprocess, sys
D = os.environ.get("LIVEWDF_FIT_DATA", os.path.expanduser("~/Documents/livewdf-power-profile-data")); O, MB = os.path.abspath(sys.argv[1]), sys.argv[2]
LITESDB = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "litesdb.py")
c = sqlite3.connect(f"{D}/lites.sqlite3", timeout=60); n = 0
for f in sorted(glob.glob(f"{O}/scores/*.jsonl")):
    for l in open(f):
        r = json.loads(l)
        if r["cand"] == "shipped" or not r.get("file"): continue
        p = r["file"]; name = os.path.basename(p)[:-5]; sec = os.path.basename(os.path.dirname(p)).replace("profiles-", ""); slug = p.split("/fits/")[1].split("/")[0]
        row = c.execute("select id from fit where command_or_log like ? order by id desc limit 1", (f"%/fits/{slug}/fits/{sec}-{name}.log",)).fetchone()
        if not row or c.execute("select count(*) from result where fit_id=? and measured_by=?", (row[0], MB)).fetchone()[0]: continue
        for inp, v in r["res"].items():
            for metric, key in (("level_db", "level"), ("difference_left_db", "left")):
                subprocess.run(["python3", LITESDB, "add-result", str(row[0]), f"measured_by={MB}", f"input={inp}", "setting=default", f"metric={metric}", f"value={v[key]}", "unit=dB", f"source={f}"], check=True, capture_output=True); n += 1
print(n, "results")
