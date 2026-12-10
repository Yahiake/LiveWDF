#!/usr/bin/env python3
"""Three fit lanes (kfit pod, bfit box, laptop) pull jobs from jobs.jsonl (re-read before every pick, so jobs can be appended):
{"id": "vt40-s0", "cmd": ["python", "switchlite.py", doc, "Sensitivity=0"], "env": {...}, "cwd": <dir under $LIVEWDF_FIT_DATA, default this fit-tools>, "lanes": ["kfit","bfit","local"]}.
A job runs once; a failure is retried on the same lane up to 3 times (fits already done are kept by autolite). Exits when jobs.jsonl is exhausted and STOP exists.
  driver.py <queue dir with jobs.jsonl> [lane ...]"""
import json, os, subprocess, sys, threading, time
H = os.path.expanduser("~"); D = os.environ.get("LIVEWDF_FIT_DATA", f"{H}/Documents/livewdf-power-profile-data"); O = os.path.abspath(sys.argv[1])
HERE = os.path.dirname(os.path.abspath(__file__)); FIT = os.path.dirname(HERE)
PY = os.environ.get("AUTOLITE_PY", f"{H}/development/rpi-pedal-buildroot/.venv/bin/python")
RUN = {"kfit": "livewdf-kfit", "bfit": f"{HERE}/bfit-run", "local": f"{HERE}/lfit"}
lock, claimed = threading.Lock(), set()
for f in os.listdir(f"{O}/state") if os.path.isdir(f"{O}/state") else []:
    if f.endswith(".done"): claimed.add(f[:-5])
os.makedirs(f"{O}/state", exist_ok=True)


def pick(lane):
    with lock:
        for l in open(f"{O}/jobs.jsonl"):
            if not l.strip() or l.startswith("#"): continue
            j = json.loads(l)
            if j["id"] in claimed or lane not in j.get("lanes", RUN): continue
            claimed.add(j["id"]); return j


def lane(name):
    while True:
        if name == "bfit" and subprocess.run(["timeout", "8", "ssh", "batocera-fit", "true"], capture_output=True).returncode:
            if os.path.exists(f"{O}/STOP"): return
            time.sleep(120); continue  # the box is off the network: its jobs go to the other lanes
        j = pick(name)
        if not j:
            if os.path.exists(f"{O}/STOP"): return
            time.sleep(60); continue
        env = dict(os.environ, AUTOLITE_RUNNER=RUN[name], AUTODYN_RUNNER=RUN[name], KFIT_WAIT="1", **j.get("env", {}))
        env["PATH"] = f"{D}/fit-queue-2026-12-05/bin:" + env["PATH"]
        cmd = [PY if c == "python" else c for c in j["cmd"]]
        for k in range(3):
            with open(f"{O}/logs/{j['id']}.log", "a") as lf:
                lf.write(f"## {time.strftime('%F %T')} lane {name} try {k}\n"); lf.flush()
                r = subprocess.run(cmd, cwd=f"{D}/{j['cwd']}" if "cwd" in j else FIT, env=env, stdout=lf, stderr=subprocess.STDOUT)
            open(f"{O}/state/{j['id']}.{name}.rc", "w").write(f"{r.returncode} {time.strftime('%F %T')}\n")
            if r.returncode == 0: break
            time.sleep(300)
        open(f"{O}/state/{j['id']}.done", "w").write(f"{name} rc {r.returncode}\n")
        print(f"{time.strftime('%T')} {j['id']} lane {name} rc {r.returncode}", flush=True)


ts = [threading.Thread(target=lane, args=(n,)) for n in (sys.argv[2:] or RUN)]
[t.start() for t in ts]; [t.join() for t in ts]
