"""(autolite_mod copy of bbd-lite-tools-2026-12-03/cost.py: any device, `<tag>` = slug, SLOT/NAME/LABEL from the environment.)
cost.py <bench> <repo dir with schematics/> <out dir> <tag>: one device's slot cost in the plugin, Full then Lite back to
back (run it inside `livewdf-paced --max 140 --`, one window per device). The device (CE-2 in the modulation slot, Carbon Copy
in the delay slot) behind the JCM800 on Lite, cab on, take 143950 first 15 s, block 128, --live-preview --paced --like-app
--slot-costs, chrt -f 83 taskset -c 0-5, lite_modulation 0 (Full) and 2 (Lite); MODES="lite" for one, ROUND=n names the run. Prints the device slot's line; logs in <out>/raw."""
import json, os, re, sys
sys.path.insert(0, os.path.expanduser("~/Documents/livewdf-power-profile-data/realtime-check"))
bench, repo, out, only = sys.argv[1:5]
os.environ["RTCHECK_REPO"] = repo
import rtcheck as rt  # noqa: E402
os.makedirs(out + "/raw", exist_ok=True)
x = rt.load_take("143950")[:15 * rt.FS]
rt.write_wav(f"{out}/in-{only}.wav", x)
amp = f"{repo}/schematics/amps/Marshall JCM800 2203 - High Input.livewdf"
devs = [("ce2", "modulation", "Boss CE-2 Chorus", "MOD"), ("cc", "delay", "MXR Carbon Copy Analog Delay", "DELAY"),
        ("sc", "modulation", "EHX Small Clone MN3007", "MOD"), ("bf2", "modulation", "Boss BF-2 Flanger", "MOD"),
        ("em", "modulation", "EHX Electric Mistress 9V", "MOD"), ("dmm", "delay", "EHX Deluxe Memory Man", "DELAY"),
        ("dm2", "delay", "Boss DM-2 Analog Delay", "DELAY")]
if "NAME" in os.environ: devs = [(only, os.environ["SLOT"], os.environ["NAME"], os.environ["LABEL"])]
rows = []
for rnd in (int(os.environ.get("ROUND", 1)),):
    for tag, slot, name, label in (d for d in devs if d[0] == only):
        for mode, v in (m for m in (("full", 0), ("lite", 2)) if m[0] in os.environ.get("MODES", "full lite")):
            args = ["--slot", str(rt.SLOTS.index(slot)), f"{repo}/schematics/pedals_fx/{name}.livewdf", "--block", "128", "--live-preview",
                    "--set", "power_amp", "2", "--set", "cab_enabled", "1"]
            for s in rt.SWITCHES: args += ["--set", s, str(v if s == "lite_modulation" else 2)]
            load = open("/proc/loadavg").read().split()[0]
            cmd, o = rt.run_bench(bench, out, f"{out}/home-{tag}-{mode}-{rnd}", amp, f"{out}/in-{only}.wav", args, f"{out}/raw/{tag}-{mode}-r{rnd}.csv",
                                  ["--paced", "--like-app", "--slot-costs"], pre=["chrt", "-f", "83", "taskset", "-c", "0-5"], timeout=60)
            open(f"{out}/raw/{tag}-{mode}-r{rnd}.log", "w").write(" ".join(cmd) + "\n" + o)
            line = next((l for l in o.splitlines() if re.match(r"\s*" + label + r"\s+p50", l)), "no slot line")
            late = re.search(r"late blocks (\d+)", o)
            r = dict(dev=tag, mode=mode, round=rnd, load1=load, line=line.strip(), late=late.group(1) if late else "?")
            rows.append(r); print(json.dumps(r), flush=True)
json.dump(rows, open(f"{out}/cost-{only}-r{rnd}.json", "w"), indent=1)
