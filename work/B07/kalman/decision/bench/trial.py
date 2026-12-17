"""Matched episode analysis. Only the original simulator creates images, judges or times."""

import csv, gzip, hashlib, json, os, random, statistics, subprocess, sys
from policy import route_id, SLOTS, ROUTE_COUNT
from collections import Counter, defaultdict
from pathlib import Path
from base.generate import HEADER
from jobs import write_config, identities, read_trials, candidate
from scenes import draw, FAMILIES

d, base, phase, batch, count, *modes = sys.argv[1:]
base = Path(base)
work = Path("scratch").resolve()
out = Path("out")
stock = json.loads(Path("bench/Stock-B.json").read_text())
assert Path(d).name == stock["build"] and stock["key"] == candidate(stock["config"])
if modes and modes[0]=="fine":
    stock["config"]["fine"]=1
    modes.pop(0)
if modes and modes[0].startswith("wire"):
    wire=int(modes.pop(0)[4:])
    assert 0<=wire<=10
    stock["config"]["wire"]=wire*0.001
if modes and modes[0].startswith("lag"):
    ms=int(modes.pop(0)[3:])
    assert 0<=ms<=120
    stock["config"]["extra_frame"]=ms*0.001
cfg = work / "config"
write_config(cfg, stock["config"])
rng = random.Random("kalman-decision-20261215-" + batch)
lines = [",".join(HEADER)]
pressure = phase in ("pressure","stress","mapstress")
catalogue = phase in ("routes","mapstress")
families = [f"{name}.{level}" for name in FAMILIES for level in (1,2,3)] if pressure else ("nominal","rows","drift","combined")
namespace,part=divmod(int(batch),1000)
assert 8<=part<128 and 0<=namespace<2**32 and int(count)*len(families)*2<2**23
for family in families:
    for field in (1, 2):
        for i in range(int(count)):
            row = draw(rng, phase, part, len(lines) - 1, field, family, namespace=namespace)
            lines.append(",".join(map(str, row)))
inputs = work / "input.csv"
(out / "invocation.json").write_text(json.dumps(sys.argv[3:]) + "\n")
inputs.write_text("\n".join(lines) + "\n")


def archive(path):
    with gzip.open(out / (path.name + ".gz"), "wb", compresslevel=2) as f:
        f.write(path.read_bytes())


archive(inputs)
judged = phase in ("confirm", "verify", "final", "audit", "diagnose", "measure","pressure","stress","vsstock","feedback","timing")
ids = identities(lines[1:])


def settings(mode):
    part, _, controller = mode.partition("-")
    if part.startswith("poll"):
        # Audit only. Externally selectable servo feedback period. Never mix
        # polling periods when attributing effects to new decision logic.
        _, options, ctrl = settings(controller)
        params = options | {"poll_ms":int(part[4:])}
        target = work / ("config-"+mode)
        write_config(target, params)
        return target, params, ctrl
    if part=="race":
        chosen=json.loads(Path("bench/Decision.json").read_text())
        assert chosen["based_on"]==stock["key"] and chosen["build"]==stock["build"]
        for row in chosen["charts"]:
            path=Path("core/data")/row["chart"]
            assert hashlib.sha256(path.read_bytes()).hexdigest()==row["sha256"]
        target,options,_=settings(chosen["choice"]+"-release")
        assert all(v==options[k] for k,v in chosen["config"].items() if k not in ("extra_frame","wire","fine"))
        return target,options,controller or "release"
    if not part.startswith("path"):
        return cfg, stock["config"], mode
    routes = [int(x) for x in part[4:].split("_")]
    if len(routes) == 1:
        routes *= 8
    assert len(routes) == 8 and all(0<=r<ROUTE_COUNT for r in routes)
    params = stock["config"] | dict(zip(SLOTS,routes))
    target = work / part
    write_config(target, params)
    return target, params, controller


def player(mode):
    if mode=="pace":
        return base / "scratch/pace/play"
    if mode=="stock":
        return Path(d) / "play"
    if settings(mode)[2]=="release":
        return work / "release"
    return work / "play"


def play(mode, prefix=""):
    path = work / (prefix + mode + ".csv")
    binary = player(mode)
    conf, params, ctrl = settings(mode)
    subprocess.run([binary, inputs, path, conf], cwd=d, env=os.environ | {"CTRL": ctrl}, check=True)
    with (out / "raw.sha256").open("a") as log:
        log.write(hashlib.sha256(path.read_bytes()).hexdigest()+"  "+path.name+"\n")
    if judged or catalogue:
        read_trials(path, ids, params, work / (mode + ".pack"))
    if judged:
        archive(path)
    with path.open() as f:
        reader = csv.reader(f)
        head = next(reader)
        assert head[12:14] == ["ten", "contact"] and head[32:34] == ["frames", "rapid"]
        assert head[53]=="disagree" and head[35]=="latency"
        result = list(reader)
        assert len(result) == 4 * (len(lines) - 1)
    if not judged:
        path.unlink()
    return result


def summary(pairs):
    clusters = defaultdict(lambda: [0, 0, 0, 0.0, 0, 0., 0, 0])
    completed = contacts = prior = original = lost = gain = under90 = under60 = 0
    delta = []
    reasons = Counter()
    lostwhy = Counter()
    names = ["ten", "drive", "rotate", "watch", "arm", "frames", "rapid", "straight_m"]
    cols = [12, 17, 18, 19, 20, 32, 33, 57]
    values = [[0.0] * len(cols) for _ in range(2)]
    for x, y in pairs:
        a, b = float(x[12]), float(y[12])
        c, d = int(x[13]) > 0, int(y[13]) > 0
        t = clusters[x[1]]
        t[0] += (b > 0) - (a > 0)
        t[1] += d - c
        t[2] += 1
        t[5] += min(120., b if b>0 else 120.) - min(120., a if a>0 else 120.)
        t[6] += (0<b<=120)-(0<a<=120)
        t[7] += (0<b<90)-(0<a<90)
        completed += b > 0
        prior += a > 0
        original += c
        contacts += d
        lost += a > 0 >= b
        gain += b > 0 >= a
        under90 += 0 < b < 90
        under60 += 0 < b < 60
        if b <= 0:
            reasons[y[9]] += 1
            if a > 0:
                lostwhy[y[9]] += 1
        if min(a, b) > 0:
            delta.append(b - a)
            t[3] += b - a
            t[4] += 1
            for row, totals in [(x, values[0]), (y, values[1])]:
                for k, i in enumerate(cols):
                    totals[k] += float(row[i])
    n = len(pairs)
    k = len(delta)

    def ci(j, count):
        mean = sum(t[j] for t in clusters.values()) / count
        deviations = [t[j] - t[4 if j == 3 else 2] * mean for t in clusters.values()]
        width = 1.96 * statistics.stdev(deviations) * len(deviations) ** 0.5 / count if len(deviations)>1 else 0.
        return [mean, mean - width, mean + width]

    if not k:
        return dict(n=n, prior=prior, completed=completed, contacts=contacts, prior_contact=original,
                    both=k, lost=lost, gained=gain, faults=reasons, regressions=lostwhy,
                    delta_success=ci(0,n),delta_contact=ci(1,n),delta_cap120=ci(5,n),
                    delta_done120=ci(6,n),delta_done90=ci(7,n))
    return dict(
        n=n,
        prior=prior,
        completed=completed,
        prior_contact=original,
        contacts=contacts,
        lost=lost,
        gained=gain,
        under90=under90,
        under60=under60,
        both=k,
        faster=sum(v < 0 for v in delta),
        median=statistics.median(delta),
        delta_s=ci(3, k),
        delta_success=ci(0, n),
        delta_contact=ci(1, n),
        delta_cap120=ci(5, n),
        delta_done120=ci(6, n),
        delta_done90=ci(7, n),
        previous={s: a / k for s, a in zip(names, values[0])},
        current={s: a / k for s, a in zip(names, values[1])},
        faults=reasons,
        regressions=lostwhy,
    )


if phase=="timing":
    # Repeat identical episode and rule IDs across the whole matrix. Derive
    # contact regressions directly from both rows, even for failed attempts.
    assert modes[0]=="race"
    panel={}
    for wire, lags in [(0,(0,15,35,45,50,55,60,61,62,65,75,90,110)),
                       (4,(0,35,60,62,65,90))]:
        for delay in lags:
            opts=stock["config"]
            opts.update(extra_frame=delay*0.001, wire=wire*0.001)
            write_config(cfg,opts)
            label=f"{wire}-{delay}"
            prefix=label+"-"
            base_case=play("race",prefix)
            for mode in modes:
                current=base_case if mode=="race" else play(mode,prefix)
                grouped=defaultdict(list)
                for x,y in zip(base_case,current,strict=True):
                    assert x[1:4]==y[1:4] and x[5:8]==y[5:8] and x[35]==y[35]
                    assert x[53]==y[53]=="0"
                    for group in ("all",x[3], "ordinary" if x[3]!="combined" else "compound"):
                        grouped[group].append((x,y))
                record={}
                for group,matched in grouped.items():
                    obj=summary(matched)
                    obj["new_touch_from_success"]=sum(float(x[12])>0 and int(y[13])>0 for x,y in matched)
                    obj["saved_from_touch"]=sum(float(y[12])>0 and int(x[13])>0 for x,y in matched)
                    obj["new_contact_stages"]=Counter(y[10]+"/"+y[9] for x,y in matched if int(y[13])>0 and int(x[13])==0)
                    obj["new_contact_causes"]=Counter(x[9] for x,y in matched if int(y[13])>0 and int(x[13])==0)
                    record[group]=obj
                panel[label+"/"+mode]=record
                v=record["all"]
                print("TIMING",label,mode,v["completed"],v["contacts"],v.get("under90",0),
                      round(v.get("delta_s",[0])[0],4),v["new_touch_from_success"],flush=True)
                del current,grouped
            del base_case
            (out/"timing.json").write_text(json.dumps(panel,indent=2)+"\n")
    raise SystemExit(0)

if catalogue:
    modes = modes + [f"path{i}-{m}" for i in range(ROUTE_COUNT) for m in modes]
    (out / "modes.txt").write_text("\n".join(modes) + "\n")
if phase in ("design","eliminate","contrast","joint"):
    from search import designs
    modes = designs(phase, modes)
    (out / "modes.txt").write_text("\n".join(modes) + "\n")
ref = play("stock" if phase=="vsstock" else "pace")
for mode in modes:
    results = play(mode)
    assert all(x[1:4] == y[1:4] and x[5:8] == y[5:8] for x, y in zip(ref, results))
    if "path" not in mode and "race" not in mode:
        assert all(x[4] == y[4] for x,y in zip(ref, results))
    if mode == "off" and phase!="vsstock":
        assert ref == results, "disabled controller changed reference behaviour"
    groups = defaultdict(list)
    for x, y in zip(ref, results):
        groups["all"].append((x, y))
        if pressure:
            name,level=x[3].split(".")
            groups[name].append((x,y))
            groups["level"+level].append((x,y))
        else:
            groups["ordinary" if x[3] != "combined" else "combined"].append((x, y))
        if catalogue or judged:
            slot = str((int(x[2])-1)*4+int(x[5]))
            groups["slot"+slot].append((x,y))
            if not pressure:
                groups["slot"+slot+("/combined" if x[3]=="combined" else "/ordinary")].append((x,y))
        if judged:
            for name in [
                x[3] if x[3] != "combined" else "compound",
                "map" + x[2],
                "rule" + x[5],
                x[2] + "/" + x[3] + "/" + x[5],
            ]:
                groups[name].append((x, y))
    report = {key: summary(v) for key, v in groups.items()}
    (out / (mode + ".json")).write_text(json.dumps(report, indent=2) + "\n")
    for key in (["all", "level1", "level2","level3"] if pressure else ["all", "ordinary", "combined"]):
        r = report[key]
        print(
            "RESULT",
            mode,
            key,
            r["n"],
            r["completed"],
            r.get("prior", 0),
            r["contacts"],
            r.get("prior_contact", 0),
            round(r.get("delta_s", [999])[0], 4),
            r.get("under90", 0),
            flush=True,
        )
    del groups, results

if phase in ("diagnose","measure"):
    from events import measure
    files = []
    for mode in ["pace"]+modes:
        binary=player(mode)
        conf, _, ctrl=settings(mode)
        files.append((mode,binary,conf,ctrl,d))
    measure(lines,files,work,out)
