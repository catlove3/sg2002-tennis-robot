"""Stratified hypercube for control gains, independent of rollout random numbers.

Selectors only see aggregate matched outcomes. Search never reads the test splits
or sends sampling parameters to the controller.
"""
from pathlib import Path
import itertools
import json
import random
import sys


def latin(seed, n, bounds):
    rng = random.Random(seed)
    columns = []
    for lo, hi in bounds:
        levels = [round(lo + (hi - lo) * (j + rng.random()) / n) for j in range(n)]
        rng.shuffle(levels)
        columns.append(levels)
    return zip(*columns)


def policy(row):
    a, b, w, d, g, c, view, duration, servo = row
    return f"arc{a}-loaded{b}-wait{w}-dwell{d}-drag{g}-coast{c}-view{view}-dur{duration}-pp{servo}"


def designs(phase, args):
    if phase == "joint":
        return joint(*map(int,args))
    if phase == "contrast":
        return args
    if phase == "eliminate":
        return args
    seed, size = map(int, args)
    modes = ["off", "arc1200-view100", "arc1450-view100-wait45",
             "arc1200-view100-pp180", "arc1200-view100-pp240"]
    # Two independent turn and dwell policies for the bare and loaded chassis,
    # with continuous modifiers conditioned on observed post-turn decay.
    rows = latin(seed, size, [
        (450, 2350), (350, 2700), (0, 95), (0, 95), (38, 130),
        (0, 100), (40, 130), (160, 850), (90, 310)
    ])
    modes += [policy(v) for v in rows]
    # Structured comparisons change exactly one factor from the centre.
    centre = [1200, 1200, 35, 35, 100, 100, 100, 510, 200]
    modes.append(policy(centre))
    for j, levels in enumerate((
        (0, 600, 1000, 1600, 2000, 2450), (0, 500, 900, 1800, 2200, 2600),
        (0, 20, 50, 75, 100), (0, 20, 50, 75, 100),
        (0, 40, 65, 85, 125), (0, 20, 50, 75),
        (0, 50, 80, 120, 145), (120, 200, 300, 410, 650, 900),
        (0, 80, 125, 160, 240, 285, 400)
    )):
        for level in levels:
            v = centre[:]
            v[j] = level
            modes.append(policy(v))
    assert len(set(modes)) == len(modes)
    return modes


def joint(seed,n):
    """Interactions of event timing, target offset and endpoint learning."""
    base="arc1200-view100-pp180-via0-cut500"
    choices = ["off",base,base+"-wait45",base+"-sync15"]
    for ang,yaw in itertools.product((0,8,16,25),(0,8,16,25)):
        choices += [base+f"-ang{ang}-yaw{yaw}",base+f"-wait35-ang{ang}-yaw{yaw}"]
    choices += [base+x for x in ["-ang10","-ang20","-ang10-ilc5","-ang10-wait45","-ang10-wait45-sync15"]]
    cells = latin(seed,n,[(750,1800),(600,2180),(0,76),(0,88),(72,119),(112,265),
                        (260,665),(0,28),(0,28),(50,128),(38,150),(16,26),(14,26),
                        (14,105),(210,760),(0,80),(20,100)])
    for i,(a,b,w,d,v,p,c,g,y,x,r,t,e,h,l,j,f) in enumerate(cells):
        mode=f"arc{a}-loaded{b}-wait{w}-dwell{d}-view{v}-pp{p}-via0-cut{c}-ang{g}-yaw{y}"
        if i%3:
            mode+=f"-shot{x}-shbin{r}-reach{t}-rim{e}"
        if (i//3)%2:
            mode+=f"-hold{h}"
        if (i//6)%2:
            mode+=f"-coast{f}-dur{l}"
        if (i//12)%2:
            mode+=f"-pace{j}"
        choices.append(mode)
    return choices


def read(root):
    rows = {}
    for path in Path(root).glob("*.json"):
        data = json.loads(path.read_text())
        if isinstance(data, dict) and "all" in data:
            rows[path.stem] = data
    return rows


def objectives(data):
    # Ensemble of rankings to retain competing speed and reliability tradeoffs.
    a, b, c = [data[k] for k in ("all", "ordinary", "combined")]
    gain = lambda x: 100*x["delta_success"][0]
    touch = lambda x: 100*x["delta_contact"][0]
    saving = lambda x: -x["delta_s"][0]
    capped = lambda x: -x["delta_cap120"][0]
    return [saving(a), capped(a), gain(a), -touch(a),
            capped(b)+gain(b)-touch(b), capped(c)+gain(c)-touch(c),
            capped(a)+gain(a)-touch(a), capped(a)+0.5*gain(a)-2*touch(a)]


def shortlist(source, n):
    rows = read(source)
    scores = {k: objectives(v) for k, v in rows.items() if k != "off"}
    rankings = [sorted(scores, key=lambda k: (-scores[k][i], k)) for i in range(8)]
    selected = dict.fromkeys(["off", "arc1200-view100", "arc1200-view100-pp180"])
    for r in itertools.chain.from_iterable(zip(*rankings)):
        if len(selected) >= n:
            break
        selected[r] = True
    return list(selected)


def follow(source,n):
    top=shortlist(source,n)
    pool=top[:]
    for name in top:
        if name=="off":
            continue
        pool.append(name+"-via0-cut500-ang16-yaw20-aim80")
    for gain in (0,12,24):
        for dwell in (0,35,60):
            for endpoint in ("","-reach22-rim22"):
                pool.append(f"arc1200-view100-pp180-via0-cut500-ang{gain}-aim80-wait{dwell}"+endpoint)
    return list(dict.fromkeys(pool))


if __name__ == "__main__":
    function=follow if len(sys.argv)>3 and sys.argv[3]=="paired" else shortlist
    print("\n".join(function(sys.argv[1], int(sys.argv[2]))))
