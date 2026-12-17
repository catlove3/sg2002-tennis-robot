"""Tournament over the public library of ten-ball routes.

Use only training estimates for each known map and legal bucket rule.
Joint choices are replayed from scratch on other episodes, never patched
together from the winners' CSV rows.
"""
import json
import sys
from pathlib import Path


def catalogue(src,controller):
    data=[]
    for r in range(53):
        path=Path(src)/f"path{r}-{controller}.json"
        data.append(json.loads(path.read_text()))
    return data


def rewards(a):
    if not a["both"]:
        # No paired time can be evaluated in this slot. Keep the result in
        # the original report, skip comparisons requiring a paired time.
        return [float("-inf")]*9
    saved=-a["delta_s"][0]
    capped=-a["delta_cap120"][0]
    gain=100*a["delta_success"][0]
    contact=100*a["delta_contact"][0]
    early=100*a["delta_done90"][0]
    # Different preferences, with no scene or route hidden from the report.
    return [saved,capped,gain,-contact,early,
            capped+0.15*gain-0.5*contact,
            capped+0.5*gain-contact,
            capped+1.5*gain-2.*contact,
            capped+0.06*early-0.25*contact]


def assemble(src,controller):
    bank=catalogue(src,controller)
    labels=["clock","deadline","complete","contact","sub90","time","mixed","caution","fast"]
    portfolio={}
    for suffix in ("","/ordinary","/combined"):
        for j,label in enumerate(labels):
            assignment=[]
            for slot in range(8):
                def score(i):
                    return rewards(bank[i]["slot"+str(slot)+suffix])[j]
                assignment.append(max(range(53),key=score))
            key="path"+"_".join(map(str,assignment))
            portfolio.setdefault(key,[]).append(label+suffix)
    return portfolio


if __name__=="__main__":
    print(json.dumps(assemble(sys.argv[1],sys.argv[2]),indent=2))
