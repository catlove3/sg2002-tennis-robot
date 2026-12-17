"""Rank precomputed legal routes without looking at the evaluation noise.

An episode counts as 120 s if it fails or exceeds the 120 s reference. Use
different tradeoffs to propose charts. The 120 s cap is only a reporting metric,
never a vehicle timeout. Every proposed complete portfolio must be simulated.
"""
import json
import sys
from pathlib import Path

from routes import catalogue


def plans(usual,stress,controller):
    matrix=catalogue(usual,controller)
    severe=catalogue(stress,controller)
    choices={}
    for slot in range(8):
        key="slot"+str(slot)
        def cost(x):
            return [x[k][0] for k in ("delta_cap120","delta_success","delta_contact")]
        rows=[]
        for u,s in zip(matrix,severe):
            rows.append([cost(u[key+"/ordinary"]),cost(u[key+"/combined"]),cost(s[key])])
        for freq in [(3,1,0),(3,1,2),(1,1,1),(0,0,1),(1,0,0)]:
            for grade,weight,loss in [("time",0,0),("contact",60,0),("steady",90,60),("success",30,120),("risk",240,60)]:
                def score(v):
                    c,g,r=v
                    return c + weight*r - loss*g
                def rank(k):
                    return sum(score(u)*f for u,f in zip(rows[k],freq))
                mark=grade+"-"+"".join(map(str,freq))
                choices.setdefault(mark,[]).append(min(range(len(rows)),key=rank))
    recipes={}
    for name,ids in choices.items():
        label="path"+"_".join(map(str,ids))
        recipes.setdefault(label,[]).append(name)
    return recipes


if __name__=="__main__":
    print(json.dumps(plans(*sys.argv[1:]),indent=2))
