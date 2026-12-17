"""Verify raw archives in the allocation before returning their summaries.

In a downloaded job, pass its directory as the first argument to verify only
the compressed files present there. A missing file is reported, not recreated.
"""
from pathlib import Path
import gzip
import hashlib
import json
import sys


def sha(path, compressed=False):
    h=hashlib.sha256()
    with (gzip.open(path,"rb") if compressed else path.open("rb")) as f:
        for buf in iter(lambda:f.read(1048576),b""):
            h.update(buf)
    return h.hexdigest()


def audit(work):
    out=work/"out"
    inputs=out/"input.csv.gz"
    checks={}
    for row in (out/"raw.sha256").read_text().splitlines():
        expected,name=row.split()
        assert Path(name).name==name and name not in checks
        checks[name]=expected
    if "pace.csv" in checks and "off.csv" in checks:
        assert checks["pace.csv"]==checks["off.csv"]
    found=0
    for key,expected in checks.items():
        path=out/(key+".gz")
        if path.exists():
            assert sha(path,True)==expected,(path,expected)
            found+=1
    assert found in (0,len(checks))
    profile=hashlib.sha256()
    for row in (out/"source.sha256").read_text().splitlines():
        h,name=row.split()
        if name.startswith("core/"):
            assert h==sha(work/name),name
            profile.update((row+"\n").encode())
    original=sha(work/"scratch/input.csv")
    assert sha(inputs,True)==original
    keep=sorted(p for p in out.iterdir() if p.is_file() and p.name not in ("manifest.json","status"))
    info=dict(core=profile.hexdigest(),modes=len(checks),raw_verified=found,
              input_sha256=original,files={p.name:sha(p) for p in keep})
    (out/"manifest.json").write_text(json.dumps(info,indent=2,sort_keys=True)+"\n")
    print("VERIFIED",info["core"],len(checks),found,original,flush=True)


def local(path):
    assert (path/"out/status").read_text().strip()=="0"
    info=json.loads((path/"out/manifest.json").read_text())
    missing=[]
    for name,h in info["files"].items():
        assert name==Path(name).name
        p=path/"out"/name
        if not p.exists():
            missing.append(name)
        else:
            assert sha(p)==h,p
    for s in (path/"out/source.sha256").read_text().splitlines():
        h,name=s.split()
        if not name.startswith("core/data/"):
            assert sha(path/name)==h,name
    print(path,info["core"],"verified files",len(info["files"])-len(missing),"missing",missing)


if __name__=="__main__":
    if len(sys.argv)>1:
        for x in sys.argv[1:]:
            local(Path(x))
    else:
        audit(Path.cwd())
