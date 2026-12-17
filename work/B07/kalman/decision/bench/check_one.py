"""Replay integrity checks, run from the decision directory."""
from pathlib import Path
import gzip
import hashlib


def read_hashes(p):
    return {x.split()[1]:x.split()[0] for x in (p/"raw.sha256").read_text().splitlines()}


def compare(old,new):
    expected=read_hashes(old)
    names=[]
    for path in sorted(new.glob("*.csv.gz")):
        if path.name=="input.csv.gz":
            continue
        h=hashlib.sha256()
        with gzip.open(path) as f:
            for i,raw in enumerate(f):
                cols=raw.split(b",")
                if not i:
                    first=cols.index(b"survey")
                    assert cols[first:first+7]==[b"survey",b"located",b"partial",b"empty",b"full",b"red_checks",b"last_cmd"]
                # Exclude only the additive diagnostic columns. Include the
                # original SHA-256 fields for raw bus events and wheel readings.
                h.update(b",".join(cols[:first]+cols[-2:]))
        assert h.hexdigest()==expected[path.stem],path
        names.append(path.stem)
    assert names
    print("PASS all retained columns and event hashes",names)


if __name__=="__main__":
    folder=lambda i: Path("results")/str(i)/"out"
    a=read_hashes(folder(41430))
    assert len(a)==48 and a==read_hashes(folder(41442))
    print("PASS all 48 output hashes after landing-status split")
    compare(folder(41450),folder(41466))
