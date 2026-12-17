"""Decode the frozen replay's raw request and wheel tapes after the test.
No planner gets access to either stream. Extracted rows must exactly match
the batch run, including the two SHA-256 hashes supplied by the simulator.
"""
import csv, ctypes, gzip, hashlib, json, multiprocessing, os, struct, subprocess
from collections import Counter
from pathlib import Path

BUS=struct.Struct("<4i5d2iQ43di")
WHEEL=struct.Struct("<3Q4i4d4i")
z=ctypes.CDLL("libzstd.so.1")
z.ZSTD_getFrameContentSize.argtypes=[ctypes.c_char_p,ctypes.c_size_t]
z.ZSTD_getFrameContentSize.restype=ctypes.c_uint64
z.ZSTD_decompress.argtypes=[ctypes.c_void_p,ctypes.c_size_t,ctypes.c_char_p,ctypes.c_size_t]
z.ZSTD_decompress.restype=ctypes.c_size_t


def unpack(path,signature,size):
    p=path.read_bytes()
    n=z.ZSTD_getFrameContentSize(p,len(p))
    assert 0<=n<64*1024*1024 and n%size==0
    raw=ctypes.create_string_buffer(n)
    assert z.ZSTD_decompress(raw,n,p,len(p))==n
    assert hashlib.sha256(raw.raw).hexdigest()==signature
    path.unlink()
    return raw.raw


def parse(bus,wheel,row):
    count=Counter()
    stage=-1
    rolling=False
    times=[]
    last=0
    pivots=[]
    uid=0
    pending=None
    for rec in BUS.iter_unpack(bus):
        tag,key,x,y,a,b,c,d,e,n,hint,serial,before,after,*extra=rec
        wait,ok=extra[-2:]
        if ok!=1:
            count["error"]+=1
            continue
        if tag==11:
            if pending is not None:
                name,begin,delay=pending
                count["measured_"+name+"_s"]+=(serial-begin)*1e-6
                pending=None
            last=serial
        if tag==1:
            stage=key
            times.append([stage, x, last, 0])
            count["via"]+=x
        if tag==2 and y:
            if key>=9000:
                name="fine_turn"
            elif key>=4096:
                name="scan"
            elif key%32==22:
                name="realign"
            else:
                name="main_turn"
            count[name]+=1
            count["all_pivots"]+=1
            count["pivot_settle_s"]+=b
            count["pivot_travel_m"]+=abs(d)
            pending=(name,last,b)
        if tag==2 and not y:
            if key>=9000:
                count["fine_feed"]+=1
            elif 5150<=key<5200:
                count["backtrack"]+=1
        if tag==3:
            if not rolling:
                count["forward_starts"]+=1
            rolling=True
            count["steered"]+=x!=y
        if tag==4:
            assert rolling
            count["brake_calls"]+=1
            count["brake_pause_s"]+=a
            rolling=False
        if tag==5:
            count["still_s"]+=a
        if tag==6:
            count["rolling_views" if rolling else "static_views"]+=1
            if not rolling:
                count["static_camera_s"]+=wait
            if key>=2020:
                count["retry_views"]+=1
            elif key>=1500:
                count["moving_rechecks"]+=1
            elif key>=1100:
                count["far_views"]+=1
        if tag==10:
            count["postbrake_views"]+=1
            count["postbrake_camera_s"]+=wait
        if tag==12:count["grip_or_drop"]+=1
        if tag==13:count["arm_polls"]+=1
        if tag==14:count["deploy"]+=1
        if tag==15:count["preopen"]+=1
        if times:
            times[-1][3]=last
    count["wheel_records"]=len(wheel)//WHEEL.size
    # Use the controller receipt clock, never nominal pulse duration.
    if float(row[12])>0.:
        assert count["grip_or_drop"]==20
        assert count["postbrake_views"]==int(row[32])
        assert count["forward_starts"]==count["brake_calls"] and not rolling
        p=sum(count["measured_"+k+"_s"] for k in ("main_turn","fine_turn","realign","scan"))
        count["pivot_timestamp_error_s"]=abs(p-float(row[18]))
    return dict(count), times


def extract(job):
    identifier,header,line,row,env_mode,binary,cwd,config,temp=job
    place=temp/str(os.getpid())
    place.mkdir(exist_ok=True)
    inputs=place/"one.csv"
    trials=place/"out.csv"
    inputs.write_text(header+"\n"+line+"\n")
    subprocess.run([binary,inputs,trials,config,row[5]],cwd=cwd,
                   env=os.environ | {"CTRL":env_mode,"OMP_NUM_THREADS":"1"},
                   stdout=subprocess.DEVNULL,stderr=subprocess.PIPE,check=True)
    with trials.open() as f:
        head,single=csv.reader(f)
    assert row==single,identifier
    bus=unpack(place/"out.csv.bus.zst",row[-2],BUS.size)
    wheel=unpack(place/"out.csv.wheel.zst",row[-1],WHEEL.size)
    stats,times=parse(bus,wheel,row)
    return dict(index=identifier,episode=row[1],field=row[2],family=row[3],rule=row[5],
                outcome=row[9],seconds=float(row[12]),bus=row[-2],wheel=row[-1],
                measures=stats,stages=times)


def describe(ref,cur):
    assert len(ref)==len(cur)
    pairs=[]
    for a,b in zip(ref,cur):
        assert all(a[k]==b[k] for k in ["index","episode","rule","field","family"])
        if a["seconds"]>0 and b["seconds"]>0:
            pairs.append((a,b))
    assert pairs
    result={}
    for side,name in enumerate(("previous","current")):
        totals=Counter()
        maximum=0.
        for ab in pairs:
            stats=ab[side]["measures"]
            totals.update(stats)
            maximum=max(maximum,stats.get("pivot_timestamp_error_s",0.))
        result[name]={k:t/len(pairs) for k,t in totals.items()}
        result[name]["max_timestamp_error"]=maximum
    result["difference"]={k:result["current"].get(k,0.)-result["previous"].get(k,0.)
                          for k in sorted(set(result["previous"])|set(result["current"]))}
    result["pairs"]=len(cur)
    result["both"]=len(pairs)
    return result


def measure(lines,files,work,out):
    # No filtering on success until after extraction. Cover all four rules.
    temp=work/"events"
    temp.mkdir()
    first=None
    report={}
    with multiprocessing.get_context("fork").Pool(int(os.environ["SLURM_CPUS_PER_TASK"])) as pool:
        for mode,binary,config,ctrl,cwd in files:
            with (work/(mode+".csv")).open() as f:
                csvrows=csv.reader(f)
                next(csvrows)
                jobs=[(i,lines[0],lines[1+i//4],row,ctrl,binary,cwd,config,temp)
                      for i,row in enumerate(csvrows)]
            extracted=[]
            with gzip.open(out/(mode+".events.jsonl.gz"),"wt",compresslevel=2) as f:
                for r in pool.imap(extract,jobs,chunksize=4):
                    extracted.append(r)
                    f.write(json.dumps(r,separators=(",",":"))+"\n")
                    if len(extracted)%1024==0:
                        print("EVENTS",mode,len(extracted),len(jobs),flush=True)
            if first is None:
                first=extracted
            report[mode]=describe(first,extracted)
            print("RECHECK",mode,report[mode]["both"],report[mode]["pairs"],flush=True)
            (out/"events.json").write_text(json.dumps(report,indent=2,sort_keys=True)+"\n")
