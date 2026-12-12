"""Independent one-way UDP fixture check. No controller, DDS, or flight claim."""
import argparse
import hashlib
import heapq
import json
import secrets
import shlex
import socket
import sqlite3
import struct
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"analysis"))
from measure_trajectory_transport import stats

RECEIVER = """
import hashlib,json,socket,struct,sys,time
addr,pc,key=sys.argv[1:]; key=bytes.fromhex(key)
s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM); s.bind((addr,0)); s.settimeout(12)
print(s.getsockname()[1],flush=True)
rows=[]
while True:
    try: pkt,src=s.recvfrom(65535)
    except socket.timeout: break
    now=time.time_ns()
    if src[0]!=pc or pkt[:16]!=key: continue
    if pkt[16:17]==b'C':
        s.sendto(pkt[:25]+struct.pack('!QQ',now,time.time_ns()),src)
    if pkt[16:17]==b'D':
        rows.append([struct.unpack_from('!I',pkt,17)[0],now,hashlib.blake2s(pkt[21:],digest_size=8).hexdigest()])
    if pkt[16:17]==b'F': break
print(json.dumps(rows),flush=True)
"""


def run(args):
    token=secrets.token_bytes(16)
    s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM); s.bind((args.pc,0)); s.settimeout(.5)
    cmd=shlex.join(["python3","-B","-u","-c",RECEIVER,args.pi,args.pc,token.hex()])
    proc=subprocess.Popen(["ssh","-T","-o","BatchMode=yes","-o","ConnectTimeout=6",args.ssh,cmd],
                          stdout=subprocess.PIPE,text=True)
    try:
        remote=(args.pi,int(proc.stdout.readline()))
        def clock():
            lo,hi=[],[]
            for i in range(64):
                header=token+b'C'+secrets.token_bytes(8); t1=time.time_ns(); s.sendto(header,remote)
                try: reply,src=s.recvfrom(100)
                except socket.timeout: continue
                t4=time.time_ns()
                if src!=remote or reply[:25]!=header: continue
                t2,t3=struct.unpack_from("!QQ",reply,25); lo.append(t3-t4); hi.append(t2-t1)
            if not lo or max(lo)>min(hi): raise RuntimeError("invalid clock exchange")
            return max(lo),min(hi)
        before=clock()
        batches=[]
        with sqlite3.connect(f"file:{args.bag}?mode=ro",uri=True) as db:
            for src in range(1,5):
                base=f"/common/px4_{src}/trajectory_intent"
                topic = next((base + suffix for suffix in ("/plan", "/refresh", "")
                              if db.execute("SELECT 1 FROM messages WHERE topic_id="
                                            "(SELECT id FROM topics WHERE name=?) LIMIT 1",
                                            (base + suffix,)).fetchone()), base)
                rows=[r[0] for r in db.execute("SELECT data FROM messages WHERE topic_id="
                    "(SELECT id FROM topics WHERE name=?) ORDER BY timestamp LIMIT 500",
                    (topic,))]
                if len(rows)<500: raise RuntimeError("short recorded trajectory stream")
                batches.append(rows)
        sent={}; pending=[]; seq=0
        for case in ("control","fixed50","burst100"):
            start=time.monotonic_ns(); tick=0
            while tick<240 or pending:
                now=time.monotonic_ns()
                if tick<240 and now>=start+tick*50_000_000:
                    delay=50 if case=="fixed50" else 100 if case=="burst100" and 60<=tick<180 else 0
                    for src in range(4):
                        seq+=1; raw=batches[src][tick]; rx=time.monotonic_ns()
                        # Keep FIFO per writer at the falling edge, just like the ROS relay.
                        previous=sent.get(seq-4,{}).get("due",-1)
                        due=max(rx+delay*10**6,previous)
                        sent[seq]=dict(case=case,delay=delay,wall=time.time_ns(),mono=rx,due=due,
                            digest=hashlib.blake2s(raw,digest_size=8).hexdigest(),bytes=len(raw))
                        heapq.heappush(pending,(due,seq,raw))
                    tick+=1
                while pending and pending[0][0]<=time.monotonic_ns():
                    _,n,raw=heapq.heappop(pending); sent[n]["hold_ms"]=(time.monotonic_ns()-sent[n]["mono"])/1e6
                    s.sendto(token+b'D'+struct.pack("!I",n)+raw,remote)
                deadline=min([p for p in [start+tick*50_000_000 if tick<240 else None,
                                           pending[0][0] if pending else None] if p is not None],default=0)
                if deadline: time.sleep(max(0,min(.005,(deadline-time.monotonic_ns())/1e9)))
        after=clock(); s.sendto(token+b'F',remote); received=json.loads(proc.stdout.readline())
        if proc.wait(timeout=8)!=0: raise RuntimeError("receiver failed")
        lo,hi=min(before[0],after[0]),max(before[1],after[1]); offset=(lo+hi)/2
        matched={}
        for n,rx,digest in received:
            if n in matched or sent[n]["digest"]!=digest: raise RuntimeError("changed/duplicate payload")
            matched[n]=(rx-sent[n]["wall"]-offset)/1e6
        out=dict(scope="Recorded ROS CDR over dedicated UDP, not DDS or flight; Pi ARM build ongoing",
                 clock_before_ns=before,clock_after_ns=after,clock_uncertainty_ms=(hi-lo)/2e6,
                 cdr_bytes=sorted({r["bytes"] for r in sent.values()}),per_condition={})
        for case,delay in sorted({(r["case"],r["delay"]) for r in sent.values()}):
            ids=[n for n,r in sent.items() if (r["case"],r["delay"])==(case,delay)]
            out["per_condition"][f"{case}/{delay}"]=dict(sent=len(ids),matched=sum(n in matched for n in ids),
                hold=stats([sent[n]["hold_ms"] for n in ids]),delay=stats([matched[n] for n in ids if n in matched]))
        args.output.write_text(json.dumps(out,indent=2)+"\n"); print(json.dumps(out,indent=2))
    finally:
        s.close()
        if proc.poll() is None: proc.terminate(); proc.wait(timeout=8)


if __name__=="__main__":
    ap=argparse.ArgumentParser()
    for field in ("pc","pi","ssh"): ap.add_argument("--"+field,required=True)
    for field in ("bag","output"): ap.add_argument("--"+field,type=Path,required=True)
    run(ap.parse_args())
