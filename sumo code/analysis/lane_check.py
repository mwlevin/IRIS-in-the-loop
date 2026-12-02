"""Compare CTM link lane counts (from max-pressure log dumps) with SUMO lanes.
Usage (cwd = 'sumo code', sumo_test venv): python lane_check.py <max-pressure log excerpt>"""
import sys,re,sumolib
net=sumolib.net.readNet('610EB/610EB.net.xml')
path,_=net.getShortestPath(net.getEdge('ent-EB610-94'),net.getEdge('exit-EB610'))
segs=[];s=0
for e in path: segs.append((s,s+e.getLength(),e.getID(),e.getLaneNumber())); s+=e.getLength()
txt=open(sys.argv[1]).read()
mile={}
for m in re.finditer(r'(SN|EN|XN|LN):(\S+) mile=(\S+)',txt):
    mile['n-'+m.group(2)[3:] if m.group(1)=='SN' else m.group(2)]=float(m.group(3))
links={}
for a,b,L,lanes in re.findall(r'C:(\S+?)>(\S+?):L=([\d.]+):cl=[\d.]+:lanes=(\d+)',txt): links[(a,b)]=(float(L),int(lanes))
def lanes_at(x):
    for a,b,i,n in segs:
        if a<=x<b: return n
bad=0;badlen=0;totlen=0
for (a,b),(L,lanes) in sorted(links.items(),key=lambda k:mile.get(k[0][0],0)):
    if a not in mile: print('no mile',a); continue
    x0=mile[a]*1609.344; x1=x0+L*1609.344
    tot=0; match=0; x=x0+0.5; seq=[]
    while x<x1:
        n=lanes_at(x); tot+=1; match+=(n==lanes)
        if not seq or seq[-1]!=n: seq.append(n)
        x+=1
    frac=match/max(tot,1); badlen+=tot-match; totlen+=tot
    flag='' if frac>0.95 else '  <-- %.0f%% matches'%(100*frac)
    bad+= frac<=0.95
    print(f"{a+'>'+b:22s} L={L*1609.344:6.0f}m lanes={lanes} sumo={seq}{flag}")
print('links:',len(links),'mismatched (>5% of length):',bad, f' length with wrong lanes: {badlen} m of {totlen} m')
