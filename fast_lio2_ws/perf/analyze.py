from pathlib import Path
import json,sys,numpy as np
out=Path(sys.argv[1])
d=np.load(out/'timing.npz')
a=d['raw'];b=d['odom']
assert len(a)>20 and len(b)>20
def pct(x):return np.round(np.percentile(x,[50,95,99,100]),2).tolist()
report={}
for k,x in d.items():
 if len(x)<2:continue
 report[k]={'count':len(x),'Hz':round((len(x)-1)/(x[-1,0]-x[0,0]),3),'max_gap_ms':round(1000*np.diff(x[:,0]).max(),2),'nonincreasing':int(sum(np.diff(x[:,1])<=0))}
j=np.searchsorted(a[:,1],b[:,1]);j=np.clip(j,1,len(a)-1)
j-=np.abs(a[j-1,1]-b[:,1])<np.abs(a[j,1]-b[:,1])
ok=(abs(a[j,1]-b[:,1])<.015)&(a[j,0]>a[0,0]+5)
delay=1000*(b[ok,0]-a[j[ok],0])
report.update(matched=int(ok.sum()),delay_ms_p50_p95_p99_max=pct(delay),over50ms_pct=round(100*np.mean(delay>50),2),first_last10s_ms=[round(np.median(delay[:200]),2),round(np.median(delay[-200:]),2)],missing_after_warmup=int(sum(a[:,0]>a[0,0]+5)-len(np.unique(j[ok]))))
usage=json.loads((out/'usage.json').read_text())
for k in ['mapping','adapter']:
 x=np.array([[u['t'],*u[k]] for u in usage if k in u and u['t']>a[0,0]+5 and u['t']<a[-1,0]])
 if len(x)>1:report[k]={'cpu_pct_one_core':round(100*(x[-1,1]-x[0,1])/(x[-1,0]-x[0,0]),2),'max_rss_MiB':round(max(x[:,2]),1)}
for k in usage[-1]:
 if 'cpu' in k.lower() or 'soc' in k.lower():report[k]=max(u[k] for u in usage if k in u)
s=json.dumps(report,indent=2);print(s);(out/'summary.json').write_text(s)
