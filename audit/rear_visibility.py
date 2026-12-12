"""Optical ray geometry at the three stationary starting poses. No decisions from future returns."""
from pathlib import Path
import csv,struct,sys,json,math
import numpy as np
from compare_grid import blocks

def blobs(f,count):
    return [f.read(struct.unpack('<I',f.read(4))[0]) for _ in range(count)]

def scans(block):
    with (block/'inputs.bin').open('rb') as f:
        while True:
            b=f.read(400)
            if not b:return
            ts,*tf=struct.unpack('<Q49d',b)
            scan,raw,cloud=blobs(f,3)
            m=16+struct.unpack_from('<I',cloud,12)[0]
            h,n,nfields=struct.unpack_from('<III',cloud,m)
            m+=12
            offsets={}
            for _ in range(nfields):
                length=struct.unpack_from('<I',cloud,m)[0];m+=4
                name=cloud[m:m+length].decode();m+=length
                offset,kind,k=struct.unpack_from('<IBI',cloud,m);m+=9
                offsets[name]=offset
            assert [offsets[c] for c in 'xyz']==[0,4,8]
            endian,step,stride,size=struct.unpack_from('<BIII',cloud,m)
            assert h==1 and not endian and size==step*n
            p=np.ndarray((n,3),dtype='<f4',buffer=cloud,offset=m+13,strides=(step,4))
            yield ts,tf,scan,raw,p

def livox(block):
    with (block/'livox.bin').open('rb') as f:
        while True:
            h=f.read(20)
            if not h:return
            ns,receipt,n=struct.unpack('<QdI',h)
            b=f.read(n); start=16+struct.unpack_from('<I',b,12)[0]
            clock,rows,dev,reserve,pts=struct.unpack_from('<QIB3sI',b,start)
            assert pts==rows and start+20+19*rows==n and b[16:start]==b'laser_link'
            p=np.frombuffer(b,offset=start+20,dtype=[('dt','<u4'),('xyz','<f4',3),('intensity','u1'),('tag','u1'),('line','u1')])
            ok=(p['line']<4)&((p['tag']&0x30)<=0x10)
            ok[0]=False
            keep=ok & (np.cumsum(ok)%2==0) & (np.sum(p['xyz']**2,axis=1)>.3**2)
            end=ns+int(p['dt'][keep][-1])
            yield end,receipt,int(keep.sum()),p['xyz']

def optical(cloud,tf):
    assert np.allclose(tf[28:31],[.071,.02329,.07088]) and np.allclose(tf[35:38],[.06,0.,.115])
    assert np.allclose(tf[31:35],[0,0,0,1]) and np.allclose(tf[38:42],[0,0,0,1])
    return cloud+(np.array(tf[28:31])-tf[35:38])

def ranges(b):
    m=16+struct.unpack_from('<I',b,12)[0]
    lo,_,step,_,_,r0,r1,n=struct.unpack_from('<7fI',b,m)
    r=np.frombuffer(b,'<f4',n,offset=m+32)
    a=lo+step*np.arange(n)
    good=(r>=r0)&(r<r1)
    return np.column_stack([r[good]*np.cos(a[good])-.06,r[good]*np.sin(a[good]),np.zeros(sum(good))])

def measures(d,tf,cell):
    # Rays pointing through rear plane; z is relative to optical centre.
    d=d[(d[:,0]<-.235)&np.isfinite(d).all(axis=1)]
    u,v=-.235*d[:,1]/d[:,0],-.235*d[:,2]/d[:,0]
    angle=np.rad2deg(np.arctan2(u,.235))
    band=(v>=-.015)&(v<.035)
    x,y=tf[7:9];a=2*math.atan2(tf[12],tf[13])
    c,s=math.cos(a),math.sin(a)
    dx=c*d[:,0]-s*d[:,1];dy=s*d[:,0]+c*d[:,1]
    # Line/rectangle clip outside the rear plane, positive length, before the measured end.
    enter=-.235/d[:,0];leave=np.ones(len(d))
    for src,delta,lo in [(x,dx,cell[0]*.05-5.),(y,dy,cell[1]*.05-5.)]:
        aa=(lo-src)/np.where(delta==0.,1e-30,delta)
        bb=(lo+.05-src)/np.where(delta==0.,1e-30,delta)
        enter=np.maximum(enter,np.minimum(aa,bb));leave=np.minimum(leave,np.maximum(aa,bb))
    cross=leave-enter>1e-7
    dz=d[:,2]
    at_z=(np.minimum(enter*dz,leave*dz)<.035)&(np.maximum(enter*dz,leave*dz)>-.015)
    sector=np.arange(-45,46,1)
    hist=np.histogram(angle[band],sector)[0]
    return [int(cross.sum()),int(sum(cross&at_z)),int(sum(abs(u)<.025)),int(sum(abs(u[band])<.025))],hist

def run(root):
    attempts=[r for r in csv.DictReader((root/'turn'/'edge.csv').open()) if r['gen'] in ('1','3','6')]
    stamps={round(float(r['stamp'])*1e6):r for r in attempts}
    results={}
    folders=blocks(root)
    for i,block in enumerate(folders):
        with np.load(block/'bag.npz') as z:timings=z['observed_timing']
        if not any(round(t*1e6) in stamps for t in timings[:,1]):continue
        # Source and mapper receipt may lie on opposite sides of a chunk boundary.
        raw={t:(receipt,n,p) for t,receipt,n,p in livox(block)}
        if i and any(round(t*1e6) in stamps for t in timings[:4,1]):
            raw.update({t:(receipt,n,p) for t,receipt,n,p in livox(folders[i-1])
                        if receipt>=int(block.name)-.6})
        for ts,tf,s,r,p in scans(block):
            rec=stamps.get(round(ts/1000))
            if rec is None:continue
            end=min(raw,key=lambda k:abs(k-ts))
            assert abs(ts-end)<5000000
            rt,n,xyz=raw.pop(end)
            assert rt<float(rec['t'])
            cell=int(rec['ix']),int(rec['iy'])
            group=results.setdefault(rec['gen'],{})
            for label,d in [('raw',xyz),('registered',optical(p,tf)),('scan_raw',ranges(r)),('scan',ranges(s))]:
                counts,hist=measures(d,tf,cell)
                row=group.setdefault(label,[])
                row.append([ts,n==len(p),int(ts-end),counts,hist.tolist()])
    assert sum(len(x['raw']) for x in results.values())==len(stamps)
    (root/'turn'/'rear-rays.json').write_text(json.dumps(results))
    for gen,group in results.items():
        for label,rows in group.items():
            h=np.sum([r[-1] for r in rows],axis=0)
            i=45
            while i>0 and h[i-1]==0:i-=1
            j=45
            while j<90 and h[j]==0:j+=1
            print(gen,label,len(rows),sum(r[1] for r in rows),max(abs(r[2]) for r in rows),
                  np.sum([r[-2] for r in rows],axis=0),'unseen deg from rear',i-45,j-45)
if __name__=='__main__':run(Path(sys.argv[1]))
