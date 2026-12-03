"""python tools/step2bot.py model.step  ->  replibot.js   (pip install cascadio trimesh)"""
import sys,re,json,base64,collections,tempfile,numpy as np,trimesh,cascadio
CELL=float(sys.argv[2]) if len(sys.argv)>2 else .18   # inches; bigger = lighter, rougher
glb=tempfile.mktemp('.glb');cascadio.step_to_glb(sys.argv[1],glb,tol_linear=2.0,tol_angular=1.0)
s=trimesh.load(glb)
par={b:a for a,b in s.graph.transforms.edge_data}
def path(n):
    p=[]
    while n in par:p.append(n);n=par[n]
    return '|'.join(p)
R=np.array([[-1,0,0],[0,0,1],[0,1,0]])*39.3701        # CAD (z up, front -x) -> game (x front, y up), inches
parts=collections.defaultdict(list);wheels=[]
for n in s.graph.nodes_geometry:
    T,g=s.graph[n];m=s.geometry[g];p=path(n)
    v=trimesh.transform_points(m.vertices,T)@R.T
    if re.search('screw|washer|nut\\b|shim|spacer',p,re.I) or np.linalg.norm(np.ptp(v,axis=0))<.5:continue
    c=np.array(getattr(m.visual.material,'baseColorFactor',None) if hasattr(m.visual,'material') else None)
    c=c[:3]/255 if c.ndim else np.array([.5,.5,.5])
    c=tuple((np.round(c**(1/2.2)*6)/6*255).astype(int).tolist())
    grp='lift' if re.search('Claw Assembly|27mm Width|2000 Series Dual|Part 1_3',p) else 'wheel' if 'Mecanum Wheel' in p else 'base'
    (wheels if grp=='wheel' else parts[grp,c]).append((c,v,m.faces) if grp=='wheel' else (v,m.faces))
allv=np.vstack([v for l in parts.values() for v,f in l]+[w[1] for w in wheels])
lo,hi=allv.min(0),allv.max(0);off=np.array([(lo[0]+hi[0])/2,lo[1],(lo[2]+hi[2])/2])  # centred, wheels on floor
centres={}
for c,v,f in wheels:
    q=v.mean(0)-off;k='w%d%d'%(q[0]>0,q[2]>0);parts[k,c].append((v,f));centres.setdefault(k,[]).append(v-off)
centres={k:((np.vstack(l).min(0)+np.vstack(l).max(0))/2) for k,l in centres.items()}
out=[];tris=0
for (grp,c),l in parts.items():
    n=0;V=[];F=[]
    for v,f in l:V.append(v-off);F.append(f+n);n+=len(v)
    V=np.vstack(V);F=np.vstack(F)
    _,inv=np.unique(np.round(V/CELL).astype(int),axis=0,return_inverse=True);inv=inv.ravel()
    U=np.zeros((inv.max()+1,3));np.add.at(U,inv,V);U/=np.bincount(inv)[:,None]
    F=inv[F];F=F[(F[:,0]!=F[:,1])&(F[:,1]!=F[:,2])&(F[:,0]!=F[:,2])]
    if not len(F):continue
    F=F[np.unique(np.sort(F,1),axis=0,return_index=True)[1]]
    used,F=np.unique(F,return_inverse=True);U=U[used]-centres.get(grp,0);tris+=len(F)//1 if F.ndim>1 else len(F)//3
    b=lambda a:base64.b64encode(a.tobytes()).decode()
    out.append({'g':grp,'c':'#%02x%02x%02x'%c,'v':b(np.round(U*500).astype('<i2')),'i':b(F.ravel().astype('<u4'))})
claw=np.vstack([v-off for (g,c),l in parts.items() if g=='lift' for v,f in l])
data={'claw':((claw.min(0)+claw.max(0))/2).round(2).tolist(),'wheels':{k:v.round(3).tolist() for k,v in centres.items()},'meshes':out}
open('replibot.js','w').write('window.REPLIBOT='+json.dumps(data,separators=(',',':'))+';\n')
print('tris',tris,'meshes',len(out),'size',(hi-lo).round(1),'claw',data['claw'],list(centres))
assert len(centres)==4 and any(m['g']=='lift' for m in out) and tris<400000
