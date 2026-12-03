"""python tools/step2bot.py model.step  ->  replibot.js   (pip install cascadio trimesh)"""
import sys,re,json,base64,collections,tempfile,numpy as np,trimesh,cascadio
CELL=float(sys.argv[2]) if len(sys.argv)>2 else .18   # inches; bigger = lighter, rougher
glb=tempfile.mktemp('.glb');cascadio.step_to_glb(sys.argv[1],glb,tol_linear=2.0,tol_angular=1.0)
s=trimesh.load(glb)
par={b:a for a,b in s.graph.transforms.edge_data}
def path(n):
    p=[]
    while n in par:p.append(n);n=par[n]
    return p[::-1]
R=np.array([[-1,0,0],[0,0,1],[0,1,0]])*39.3701        # CAD (z up, front -x) -> game (x front, y up), inches

# Which part moves with what. Names and numbers are specific to this CAD export (CAD inches).
def group(p,c):          # p = node path, c = part centre
    j='|'.join(p)
    if 'Mecanum Wheel' in j:return 'wheel'
    if 'Sweeper' in j:return 'base'
    if 'Claw Assembly' in j:
        if 'Spur gear' in j:return 'jaw0' if c[1]<2.75 else 'jaw1'
        return 'wrist'
    if any(x.startswith('Part 1_3') and not x.startswith('Part 1_3_') for x in p[2:3]):return 'wrist'
    if 'Steel Viper-Slide (14-Ball' in j:return 'cage' if 'Cage' in j else 'ext' if p[-2].startswith('In') or p[-1].startswith('In') else 'pivot'
    if '27mm Width' in j:return 'wrist' if 'Hub Shaft' in j else 'ext'
    if '(25-2) 2000-0025-0002 <1>_3' in j or '(25-2) 2000-0025-0002 <2>' in j:return 'pivot'
    if '(25-2) 2000-0025-0002 <1>' in j:return 'ext'
    if '43mm Width' in j or '1102 Series Flat Beam (11 Hole' in j:return 'pivot'
    stray=any(x.startswith('2500-0014-0336 Out') for x in p[2:4]) and '3210-' not in j   # one lift rail sits outside its kit
    if '3210-0002-0004' in j or stray:
        if re.search('U-Channel|Motor|gearbox|Shaft|Quad Block|1309-|3407-|2915-',j):return 'base'
        u=7.13-c[1] if c[1]>2.5 else c[1]+2.05           # depth into the slide stack from its outer face
        k=int(np.clip(round((u-.66)/.475)+1,0,4))        # slide number 1..4
        if re.search(r'(^|\|)(2500-0014-0336 )?Out',j) and k:k-=1   # outer rail rides on the previous stage
        return 'stage%d'%k if k else 'base'
    return 'base'

parts=collections.defaultdict(list);wheels=[]
for n in s.graph.nodes_geometry:
    T,g=s.graph[n];m=s.geometry[g];p=path(n);j='|'.join(p)
    cad=trimesh.transform_points(m.vertices,T);v=cad@R.T
    if re.search('screw|washer|nut\\b|shim|spacer',j,re.I) or np.linalg.norm(np.ptp(v,axis=0))<.5:continue
    c=np.array(getattr(m.visual.material,'baseColorFactor',None) if hasattr(m.visual,'material') else None)
    c=c[:3]/255 if c.ndim else np.array([.5,.5,.5])
    c=tuple((np.round(c**(1/2.2)*6)/6*255).astype(int).tolist())
    grp=group(p,(cad.min(0)+cad.max(0))*39.3701/2)
    if grp=='wheel':wheels.append((c,v,m.faces))
    else:parts[grp,c].append((v,m.faces))
allv=np.vstack([v for l in parts.values() for v,f in l]+[w[1] for w in wheels])
lo,hi=allv.min(0),allv.max(0);off=np.array([(lo[0]+hi[0])/2,lo[1],(lo[2]+hi[2])/2])  # centred, wheels on floor
pt=lambda x,y,z:(np.array([x,y,z])/39.3701@R.T-off)                                  # CAD inches -> game
origin={'pivot':pt(-2.83,2.5,2.73),'wrist':pt(-3.06,2.5,13.76),'jaw0':pt(-5.27,1.07,14.3),'jaw1':pt(-5.27,4.42,14.3)}
centres={}
for c,v,f in wheels:
    q=v.mean(0)-off;k='w%d%d'%(q[0]>0,q[2]>0);parts[k,c].append((v,f));centres.setdefault(k,[]).append(v-off)
for k,l in centres.items():a=np.vstack(l);origin[k]=(a.min(0)+a.max(0))/2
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
    used,F=np.unique(F,return_inverse=True);U=U[used];tris+=F.size//3
    b=lambda a:base64.b64encode(a.tobytes()).decode()
    out.append({'g':grp,'c':'#%02x%02x%02x'%c,'v':b(np.round(U*500).astype('<i2')),'i':b(F.ravel().astype('<u4'))})
data={'claw':pt(-5.3,2.5,14.4).round(3).tolist(),'origin':{k:v.round(3).tolist() for k,v in origin.items()},'meshes':out}
open('replibot.js','w').write('window.REPLIBOT='+json.dumps(data,separators=(',',':'))+';\n')
got=collections.Counter(m['g'] for m in out)
print('tris',tris,'size',(hi-lo).round(1),'claw',data['claw'],'pivot',data['origin']['pivot'],dict(got))
need={'base','stage1','stage2','stage3','stage4','pivot','cage','ext','wrist','jaw0','jaw1','w00','w01','w10','w11'}
assert need<=set(got) and tris<400000,need-set(got)
