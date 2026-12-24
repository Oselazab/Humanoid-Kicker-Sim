import re,sys,json,collections
import networkx as nx
from shapely.geometry import Point,LineString,Polygon,box
from shapely.ops import unary_union
from shapely.strtree import STRtree
D=sys.argv[1]+'/Humanoid_vB_BuckModules-'
def parse(f):
  ap={};o=[];cur=None;x=y=0;reg=False;ring=[];rings=[];A={}
  for l in open(f):
    l=l.strip()
    m=re.match(r'%ADD(\d+)(\w+),([^*]*)\*%',l)
    if m:
      v=[float(t) for t in m[3].split('X')];n=m[2]
      if n=='C': s=('c',v[0]/2)
      elif n=='R': s=('p',box(-v[0]/2,-v[1]/2,v[0]/2,v[1]/2))
      elif n=='O':
        w,h=v[:2];r=min(w,h)/2
        s=('p',LineString([(-(w/2-r),-(h/2-r)),(w/2-r,h/2-r)]).buffer(r))
      else: s=('p',Polygon([(v[i],v[i+1]) for i in (1,3,5,7)]).buffer(v[0]))
      ap[int(m[1])]=s;continue
    m=re.match(r'%TO\.([PNC]),([^*]*)',l)
    if m: A[m[1]]=m[2];continue
    if l.startswith('%TD'): A={};continue
    if l=='G36*': reg=True;ring=[];rings=[];continue
    if l=='G37*':
      reg=False
      if len(ring)>2: rings.append(ring)
      for r in rings:
        o.append(('zone',Polygon(r).buffer(0),dict(A),None))
      continue
    m=re.match(r'D(\d+)\*$',l)
    if m and int(m[1])>=10: cur=int(m[1]);continue
    m=re.match(r'(?:G01)?(?:X(-?\d+))?(?:Y(-?\d+))?D0([123])\*',l)
    if not m:
      if re.match(r'(X|Y)',l): print('??',l)
      continue
    nx_=int(m[1])/1e6 if m[1] else x; ny=int(m[2])/1e6 if m[2] else y;op=m[3]
    if reg:
      if op=='2':
        if len(ring)>2: rings.append(ring)
        ring=[(nx_,ny)]
      else: ring.append((nx_,ny))
    elif op=='1':
      k=ap[cur];o.append(('trk',LineString([(x,y),(nx_,ny)]).buffer(k[1]),dict(A),None))
    elif op=='3':
      k=ap[cur]
      if k[0]=='c': g=Point(nx_,ny).buffer(k[1])
      else:
        from shapely.affinity import translate; g=translate(k[1],nx_,ny)
      o.append(('pad' if 'P' in A else 'via',g,dict(A),(nx_,ny)))
    x,y=nx_,ny
  return o
B=parse(D+'B_Cu.gbl');F=parse(D+'F_Cu.gtl')
T=[l for l in open(D[:-1]+'.drl')]
G=nx.Graph();info={};vias={}
def add(layer,objs):
  keep=[]
  for i,(k,g,a,c) in enumerate(objs):
    if layer=='F' and k=='pad' and any(kk=='pad' and cc and c and abs(cc[0]-c[0])+abs(cc[1]-c[1])<.02 for kk,_,_,cc in B): continue # drilled-off dot
    n=(layer,i);keep.append((n,g));info[n]=(k,a,c);G.add_node(n)
    if k=='via': vias.setdefault((round(c[0],3),round(c[1],3)),[]).append(n)
  t=STRtree([g for _,g in keep])
  for n,g in keep:
    for j in t.query(g,predicate='intersects'):
      if keep[j][0]!=n: G.add_edge(n,keep[j][0])
add('B',B);add('F',F)
V={}
for i,(c,ns) in enumerate(sorted(vias.items(),key=lambda t:(t[0][0],-t[0][1]))):
  assert len(ns)==2,(c,ns)
  v=('V',i);V[v]=c;G.add_edges_from([(v,n) for n in ns])
netof=lambda n:info[n][1].get('N')
def pads(s): return sorted({info[n][1]['P'].replace(',','.') .split('.')[0]+'.'+info[n][1]['P'].split(',')[1] for n in s if n[0]!='V' and info[n][0]=='pad'})
C=list(nx.connected_components(G));cn=collections.defaultdict(list)
for c in C:
  ns={netof(n) for n in c if n[0]!='V'};
  if len(ns)>1: print('SHORT',ns)
  for n in ns: cn[n].append(pads(c))
print('vias',len(V),'components',len(C))
for n,c in cn.items():
  if len([p for p in c if p])>1 or len(c)>1: print('SPLIT',n,c)
print('F_Cu SMD/TH pads kept on top:',[pads([n]) for n in G if n[0]=='F' and info[n][0]=='pad'][:10])
# no vias soldered: islands per net
H=G.copy();H.remove_nodes_from(V)
out=collections.defaultdict(list)
for v,c in V.items():
  net=netof(vias[c][0]);K=G.subgraph(next(x for x in C if v in x)).copy();K.remove_node(v)
  parts=[pads(x) for x in nx.connected_components(K)]
  parts=sorted([p for p in parts if p],key=len,reverse=True)
  out[net].append((v[1]+1,c,parts[1:] ))
json.dump({k:v for k,v in out.items()},open('/tmp/vias.json','w'))
for n in sorted(out):
  isl=[pads(c) for c in nx.connected_components(H) if any(netof(x)==n for x in c)]
  print('\n##',n,'vias',len(out[n]),'islands with pads w/o vias',len([i for i in isl if i]))
  for i in sorted([i for i in isl if i],key=len,reverse=True)[1:] : print('   island:',' '.join(i))
  for v in out[n]: print('  V%d (%.2f,%.2f) alone cuts: %s'%(v[0],v[1][0],-v[1][1],v[2]))
