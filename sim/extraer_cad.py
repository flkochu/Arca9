#!/usr/bin/env python3
"""
Del diseño 3D a los eslabones del simulador
===========================================
Lee la exportación del CAD de "Arca9 robótico" (un .json con mallas, colores, masas y ejes, en mm) y
escribe eslabones.json y piezas/*.stl: 13 eslabones (cuerpo y 3 por pata) en metros y kilos, con
x = frente, y = izquierda, z = arriba, y las patas en q = 0 (rectas hacia abajo).

Solo hace falta volver a correrlo si cambia el diseño 3D. Para cambiar una distancia o el servo
basta con generar.py. Necesita: pip install numpy trimesh fast-simplification

Masas: las piezas impresas pesan lo que estima el laminador del CAD (`FILAMENTO`, en gramos, con sus
paredes y relleno, sin soportes); lo comprado, lo de su ficha. Cada pieza se toma como de densidad
pareja. No incluye tornillos, cables, las dos ESP32 ni el PCA9685.

Uso:  python extraer_cad.py exportacion.json
"""
import sys
import json,base64,os,numpy as np,trimesh,re,collections
d=json.load(open(sys.argv[1]))
O=os.path.join(os.path.dirname(os.path.abspath(__file__)),'')
FILAMENTO=dict(chasis=153,placa_del=14,placa_tra=14,bandeja=33,carcasa=70,espina=54,panel_izq=20,panel_der=20,costillar=99,cuello=51,cabeza=83,cresta=6,luz_izq=1,luz_der=1,luz_tra=1,asa=81,agarre=9,hombro=40,muslo=75,espinilla=40,placa=2,armadura=10,pie=3)
S=np.array([[0,-1,0],[1,0,0],[0,0,1.]])     # CAD -> robot
ax={j['name']:np.array(j['axis'],float) for j in d['joints']}
val={j['name']:j['value'] for j in d['joints']}
def rot(p,a,t):
    M=trimesh.transformations.rotation_matrix(np.radians(t),a,p); return M
def malla(b):
    s=d['shapes'][b['shape']]
    v=np.frombuffer(base64.b64decode(s['positions']),'<f4').reshape(-1,3).astype(float)
    f=np.frombuffer(base64.b64decode(s['indices']),'<u4').reshape(-1,3)
    M=np.array(b['matrix'],float).reshape(4,4)
    if abs(M[3,:3]).sum()>0: M=M.T
    m=trimesh.Trimesh(v,f,process=False); m.apply_transform(M); m.merge_vertices()
    if m.volume<0: m.invert()
    return m
def eslabon(n):
    m=re.match(r'(hombro|muslo|espinilla|armadura|placa|pie|servo_\w+?)_(fl|fr|rl|rr)$',n)
    if not m: return 'cuerpo'
    a,l=m.groups()
    if a=='servo_abd': return 'cuerpo'
    return l+'_'+{'hombro':'hombro','servo_cad':'hombro','muslo':'muslo','servo_rod':'muslo','armadura':'muslo','placa':'muslo','espinilla':'espinilla','pie':'espinilla'}[a]
# quitar la pose: rotar de regreso cada pata a q=0
def deshacer(l,e):
    M=np.eye(4)
    if e=='cuerpo': return M,np.zeros(3)
    o,a=ax['abd_'+l]
    if e=='hombro': return M,o
    oc,ac=ax['cad_'+l]; R1=rot(oc,ac,-val['cad_'+l])
    if e=='muslo': return R1,oc
    ok,ak=ax['rod_'+l]; R2=rot(ok,ak,-val['rod_'+l])
    k0=(R1@np.append(ok,1))[:3]
    return R1@R2,k0
partes=collections.defaultdict(list); org={}
for b in d['bodies']:
    n=b['id'].split('#')[1]; e=eslabon(n); m=malla(b)
    l,k=(e.split('_') if e!='cuerpo' else ('','cuerpo'))
    M,o=deshacer(l,k); m.apply_transform(M); org[e]=o
    base=re.sub(r'_(fl|fr|rl|rr)$','',n)
    g=b['grams'] if (b['statesMass'] or base not in FILAMENTO) else FILAMENTO[base]
    m.apply_translation(-o); m.vertices=m.vertices@S.T/1000
    partes[e].append((n,b['color'],m,g/1000))
os.makedirs(O+'piezas',exist_ok=True)
sal={}; tot=0
for e,ps in partes.items():
    M=0;c=np.zeros(3)
    for n,col,m,g in ps:
        assert m.volume>0,n
        M+=g;c+=g*m.center_mass
        if not m.is_watertight: print('abierta',n)
    c/=M; I=np.zeros((3,3))
    for n,col,m,g in ps:
        r=m.center_mass-c
        I+=m.moment_inertia*(g/m.volume)+g*((r@r)*np.eye(3)-np.outer(r,r))
    assert np.all(np.linalg.eigvalsh(I)>0)
    tot+=M
    vis=[]
    cols=collections.defaultdict(list)
    for n,col,m,g in ps: cols[col].append(m)
    for i,(col,ms) in enumerate(cols.items()):
        out=[]
        for m in ms:
            t=max(300,int(len(m.faces)*.35))
            out.append(m.simplify_quadric_decimation(face_count=t) if len(m.faces)>t else m)
        t=trimesh.util.concatenate(out); f=f'{e}_{i}.stl'; t.export(O+'piezas/'+f); vis.append(dict(archivo=f,color=col))
    allv=np.vstack([m.vertices for _,_,m,_ in ps])
    sal[e]=dict(origen_m=(S@org[e]/1000).round(6).tolist(),masa_kg=round(M,5),centro_m=c.round(6).tolist(),
        inercia_kgm2=[float('%.6g'%x) for x in (I[0,0],I[1,1],I[2,2],I[0,1],I[0,2],I[1,2])],mallas=vis,piezas=[p[0] for p in ps])
    print(e,round(M,4),sal[e]['origen_m'],c.round(4),allv.min(0).round(3),allv.max(0).round(3))
print('total',tot)
json.dump(dict(fuente='Diseño 3D "Arca9 robótico" (24 dic 2026)',ejes='x = frente, y = izquierda, z = arriba; m, kg',eslabones=sal),open(O+'eslabones.json','w',encoding='utf-8'),ensure_ascii=False,indent=1)
