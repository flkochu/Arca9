#!/usr/bin/env python3
"""
Ajusta el servo del simulador a la prueba 08 (flexión rápida de la rodilla FL)
==============================================================================
Repite en un modelo de una articulación los mismos pulsos de datos/2026-11-09_flexion_fl y busca los
4 números con los que el ángulo simulado se parece más al del cable verde:

    retardo   s que tarda el servo en reaccionar
    kp        N·m por radián de error
    freno     N·m por rad/s (con el par máximo, da la velocidad máxima)
    inercia   kg·m² del motor y los engranes, vistos desde el eje

El par máximo NO se ajusta: es el de la ficha (15.5 kg·cm a 6 V), porque en el aire casi no se usa.
Por lo mismo, kp está medido sin carga: cuánto cede la pata con el peso del perro falta medirlo.

La espinilla que se supone es la del diseño nuevo (43 g); la que se midió era la de SpotMicro.

Uso:  python ajustar_servo.py      (necesita numpy y scipy; imprime los números que van en generar.py)
"""
import sys,csv,os,numpy as np
RAIZ=os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0,os.path.join(RAIZ,'pc'))
from escala import Escala,Retro
from pata import Pata
from scipy.optimize import least_squares
D=os.path.join(RAIZ,'datos','2026-11-09_flexion_fl','')
E=Escala();R=Retro(E);P=Pata(os.path.join(RAIZ,'datos','2026-11-09_patas','pata_fl.json'))
def lee(f):
    o={}
    for r in csv.DictReader(open(D+f)): o.setdefault(r['velocidad'],[]).append([float(r['t_s']),float(list(r.values())[2])])
    return {k:np.array(v) for k,v in o.items()}
C=lee('comandos.csv');M=lee('muestras.csv')
def q(g): return (np.asarray(g)-P.cero['rod'])/P.signo['rod']
dt=.002
def sim(p,c,tt):
    T,kp,b,J,sat=p
    u=np.radians(q([E.us_a_real(x) for x in c[:,1]]))
    i=np.searchsorted(c[:,0],tt-T,side='right')-1; ref=u[np.clip(i,0,None)]
    x=ref[0];v=0;out=np.empty(len(tt))
    m,l=.043,.065
    for k in range(len(tt)):
        tau=min(max(kp*(ref[k]-x),-sat),sat)
        g=-m*9.81*l*np.sin(x)
        v=(v+dt*(tau+g)/J)/(1+dt*b/J); x+=dt*v; out[k]=x
    return np.degrees(out)
datos={}
for k in C:
    t=M[k][:,0]; y=q([R.grados(2,mv) for mv in M[k][:,1]])
    tt=np.arange(0,t[-1],dt); datos[k]=(C[k],tt,np.interp(tt,t,y))
sat=15.5*.0980665
def res(p):
    p=np.exp(p); return np.concatenate([(sim([p[0],p[1],p[2],p[3],sat],c,tt)-y)[::4]for c,tt,y in datos.values()])
r=least_squares(res,np.log([.05,8,.3,.004]),diff_step=.03,max_nfev=25,loss='soft_l1')
p=np.exp(r.x);print('retardo %.3f s, kp %.2f N·m/rad, freno %.3f N·m·s/rad, inercia %.4f kg·m², par máximo %.2f N·m, velocidad máxima %.0f °/s'%(*p,sat,np.degrees(sat/p[2])))
for k,(c,tt,y) in datos.items():
    e=sim([*p,sat],c,tt)-y; print(k,'°/s: error RMS',np.sqrt(np.mean(e**2)).round(2),'° · promedio',e.mean().round(2),'° · máximo',abs(e).max().round(1))
