#!/usr/bin/env python3
"""
Genera los modelos de Arca9 para simuladores
============================================
De eslabones.json (masas, inercias y mallas del diseño "Arca9 robótico"), los límites medidos de cada
pata (datos/*/pata_xx.json) y los servos de abajo, escribe en modelos/:

    arca9_fs5115m.xml   MuJoCo, con los servos de hoy (ajustados a la prueba 08)
    arca9_ds3240.xml    MuJoCo, con los servos de 40 kg·cm (números de ficha, SIN medir)
    arca9.urdf          URDF, para Gazebo, Isaac Sim, PyBullet o RViz (servos de hoy)

Los tres comparten nombres y convenciones. Articulaciones: fl_abd, fl_cad, fl_rod, fr_..., rl_...,
rr_..., en el orden de los canales 0 a 11, con los ángulos de pc/pata.py (0 = la pata recta hacia
abajo; + = se abre, el muslo va adelante, la rodilla se dobla) y en radianes. x = frente,
y = izquierda, z = arriba.

Uso (solo Python, sin instalar nada):
    python generar.py                       # con las medidas de MEDIDAS
    python generar.py --ancho-caderas 80    # mm entre los ejes de abducción izquierdo y derecho
"""
import argparse
import json
import math
import os
import sys

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(AQUI), "pc"))
from pata import Pata, buscar_pata, ART          # noqa: E402

PATAS = ("fl", "fr", "rl", "rr")
MEDIDAS = {"largo_caderas": 186.0,     # mm, medido
           "ancho_caderas": 78.0,      # mm, publicado para SpotMicro: FALTA MEDIRLO
           "hombro": 55.0, "muslo": 110.0, "espinilla": 130.0}      # mm, medidos (pata_xx.json)
RADIO_PIE = 0.011
# Lo que permite el diseño 3D sin chocar, en grados de articulación. Se cruza con lo medido.
LIMITES_DISENO = {"abd": (-15, 45), "cad": (-75, 75), "rod": (2, 122)}
KGCM = 0.0980665                       # N·m por kg·cm
SERVOS = {
    # retardo, kp, freno e inercia: ajustar_servo.py contra la prueba 08. Par: ficha de Pololu a 6 V.
    "fs5115m": {"par": 15.5 * KGCM, "kp": 5.03, "freno": 0.328, "inercia": 0.0071, "retardo": 0.036},
    # SIN MEDIR: 40 kg·cm y ~325 °/s a 6 V, entre los datos de ficha a 5 V y a 6.8 V. El retardo es el
    # del FS5115M, y kp e inercia, los suyos en proporción al par.
    "ds3240": {"par": 40 * KGCM, "kp": 13.0, "freno": 0.69, "inercia": 0.0183, "retardo": 0.036},
}
# Formas simples para los choques, en el eje de cada eslabón: (tipo, centro o extremos, tamaño)
CHOQUES = {
    "cuerpo": [("box", (0, 0, 0.004), (0.074, 0.062, 0.044)), ("box", (0, 0, 0.054), (0.114, 0.024, 0.012)),
               ("box", (0.150, 0, 0.012), (0.030, 0.056, 0.036)), ("cylinder", (-0.014, 0, 0.078), (0.028, 0.016))],
    "hombro": [("box", (0, 0.014, -0.010), (0.014, 0.027, 0.028))],
    "muslo": [("box", (0, 0, -0.035), (0.015, 0.009, 0.045)), ("box", (0, 0, -0.098), (0.016, 0.020, 0.030))],
    "espinilla": [("box", (0, 0, -0.037), (0.010, 0.026, 0.009)), ("capsule", (0, 0, -0.05, 0, 0, -0.105), (0.008,))],
}


def n(x):
    return f"{x:.6g}"


def v(xs):
    return " ".join(n(x) for x in xs)


def rgba(h):
    return v([int(h[i:i + 2], 16) / 255 for i in (1, 3, 5)] + [1])


def limites(pata):
    """Límites de cada articulación, en grados: los medidos (con el margen de pata.py) y los del diseño."""
    p = Pata(buscar_pata(f"pata_{pata}.json"))
    salida = {}
    for a in ART:
        med = sorted((g - p.cero[a]) / p.signo[a] for g in p.lim[a])
        lo, hi = max(med[0], LIMITES_DISENO[a][0]), min(med[1], LIMITES_DISENO[a][1])
        if not lo < hi:
            sys.exit(f"{p.fuente}: los límites de {a} no cruzan con los del diseño ({lo:.1f}° a {hi:.1f}°)")
        salida[a] = (lo, hi)
    return salida


class Robot:
    def __init__(self, medidas):
        with open(os.path.join(AQUI, "eslabones.json"), encoding="utf-8") as f:
            self.esl = json.load(f)["eslabones"]
        self.m = medidas
        self.lim = {p: limites(p) for p in PATAS}

    def articulaciones(self, p):
        """(nombre, eslabón padre, hijo, origen en el padre, eje, tipo) de la pata p."""
        m, izq, ade = self.m, 1 if p[1] == "l" else -1, 1 if p[0] == "f" else -1
        return [
            (f"{p}_abd", "cuerpo", f"{p}_hombro",
             (ade * m["largo_caderas"] / 2000, izq * m["ancho_caderas"] / 2000, 0), (izq, 0, 0), "abd"),
            (f"{p}_cad", f"{p}_hombro", f"{p}_muslo", (0, izq * m["hombro"] / 1000, 0), (0, -1, 0), "cad"),
            (f"{p}_rod", f"{p}_muslo", f"{p}_espinilla", (0, 0, -m["muslo"] / 1000), (0, -1, 0), "rod")]

    def pie(self):
        return (0, 0, -self.m["espinilla"] / 1000 + RADIO_PIE)

    def choques(self, e):
        izq = -1 if e[1:2] == "r" and "_" in e else 1
        for t, c, s in CHOQUES[e.split("_")[-1]]:
            yield t, (c[0], c[1] * izq, *c[2:]), s


def mjcf(r, servo, nombre):
    s = SERVOS[servo]
    o = ['<!-- Generado por sim/generar.py. No lo edites: cambia generar.py y vuelve a correrlo. -->',
         f'<mujoco model="{nombre}">',
         '  <compiler angle="radian" meshdir="../piezas" autolimits="true"/>',
         '  <option timestep="0.002" integrator="implicitfast"/>',
         f'  <custom><numeric name="retardo_servo" data="{n(s["retardo"])}"/></custom>',
         '  <visual><global offwidth="1280" offheight="960"/><headlight ambient="0.35 0.35 0.35" diffuse="0.35 0.35 0.35"/>'
         '<quality shadowsize="4096"/><map shadowclip="4"/></visual>',
         '  <statistic center="0 0 0.12" extent="0.5"/>',
         '  <default>',
         f'    <joint damping="{n(s["freno"])}" armature="{n(s["inercia"])}"/>',
         f'    <position kp="{n(s["kp"])}" forcerange="{n(-s["par"])} {n(s["par"])}"/>',
         '    <default class="visual"><geom type="mesh" contype="0" conaffinity="0" group="2" mass="0"/></default>',
         '    <default class="choque"><geom group="3" rgba="0.9 0.3 0.2 0.4" mass="0"/></default>',
         '    <default class="pie"><geom type="sphere" group="3" condim="4" friction="0.9 0.01 0.001" mass="0"/></default>',
         '  </default>', '  <asset>',
         '    <texture name="cielo" type="skybox" builtin="gradient" rgb1="0.93 0.95 0.97" rgb2="0.75 0.81 0.87" width="256" height="256"/>',
         '    <texture name="piso" type="2d" builtin="checker" rgb1="0.72 0.75 0.78" rgb2="0.62 0.66 0.70" width="256" height="256"/>',
         '    <material name="piso" texture="piso" texrepeat="10 10"/>']
    for e in r.esl.values():
        for m in e["mallas"]:
            o.append(f'    <mesh name="{m["archivo"][:-4]}" file="{m["archivo"]}"/>')
    o += ['  </asset>', '  <worldbody>', '    <light pos="0 0 2" dir="0 0 -1" directional="true" diffuse="0.5 0.5 0.5"/>',
          '    <geom name="piso" type="plane" size="5 5 0.1" material="piso" friction="0.9 0.01 0.001"/>']

    def eslabon(nom, sangria, pos, extra):
        e, t = r.esl[nom], "  " * sangria
        o.append(f'{t}<body name="{nom}" pos="{v(pos)}">')
        o.extend(t + "  " + x for x in extra)
        o.append(f'{t}  <inertial pos="{v(e["centro_m"])}" mass="{n(e["masa_kg"])}" fullinertia="{v(e["inercia_kgm2"])}"/>')
        for m in e["mallas"]:
            o.append(f'{t}  <geom class="visual" mesh="{m["archivo"][:-4]}" rgba="{rgba(m["color"])}"/>')
        for tipo, c, tam in r.choques(nom):
            donde = f'fromto="{v(c)}"' if len(c) == 6 else f'pos="{v(c)}"'
            o.append(f'{t}  <geom class="choque" type="{tipo}" {donde} size="{v(tam)}"/>')

    eslabon("cuerpo", 2, (0, 0, 0.19), ['<freejoint name="libre"/>', '<site name="imu" size="0.005"/>',
                                        '<camera name="lado" pos="0.5 -0.9 0.35" xyaxes="0.87 0.49 0 -0.16 0.28 0.95" mode="trackcom"/>'])
    for p in PATAS:
        for i, (j, _, hijo, pos, eje, a) in enumerate(r.articulaciones(p)):
            lo, hi = r.lim[p][a]
            eslabon(hijo, 3 + i, pos, [f'<joint name="{j}" axis="{v(eje)}" range="{n(math.radians(lo))} {n(math.radians(hi))}"/>'])
        o.append(f'            <geom name="{p}_pie" class="pie" pos="{v(r.pie())}" size="{RADIO_PIE}"/>')
        o.append(f'            <site name="{p}_punta" pos="{v((0, 0, -r.m["espinilla"] / 1000))}" size="0.003"/>')
        o += ['          </body>', '        </body>', '      </body>']
    o += ['    </body>', '  </worldbody>', '  <actuator>']
    for p in PATAS:
        for a in ART:
            lo, hi = r.lim[p][a]
            o.append(f'    <position name="{p}_{a}" joint="{p}_{a}" ctrlrange="{n(math.radians(lo))} {n(math.radians(hi))}"/>')
    o += ['  </actuator>', '  <sensor>', '    <gyro name="giro" site="imu"/>',
          '    <accelerometer name="aceleracion" site="imu"/>',
          '    <framequat name="orientacion" objtype="site" objname="imu"/>', '  </sensor>', '</mujoco>', '']
    return "\n".join(o)


def urdf(r):
    s = SERVOS["fs5115m"]
    vel = s["par"] / s["freno"]
    o = ['<?xml version="1.0" encoding="utf-8"?>',
         '<!-- Generado por sim/generar.py. No lo edites: cambia generar.py y vuelve a correrlo. -->',
         '<robot name="arca9">']
    for nom, e in r.esl.items():
        ixx, iyy, izz, ixy, ixz, iyz = e["inercia_kgm2"]
        o += [f'  <link name="{nom}">', '    <inertial>', f'      <origin xyz="{v(e["centro_m"])}"/>',
              f'      <mass value="{n(e["masa_kg"])}"/>',
              f'      <inertia ixx="{n(ixx)}" ixy="{n(ixy)}" ixz="{n(ixz)}" iyy="{n(iyy)}" iyz="{n(iyz)}" izz="{n(izz)}"/>',
              '    </inertial>']
        for m in e["mallas"]:
            o.append(f'    <visual><geometry><mesh filename="../piezas/{m["archivo"]}"/></geometry>'
                     f'<material name="c{m["color"][1:]}"><color rgba="{rgba(m["color"])}"/></material></visual>')
        for tipo, c, tam in r.choques(nom):
            if tipo == "box":
                g = f'<box size="{v(2 * x for x in tam)}"/>'
            elif tipo == "cylinder":
                g = f'<cylinder radius="{n(tam[0])}" length="{n(2 * tam[1])}"/>'
            else:                     # cápsula vertical: el URDF no tiene cápsulas
                g, c = f'<cylinder radius="{n(tam[0])}" length="{n(abs(c[5] - c[2]))}"/>', (c[0], c[1], (c[2] + c[5]) / 2)
            o.append(f'    <collision><origin xyz="{v(c)}"/><geometry>{g}</geometry></collision>')
        if nom.endswith("espinilla"):
            o.append(f'    <collision><origin xyz="{v(r.pie())}"/><geometry><sphere radius="{RADIO_PIE}"/></geometry></collision>')
        o.append('  </link>')
    for p in PATAS:
        for j, padre, hijo, pos, eje, a in r.articulaciones(p):
            lo, hi = r.lim[p][a]
            o += [f'  <joint name="{j}" type="revolute">', f'    <parent link="{padre}"/><child link="{hijo}"/>',
                  f'    <origin xyz="{v(pos)}"/><axis xyz="{v(eje)}"/>',
                  f'    <limit lower="{n(math.radians(lo))}" upper="{n(math.radians(hi))}" effort="{n(s["par"])}" velocity="{n(vel)}"/>',
                  f'    <dynamics damping="{n(s["freno"])}" friction="0"/>', '  </joint>']
    return "\n".join(o + ['</robot>', ''])


def main():
    ap = argparse.ArgumentParser(description="Genera los modelos de Arca9 para MuJoCo y URDF")
    for k, x in MEDIDAS.items():
        ap.add_argument("--" + k.replace("_", "-"), type=float, default=x, help=f"mm (default {x:g})")
    r = Robot(vars(ap.parse_args()))
    destino = os.path.join(AQUI, "modelos")
    os.makedirs(destino, exist_ok=True)
    for archivo, texto in (("arca9_fs5115m.xml", mjcf(r, "fs5115m", "arca9")),
                           ("arca9_ds3240.xml", mjcf(r, "ds3240", "arca9_ds3240")), ("arca9.urdf", urdf(r))):
        with open(os.path.join(destino, archivo), "w", encoding="utf-8", newline="\n") as f:
            f.write(texto)
        print("escribí", os.path.join("sim", "modelos", archivo))
    print(f"masa: {sum(e['masa_kg'] for e in r.esl.values()):.2f} kg")
    for p in PATAS:
        print(p.upper(), "  ".join(f"{a} {lo:.0f} a {hi:.0f}°" for a, (lo, hi) in r.lim[p].items()))


if __name__ == "__main__":
    main()
