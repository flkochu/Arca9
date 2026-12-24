#!/usr/bin/env python3
"""
Arca9 en MuJoCo: poses y pasos
==============================
Abre el modelo digital de Arca9 y lo mueve con los mismos ángulos que el perro de verdad: los
comandos son los 12 grados reales de servo de pc/agmen (canales 0 a 11), con la cinemática, los
signos y los límites de pc/pata.py. Un comando tarda en llegar al servo lo mismo que se midió.

    pip install mujoco
    python sim/arca9_sim.py                          # ventana: parado, sentado, echado, en ciclo
    python sim/arca9_sim.py --marcha                 # camina en trote
    python sim/arca9_sim.py --marcha --servo ds3240  # con los servos de 40 kg·cm
    python sim/arca9_sim.py --revisar                # sin ventana: corre todo e imprime los números

Desde otro programa:
    sim = Arca9Sim()
    sim.mandar(q12)          # grados reales de servo, como /arca9/comando
    sim.avanzar(0.02)
    sim.servos(), sim.altura(), sim.inclinacion(), sim.pares()
"""
import argparse
import math
import os
import sys
import time
from collections import deque

import mujoco
import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
PC = os.path.join(os.path.dirname(AQUI), "pc")
for ruta in (PC, os.path.join(PC, "agmen")):
    if ruta not in sys.path:
        sys.path.insert(0, ruta)
from pata import ART, ErrorPata                             # noqa: E402
from perro import Perro, PATAS                   # noqa: E402
from poses import DELANTERAS, POSES, jerk_minimo     # noqa: E402
from marcha import Paso                          # noqa: E402

CICLO = ["parado", "sentado", "parado", "echado", "parado"]
DT = 0.02                    # un comando cada 20 ms, como el puente
PIES = -3.0                  # cm: cuánto se corren los pies de las poses de pc/agmen/poses.py. Con el diseño
                             # nuevo el peso queda más atrás y con 0 el perro se va de espaldas
FASE = {"fl": 0.0, "rr": 0.0, "fr": 0.5, "rl": 0.5}      # trote: patas en diagonal


def pose12(perro, nombre, pies=PIES):
    """Los 12 grados de una pose de poses.py, con los pies corridos `pies` cm hacia adelante."""
    xz = {p: POSES[nombre]["delantera" if p in DELANTERAS else "trasera"] for p in PATAS}
    return perro.comando_de_pies({p: (x + pies, z) for p, (x, z) in xz.items()})[0]


class Arca9Sim:
    def __init__(self, servo="fs5115m", pose="parado", soporte=False, pies=PIES):
        """soporte=True: el cuerpo queda fijo en el aire, como en las pruebas del perro."""
        esp = mujoco.MjSpec.from_file(os.path.join(AQUI, "modelos", f"arca9_{servo}.xml"))
        if soporte:
            esp.delete(esp.joint("libre"))
            esp.body("cuerpo").pos = (0, 0, 0.35)
        self.soporte = soporte
        self.m = esp.compile()
        self.d = mujoco.MjData(self.m)
        self.perro = Perro()
        self.par_max = float(self.m.actuator_forcerange[0, 1])
        self.pasos_retardo = round(float(self.m.numeric("retardo_servo").data[0]) / self.m.opt.timestep)
        self.reiniciar(pose12(self.perro, pose, pies))

    # ---- grados reales de servo <-> radianes de articulación (en el orden de los canales)
    def a_articulacion(self, q12):
        return np.radians([x for p in PATAS for x in
                           self.perro.patas[p].q([q12[c] for c in self.perro.patas[p].canales])])

    def servos(self):
        """Los 12 ángulos, en grados reales de servo (lo que mediría el cable verde)."""
        q, salida = np.degrees(self.d.qpos[-12:]), [0.0] * 12
        for i, p in enumerate(PATAS):
            pata = self.perro.patas[p]
            for ch, g in zip(pata.canales, pata.servo(*q[3 * i:3 * i + 3])):
                salida[ch] = float(g)
        return salida

    def reiniciar(self, q12):
        """Pone al perro quieto en esa pose, con el pie más bajo justo en el piso."""
        mujoco.mj_resetData(self.m, self.d)
        u = self.a_articulacion(q12)
        self.d.qpos[-12:] = u
        mujoco.mj_kinematics(self.m, self.d)
        if not self.soporte:
            pies = [self.d.geom(f"{p}_pie").xpos[2] for p in PATAS]
            self.d.qpos[2] -= min(pies) - self.m.geom("fl_pie").size[0]
        self.cola = deque([u] * (self.pasos_retardo + 1))
        self.objetivo = u
        mujoco.mj_forward(self.m, self.d)

    def mandar(self, q12):
        self.objetivo = self.a_articulacion(q12)

    def avanzar(self, segundos):
        """Avanza el tiempo y regresa el par más grande (N·m) de cada servo en ese rato."""
        pico = np.zeros(12)
        for _ in range(round(segundos / self.m.opt.timestep)):
            self.cola.append(self.objetivo)
            self.d.ctrl[:] = self.cola.popleft()
            mujoco.mj_step(self.m, self.d)
            pico = np.maximum(pico, np.abs(self.d.actuator_force))
        return pico

    def pares(self):
        return self.d.actuator_force.copy()

    def altura(self):
        return float(self.d.body("cuerpo").xpos[2])

    def inclinacion(self):
        """Grados entre la vertical del cuerpo y la del mundo."""
        return math.degrees(math.acos(min(1.0, max(-1.0, float(self.d.body("cuerpo").xmat[8])))))

    def choques_propios(self):
        """Pares de eslabones de Arca9 que se están tocando entre sí."""
        nombre = lambda g: self.m.body(self.m.geom_bodyid[g]).name
        return {tuple(sorted((nombre(c.geom1), nombre(c.geom2)))) for c in self.d.contact
                if self.m.geom_bodyid[c.geom1] and self.m.geom_bodyid[c.geom2]}


def comandos_poses(perro, secuencia, mover=2.0, quieto=2.0, pies=PIES):
    """Genera los comandos (cada DT) para ir de pose en pose, con jerk mínimo como poses.py."""
    q = [np.array(pose12(perro, s, pies)) for s in secuencia]
    for a, b in zip(q, q[1:]):
        for k in range(round(mover / DT)):
            yield a + (b - a) * jerk_minimo((k + 1) * DT / mover)
        for _ in range(round(quieto / DT)):
            yield b


def comandos_marcha(perro, segundos, periodo=0.4, largo=4.0, alto=2.5, x0=-2.0, z0=18.0):
    """Trote: el paso de la prueba 05 (pc/marcha.py) en las 4 patas, en diagonal. Empieza y acaba
    con pasos chicos. Los pies van 2 cm detrás de la cadera (x0): ahí queda el peso del diseño nuevo."""
    n = round(segundos / DT)
    for k in range(n):
        t = k * DT
        g = min(1.0, t / 1.0, (n - k) * DT / 1.0)
        paso = Paso(periodo, x0, z0, largo * g, alto * g, 0.5, pasos=10 ** 6, espera=0.0)
        yield perro.comando_de_pies({p: paso.pie((t / periodo + FASE[p]) % 1.0 * periodo) for p in PATAS})[0]


def parar_para_marcha(sim):
    """Pone al perro donde empieza el trote y lo deja asentarse 1 s."""
    sim.reiniciar(next(comandos_marcha(sim.perro, 10.0)))
    sim.avanzar(1.0)


def correr(sim, comandos, ver=None):
    r = {"pico": np.zeros(12), "inclinacion": 0.0, "altura_min": 9.0, "choques": set()}
    for q in comandos:
        t = time.perf_counter()
        sim.mandar(q)
        r["pico"] = np.maximum(r["pico"], sim.avanzar(DT))
        r["inclinacion"] = max(r["inclinacion"], sim.inclinacion())
        r["altura_min"] = min(r["altura_min"], sim.altura())
        r["choques"] |= sim.choques_propios()
        if ver is not None:
            if not ver.is_running():
                break
            ver.sync()
            time.sleep(max(0.0, DT - (time.perf_counter() - t)))
    return r


def resumen(sim, r):
    peor = int(np.argmax(r["pico"]))
    return (f"inclinación máx. {r['inclinacion']:.1f}° · altura mín. {100 * r['altura_min']:.1f} cm · par máx. "
            f"{r['pico'][peor]:.2f} de {sim.par_max:.2f} N·m ({sim.m.actuator(peor).name}) · choques entre piezas: "
            f"{', '.join('-'.join(c) for c in sorted(r['choques'])) or 'ninguno'}")


def revisar(servo, marcha, pies):
    sim = Arca9Sim(servo, pies=pies)
    print(f"Servo {servo} · masa {sum(sim.m.body_mass):.2f} kg")
    sim.avanzar(2.0)
    q, u = sim.d.qpos[-12:], sim.objetivo
    print(f"parado 2 s: altura {100 * sim.altura():.1f} cm · par por articulación (N·m) " + ", ".join(
        f"{a} {np.abs(sim.pares()[i::3]).max():.2f}" for i, a in enumerate(ART)) +
        f" · la que más cede: {np.degrees(np.abs(q - u)).max():.1f}°")
    for a, b in zip(CICLO, CICLO[1:]):
        r = correr(sim, comandos_poses(sim.perro, [a, b], pies=pies))
        print(f"{a} a {b}: acaba inclinado {sim.inclinacion():.0f}° ·", resumen(sim, r))
    sim = Arca9Sim(servo)
    parar_para_marcha(sim)
    r = correr(sim, comandos_marcha(sim.perro, 8.0, **marcha))
    print(f"trote 8 s: avanzó {100 * sim.d.qpos[0]:.0f} cm, se desvió {100 * sim.d.qpos[1]:+.0f} cm ·", resumen(sim, r))


def main():
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass
    ap = argparse.ArgumentParser(description="Arca9 en el simulador MuJoCo")
    ap.add_argument("--servo", choices=("fs5115m", "ds3240"), default="fs5115m")
    ap.add_argument("--marcha", action="store_true", help="caminar en trote (si no, las tres poses)")
    ap.add_argument("--revisar", action="store_true", help="sin ventana: poses y trote, e imprime los números")
    ap.add_argument("--pies", type=float, default=PIES,
                    help=f"cm que se corren los pies en las poses (default {PIES:g}; 0 = como en poses.py)")
    ap.add_argument("--soporte", action="store_true", help="con el cuerpo fijo en el aire")
    ap.add_argument("--periodo", type=float, default=0.4, help="s por paso del trote")
    ap.add_argument("--largo", type=float, default=4.0, help="cm de largo del paso")
    ap.add_argument("--alto", type=float, default=2.5, help="cm que sube el pie")
    a = ap.parse_args()
    marcha = {"periodo": a.periodo, "largo": a.largo, "alto": a.alto}
    if a.revisar:
        return revisar(a.servo, marcha, a.pies)
    import mujoco.viewer
    sim = Arca9Sim(a.servo, soporte=a.soporte, pies=a.pies)
    with mujoco.viewer.launch_passive(sim.m, sim.d) as ver:
        while ver.is_running():
            sim.reiniciar(pose12(sim.perro, "parado", a.pies))
            if a.marcha:
                parar_para_marcha(sim)
            correr(sim, comandos_marcha(sim.perro, 12.0, **marcha) if a.marcha else
                   comandos_poses(sim.perro, CICLO, pies=a.pies), ver)


if __name__ == "__main__":
    try:
        main()
    except ErrorPata as e:
        sys.exit(f"Ese paso no cabe en los límites de las patas: {e}")
