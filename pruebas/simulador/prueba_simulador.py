#!/usr/bin/env python3
"""
Prueba del modelo digital (sim/) contra lo medido en el perro
=============================================================
Revisa que los modelos carguen, que sus medidas, masas y ángulos sean los de pc/pata.py, que MuJoCo y
URDF digan lo mismo y que la rodilla simulada repita la prueba 08. No usa hardware.

    pip install mujoco pyserial matplotlib
    python pruebas/simulador/prueba_simulador.py
"""
import csv
import json
import os
import sys

import mujoco
import numpy as np

RAIZ = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
for ruta in ("sim", "pc"):
    sys.path.insert(0, os.path.join(RAIZ, ruta))
from arca9_sim import Arca9Sim, CICLO, PATAS, comandos_marcha, comandos_poses, correr, parar_para_marcha   # noqa: E402
from escala import Escala, Retro                                       # noqa: E402
from pata import ART                                                    # noqa: E402

fallas = 0


def revisar(nombre, bien, detalle=""):
    global fallas
    fallas += not bien
    print(("OK    " if bien else "FALLA ") + nombre + (f" · {detalle}" if detalle else ""))


def pies(m, d):
    """Punta de cada pata vista desde su cadera (origen del muslo), en cm: adelante y abajo."""
    return {p: 100 * (d.site(f"{p}_punta").xpos - d.body(f"{p}_muslo").xpos) * (1, 1, -1) for p in PATAS}


def modelos():
    esl = json.load(open(os.path.join(RAIZ, "sim", "eslabones.json"), encoding="utf-8"))["eslabones"]
    masa = sum(e["masa_kg"] for e in esl.values())
    for servo in ("fs5115m", "ds3240"):
        s = Arca9Sim(servo)
        revisar(f"{servo}: 12 servos en el orden de los canales",
                [s.m.actuator(i).name for i in range(s.m.nu)] == [f"{p}_{a}" for p in PATAS for a in ART])
        revisar(f"{servo}: masa", abs(sum(s.m.body_mass) - masa) < 1e-4, f"{masa:.3f} kg")
    s, rng, peor, ida = Arca9Sim(), np.random.default_rng(9), 0.0, 0.0
    lim = s.m.jnt_range[1:]
    for _ in range(200):
        q = rng.uniform(lim[:, 0], lim[:, 1])
        q[0::3] = 0                     # Pata.fk es el plano de la pata, sin abducción
        s.d.qpos[:7], s.d.qpos[7:19] = (0, 0, 1, 1, 0, 0, 0), q
        mujoco.mj_kinematics(s.m, s.d)
        for i, p in enumerate(PATAS):
            x, z = s.perro.patas[p].fk(*np.degrees(q[3 * i + 1:3 * i + 3]))
            real = pies(s.m, s.d)[p]
            peor = max(peor, abs(real[0] - x), abs(real[2] - z), abs(real[1]))
        ida = max(ida, np.abs(s.a_articulacion(s.servos()) - q).max())
    revisar("el pie cae donde dice pc/pata.py (200 posturas)", peor < 0.01, f"peor diferencia {10 * peor:.4f} mm")
    revisar("grados de servo ida y vuelta", ida < 1e-9)
    s.d.qpos[7:19] = 0
    s.d.qpos[7::3] = np.radians(30)
    mujoco.mj_kinematics(s.m, s.d)
    revisar("abducción positiva abre las 4 patas",
            all((s.d.site(f"{p}_punta").xpos[1] - s.d.body(f"{p}_hombro").xpos[1]) * (1 if p[1] == "l" else -1) > 0.05
                for p in PATAS))


def urdf_igual():
    esp = mujoco.MjSpec.from_file(os.path.join(RAIZ, "sim", "modelos", "arca9.urdf"))
    esp.compiler.fusestatic = False
    esp.compiler.discardvisual = True
    esp.meshdir = os.path.join(RAIZ, "sim", "piezas")
    for malla in esp.meshes:
        malla.file = os.path.basename(malla.file)
    base = esp.body("cuerpo")
    if base is not None and not base.joints:
        base.add_freejoint()
    u = esp.compile()
    s, du = Arca9Sim(), mujoco.MjData(u)
    q = s.m.jnt_range[1:].mean(axis=1) + 0.1
    s.d.qpos[:7] = (0, 0, 0, 1, 0, 0, 0)
    s.d.qpos[7:19] = q
    for i in range(12):
        du.joint(s.m.actuator(i).name).qpos[0] = q[i]
    mujoco.mj_forward(s.m, s.d)
    mujoco.mj_forward(u, du)
    nombres = [s.m.body(i).name for i in range(1, s.m.nbody)]
    revisar("URDF: los 13 eslabones quedan donde los de MuJoCo",
            max(np.abs(s.d.body(n).xipos - du.body(n).xipos).max() for n in nombres) < 1e-5)
    revisar("URDF: mismas masas y límites",
            all(abs(s.m.body(n).mass[0] - u.body(n).mass[0]) < 1e-6 for n in nombres) and
            all(np.abs(s.m.joint(s.m.actuator(i).name).range - u.joint(s.m.actuator(i).name).range).max() < 1e-5
                for i in range(12)))


def prueba_08():
    """Los pulsos de la flexión rápida, en la rodilla FL del modelo completo, colgado del cuerpo."""
    d = os.path.join(RAIZ, "datos", "2026-11-09_flexion_fl")
    esc = Escala()
    retro = Retro(esc)

    def leer(archivo):
        with open(os.path.join(d, archivo), encoding="utf-8") as f:
            salida = {}
            for r in csv.DictReader(f):
                salida.setdefault(r["velocidad"], []).append((float(r["t_s"]), float(list(r.values())[2])))
            return salida
    mandos, muestras = leer("comandos.csv"), leer("muestras.csv")
    for vel, tope in (("60", 1.5), ("120", 1.5), ("180", 1.5), ("240", 2.0), ("max", 3.0)):
        s = Arca9Sim(soporte=True)
        # Como en la prueba: cadera a 0° y sin los topes del diseño nuevo (la pata vieja llegó a 125.8°)
        s.m.jnt_limited[:], s.m.actuator_ctrllimited[:] = 0, 0
        q12 = s.servos()
        q12[:3] = [float(g) for g in s.perro.patas["fl"].servo(0, 0, 0)]
        q12[2] = float(esc.us_a_real(mandos[vel][0][1]))
        s.reiniciar(q12)
        eventos = [(t, 0, us) for t, us in mandos[vel]] + [(t, 1, mv) for t, mv in muestras[vel]]
        ahora, error = 0.0, []
        for t, es_muestra, x in sorted(eventos):
            pasos = max(0, round((t - ahora) / s.m.opt.timestep))
            s.avanzar(pasos * s.m.opt.timestep)
            ahora += pasos * s.m.opt.timestep
            if es_muestra:
                error.append(s.servos()[2] - float(retro.grados(2, x)))
            else:
                q12[2] = float(esc.us_a_real(x))
                s.mandar(q12)
        rms = float(np.sqrt(np.mean(np.square(error))))
        revisar(f"rodilla FL igual que en la prueba 08, {vel} °/s", rms < tope,
                f"error RMS {rms:.2f}°, máximo {np.abs(error).max():.1f}°")


def movimiento():
    for servo in ("fs5115m", "ds3240"):
        s = Arca9Sim(servo)
        for a, b in zip(CICLO, CICLO[1:]):
            r = correr(s, comandos_poses(s.perro, [a, b]))
            revisar(f"{servo}: de {a} a {b}", s.inclinacion() < (30 if b == "sentado" else 8) and not r["choques"],
                    f"inclinado {s.inclinacion():.0f}°, altura {100 * s.altura():.0f} cm, par máx. {r['pico'].max():.2f} de {s.par_max:.2f} N·m")
    parar_para_marcha(s)
    x = s.d.qpos[0]
    r = correr(s, comandos_marcha(s.perro, 8.0))
    revisar("ds3240: trota hacia adelante sin caerse", s.d.qpos[0] - x > 0.4 and r["inclinacion"] < 15,
            f"avanza {100 * (s.d.qpos[0] - x):.0f} cm en 8 s")


if __name__ == "__main__":
    modelos()
    urdf_igual()
    prueba_08()
    movimiento()
    print("TODO BIEN" if not fallas else f"{fallas} FALLAS")
    sys.exit(bool(fallas))
