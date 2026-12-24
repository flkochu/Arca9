# Arca9 en el simulador

El modelo digital del diseño "Arca9 robótico": 13 eslabones con su masa e inercia, 12 articulaciones con
los límites medidos y servos que tardan y ceden como los de la prueba 08. Resultados y qué falta medir:
[nota 10](../docs/bitacora/10_simulador.md).

## Verlo en Windows

Desde la carpeta del repositorio:

```
pip install mujoco numpy matplotlib pyserial
python sim\arca9_sim.py                           # parado, sentado, echado, en ciclo
python sim\arca9_sim.py --marcha --servo ds3240   # trote, con los servos de 40 kg·cm
python sim\arca9_sim.py --soporte                 # con el cuerpo fijo en el aire, como en el soporte
python sim\arca9_sim.py --revisar                 # sin ventana: imprime inclinación, altura y pares
```

En la ventana: arrastra para girar la vista, rueda para acercar, tecla `3` para ver las formas de choque
y doble clic + Ctrl + arrastrar para empujar al perro. `--periodo`, `--largo` y `--alto` cambian el paso.

## Archivos

| Archivo | Qué es |
|---|---|
| `modelos/arca9_fs5115m.xml` | MuJoCo, con los servos de hoy |
| `modelos/arca9_ds3240.xml` | MuJoCo, con los de 40 kg·cm (números de ficha, **sin medir**) |
| `modelos/arca9.urdf` | URDF, para otros simuladores. No lleva el retardo del servo |
| `generar.py` | Escribe los tres modelos. Aquí se cambian las distancias, los servos y las formas de choque |
| `arca9_sim.py` | El simulador: ventana, poses, trote y la clase `Arca9Sim` para usarlo desde otro programa |
| `ajustar_servo.py` | Saca los números del servo de la prueba 08 (necesita `scipy`) |
| `eslabones.json`, `piezas/` | Masas, inercias y mallas de cada eslabón, sacadas del diseño 3D |
| `extraer_cad.py` | Cómo se sacaron; solo se repite si cambia el diseño |

No edites los archivos de `modelos/`: se vuelven a escribir con `python sim/generar.py`.

## Convenciones

Las de `pc/pata.py`: `fl_abd`, `fl_cad`, `fl_rod`, `fr_...`, `rl_...`, `rr_...`, en el orden de los canales
0 a 11; 0 = pata recta hacia abajo; + = se abre, el muslo va adelante, la rodilla se dobla. x = frente,
y = izquierda, z = arriba. `Arca9Sim.mandar()` recibe los mismos 12 grados reales de servo que
`/arca9/comando`, así que lo que se pruebe aquí usa los mismos números que el perro.
