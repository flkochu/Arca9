# 10 · Modelo digital de Arca9 para simuladores

| | |
|---|---|
| Fecha | 24 de diciembre de 2026 |
| Perro | El diseño 3D "Arca9 robótico" (todavía no está impreso), con las medidas de las patas de la nota 07 |
| Código | `sim/` (instrucciones en [sim/README.md](../../sim/README.md)) |
| Simulador | MuJoCo; también hay un URDF para otros |
| Pruebas | `pruebas/simulador/prueba_simulador.py`: TODO BIEN |
| Resultado | **La rodilla simulada repite la prueba 08 con 0.8–2.1° de error RMS.** Con los servos de hoy el perro simulado se para, se sienta y se echa, pero no trota. Con los de 40 kg·cm sí trota (79 cm en 8 s), aunque ese servo todavía es de ficha |

![Parado, sentado, echado y trotando](10_simulador.jpg)

## Por qué MuJoCo

El plan es poses → marcha → aprendizaje por refuerzo. MuJoCo se instala con `pip` en Windows, corre sin
tarjeta de video, simula bien los contactos de las patas y tiene una versión para entrenar en paralelo
(MJX). El URDF sale de los mismos datos, por si después conviene Gazebo o Isaac Sim.

## De dónde sale cada número

| Dato | De dónde | ¿Medido? |
|---|---|---|
| Muslo 110, espinilla 130, hombro 55 mm; entre caderas 186 mm | notas 05 y 07, y Adán | sí |
| Entre ejes de abducción, izquierda a derecha: 78 mm | SpotMicro publicado | **no** |
| Límites de cada articulación | `pata_xx.json`, cruzados con lo que permite el diseño | sí / diseño |
| Masa: 2.47 kg | impreso: filamento que estima el laminador; lo comprado: ficha | **no** |
| Servo FS5115M-FB: retardo 36 ms, kp 5.03 N·m/rad, freno 0.328 N·m·s/rad, inercia 0.0071 kg·m² | ajuste a la prueba 08 (`sim/ajustar_servo.py`) | sí, sin carga |
| Par máximo del FS5115M-FB: 1.52 N·m (15.5 kg·cm a 6 V) | ficha | no |
| Servo de 40 kg·cm (DS3240): 3.92 N·m, ~325 °/s | ficha, entre 5 y 6.8 V; el retardo y kp son supuestos | **no** |
| Fricción del piso: 0.9 | supuesto (hule en piso seco) | **no** |

La masa no incluye tornillos, cables, las ESP32, el PCA9685 ni el regulador: el perro real va a pesar más.

## Resultados

**La rodilla contra la prueba 08** (cuerpo fijo, cadera a 0°, los mismos pulsos):

| Velocidad | 60 °/s | 120 °/s | 180 °/s | 240 °/s | máxima |
|---|---|---|---|---|---|
| Error RMS | 0.82° | 0.90° | 1.00° | 1.19° | 2.11° |
| Error máximo | 2.5° | 2.9° | 3.2° | 4.1° | 7.0° |

El ajuste y la comparación usan los mismos datos: dice que el modelo describe esa prueba, no que
adivine otra.

**En el piso** (par más grande de cualquier servo; pies corridos 3 cm hacia atrás):

| | FS5115M-FB (1.52 N·m) | 40 kg·cm (3.92 N·m) |
|---|---|---|
| Parado, lo que cede la articulación que más cede | 5.5° | 1.7° |
| Sentado → parado | **1.52 N·m, al tope** | 1.93 N·m |
| Echado → parado | 1.26 N·m | 1.39 N·m |
| Trote de 0.4 s, pasos de 4 cm, 8 s | **no avanza** (−18 cm) | 79 cm, 2.86 N·m |

Con el FS5115M las patas ceden al cargar el doble de peso y el pie que debía ir en el aire arrastra.

**Las poses de `poses.py`, tal cual, se van hacia atrás con este diseño.** Tienen los pies 2 cm adelante
de la cadera, y el centro de masa del diseño nuevo queda 1 cm atrás del centro. Con los servos de hoy se
inclina 17° ya desde parado; con los de 40 kg·cm, 36° al levantarse de sentado. Corriendo los pies 3 cm hacia
atrás las tres quedan bien. El simulador lo hace solo (`--pies`); `poses.py` no se cambió, porque el
perro de hoy tiene otro cuerpo.

## Sigue

- [ ] Medir los 78 mm entre los ejes de abducción y correr `python sim/generar.py --ancho-caderas <mm>`.
- [ ] Pesar el perro.
- [ ] Medir cuánto cede el servo **con carga**: colgar un peso conocido del pie y leer el cable verde. Es
      lo que más cambia estos resultados, porque kp se midió con la pata en el aire.
- [ ] Repetir la prueba 08 con el servo de 40 kg·cm cuando llegue, y poner sus números en `sim/generar.py`.
- [ ] Una marcha que levante una pata a la vez, para los servos de hoy.
- [ ] El entorno de aprendizaje por refuerzo sobre este modelo.
