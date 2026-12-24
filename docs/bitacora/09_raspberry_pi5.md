# 09 · Arca9 controlado desde la Raspberry Pi 5

| | |
|---|---|
| Fecha | 14 de diciembre de 2026: preparación. 23 de diciembre: instalación y pruebas sin el perro en la Pi. Con la ESP32 real, pendiente |
| Perro | El mismo de la nota 07. Cambia solo quién está del otro lado del USB de la ESP32 principal: la Pi 5 en lugar de la compu |
| Firmware | `esp32_principal` del 9 de noviembre (`PROTO=3`, `DIAG=1`), sin cambios |
| Agmen | 0.14.0 (perfiles), instalado desde GitHub: todavía no está en PyPI (`PENDIENTES_AGMEN.md` #15) |
| Código | `pc/arca9_serial.py` (`--port auto`), `pc/agmen/robot.toml` (el puente con `--port auto`) |
| Pi | Raspberry Pi 5 Model B Rev 1.0, 4 GB, **Ubuntu 24.04.5** (aarch64), Python 3.12.3. Usuario `flkochu`, equipo `flkochu-desktop` |
| Pruebas | `pruebas/puente_agmen/prueba_puente.py` **en la Pi**: TODO BIEN, 0 fallas (las 4 partes, ~20 s) |
| Resultado | **Sin el perro, la Pi corre todo igual que la compu**: el robot simulado a 50.0 Hz, llega a "parado" a 0.4° y sin saltos al cambiar de mando; el firmware de verdad en el arnés, a ~50 Hz sin errores ni `S` perdidos. Agmen compila en la Pi en 70 s. Falta la ESP32 real |

## Por qué

Hasta ahora la compu manejaba al perro por USB. Para que el perro sea independiente (y después
cargue la marcha y la política de aprendizaje por refuerzo), el control se pasa a una Raspberry Pi 5,
que puede ir montada en el perro. La compu queda solo para ver y mandar desde el panel, por WiFi.

## Cómo queda

```
 Raspberry Pi 5                                                 tu laptop
 agmen run pc/agmen/robot.toml --red                            navegador: el link "panel en tu red"
   hub · mux "mando" · poses.py · puente.py ──USB── ESP32     ◄── WiFi ──►   (ver y botones Poses)
```

**Todo corre en la Pi.** El ciclo de 50 Hz con la ESP32 y `poses.py`, que mantiene al perro de pie,
no dependen del WiFi. Si el WiFi se cae, el panel deja de mandar (el panel tiene "hombre muerto") y
`poses.py` sigue mandando la última pose: el perro se queda como estaba.

**No se usa `agmen agent` (capítulo 18 de Agmen) para partir el robot entre la laptop y la Pi.** Con
el agente, si la Pi deja de oír a la laptop 10 s, detiene sus nodos. Detener el puente manda `D`
(suelta los servos), y un perro de pie se cae. Para un robot con patas eso no sirve
(`PENDIENTES_AGMEN.md` #16).

## Qué cambió en el código

- **`--port auto`** (`pc/arca9_serial.py`, `buscar_puerto()`): busca la ESP32 entre los puertos USB
  por su chip (CP210x, CH340 o CH9102). Así el mismo `robot.toml` sirve en la compu (COM6) y en la Pi
  (`/dev/ttyUSB0`). El UART de la Pi (`/dev/ttyAMA*`) no es USB y se descarta. Si hay más de una
  ESP32, o ningún USB, no adivina: lo dice con la lista de puertos.
- **Sin permiso al puerto en Linux**: el error dice que hace falta el grupo `dialout`.
- El puente imprime en qué puerto encontró la ESP32.

## Procedimiento en la Pi

1. **Sistema.** Raspberry Pi OS de 64 bits o Ubuntu de 64 bits (la Pi de Arca9 tiene Ubuntu 24.04: ahí
   hubo que instalar el servidor SSH, `sudo apt install -y openssh-server`, y `sudo` pide contraseña). Fuente oficial de 27 W (5.1 V, 5 A):
   con una más chica, la Pi limita los USB a 600 mA. La Pi se alimenta por su USB-C, **nunca** de la
   fuente de 6 V de los servos. La ESP32 principal se alimenta del USB de la Pi, como antes de la
   compu; la tierra común es la misma.
2. **Lo que se instala**, en la Pi (Raspberry Pi OS no deja `pip install` fuera de un entorno virtual):
   ```
   sudo apt install -y git cmake g++ python3-dev python3-venv
   sudo usermod -aG dialout $USER          # permiso al puerto USB; cierra sesión y vuelve a entrar
   git clone https://github.com/flkochu/Arca9 && cd Arca9
   python3 -m venv ~/arca9-venv && source ~/arca9-venv/bin/activate
   pip install "agmen @ git+https://github.com/flkochu/Agmen@5b91a00469791bb031f1828ebdb4966718b0c27b"
   pip install -r pc/requirements.txt
   ```
   Agmen se compila en la Pi (unos minutos). Es el mismo Agmen 0.14.0 con el que pasaron las pruebas
   del 14 de diciembre. Cuando 0.14 esté en PyPI basta `pip install -U agmen`.
3. **Las pruebas sin el perro**, en la Pi:
   ```
   python pruebas/puente_agmen/prueba_puente.py
   ```
   La parte 4 (el firmware de verdad en el arnés) también corre en la Pi: tiene g++.
4. **Revisar que la Pi ve la ESP32**, con la ESP32 conectada y el perro sin fuente de servos:
   ```
   python -c "import sys; sys.path.insert(0, 'pc'); from arca9_serial import buscar_puerto; print(buscar_puerto())"
   python pc/ver_servos.py --port auto      # los 12 ángulos en vivo, servos sueltos
   ```
5. **El robot, en simulación y luego con el perro.** Corre `agmen run` dentro de `tmux` (o `screen`):
   si se cierra el SSH, `agmen run` se cierra, el puente manda `D` y el perro se cae.
   ```
   tmux new -s arca9
   agmen run pc/agmen/robot.toml --sim --red --no-browser     # primero sin el perro
   agmen run pc/agmen/robot.toml --red --no-browser           # con el perro, en el soporte
   ```
   Abre en la laptop el link `panel en tu red (…)` que imprime la terminal (lleva la clave y cambia
   cada vez que arranca). La laptop y la Pi tienen que estar en la misma red WiFi.

## Qué medir en la primera corrida

| Qué | Cómo | Con la compu (notas 06 a 08) |
|---|---|---|
| Frecuencia de `/arca9/articulaciones` | `agmen topic hz /arca9/articulaciones` en la Pi | 50 Hz |
| Tiempo de `S` de ida y vuelta | las líneas `compu:` y `ESP32:` que el puente imprime cada 10 s | ~11 ms con la ESP32 falsa; peor 13–20 ms |
| `S` perdidos y errores | `estado.errores` y `S perdidos` en el informe | 0 |
| CPU de la Pi | `top` (o la tarjeta CPU del panel) | — |
| El panel por WiFi | botones Poses desde la laptop; y apagar el WiFi de la laptop con el perro de pie | el perro se queda de pie |

## Resultados del 23 de diciembre (sin el perro)

La instalación se hizo desde la compu de Windows por SSH (con llave), siguiendo el paso 2 de arriba.
Lo único que pidió `sudo` (paquetes de `apt` y el grupo `dialout`) se corrió en la terminal de la Pi.

| Qué | Resultado |
|---|---|
| Agmen | 0.14.0 del commit fijo; compila en 70 s y `agmen._core` (el núcleo de C++) carga |
| `prueba_puente.py`, partes 1 y 2 (lógica, patas y poses) | Todo OK |
| Parte 3, `agmen run pc/agmen/robot.toml --sim` | `/arca9/articulaciones` a 50.0 Hz; llega a "parado" a 0.4°; sin saltos al tomar y soltar el mando |
| Parte 4, el firmware de verdad en el arnés | ~50 Hz, sin errores ni `S` perdidos |
| Prueba completa | **TODO BIEN (0 fallas)**, ~20 s |

En la Pi quedan `~/Arca9` (el repositorio), `~/arca9-venv` (Python con Agmen) y
`~/arca9-instalacion` (los registros; la salida completa en `prueba_puente.log`).

Para Agmen: es la primera vez que corre en una Raspberry Pi de verdad (su capítulo 18 dice que no se
había probado), aunque solo en una computadora, sin `agmen agent`. No apareció ninguna falla nueva.

## La ESP32 real en la Pi (24 de diciembre, sin mover servos)

La Pi ve la ESP32 principal como `/dev/ttyUSB0` (chip CP2102) y `--port auto` la encuentra sola;
`brltty` (que en Ubuntu se adueña de los CH340) no estorba. Solo se le preguntó `?`:

```
OK1-RETRO listo PCA=ok FB=12 AUX=ok DESC=0 PROTO=3 RESET=encendido SEG=78 DIAG=1 NS=0 SMAX=0 LINMAX=1999076 VUELTAMAX=9282 I2CERR=0 I2CCOD=0 I2CMAX=0
```

- **Abrir el puerto no la reinició** (`SEG=78`: llevaba prendida desde que se conectó). En Windows sí
  se reiniciaba, y el código contaba con eso para que arrancara con los servos sueltos. En Linux,
  pyserial pone DTR y RTS a la vez y el circuito de auto-reset de la DevKit no reacciona. Desde ahora
  `arca9_serial.ESP32()` la reinicia a propósito con DTR/RTS (`reiniciar_por_usb`), igual que el
  botón EN. `eficiencia_servos.py` y `angulo_real.py` tienen su propia copia vieja y no lo hacen.
- Linux anotó una vez `cp210x ttyUSB0: failed set request 0x12 status: -110` (una orden al chip USB
  que no terminó a tiempo). Si se repite: otro cable, o la ESP32 directo a la Pi y no en un hub.
- `LINMAX` de 2 s: probablemente la primera línea, a medias, al abrir el puerto sin reinicio. Por revisar.

## Pendientes

- Conectar la ESP32 principal a la Pi: primero solo `--port auto` y `ver_servos.py --revisar`, sin
  fuente de servos; luego `agmen run ... --sim --red` desde la laptop, y al final con el perro en el soporte.
- Después: arrancar `agmen run` solo al prender la Pi (un servicio de systemd), una vez que la
  primera corrida salga bien.
