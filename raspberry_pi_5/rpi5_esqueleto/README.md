# Software de la Raspberry Pi 5 (IEE2913, Grupo 9) — lazo externo de seguimiento

Programa único que corre en la RPi. Hace lo siguiente:
- detecta el láser rojo;
- ubica el objetivo en el mundo con la pose real de la plataforma (AS5600, por telemetría);
- predice dónde estará el objetivo cuando el ESP32 aplique la consigna;
- le manda θ_ref (y ω_ff, opcional) al firmware `esp_32/esp32_pan_tilt`, que cierra el lazo de posición con el PI de `pid_t_2.pdf`.

El mismo código corre en el PC con una cámara simulada y un ESP32 simulado, en **lazo cerrado**.

## Estructura y trazabilidad a los diagramas de bajo nivel

| Archivo | Bloque | Qué hace |
|---|---|---|
| `pt/parametros.py` | PI-7 y todos | Todos los números con unidades. Ya actualizado a las decisiones del 25 % (80 fps, exposición 2 ms, RLS orden 3 con λ = 0,80) |
| `pt/camara.py` | PI-1 | `FuenteCamara`: planos Y y V, balance de blancos fijo. `FuenteSintetica`: láser rojo, lámpara blanca opcional y escena que responde a la pose simulada |
| `pt/deteccion.py` | PI-2 a PI-6 | `DetectorForma` (avión y objeto circular por FORMA, plano Y), `DetectorLaserRojo` (plano V con confirmación en Y, traído de `laser_op.py`), `DetectorLuz`, `DetectorLaser` (brillo, el original) y `DetectorAvionRojo` (avión por color, `avion_rojo`) |
| `pt/formas.py` | PI-3 / PI-6 | Descriptores de Fourier del contorno, normalización afín y banco de plantillas (incorporadas y aprendidas en `formas.json`) |
| `pt/geometria.py` | CS-1 | Píxel → ángulo, y **dirección del objetivo en el mundo** con la pose actual (composición exacta de rotaciones) |
| `pt/prediccion.py` | EP-1 a EP-5 | Gating conjunto de pan y tilt, reinicio informado (sin pasar por PÉRDIDA), RLS del equipo (`pt/rls_predictor.py`, sin cambios), predicción y velocidad al instante de aplicación |
| `pt/control.py` | CS-2 | `ReferenciaVisual`: θ_ref y ω_ff a partir de la estimación; retención fuera de SEGUIMIENTO |
| `pt/enlace.py` | CS-3 | `EnlaceTrama` (ESP32 real, telemetría en un hilo), `EnlaceSimulado` (planta de pid_t_2 y el mismo PI) y `EnlaceNulo` |
| `pt/modelo_eje.py` | Modelo | Planta de pid_t_2, réplica exacta del PI del firmware, polos, Routh, métricas y ajuste de ζ |
| `pt/supervisor.py` | SE-2 / SE-3 | BÚSQUEDA ⇄ SEGUIMIENTO ⇄ PÉRDIDA ⇄ **BARRIDO**; MODO_SEGURO por enlace caído o falla del ESP32; HOMING por AS5600 |
| `pt/barrido.py` | CS-5 / SE-2 | Patrón de búsqueda del estado BARRIDO: recorre el campo y vuelve a (0°, 0°) |
| `pt/registro.py` | MR-2 / CTL-7 | CSV por cuadro: pose, objetivo, consigna, telemetría y error de centrado. **Apagado salvo que se pida** (ver más abajo) |
| `pt/monitor_red.py` | MON-1 / MON-2 | Servidor web del tablero en un hilo aparte: flujo en vivo, exportación CSV y `POST /ajustes` (ajustes en vivo) |
| `pt/recorte.py` | PI-2 | Recorte de la zona de trabajo (cuadrilátero elegido en el tablero): lo de afuera no lo ve el detector. Opcional y apagado por defecto (sección 6) |
| `pt/ajustes.py` | MON-1 | Parámetros que el tablero puede cambiar en caliente: validación de tipo y rango, cola hacia el lazo y perfiles por objetivo |
| `pt/monitor_web/index.html` | MON-1 | Tablero: imagen, detección, objeto, error, ángulos, referencia, ω_cmd, límites, fallas y modo |
| `main.py` | — | Une todo. `Ventana` (HDMI) y `MonitorRed` (red local) |
| `herramientas/respuesta_escalon.py` | CTL-7 | Escalón real contra el modelo de pid_t_2; estima ζ (es decir, b) |
| `herramientas/analizar_registro.py` | CTL-7 | Presupuesto medido de una corrida (latencias, detección, error de centrado, atraso) y comparación por tramos |
| `herramientas/comparar_ganancias_ff.py` | CTL-7 | Tabla y figuras: con y sin feedforward para cada grupo de ganancias del PI, simulado y medido |
| `herramientas/fijar_ganancias.py` | CTL-7 | Fija en el ESP32 las ganancias de un grupo (comando `k` de la consola), con `main.py` detenido |
| `herramientas/aprender_forma.py` | DET-2 | Aprende una vista del objetivo real (cámara o fotos) y la guarda en `formas.json` |
| `herramientas/grabar_cuadros.py` | DET-2 | Graba cuadros (plano Y, PNG sin pérdida) con la cámara, sin la torreta, para probar el detector después en el PC |
| `herramientas/reproducir_forma.py` | DET-6 | Corre el detector por forma sobre cuadros grabados: tabla por etiqueta, CSV, imágenes anotadas, `--set` y `--barrer` de parámetros |
| `pruebas_unitarias/` | — | 49 pruebas sin hardware (43 del esqueleto y 6 del recorte) |

Los comentarios usan colores: `#!` rojo (seguridad y riesgos), `#*` verde (lo importante), `#?` azul (supuestos por verificar), `#todo` naranjo (pendientes).

## Cómo se reparte el lazo

```
RPi (80 fps)                                                 ESP32 (1 kHz, pid_t_2)
cámara -> (u,w) -> objetivo en el mundo = f(u, w, θ_med(t_exp)) ─┐
                    -> RLS -> θ_ref = objetivo(t_aplicación) ─────┼──► e = θ_ref − θ_med -> PI -> ω_cmd -> STEP
                    -> ω_ff = velocidad del objetivo (opcional) ──┘                  ▲
                                         telemetría θ_med (200 Hz) ◄─────────────────┘
```

Se usa θ_med en el **instante de exposición** porque entre la foto y la llegada de la consigna (unos 18 ms) la plataforma ya se movió. Si se sumara Δθ a la posición del momento, ese movimiento se contaría dos veces.

## 1. En el PC

```bash
pip install numpy pyserial matplotlib
python pruebas_unitarias/test_esqueleto.py                 # 43 pruebas
python pruebas_unitarias/test_recorte.py                   # 6 pruebas del recorte
python main.py                                             # visión sola, cámara fija
python main.py --enlace simulado --lampara                 # lazo cerrado simulado, PI puro
python main.py --enlace simulado --lampara --feedforward   # ídem con ω_ff
python herramientas/respuesta_escalon.py --solo-modelo --eje pan --kp 5 --ki 6.25 --escalon 10
```

## 2. En la Raspberry Pi

**Enlace con el ESP32 por el UART del header** (cableado del 22-10): RX0 del ESP32 al pin 8 (GPIO14, TXD), TX0 al pin 10 (GPIO15, RXD) y GND común. El puerto es `/dev/ttyAMA0`, que ya es el valor por defecto de `--puerto`. Hay que habilitarlo una sola vez:

```bash
echo "dtparam=uart0=on" | sudo tee -a /boot/firmware/config.txt
sudo reboot
ls -l /dev/ttyAMA0          # debe existir
```

No usar `/dev/serial0`: en la RPi 5 apunta al conector de depuración (`ttyAMA10`), no a los pines 8 y 10.

**Detectores:**
- `--detector rojo` es el láser rojo, por color.
- `--detector luz` es el flash del celular. Viene de `mi_proyecto_camara/luz_2.py`. Ninguna otra luz blanca intensa puede quedar en el cuadro.
- `--detector brillo` es el original.
- `--detector avion` es el avión **por forma** (silueta en el plano Y, sin usar el color); `ovni` es lo mismo para un objeto circular. `avion_rojo` es el avión **por color** (plano V), retirado el 18-11 y restituido el 19-11 como opción aparte. Ver la sección 5.

Antes de medir: `vcgencmd get_throttled` debe dar `0x0`. Dependencias: `sudo apt install -y python3-serial python3-opencv python3-matplotlib`.

```bash
python3 pruebas_unitarias/test_esqueleto.py
python3 main.py --fuente camara --duracion 20 --ventana            # 1. láser real, sin motores: revisar detección
python3 main.py --fuente camara --enlace trama --duracion 20   # 2. con ESP32, motores deshabilitados
python3 herramientas/respuesta_escalon.py --puerto /dev/ttyAMA0 --eje pan --escalon 3 --habilitar   # 3. modelo
python3 main.py --fuente camara --enlace trama --duracion 30 --habilitar      # 4. LAZO CERRADO
```

- En el paso 1, si el láser no se detecta, revisar `pico` y `motivo` en el CSV. Si el pico de V queda bajo 170, subir `ganancias_color[0]` (rojo) o bajar `exposicion_us`.
- El paso 2 sirve para comprobar que la telemetría llega y que `pan_med`/`tilt_med` se mueven al girar los ejes a mano. **Sin `--habilitar` los motores parten cortados:** la RPi manda "deshabilitar" en vez de consignas, aunque el ESP32 haya quedado energizado de una corrida anterior. Desde el 19-11 se pueden habilitar después desde el tablero (sección 4b).
- La pose se lee en el instante de la **fila** donde está el objetivo (persiana rodante del IMX219; `t_lectura_ms` en `parametros.py` es una estimación por medir).
- El procedimiento de signos y cero del ESP32 está en `esp_32/esp32_pan_tilt/README.md`, y se hace **antes** del paso 3.

## 3. Monitoreo por la red, sin monitor HDMI (MON-1 / MON-2)

`--monitor` levanta un tablero web en la propia RPi, en hilos aparte del lazo. Se abre desde el navegador del PC o del celular, conectados a la misma red que la RPi.

```bash
# [RPi]
python3 main.py --fuente camara --enlace trama --duracion 0 --monitor
# [PC] navegador:  http://g9-cap.local:8000   (o http://<IP de la RPi>:8000)
```

- **Muestra (MON-1):**
  - estado de detección;
  - posición del objeto en la imagen y en el mundo;
  - error de centrado en pan y tilt;
  - θ_med por eje y referencia de centrado (centro de la imagen y θ_ref);
  - ω_cmd por actuador;
  - límites y finales de carrera;
  - las 8 fallas del ESP32, el enlace y el modo seguro;
  - modo de operación (supervisor y ESP32);
  - la imagen con el objeto y la consigna superpuestos.
- **Dinámica (MON-2):** cada refresco (20 por segundo) trae **todos** los cuadros nuevos, así que los gráficos tienen los 80 Hz completos. Tienen cursor sincronizado, ventana de 5 a 60 s y pausa.
- **Video (03-12-2026):** la imagen va por un flujo MJPEG (`/video.mjpg`), a **20 cuadros/s** por defecto. Antes se pedía un cuadro a la vez con `fetch` a 5 Hz, y **cada cuadro abría su propia conexión TCP** (el servidor respondía en HTTP/1.0 y cerraba): por eso el seguimiento se veía cortado. Ahora es una sola conexión y el servidor empuja cada cuadro apenas el lazo lo publica; el resto del tablero viaja por la misma conexión reutilizada (HTTP/1.1).
  - `--monitor-imagen-hz` (20 por defecto, 0 = sin imagen) y `--monitor-imagen-calidad` (55; menos = menos red). A 640×480 y calidad 55, 20 cuadros/s son unos **4 Mbit/s**: si el hotspot no da abasto, bajar primero la calidad y después los cuadros por segundo.
  - Si el navegador no muestra MJPEG, el tablero vuelve solo al modo anterior a los 3 s y lo avisa por la consola del navegador.
  - Con la pestaña oculta el flujo se corta, para no gastar los datos del celular.
- **Exportar (MON-2):**
  - `/historial.csv`: últimos 120 s, una fila por cuadro;
  - `/telemetria.csv`: θ_med, θ_ref y ω_cmd del ESP32 a 200 Hz;
  - `/registro.csv`: el CSV completo de la corrida.
- **Ajustes en vivo (desde el 17-11-2026):** el tablero ya no es de sólo lectura. Ver la sección 4.
- Al terminar la corrida, el tablero queda abierto para exportar; se cierra con `Ctrl+C`.
- **Sin dependencias nuevas:** usa la biblioteca estándar, y OpenCV para la imagen. Opciones en `python3 main.py --help`, grupo *monitoreo por red*.
- **Prueba en el PC:** `python main.py --enlace simulado --lampara --monitor --duracion 30`, y abrir `http://localhost:8000`.

## 4. Ajustes en vivo: un solo `main.py` para todos los objetivos

La tarjeta **Ajustes en vivo** del tablero cambia parámetros con el lazo corriendo. Ya no hay que volver a ejecutar `main.py` para pasar del láser a la luz o al avión.

```bash
# [RPi] una sola ejecución para toda la demostración
python3 main.py --fuente camara --enlace trama --habilitar --duracion 0 --monitor
# [PC o celular] http://g9-cap.local:8000  ->  tarjeta "Ajustes en vivo"
```

| Grupo | Qué se puede cambiar | Efecto en el lazo |
|---|---|---|
| Cámara | exposición, ganancia analógica, ganancias de color (rojo, azul) | `set_controls` de Picamera2; la cámara lo toma unos cuadros después. El tablero muestra lo que la cámara informa |
| Objetivo | **Modo prueba**, y detector: `rojo`, `luz`, `avion`, `ovni`, `avion_rojo`, `brillo` | detector y estimador parten de cero y el supervisor vuelve a BÚSQUEDA; la plataforma **retiene** hasta adquirir el objetivo nuevo |
| Detector | umbrales del detector activo (en `avion` y `ovni`: polaridad, contraste, parecido exigido, ancho máximo, área mínima, alargamiento, borde, quitar lo delgado, rechazo de saltos) | inmediato, sin interrumpir el seguimiento |
| Recorte de imagen | zona de trabajo (cuadrilátero) para todos los detectores | inmediato; apagado por defecto (sección 6) |
| Predicción | λ (0,60 a 0,99), piso del gating, orden del RLS, feedforward ω_ff | λ, gating y ω_ff sin interrupción; cambiar el orden reinicia el estimador |

- **Perfiles por objetivo** (`laser`, `luz`, `avion`): un clic aplica detector, cámara, umbrales y λ juntos.
  - Los valores iniciales están en `PERFILES` de `pt/parametros.py`. Son valores de partida, no medidos en la plataforma.
  - **Guardar perfil** escribe los valores vigentes en `perfiles.json` (junto a `main.py`), que tiene prioridad en las corridas siguientes. Conviene subirlo al repositorio una vez ajustado.
  - **El perfil se aplica solo** en dos casos, para no repetir los ajustes a mano: al elegir otro detector en el tablero, y al partir `main.py` con `--fuente camara --detector <objetivo>`. Se usa el perfil que se llama igual que el detector; si no existe, el primero cuyo campo `detector` es ése (`laser` para `rojo`). Lo escrito en la línea de comandos (`--exposicion`, `--ganancia`) manda sobre el perfil.
  - Con `--sin-perfil` no se aplica en ninguno de los dos casos (los botones de perfil siguen disponibles). Con la fuente sintética no se aplica al partir, para que las simulaciones no dependan de `perfiles.json`.
  - El perfil `avion` es completo (cámara, umbrales de forma, λ y piso del gating): el origen de cada valor está comentado en `pt/parametros.py`. La cámara (8000 µs, ganancia 4,0) y el contraste mínimo (12) son valores de partida: ajustarlos con el avión real frente a la cámara y usar **Guardar perfil**.
- **Cómo viaja un cambio:** el navegador hace `POST /ajustes`; el servidor valida clave, tipo y rango (`pt/ajustes.py`) y lo encola; el lazo lo aplica al comienzo del cuadro siguiente y lo confirma. El tablero muestra siempre el valor vigente.
- **Registro:** el CSV tiene las columnas `detector`, `exp_us`, `ganancia`, `lam` y `ff` (feedforward activo), así que una corrida con varios objetivos se puede separar después.
- **Análisis:** `herramientas/analizar_registro.py` parte cada CSV en tramos con el mismo detector y feedforward, analiza cada uno y entrega una tabla comparativa.

**Comparar con y sin feedforward, eligiendo el objetivo desde el tablero:**

```bash
# 1. sin feedforward: ejecutar, elegir el perfil (p. ej. "avion") en el tablero, mover el objetivo, Ctrl+C
python3 main.py --fuente camara --enlace trama --habilitar --monitor --duracion 0 --registro registros/sin_ff
# 2. con feedforward: igual, repitiendo el mismo movimiento
python3 main.py --fuente camara --enlace trama --habilitar --monitor --duracion 0 --feedforward --registro registros/con_ff
# 3. comparación: sólo los tramos con el detector elegido
python3 herramientas/analizar_registro.py --detector avion registros/sin_ff/*.csv registros/con_ff/*.csv
```

También sirve una sola corrida, marcando la casilla de feedforward a mitad de camino: el paso 3 es el mismo, con ese único CSV.

**Comparar grupos de ganancias, con y sin feedforward** (`herramientas/comparar_ganancias_ff.py`). Grupo A: arranque de `config.h` (pan 3 / 2,25; tilt 10 / 25). Grupo B: `pid_t_2.pdf` §8 (pan 5 / 6,25; tilt 20 / 100).

```bash
# Simulación (PC, ~1,5 min): cuatro corridas de main.py --enlace simulado --ganancias-sim ...
python3 herramientas/comparar_ganancias_ff.py
# Después del laboratorio: agrega las filas "medido" (una carpeta de registros por grupo)
python3 herramientas/comparar_ganancias_ff.py --reusar --detector avion --lab-a registros/lab_A/*.csv --lab-b registros/lab_B/*.csv
```

Deja en `docs/figuras/` la tabla (`comp_ganancias_ff.csv` y `.md`) y las figuras (`comp_ganancias_ff_barras`, `comp_ganancias_ff_traza_sim` y `_traza_lab`, en PNG y PDF). En el ESP32 real las ganancias se cambian con `python3 herramientas/fijar_ganancias.py B` (manda `k pan 5 6.25` y `k tilt 20 100` por el UART del enlace, con `main.py` detenido; no quedan guardadas tras un reinicio). `--ganancias-sim` sólo afecta al lazo simulado.
- **Detección por forma (revisión del 18-11):** el detector `avion` ya no usa el color: reconoce la silueta en el plano Y (contraste local y descriptores de Fourier del contorno). `ovni` busca una figura circular con el mismo método. Requieren OpenCV. Las vistas del avión se aprenden del avión real y quedan en `formas.json` (hoy: `avion_arriba` y `avion_lado`); para rehacer una: `python3 herramientas/aprender_forma.py --nombre avion_arriba --camara --exposicion 8000 --ganancia 4`. El avión no se simula: se prueba con cuadros reales (`grabar_cuadros.py` y `reproducir_forma.py`). Método, resultados y condiciones de operación: `docs/deteccion_por_forma.md`. Flujo de trabajo completo: sección 5.
- **Predictor (revisión del 17-11):** el tablero tiene tres controles más en el grupo Predicción: "Reinicio sin pasar por PÉRDIDA", "Gating conjunto (pan y tilt)" y "Oclusión: tope de la aceleración" (apagado, valor 0). Apagar los dos primeros deja el predictor como antes. El CSV agrega `gating_d` (innovación en veces el umbral; mayor que 1 es rechazo), `sigma_pan` y `sigma_tilt`, y `est_u` / `est_w` pueden valer `reinicio`. `analizar_registro.py` los resume en su punto 5, para ajustar el piso del gating con datos. Detalle y mediciones: `docs/prediccion_rls.pdf`, sección 6.1.
- **Riesgo asumido:** cualquier equipo conectado a la misma red puede cambiar estos valores, y con `--habilitar` un cambio de objetivo o de umbral termina moviendo la plataforma.
  - Desde el 19-11-2026 el tablero también manda al ESP32 (sección 4b): habilitar y cortar motores, ganancias, cero y referencia de prueba. `--sin-mando` lo quita.
  - `--monitor-solo-lectura` deja el tablero como antes.
  - Si el objetivo nuevo no está en cuadro, la plataforma se queda quieta: el patrón de búsqueda sigue pendiente.
- **Prueba en el PC:** `python main.py --enlace simulado --lampara --monitor --duracion 60`. Con fuente sintética no aparece el grupo Cámara.

## 4b. Un solo `main.py`: mando de la plataforma y experimentos desde el tablero (19-11)

**Para qué:** ejecutar `main.py` una vez y probar todo desde el navegador, sin entrar a la consola del ESP32 ni volver a ejecutar.

```bash
python3 main.py        # en la RPi: cámara + ESP32 + tablero (http://g9-cap.local:8000), sin fin, motores cortados
```

- **Valores por defecto.** En una máquina con `picamera2` (la RPi), `main.py` a secas usa la cámara, el ESP32 (`--enlace trama`), el tablero y no termina solo. En el PC sigue siendo la fuente sintética sin actuadores. Todo lo escrito a mano manda: `--enlace nulo`, `--sin-monitor`, `--duracion 20`, `--detector avion`, `--habilitar`.
- **Si no hay puerto serie**, sigue sólo con cámara y detección y lo avisa. Si el ESP32 está apagado, parte igual y se conecta cuando aparece.

**Tarjeta «Plataforma (ESP32)» del tablero:**

| Control | Qué hace | Cómo viaja |
|---|---|---|
| Cortar motores / Habilitar motores | deshabilita o energiza los drivers; habilitar además rearma | comando binario, inmediato |
| Rearmar | sale de MODO_SEGURO y repite el arranque | comando binario |
| Retener aquí | mantiene la posición actual como referencia manual | consigna |
| Referencia de prueba (pan, tilt) + Ir | la plataforma va a ese ángulo y deja de seguir al objetivo; «Volver al seguimiento» lo retoma | consigna, recortada a los límites |
| Ganancias del PI + Aplicar | `k <eje> <Kp> <Ki>` del firmware; no quedan guardadas en el ESP32 | consola (pausa de ~2 s) |
| Estado de sensores | `p`: ángulos, lectura cruda, imán, errores I2C, signos, ganancias | consola |
| Prueba de signos pan / tilt | `t <eje>`; requiere motores habilitados | consola (pausa de ~4 s) |
| Fijar cero aquí | corta los motores y ejecuta `z`; queda guardado en el ESP32 | consola |
| Grabar experimento | guarda las filas en `registros/exp_<etiqueta>_<fecha>.csv` hasta «Detener»; se baja desde el mismo tablero | — |

- **Aviso arriba del tablero (03-12-2026).** Lo que hay que hacer ahora aparece en una barra sobre las tarjetas, con el botón al lado, para no buscarlo en esta tarjeta:
  - **MODO_SEGURO o ESP32 en FALLA** (barra roja, con la causa): «Rearmar y habilitar motores» —un clic: rearma el ESP32 y el supervisor y energiza— o «Rearmar sin motores». La causa es el texto que anunció el firmware, no el nombre del bit: con un tope pisado dice `FINAL DE CARRERA pan, tope POSITIVO (theta +59.80 deg)`, que distingue el tope físico del límite por software. El mismo texto queda en la bitácora.
  - **Motores cortados** (barra amarilla): «Habilitar motores» y «Fijar cero aquí».
  - **Motores habilitados**: queda a la vista «Cortar motores», que no pasa por la ventana de consola.
  - **Recalibrar el cero:** cortar motores → centrar la plataforma a mano → «Fijar cero aquí» (pide confirmación, manda `z` y queda guardado en el ESP32) → «Habilitar motores». Los tres botones están en la misma barra, en ese orden.
- **Ventana de consola.** El firmware ignora su consola de texto mientras el enlace binario está activo (1 s desde la última trama). Para esos comandos la RPi calla 1,15 s, escribe la línea, espera la respuesta y retoma; el ESP32 queda reteniendo mientras tanto. La respuesta aparece en «Mensajes del ESP32». El firmware no se modificó.
- **MODO_SEGURO sin reiniciar.** Con los motores cortados se sale solo cuando el enlace lleva 1 s sano (por ejemplo, al encender o reiniciar el ESP32). Con los motores habilitados hace falta «Rearmar» (o «Habilitar motores»); si la causa sigue presente, vuelve a MODO_SEGURO y la bitácora dice por qué.
- **Registro.** El CSV trae además `kp_pan`, `ki_pan`, `kp_tilt`, `ki_tilt`, `manual` y `experimento`.
- **Comparar ganancias y feedforward con lo simulado.** Por cada caso: ganancias, casilla «Feedforward», etiqueta, «Grabar», mover el objetivo unos 40 s, «Detener». Luego, en el PC:
  ```bash
  python3 herramientas/comparar_ganancias_ff.py --reusar --lab registros/exp_*.csv
  ```
  El grupo (A o B) se reconoce por las ganancias del CSV y el caso por la columna `ff`. Salen la tabla y las figuras con las filas «simulado» y «medido».
- **Riesgo asumido (decisión del equipo):** cualquier equipo conectado al hotspot puede habilitar y mover la plataforma. `--sin-mando` quita estas órdenes y `--monitor-solo-lectura` toda escritura.

## 5. Detección del avión por forma: flujo de trabajo (revisión del 18-11)

**Por qué:** las pruebas serán a contraluz, así que el color y el brillo no sirven. `avion` reconoce la silueta: contraste local en el plano Y, contorno, descriptor de Fourier y comparación con las plantillas de `formas.json`. Método y resultados: `docs/deteccion_por_forma.md`.

**Plantillas.** No hay siluetas de avión incorporadas: cada vista se aprende con el avión del equipo. Hoy `formas.json` tiene `avion_arriba` y `avion_lado`, aprendidas de fotos de celular (18-11). Para aprender o rehacer una vista:

```bash
python3 herramientas/aprender_forma.py --nombre avion_arriba --camara --exposicion 8000 --ganancia 4
python3 herramientas/aprender_forma.py --nombre avion_lejos  --imagen registros/capturas/avion_lado_2m/*.png   # o desde cuadros grabados
python3 herramientas/aprender_forma.py --listar
```

- **El nombre debe empezar con `avion_`.** Con otro nombre el detector no la usa.
- Sin ninguna vista aprendida, el detector `avion` no detecta y el tablero lo avisa ("sin plantillas de avion"). Una plantilla por cara del avión, y se puede aprender una a cada distancia.
- El avión se debe ver completo, sobre fondo liso y con un soporte delgado (hilo o palo de menos de unos 8 mm a 2 m). Un palo grueso se funde con la silueta.

**Probar sin instalar la torreta.** Basta la cámara de la RPi apuntando a la escena:

```bash
# [RPi, con main.py detenido: la cámara no se comparte]
python3 herramientas/grabar_cuadros.py --etiqueta avion_arriba_2m --distancia 2 --exposicion 8000 --ganancia 4
python3 herramientas/grabar_cuadros.py --etiqueta sin_avion --cuadros 30 --exposicion 8000 --ganancia 4   # "sin_..." = escena sin avión
# [PC] copiar registros/capturas con scp -r y probar cuantas veces haga falta
python3 herramientas/reproducir_forma.py registros/capturas/* --roi "x1,y1,x2,y2,x3,y3,x4,y4"
python3 herramientas/reproducir_forma.py registros/capturas/* --set dist_max=0.25 --set contraste_min=60
python3 herramientas/reproducir_forma.py registros/capturas/* --barrer dist_max=0.15,0.2,0.25,0.3
python3 herramientas/reproducir_forma.py registros/capturas/avion_lado_2m --secuencia   # cuadros seguidos (ventana y salto)
```

- `reproducir_forma.py` entrega por etiqueta el % de cuadros válidos, la distancia mediana, el tiempo y los motivos de rechazo. Una detección válida en una etiqueta `sin_...` cuenta como falso positivo. Los PNG anotados quedan en `registros/reproduccion/`.
- `--roi` toma el texto que muestra el tablero al activar el recorte, y vale también para `aprender_forma.py`.
- Cada carpeta de `registros/capturas/` lleva `meta.json` (exposición, ganancia, distancia, nota) y `contacto.jpg` (miniaturas para revisar a ojo).

**Ajustes del tablero que más pesan** (grupo Detector, con `avion` u `ovni` seleccionado):

| Control | Para qué |
|---|---|
| Contraste mínimo | A contraluz el avión es casi negro: subirlo (60 a 80) deja fuera hojas y sombras tenues |
| Parecido exigido (`dist_max`) | Con plantilla aprendida, 0,15 a 0,25. Más alto deja pasar figuras ajenas (hojas, marcos) |
| Alargamiento máximo | De lejos las alas se pierden y el avión queda largo y angosto: si el motivo es «figuras muy alargadas», subirlo |
| Dónde se toma el borde | Bajarlo (0,30 a 0,35) conserva las alas finas o desenfocadas |
| Quitar lo delgado (palo) | Borra lo más delgado que una fracción de √área. Muy alto se come las alas; 0 no borra nada |
| Rechazar saltos entre cuadros | Desmarcarlo para ajustar sin esa protección; el gating del estimador sigue activo |

**Condiciones de la prueba (ventana de fondo):**
- Exposición baja (1000 a 3000 µs, ganancia 1): ventana clara, avión negro. Con exposición alta la luz se come el borde y el avión se ve más chico.
- A 2 m el avión mide unos 190 a 280 px de área, bajo los 400 px que recomienda `aprender_forma.py`. Es el límite del método y el margen es poco.
- Una vista de canto (más de 6 a 1 de largo contra ancho) se descarta. Mantener el avión de planta, o aprender también el lado.
- Si el avión pasa delante de hojas oscuras, su silueta se junta con ellas y ningún detector por forma las separa. Dejar el avión sobre la parte despejada de la ventana y poner el recorte sobre ella.

## 6. Recorte de la zona de trabajo (revisión del 18-11)

Quita de la vista del **detector** todo lo que está fuera de un cuadrilátero (la pared, los objetos de alrededor, el marco de la ventana). Vale para todos los detectores y parte **apagado**.

- **Uso:** en el tablero, «Dibujar recorte» y 4 clics sobre la imagen (el orden no importa), o la casilla «Recorte activo». «Quitar recorte» lo apaga. La zona excluida se ve oscurecida en la imagen del tablero, que sigue mostrando el cuadro completo. Con el recorte activo, el tablero muestra el texto `--roi "..."` para las herramientas.
- **Qué cambia y qué no:** sólo la imagen que recibe `det.procesar()`. Lo de afuera se rellena con la mediana de lo de adentro, para no crear un borde falso. No se recorta ni se reescala el cuadro, así que `(u, w)`, la geometría (0,115 °/px), la pose, el control y el registro siguen iguales. Cuesta unos 0,2 a 0,3 ms por cuadro.
- **No va en los perfiles:** depende de dónde esté la cámara, no del objetivo.
- **Un cuadrilátero inválido no se activa:** puntos alineados, cóncavo o de menos del 1 % del cuadro (el tablero vuelve a mostrar «apagado»).
- **Cómo volver al comportamiento anterior:**
  - desmarcar «Recorte activo» (el detector recibe el cuadro tal cual, sin copiarlo);
  - arrancar con `--sin-recorte` (no aparecen controles ni código en el lazo);
  - si algo falla dentro del recorte, se apaga solo y el detector sigue con el cuadro completo.
- **Verificado en simulación:** con el recorte apagado, la detección es idéntica al código anterior (480 de 480 cuadros); un recorte que excluye al avión lo pierde y uno que lo incluye lo recupera. Falta probarlo con la cámara real.
- **Por qué no es un zoom real:** cambiar el recorte o la escala del cuadro rompería la calibración y todo lo que depende de ella.
- **Con ventana de fondo:** elegir un solo vidrio, sin travesaños ni cortinas, con margen suficiente para que el avión no cruce el límite (en el borde su silueta queda cortada).

## 6a. Modo prueba: la visión no manda (04-12-2026)

Casilla **«Modo prueba (la visión no manda)»**, en el grupo *Objetivo* del tablero.

Con el modo prueba activo, la plataforma **sólo obedece lo que se le da a mano**: «Referencia de prueba + Ir» y «Retener aquí». El detector, el predictor, el registro y los gráficos siguen corriendo y se ven igual —el supervisor sigue pasando por SEGUIMIENTO y PÉRDIDA, así que se puede mirar la detección— pero ninguna detección mueve los motores. Tampoco se barre.

**Para qué:** probar topes, recorrido y ganancias sin que una detección falsa mande la plataforma contra un límite y la deje en MODO_SEGURO. Era el camino real: la falsa detección manda θ_ref al borde del campo, el eje corre al tope y el ESP32 corta.

**Verificado en simulación:** 2800 cuadros con 239 detecciones válidas, el supervisor recorrió BÚSQUEDA → SEGUIMIENTO → PÉRDIDA → BÚSQUEDA, y `pan_ref` se mantuvo en 0,0000° en toda la corrida.

## 6b. Qué queda guardado y qué no (04-12-2026)

**Por defecto, una corrida no guarda ningún CSV.** Antes cada ejecución de `main.py` dejaba un registro de la corrida completa en `registros/`, aunque fuera una prueba de dos minutos. Ahora los datos se piden:

| Cómo | Qué guarda | Dónde |
|---|---|---|
| `python3 main.py` | nada | — |
| «Grabar experimento» en el tablero | sólo desde que se aprieta hasta «Detener» | `registros/exp_<etiqueta>_<fecha>.csv` |
| `main.py --registro` | la corrida entera | `registros/<fuente>_<enlace>_<fecha>.csv` |
| `main.py --registro otra/carpeta` | la corrida entera | `otra/carpeta/...` |
| Tablero → «Historial» | los últimos 120 s que hay en memoria | descarga `/historial.csv` |

- La forma normal de medir es **grabar el tramo** desde el tablero: una etiqueta por caso, y cada CSV queda descargable ahí mismo. Es lo que esperan `herramientas/analizar_registro.py` y `comparar_ganancias_ff.py --lab registros/exp_*.csv`.
- Sin `--registro`, el enlace «Registro completo de la corrida» del tablero aparece apagado y `/registro.csv` devuelve 404. La exportación de `/historial.csv` y `/telemetria.csv` sigue disponible, porque esas salen de memoria.
- Al terminar, `main.py` dice si guardó algo y dónde.

## 6c. Prueba con objetivo virtual: escalón, seno, rampas y círculo (09-12-2026)

Grupo **«Prueba con objetivo virtual»** en la tarjeta *Plataforma (ESP32)* del tablero. Sirve para mostrar la respuesta del controlador y el seguimiento real sin un objetivo físico que haga el recorrido. La trayectoria la genera la RPi (`pt/objetivo_virtual.py`) y la plataforma real la sigue.

| Señal | Qué hace (desde la posición actual) | Para qué |
|---|---|---|
| escalón | salta A y se queda | t. de subida, sobrepaso, establecimiento, error final |
| cuadrada | 0 ↔ A con frecuencia f (saltos de subida y de bajada) | varios escalones en un CSV |
| seno | A·sen(2πft) | error de seguimiento, ganancia y desfase a esa f |
| triangular | rampas a ±4Af °/s | error de seguimiento de una rampa (efecto de ω_ff) |
| círculo | pan = A·sen, tilt = A(1 − cos), parte sin salto | seguimiento en los dos ejes a la vez |

**Modo:**
- **consigna (PI del ESP32):** θ_ref = objetivo, directo al ESP32, y ω_ff = dθ/dt exacta si la casilla «Feedforward» está activa. Mide el lazo interno sin cámara ni predictor.
- **cámara (seguimiento completo):** el objetivo se proyecta en la imagen con la pose real del AS5600 en cada cuadro y **reemplaza a la detección**. Pasa por la geometría, el estimador/predictor, ω_ff, el supervisor y la latencia real del cuadro. Si sale del cuadro, no se ve. Funciona aunque esté activo el «Modo prueba», que conviene dejar puesto para que ninguna detección real se meta.

**Cómo se usa:** habilitar motores, llevar la plataforma al punto de partida («Ir»), elegir señal, eje, modo, A, f y duración, y apretar «Iniciar prueba». La prueba dura 1 s quieta + la duración + 1 s quieta, se **graba sola** en `registros/exp_<etiqueta>_<fecha>.csv` (p. ej. `esc_pan_ref_A10`, `seno_tilt_cam_A5_f0p5`) y al terminar la plataforma **retiene** donde quedó el objetivo. «Detener prueba», «Cortar motores», «Ir», «Retener aquí» o «Volver al seguimiento» la cortan.

**En el CSV:** `obj_v_pan`, `obj_v_tilt` = objetivo virtual en el instante de exposición (misma base de tiempo que `pan_med`, `tilt_med`). Error real = `obj_v_* − *_med`. La consigna enviada está en `pan_ref`/`tilt_ref` y `wff_*`.

**Límites:** se rechaza la prueba si desde la posición actual se saldría de `lim_pan_deg`/`lim_tilt_deg` (con 0,5° de margen) o si la velocidad pico (A·2πf en seno y círculo, 4Af en triangular) pasa ω_max = 180 °/s. Conviene usar una duración con un número entero de períodos.

**Verificado en simulación** (`--fuente sintetica --enlace simulado --tiempo-real`): escalón, cuadrada, seno, triangular y círculo en los dos modos. Corte a mitad de camino retiene donde iba el objetivo. Seno de 8° a 0,5 Hz con ω_ff: error RMS 0,33° (consigna) y 0,62° (cámara). Falta probarlo con la plataforma real.

## 7. Barrido de búsqueda: el estado BARRIDO (03-12-2026)

**Para qué:** si el objetivo sale del cuadro, antes la plataforma se quedaba quieta mirando donde lo vio por última vez y había que buscarlo a mano. Ahora, entre PÉRDIDA y BÚSQUEDA, recorre su campo por si el objetivo salió del cuadro.

```
SEGUIMIENTO ──0,3 s sin detección──► PÉRDIDA ──3 s sin reaparecer──► BARRIDO ──┬─ objetivo ─► SEGUIMIENTO
                                                                               └─ completo ─► (0°, 0°) y BÚSQUEDA
```

**Los dos tiempos no hacen lo mismo**, y conviene no confundirlos al ajustarlos:

| Parámetro | Qué hace la plataforma en esa ventana |
|---|---|
| `t_perdida_s` = 0,3 s | **sigue mandando con la predicción del RLS**: es la que cubre las oclusiones cortas |
| `t_reintento_s` = 3 s | **retiene** la última referencia, quieta, por si el objetivo reaparece donde estaba |

Subir `t_reintento_s` es barato: la plataforma sólo espera más antes de barrer. Subir `t_perdida_s` es otra cosa: la plataforma persigue una predicción cada vez menos confiable. Medido el 17-11 (orden 3, λ = 0,80), a 300 ms de oclusión el error es 0,69° RMS y crece rápido, y EP-4 declara la extrapolación no confiable a los 0,5 s (`t_max_s`). Por eso 0,3 s.

**El recorrido** (`pt/barrido.py`, revisión del 09-12): **pasadas horizontales** de lado a lado **sólo en el medio y arriba** (la parte de abajo no se recorre), alternando el sentido, y al final **vuelta al cero** `(0°, 0°)`. Con los límites de `LazoExterno` menos el margen son dos filas, tilt 0° y +25° (desde `fila_baja_deg` = 0° hacia arriba, separadas a lo más `paso_tilt_deg` = 25°, con un campo vertical de la cámara de ~52°): `(−55°, 0°)` → `(+55°, 0°)` → sube → `(+55°, +25°)` → `(−55°, +25°)` → `(0°, 0°)`. **Cada barrido parte de cero**, por el mismo primer vértice, sin importar dónde quedó la plataforma. Desde el cero son unos 360°: **~14,4 s a 25 °/s**.

**Se interrumpe al ver algo** (09-12): con la primera detección válida la referencia se **congela donde está la plataforma** (no donde iba la referencia, que va adelantada). Con la cámara quieta la detección se estabiliza, el supervisor junta sus 5 cuadros válidos seguidos y pasa a SEGUIMIENTO. Si en `t_confirmar_s` (0,5 s) no vuelve a verse nada válido, se perdió de nuevo y el recorrido **reparte de cero** (primer vértice), sin retomar el tramo pendiente. Si se adquiere y después se pierde, el barrido siguiente también parte de cero. Antes el barrido seguía andando: a 25 °/s la detección sale intermitente, cada cuadro perdido devolvía el contador a cero y el objetivo recién se adquiría al terminar el recorrido, ya quieto en el centro. En una simulación con la detección fallando en el 70 % de los cuadros en movimiento, antes se adquiría en 6 de 20 barridos y ahora en 20 de 20, en ~0,1 s.

- **La referencia es una rampa, no un salto.** Avanza por cada segmento a `vel_deg_s`. Si saltara de vértice en vértice, el eje correría a ω_max (180 °/s) y el objetivo pasaría en dos o tres cuadros, movido.
- **Espera en cada vértice** a que la plataforma llegue (`tol_deg`, con un plazo de `espera_max_s`): el PI va atrasado (con Kp = 3 y 25 °/s, unos 8°), así que sin la espera se cortarían las esquinas.
- **Los vértices quedan `margen_deg` (5°) adentro de los límites.** Medido en simulación, la plataforma se pasa hasta 1,9° del vértice de tilt; el firmware declara falla de límite recién a 5° del límite (`MARGEN_LIMITE_DEG`), así que el margen absorbe el sobrepaso.
- **Sólo barre si puede moverse:** barrido activo, motores habilitados y sin referencia manual del tablero. Si no, PÉRDIDA pasa directo a BÚSQUEDA, como antes. Si cortan los motores a mitad de camino, el barrido se interrumpe y queda en BÚSQUEDA.
- **En BÚSQUEDA no se mueve sola:** el barrido es una pasada, no un ciclo. Para que vuelva a barrer tiene que haber adquirido y perdido el objetivo otra vez.
- **Tope de duración** (`max_s`, 60 s, sin contar las pausas por detección): si un eje no sigue la referencia, el barrido termina igual y vuelve al centro.
- El tablero muestra el tramo en curso: `Supervisor: BARRIDO (3/7)`, y `· confirmando` mientras está detenido por una detección.

**Ajustes en vivo** (grupo *Búsqueda* del tablero): activar/desactivar el barrido, `Velocidad del barrido` (2 a 90 °/s; se aplica de inmediato), `Separación entre pasadas` (5 a 50°; desde el barrido siguiente) y `Margen al límite` (0 a 20°; se toma al empezar el barrido siguiente, para no mover los vértices con la plataforma en vuelo).

**Probado en simulación** (`--enlace simulado`, oclusión larga): SEGUIMIENTO → PÉRDIDA a los 0,31 s sin detección, 3,01 s reteniendo, BARRIDO, recorrido de 17 s con la referencia entre ±55° en pan y ±25° en tilt, y vuelta al centro antes de BÚSQUEDA; con el objetivo reapareciendo a mitad del barrido, lo encuentra y pasa a SEGUIMIENTO. Falta probarlo con la plataforma real.

## 8. Trabajo con el repositorio

- Los cambios de código se suben **desde el PC**. La RPi sólo hace `git pull`: no tiene permiso de escritura en `palacioscb/G9_Capstone` y GitHub no acepta contraseña, sólo token.
- Lo que genera la RPi (perfiles, datos de medición) se trae al PC con `scp` y se sube desde ahí:
  ```bash
  scp g9-cap@g9-cap.local:~/G9_Capstone/raspberry_pi_5/rpi5_esqueleto/perfiles.json raspberry_pi_5/rpi5_esqueleto/
  ```
- `registros/` no va al repositorio (está en `.gitignore`). `perfiles.json` y `formas.json` sí.
- Antes de un `git pull` en la RPi, `git status` debe estar limpio. No mezclar en un mismo commit archivos de prueba (`A`, `consigna:`, `rtt_enlace.csv`).
- Si `git` dice que existe `.git/index.lock` y no hay otro git corriendo, es un archivo a medias: se borra (`del .git\index.lock` en Windows).

## Resultados en simulación (PC)

- **Detector rojo con una lámpara blanca en escena:** 160 de 160 cuadros, error de 0,41 px RMS (unos 0,05°, bajo el micropaso de 0,1125°). El detector por brillo se va a la lámpara en todos los cuadros (error de 254 px).
- **Modelo de pid_t_2:** reproduce los polos del PDF (pan −4,60 ± j141,8, −2,60, −2,41; tilt −58,3 ± j1365, −10,3, −9,75).
- **El PI del firmware compilado en C++ y su réplica en Python** dan la misma salida (|Δω| < 8·10⁻⁴ °/s en 3000 pasos, 1358 de ellos con límites activos).
- **Lazo cerrado simulado**, 10 s a 80 fps, objetivo de hasta 24,7°/s con dos oclusiones, ganancias de arranque y la ley final del firmware:

  | Configuración | Error de centrado RMS, todo SEGUIMIENTO | En régimen (0,6–3,2 s / 6,5–10 s) |
  |---|---|---|
  | PI puro, sin ω_ff | 31,6 px (3,6°) | — |
  | PI con ω_ff (`--feedforward`) | 11,1 px (1,3°) | 3,2 / 1,7 px (≈ 0,2–0,4°) |

  Con ω_ff, el error que queda está casi todo en la adquisición inicial y en la reaparición después de la oclusión de 0,5 s. Sin ω_ff, el PI sólo integra con |e| < 5°, así que se atrasa con un objetivo rápido.
- **Escalones (modelo con la ley final):** el peor sobrepaso es 2,3°, en escalones de 2 a 60°. Sin el tope de frenado y la banda integral llegaba a 42,7°.

## Modos reales del sensor (medido con `rpicam-hello --list-cameras`, 29-09-2026)

| Modo | Zona del sensor | fps máx | FOV H × V | °/px a 640 px |
|---|---|---|---|---|
| 640×480 | recorte 1280×960 | 200,16 | 28,2° × 21,4° | 0,045 |
| **1640×1232** (binning 2×2) | **completa** | **81,07** | **65,6° × 51,7°** | **0,115** |
| 1920×1080 | recorte 1920×1080 | 47,57 | 41,3° × 24,0° | 0,068 |
| 3280×2464 | completa | 21,19 | 65,6° × 51,7° | 0,115 |

`luz_op.py` y `laser_op.py` (en `mi_proyecto_camara`) no fijan el modo. Sus 120 fps y 5,9 ms son del modo recortado de 28°. Este programa fija 1640×1232.

## Pendiente

- Medir ζ (b) con `respuesta_escalon.py` y fijar las ganancias definitivas. El techo de estabilidad de pan depende de b: con ζ = 0,02 es Kp < 5,7.
- Calibrar f_px y las ganancias de color con el láser real. Medir el ruido de centroide y re-sintonizar λ.
- Aprender las vistas del avión real y ajustar el detector por forma a contraluz, con la ventana de fondo (sección 5). Pendiente de medir: distancia máxima útil, hojas y objetos detrás del avión, y el recorte con la cámara real.
- Probar el barrido (sección 7) con la plataforma real y ajustar la velocidad con el objetivo del día.
- Corrección de distorsión.
- La sección 5.1 del informe supone 30 fps; ahora son 80.
