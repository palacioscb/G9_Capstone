"""
monitor_red.py — tablero de monitoreo por la red local (MON-1 / MON-2), en un hilo aparte.

Sirve una página web (pt/monitor_web/index.html) desde la propia RPi. Se ve desde el navegador
de cualquier equipo en la misma red, sin monitor HDMI:  http://g9-cap.local:8000

  /                 tablero
  /config           columnas, unidades, límites y geometría (JSON, una vez)
  /flujo            Server-Sent Events: cada 1/hz s manda TODAS las filas nuevas (una por
                    cuadro, ~80 Hz) y el estado lento. El navegador ve la dinámica completa.
  /estado           último estado lento (JSON; útil con curl)
  /imagen.jpg       último cuadro en escala de grises (sólo si alguien lo pide)
  /ajustes          GET: parámetros ajustables en caliente (esquema, valores y perfiles)
                    POST (JSON): {"valores": {clave: valor}} | {"perfil": nombre} | {"guardar": nombre}
  /mando            POST (JSON): {"accion": nombre, ...argumentos} — órdenes a la plataforma
                    (pt/mando.py): habilitar, deshabilitar, retener, rearmar, estado, cero,
                    prueba_signos, ganancias, aceleracion, referencia, seguimiento, grabar, detener_grabacion
  /exp_<...>.csv    cada experimento grabado desde el tablero (pt/registro.py, Grabacion)
  /historial.csv    últimos `segundos` de filas por cuadro (variables rápidas, MON-2)
  /telemetria.csv   telemetría del ESP32 a 200 Hz (θ_med, θ_ref, ω_cmd, estado, fallas)
  /registro.csv     el CSV completo de la corrida en curso (pt/registro.py)

Sólo depende de la biblioteca estándar. La imagen usa OpenCV (o Pillow) si están instalados.
"""
#! El tablero PUEDE CAMBIAR PARÁMETROS en caliente (decisión del equipo tras la revisión del
#! 17-11-2026): exposición, ganancia, detector/objetivo, umbrales y predictor, para no volver a
#! ejecutar main.py al cambiar de objetivo en la demostración. Antes era de sólo lectura.
#! RIESGO ASUMIDO: cualquiera conectado al mismo hotspot puede cambiarlos, y con los motores
#! habilitados un cambio de objetivo o de umbral termina moviendo la plataforma.
#! Lo que acota ese riesgo:
#!   - sólo se aceptan las claves declaradas en pt/ajustes.py, con tipo y rango validados;
#!   - el POST exige Content-Type application/json y un cuerpo corto, así una página web
#!     cualquiera abierta en un equipo de la red no puede dispararlo;
#!   - main.py --monitor-solo-lectura vuelve al tablero sin escritura.
#! DESDE EL 19-11-2026 EL TABLERO TAMBIÉN MANDA AL ESP32 (ruta /mando, pt/mando.py): habilitar y
#! cortar motores, rearmar, cero, ganancias y referencia de prueba. Lo pidió el equipo por ser un
#! espacio controlado y de aprendizaje; hasta el 18-11 no había ruta para mover motores. Las
#! acciones y sus rangos están en pt/mando.py; main.py --sin-mando las quita.
#! La parada: "Cortar motores" en el tablero, Ctrl+C en la RPi o 'x' en la consola del ESP32.
#! Escucha en 0.0.0.0 (toda la red local). Nunca abrir el puerto hacia internet.
import collections
import io
import json
import math
import os
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

CARPETA_WEB = os.path.join(os.path.dirname(os.path.abspath(__file__)), "monitor_web")
CUERPO_MAX = 4096              # bytes de un POST de ajustes (un pedido real ocupa < 300)
#* Flujo de video (03-12-2026). Antes el navegador pedía /imagen.jpg con un fetch por cuadro:
#* a 5 Hz, y cada uno abría su propia conexión TCP (BaseHTTPRequestHandler respondía en HTTP/1.0
#* y cerraba). Por eso el video se veía cortado. Ahora hay un flujo MJPEG
#* (multipart/x-mixed-replace) en /video.mjpg: UNA conexión, y el servidor empuja cada cuadro
#* nuevo en cuanto el lazo lo publica. /imagen.jpg se mantiene como respaldo.
FRONTERA_MJPEG = "cuadrog9"
ESPERA_CUADRO_S = 0.5          # si el lazo no publica, el flujo reenvía el último cuadro

#* Variables rápidas, una fila por cuadro. El orden es el del CSV y el del arreglo que recibe
#* el navegador. Ángulos en grados, píxeles en px, ω en °/s.
COLUMNAS_MONITOR = [
    ("t", "s", "tiempo desde el primer cuadro"),
    ("k", "", "número de cuadro"),
    ("valido", "", "1 = objetivo detectado en este cuadro"),
    ("u", "px", "posición del objeto en la imagen (columna)"),
    ("w", "px", "posición del objeto en la imagen (fila)"),
    ("ex_px", "px", "error horizontal respecto del centro de la imagen"),
    ("ey_px", "px", "error vertical respecto del centro de la imagen"),
    ("err_pan", "deg", "error de centrado en pan (ángulo del objeto respecto del eje óptico)"),
    ("err_tilt", "deg", "error de centrado en tilt"),
    ("pan_med", "deg", "ángulo medido de pan (AS5600) en la exposición"),
    ("tilt_med", "deg", "ángulo medido de tilt"),
    ("pan_obj", "deg", "dirección del objeto en el mundo, pan"),
    ("tilt_obj", "deg", "dirección del objeto en el mundo, tilt"),
    ("pan_ref", "deg", "referencia enviada al ESP32, pan"),
    ("tilt_ref", "deg", "referencia enviada al ESP32, tilt"),
    ("w_pan", "deg/s", "señal de control ω_cmd del PI del ESP32, pan"),
    ("w_tilt", "deg/s", "señal de control ω_cmd del PI del ESP32, tilt"),
    ("lat_ms", "ms", "latencia exposición -> consigna"),
    ("conf", "", "confianza del estimador (0 a 1)"),
    ("estado", "", "estado del supervisor"),
]
NOMBRES = [c[0] for c in COLUMNAS_MONITOR]

COLUMNAS_TELEMETRIA = ["t_rpi_ns", "t_us", "pan_med", "tilt_med", "pan_ref", "tilt_ref",
                       "w_pan", "w_tilt", "estado", "fallas", "seq_consigna"]


def limpiar(x, nd=4):
    """Para JSON: NaN/inf -> None (JSON no admite NaN) y floats redondeados."""
    if isinstance(x, float):
        return round(x, nd) if math.isfinite(x) else None
    if isinstance(x, dict):
        return {k: limpiar(v, nd) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [limpiar(v, nd) for v in x]
    if hasattr(x, "item"):                       # escalares de numpy
        return limpiar(x.item(), nd)
    return x


def ips_locales():
    """IP de la RPi en la red local (para imprimir la dirección a abrir)."""
    ips = []
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("10.255.255.255", 1))         #? no manda paquetes: sólo elige la interfaz de salida
        ips.append(s.getsockname()[0])
        s.close()
    except OSError:
        pass
    return [ip for ip in ips if not ip.startswith("127.")]


class _Codificador:
    """JPEG del último cuadro. OpenCV si está; si no, Pillow; si no, sin imagen."""

    def __init__(self, calidad=55):
        #* Calidad 55: a 640x480 un cuadro pesa ~25 kB, así que 20 cuadros/s son ~4 Mbit/s, que
        #* el hotspot sostiene. Subirla encarece la red, no la RPi (imencode cuesta ~2 ms).
        self.calidad = calidad
        self.cv2 = self.pil = None
        try:
            import cv2
            self.cv2 = cv2
        except ImportError:
            try:
                from PIL import Image
                self.pil = Image
            except ImportError:
                pass

    @property
    def disponible(self):
        return bool(self.cv2 or self.pil)

    def jpeg(self, img):
        if self.cv2 is not None:
            ok, buf = self.cv2.imencode(".jpg", img, [int(self.cv2.IMWRITE_JPEG_QUALITY), self.calidad])
            return buf.tobytes() if ok else None
        if self.pil is not None:
            b = io.BytesIO()
            self.pil.fromarray(img).save(b, format="JPEG", quality=self.calidad)
            return b.getvalue()
        return None


class ServidorMonitor:
    #* Reparto de trabajo: el hilo principal (lazo a 80 fps) sólo agrega una tupla a una cola y
    #* reemplaza una referencia al estado. Todo lo caro (JSON, JPEG, CSV, sockets) ocurre en los
    #* hilos del servidor. Si el navegador se atrasa, se pierden refrescos de vista, nunca cuadros
    #* del lazo ni filas del registro.
    def __init__(self, puerto=8000, host="0.0.0.0", hz=20.0, imagen_hz=20.0, segundos=120.0,
                 fps=80.0, config=None, archivos=None, telemetria=None, max_clientes=5, ajustes=None,
                 mando=None, calidad=55):
        self.puerto, self.host = int(puerto), host
        self.periodo = 1.0 / max(float(hz), 1.0)
        self.imagen_hz = float(imagen_hz)
        self.config = dict(config or {})
        self.archivos = dict(archivos or {})       # nombre -> función que entrega la ruta
        self.telemetria = telemetria               # deque de tuplas COLUMNAS_TELEMETRIA (o None)
        self.ajustes = ajustes                     # pt.ajustes.Ajustes, o None = sólo lectura
        self.mando = mando                         # pt.mando.Mando, o None = sin órdenes al ESP32
        self.max_clientes = max_clientes
        self.filas = collections.deque(maxlen=int(segundos * fps))
        self.seq = 0                               # número de la última fila publicada
        self.lock = threading.Lock()
        self.estado = {}
        self._img, self._img_n = None, 0
        self._jpeg, self._jpeg_n = None, -1
        self._lock_jpeg = threading.Lock()
        #* El flujo de video espera aquí a que el lazo publique un cuadro nuevo, en vez de
        #* consultar cada pocos milisegundos: así el cuadro sale apenas está listo.
        self._cuadro_nuevo = threading.Condition()
        self.cod = _Codificador(calidad)
        self.clientes = 0
        self.clientes_img = 0
        self.parar = threading.Event()
        self.httpd = None
        self._hilo = None

    # ---- lado del lazo (hilo principal) ------------------------------------------------------
    def publicar_fila(self, fila):
        """fila: tupla en el orden de COLUMNAS_MONITOR."""
        with self.lock:
            self.seq += 1
            self.filas.append((self.seq, fila))

    def publicar_estado(self, estado):
        self.estado = estado                       # reemplazo atómico de la referencia

    def quiere_imagen(self):
        #* Nadie mirando -> el lazo no copia ni publica cuadros (ahorra ~0,1 ms por cuadro).
        return self.cod.disponible and self.imagen_hz > 0 and (self.clientes + self.clientes_img) > 0

    def publicar_imagen(self, img):
        self._img = img                            #! debe ser una COPIA (la cámara reusa buffers)
        self._img_n += 1
        with self._cuadro_nuevo:
            self._cuadro_nuevo.notify_all()        #* despierta a los flujos de video

    # ---- lado del servidor --------------------------------------------------------------------
    def filas_desde(self, ultimo):
        with self.lock:
            if not self.filas or self.filas[-1][0] <= ultimo:
                return [], ultimo
            nuevas = [f for (s, f) in self.filas if s > ultimo]
            return nuevas, self.filas[-1][0]

    def jpeg(self):
        return self.jpeg_n()[0]

    def jpeg_n(self):
        """(bytes del JPEG, número de cuadro). Se codifica UNA vez por cuadro, aunque haya
        varios tableros abiertos."""
        with self._lock_jpeg:
            if self._img is None:
                return None, -1
            if self._jpeg_n != self._img_n:
                self._jpeg, self._jpeg_n = self.cod.jpeg(self._img), self._img_n
            return self._jpeg, self._jpeg_n

    def esperar_cuadro(self, visto, espera=ESPERA_CUADRO_S):
        """Bloquea hasta que haya un cuadro posterior a `visto` (o hasta `espera`)."""
        with self._cuadro_nuevo:
            if self._img_n <= visto:
                self._cuadro_nuevo.wait(espera)
        return self._img_n

    def config_json(self):
        c = dict(self.config)
        c.update(columnas=[{"nombre": n, "unidad": u, "desc": d} for (n, u, d) in COLUMNAS_MONITOR],
                 hz=1.0 / self.periodo, imagen_hz=self.imagen_hz if self.cod.disponible else 0,
                 segundos=self.filas.maxlen / max(self.config.get("fps", 80.0), 1.0),
                 telemetria=self.telemetria is not None, ajustable=self.ajustes is not None,
                 mando=self.mando is not None, video=bool(self.cod.disponible))
        return limpiar(c)

    def iniciar(self):
        servidor = self

        class Manejador(BaseHTTPRequestHandler):
            server_version = "MonitorG9/1.1"
            #* HTTP/1.1 = conexión reutilizable. Con HTTP/1.0 cada /estado, /ajustes o /imagen.jpg
            #* abría y cerraba su propio socket; en el celular eso agregaba decenas de ms por
            #* petición. Todas las respuestas de _enviar() llevan Content-Length, que es lo que
            #* HTTP/1.1 exige para poder mantener la conexión abierta.
            protocol_version = "HTTP/1.1"

            def log_message(self, *args):          # sin una línea por petición en la consola
                pass

            def _enviar(self, codigo, tipo, cuerpo, extra=None):
                self.send_response(codigo)
                self.send_header("Content-Type", tipo)
                self.send_header("Content-Length", str(len(cuerpo)))
                self.send_header("Cache-Control", "no-store")
                for k, v in (extra or {}).items():
                    self.send_header(k, v)
                self.end_headers()
                self.wfile.write(cuerpo)

            def _json(self, obj, codigo=200):
                self._enviar(codigo, "application/json; charset=utf-8",
                             json.dumps(obj, separators=(",", ":"), allow_nan=False).encode())

            def _csv(self, nombre, filas, cabecera):
                b = io.StringIO()
                b.write(",".join(cabecera) + "\n")
                for f in filas:
                    b.write(",".join("" if v is None else (f"{v:.6g}" if isinstance(v, float) else str(v))
                                     for v in limpiar(list(f), 6)) + "\n")
                self._enviar(200, "text/csv; charset=utf-8", b.getvalue().encode(),
                             {"Content-Disposition": f'attachment; filename="{nombre}"'})

            def do_GET(self):
                ruta = self.path.split("?", 1)[0]
                try:
                    if ruta in ("/", "/index.html"):
                        with open(os.path.join(CARPETA_WEB, "index.html"), "rb") as f:
                            self._enviar(200, "text/html; charset=utf-8", f.read())
                    elif ruta == "/config":
                        self._json(servidor.config_json())
                    elif ruta == "/estado":
                        self._json(limpiar(servidor.estado))
                    elif ruta == "/ajustes":
                        aj = servidor.ajustes
                        self._json(limpiar(aj.descripcion()) if aj else {"habilitado": False})
                    elif ruta == "/flujo":
                        self._flujo()
                    elif ruta == "/video.mjpg":
                        self._video()
                    elif ruta == "/imagen.jpg":
                        j = servidor.jpeg()
                        if j is None:
                            self._enviar(204, "text/plain", b"")
                        else:
                            self._enviar(200, "image/jpeg", j)
                    elif ruta == "/historial.csv":
                        with servidor.lock:
                            filas = [f for (_, f) in servidor.filas]
                        self._csv(f"historial_{time.strftime('%Y%m%d_%H%M%S')}.csv", filas, NOMBRES)
                    elif ruta == "/telemetria.csv":
                        if servidor.telemetria is None:
                            self._enviar(404, "text/plain; charset=utf-8", "Sin telemetría del ESP32 en este modo.".encode())
                        else:
                            filas = list(servidor.telemetria)
                            self._csv(f"telemetria_{time.strftime('%Y%m%d_%H%M%S')}.csv", filas, COLUMNAS_TELEMETRIA)
                    elif ruta.lstrip("/") in servidor.archivos:
                        r = servidor.archivos[ruta.lstrip("/")]()
                        if not r or not os.path.exists(r):
                            self._enviar(404, "text/plain; charset=utf-8", b"Archivo no disponible.")
                        else:
                            with open(r, "rb") as f:
                                datos = f.read()
                            self._enviar(200, "text/csv; charset=utf-8", datos,
                                         {"Content-Disposition": f'attachment; filename="{os.path.basename(r)}"'})
                    else:
                        self._enviar(404, "text/plain; charset=utf-8", b"No encontrado.")
                except (BrokenPipeError, ConnectionResetError):
                    pass

            def do_POST(self):
                #! Única ruta de escritura. Aquí sólo se valida y se encola: el cambio lo aplica el
                #! lazo (main.py) al comienzo del cuadro siguiente.
                ruta = self.path.split("?", 1)[0]
                try:
                    aj = servidor.ajustes
                    #! Con HTTP/1.1 la conexión se reutiliza, así que el cuerpo se lee SIEMPRE
                    #! antes de rechazar el pedido: si quedara sin leer en el socket, la petición
                    #! siguiente empezaría leyendo esos bytes y fallaría.
                    try:
                        n = int(self.headers.get("Content-Length") or 0)
                    except ValueError:
                        n = -1
                    if not 0 < n <= CUERPO_MAX:
                        #* Largo desconocido o fuera de rango: no se puede vaciar el socket a ciegas.
                        self.close_connection = True
                        return self._json({"ok": False, "error": "cuerpo vacío o demasiado largo"}, 413)
                    cuerpo = self.rfile.read(n)
                    if ruta not in ("/ajustes", "/mando"):
                        return self._json({"ok": False, "error": "ruta desconocida"}, 404)
                    if (aj if ruta == "/ajustes" else servidor.mando) is None:
                        return self._json({"ok": False, "error": "tablero en modo sólo lectura" if ruta == "/ajustes"
                                           else "tablero sin mando del ESP32 (--sin-mando o sólo lectura)"}, 403)
                    if "application/json" not in (self.headers.get("Content-Type") or "").lower():
                        return self._json({"ok": False, "error": "Content-Type debe ser application/json"}, 415)
                    try:
                        pedido = json.loads(cuerpo.decode("utf-8"))
                    except (ValueError, UnicodeDecodeError):
                        pedido = None
                    if not isinstance(pedido, dict):
                        return self._json({"ok": False, "error": "JSON inválido"}, 400)
                    origen = self.client_address[0]
                    if ruta == "/mando":
                        #! Órdenes a la plataforma: aquí sólo se validan y se encolan (pt/mando.py).
                        ok, detalle = servidor.mando.pedir(pedido, origen)
                        print(f"Monitor: {origen} manda {pedido!r}: {detalle}")
                        return self._json({"ok": ok, "detalle": detalle}, 200 if ok else 400)
                    if "guardar" in pedido:
                        ok, detalle = aj.guardar_perfil(pedido["guardar"], origen)
                        print(f"Monitor: {origen} guarda el perfil {pedido['guardar']!r}: {detalle}")
                        return self._json({"ok": ok, "detalle": detalle}, 200 if ok else 400)
                    if "perfil" in pedido:
                        aceptados, rechazados = aj.pedir_perfil(pedido["perfil"], origen)
                    else:
                        aceptados, rechazados = aj.pedir(pedido.get("valores"), origen)
                    if aceptados or rechazados:
                        print(f"Monitor: {origen} pide {aceptados}" + (f" | rechazado: {rechazados}" if rechazados else ""))
                    self._json({"ok": bool(aceptados) and not rechazados, "aceptados": aceptados,
                                "rechazados": rechazados}, 200 if aceptados else 400)
                except (BrokenPipeError, ConnectionResetError):
                    pass

            #* Respuesta sin fin (SSE o MJPEG): no hay Content-Length que anunciar, así que esta
            #* conexión no se reutiliza. Se marca para que el manejador no espere otra petición.
            def _cabecera_flujo(self, tipo):
                self.close_connection = True
                self.send_response(200)
                self.send_header("Content-Type", tipo)
                self.send_header("Cache-Control", "no-store")
                self.send_header("X-Accel-Buffering", "no")
                self.send_header("Connection", "close")
                self.end_headers()

            def _video(self):
                """MJPEG: una conexión, un cuadro por cada uno que publica el lazo (MON-1).

                El navegador lo muestra en un <img> y el tablero lo copia al canvas para dibujar
                la superposición encima. Si falta OpenCV/Pillow no hay imagen que mandar.
                """
                if not servidor.cod.disponible or servidor.imagen_hz <= 0:
                    self._enviar(503, "text/plain; charset=utf-8", "Imagen desactivada.".encode())
                    return
                if servidor.clientes_img >= servidor.max_clientes:
                    self._enviar(503, "text/plain; charset=utf-8", "Demasiados tableros abiertos.".encode())
                    return
                self._cabecera_flujo(f"multipart/x-mixed-replace; boundary={FRONTERA_MJPEG}")
                with servidor.lock:
                    servidor.clientes_img += 1
                visto, periodo = -1, 1.0 / max(servidor.imagen_hz, 1.0)
                try:
                    while not servidor.parar.is_set():
                        t0 = time.monotonic()
                        visto = servidor.esperar_cuadro(visto)
                        j, n = servidor.jpeg_n()
                        if j is None:
                            servidor.parar.wait(periodo)
                            continue
                        visto = n
                        self.wfile.write(b"--" + FRONTERA_MJPEG.encode() + b"\r\n"
                                         b"Content-Type: image/jpeg\r\n"
                                         b"Content-Length: " + str(len(j)).encode() + b"\r\n\r\n"
                                         + j + b"\r\n")
                        self.wfile.flush()
                        #! Tope de cuadros por segundo: si el lazo publica más seguido que
                        #! imagen_hz, el flujo no inunda la red ni al navegador.
                        sobra = periodo - (time.monotonic() - t0)
                        if sobra > 0:
                            servidor.parar.wait(sobra)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass
                finally:
                    with servidor.lock:
                        servidor.clientes_img -= 1

            def _flujo(self):
                if servidor.clientes >= servidor.max_clientes:
                    self._enviar(503, "text/plain; charset=utf-8", "Demasiados tableros abiertos.".encode())
                    return
                self._cabecera_flujo("text/event-stream")
                with servidor.lock:
                    servidor.clientes += 1
                #* Al conectarse recibe los últimos ~3 s, para que los gráficos no partan vacíos.
                ultimo = max(servidor.seq - int(3 * servidor.config.get("fps", 80.0)), 0)
                try:
                    while not servidor.parar.is_set():
                        filas, ultimo = servidor.filas_desde(ultimo)
                        msg = {"e": limpiar(servidor.estado), "f": limpiar(filas)}
                        self.wfile.write(b"data: " + json.dumps(msg, separators=(",", ":"), allow_nan=False).encode() + b"\n\n")
                        self.wfile.flush()
                        servidor.parar.wait(servidor.periodo)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass
                finally:
                    with servidor.lock:
                        servidor.clientes -= 1

        class Servidor(ThreadingHTTPServer):
            daemon_threads = True
            allow_reuse_address = True

        try:
            self.httpd = Servidor((self.host, self.puerto), Manejador)
        except OSError as ex:
            raise SystemExit(f"Monitor: no se pudo abrir el puerto {self.puerto} ({ex}). "
                             f"¿Otro main.py corriendo? Probar con --monitor-puerto {self.puerto + 1}.")
        self._hilo = threading.Thread(target=self.httpd.serve_forever, kwargs={"poll_interval": 0.2},
                                      name="monitor_red", daemon=True)
        self._hilo.start()
        return self.urls()

    def urls(self):
        if self.host == "127.0.0.1":
            return [f"http://localhost:{self.puerto}  (sólo por túnel SSH)"]
        nombre = socket.gethostname()
        u = [f"http://{nombre}.local:{self.puerto}"]
        u += [f"http://{ip}:{self.puerto}" for ip in ips_locales()]
        return u

    def detener(self):
        self.parar.set()
        if self.httpd is not None:
            self.httpd.shutdown()
            self.httpd.server_close()
            self.httpd = None
