"""
Pruebas unitarias del esqueleto. Corren en el PC y en la RPi, sin hardware.

    python3 -m pytest pruebas_unitarias -q      (si tienes pytest)
    python3 pruebas_unitarias/test_esqueleto.py (sin pytest)
"""
import math
import os
import struct
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from pt.parametros import Parametros                              # noqa: E402
from pt.geometria import Geometria                                # noqa: E402
from pt.deteccion import DetectorLaser                            # noqa: E402
from pt.supervisor import Supervisor, Estado                      # noqa: E402
from pt.enlace import crc16_ccitt, armar_trama, leer_trama, trama_consigna  # noqa: E402
from pt.control import omega_a_pasos                              # noqa: E402
from pt.camara import FuenteSintetica                             # noqa: E402

P = Parametros()


def test_geometria_nominal():
    g = Geometria.desde_parametros(P)
    assert abs(g.hfov_deg - 65.6) < 0.2          # 1640x1232 -> campo completo
    assert abs(g.ifov_x_deg - 0.1154) < 0.001    # a 640 px
    assert g.pix_a_ang(g.cx, g.cy) == (0.0, 0.0)


def test_geometria_modo_recortado():
    g = Geometria.desde_optica(2.85, 1.12, (1000, 752, 1280, 960), (640, 480))
    assert abs(g.hfov_deg - 28.2) < 0.2          # el modo 640x480 del sensor recorta


def test_geometria_ida_y_vuelta():
    g = Geometria.desde_parametros(P)
    for u, w in [(0, 0), (639, 479), (100, 400), (320.3, 12.7)]:
        pan, tilt = g.pix_a_ang(u, w)
        u2, w2 = g.ang_a_pix(pan, tilt)
        assert abs(u - u2) < 1e-6 and abs(w - w2) < 1e-6


def test_signos():
    g = Geometria.desde_parametros(P)
    pan, tilt = g.pix_a_ang(g.cx + 50, g.cy - 50)   # derecha y arriba
    assert pan > 0 and tilt > 0


def test_lineal_vs_exacto_en_el_borde():
    g = Geometria.desde_parametros(P)
    exacto, _ = g.pix_a_ang(639, g.cy)
    lineal, _ = g.pix_a_ang_lineal(639, g.cy)
    assert abs(exacto - 32.8) < 0.2
    assert lineal - exacto > 3.0                     # la aproximación lineal sobreestima > 3° en el borde


def _imagen_con_punto(u, w, W=640, H=480, sigma=1.6, pico=235):
    vv, uu = np.mgrid[0:H, 0:W]
    img = 30 + pico * np.exp(-((uu - u) ** 2 + (vv - w) ** 2) / (2 * sigma ** 2))
    return np.clip(img, 0, 255).astype(np.uint8)


def test_centroide_subpixel():
    d = DetectorLaser(P.deteccion)
    for u, w in [(100.3, 200.7), (320.5, 240.25), (600.9, 20.1)]:
        d.reiniciar()
        r = d.procesar(_imagen_con_punto(u, w), usar_ventana=False)
        assert r.valido, r.motivo
        assert math.hypot(r.u - u, r.w - w) < 0.1


def test_sin_objetivo():
    d = DetectorLaser(P.deteccion)
    r = d.procesar(np.full((480, 640), 40, np.uint8))
    assert not r.valido


def test_crc_vector_conocido():
    assert crc16_ccitt(b"123456789") == 0x29B1   # CRC-16/CCITT-FALSE


def test_trama_ida_y_vuelta_y_corrupta():
    t = trama_consigna(7, 12.5, -3.25)
    seq, tipo, carga, resto = leer_trama(b"\x00basura" + t + b"\xAA")
    assert seq == 7 and tipo == 1 and len(carga) == 8 and resto == b"\xAA"
    mala = bytearray(t)
    mala[6] ^= 0xFF
    seq, _, _, _ = leer_trama(bytes(mala))
    assert seq is None
    assert leer_trama(armar_trama(1, 2, b"")[:-1])[0] is None       # incompleta


def test_supervisor_ciclo():
    s = Supervisor(P.supervisor)
    t = 0.0
    s.paso(t, False, 0.0)
    assert s.estado == Estado.BUSQUEDA
    for _ in range(P.supervisor.n_adquisicion):
        t += 0.025
        s.paso(t, True, 1.0)
    assert s.estado == Estado.SEGUIMIENTO
    for _ in range(20):
        t += 0.025
        s.paso(t, False, 0.5)
    assert s.estado == Estado.PERDIDA
    s.paso(t + 0.01, True, 1.0, enlace_ok=False)
    assert s.estado == Estado.MODO_SEGURO
    s.paso(t + 0.02, True, 1.0, enlace_ok=True)
    assert s.estado == Estado.MODO_SEGURO          # rearme sólo manual (D21)


def test_omega_a_pasos():
    assert abs(omega_a_pasos(11.25, P.actuador) - 100.0) < 1e-9   # 0,1125 °/micropaso
    assert omega_a_pasos(1e6, P.actuador) == P.actuador.v_max_pasos_s


def test_flujo_sintetico_corto():
    fu = FuenteSintetica(duracion_s=1.0, oclusiones=(), falsos=())
    d = DetectorLaser(P.deteccion)
    n = sum(d.procesar(c.img).valido for c in fu)
    assert n >= 38


# ---------------------------------------------------------------------------
#* Integración del lazo cerrado (detector rojo, geometría con pose, enlace, modelo pid_t_2)
# ---------------------------------------------------------------------------
from pt.deteccion import DetectorLaserRojo                                    # noqa: E402
from pt.enlace import (Telemetria, trama_consigna_theta, trama_telemetria,    # noqa: E402
                       leer_telemetria, HistoriaAngulos, RelojESP32, EnlaceTrama,
                       TIPO_CONSIGNA_THETA, TIPO_COMANDO, CMD_HABILITAR, CMD_DESHABILITAR)
from pt.modelo_eje import PAN, TILT, polos_lazo_cerrado, simular_escalon, metricas_escalon  # noqa: E402


def test_geometria_mundo_centro_es_la_pose():
    #! Prueba que detectó un error de signo que la ida y vuelta NO detectaba.
    g = Geometria.desde_parametros(P)
    for pan, tilt in [(20, 10), (-35, -20), (0, 25), (50, -5)]:
        po, to = g.direccion_mundo(g.cx, g.cy, pan, tilt)
        assert abs(po - pan) < 1e-9 and abs(to - tilt) < 1e-9


def test_geometria_mundo_coincide_y_vuelve():
    g = Geometria.desde_parametros(P)
    for u, w in [(0, 0), (639, 479), (100, 400)]:
        a, b = g.pix_a_ang(u, w), g.direccion_mundo(u, w, 0, 0)
        assert abs(a[0] - b[0]) < 1e-9 and abs(a[1] - b[1]) < 1e-9
    for (u, w, pan, tilt) in [(10, 20, 30, -15), (600, 450, -45, 25)]:
        po, to = g.direccion_mundo(u, w, pan, tilt)
        u2, w2 = g.mundo_a_pix(po, to, pan, tilt)
        assert abs(u - u2) < 1e-6 and abs(w - w2) < 1e-6
    po, to = g.direccion_mundo(g.cx, g.cy - 100, 0, 0)
    assert to > 0                                    # arriba en la imagen = tilt positivo


def test_detector_rojo_ignora_lampara_blanca():
    fu = FuenteSintetica(duracion_s=0.5, fps=80, oclusiones=(), falsos=(), lampara=(500, 100))
    dr, dy = DetectorLaserRojo(P.deteccion_roja), DetectorLaser(P.deteccion)
    er, ey = [], []
    for c in fu:
        r, q = dr.procesar(c.img, True, c.v), dy.procesar(c.img, True)
        assert r.valido, r.motivo
        er.append(math.hypot(r.u - c.verdad[0], r.w - c.verdad[1]))
        if q.valido:
            ey.append(math.hypot(q.u - c.verdad[0], q.w - c.verdad[1]))
    assert max(er) < 1.0                             # el rojo sigue al láser (< 1 px)
    assert ey and min(ey) > 100                      # el de brillo se va a la lámpara


def test_detector_rojo_sin_plano_v():
    r = DetectorLaserRojo(P.deteccion_roja).procesar(np.full((480, 640), 40, np.uint8), True, None)
    assert not r.valido


def test_trama_consigna_theta_y_telemetria():
    seq, tipo, carga, _ = leer_trama(trama_consigna_theta(9, 12.5, -3.25, 4.0, -1.0))
    assert seq == 9 and tipo == TIPO_CONSIGNA_THETA
    assert struct.unpack("<ffff", carga) == (12.5, -3.25, 4.0, -1.0)
    t = Telemetria(123456, 1.5, -2.5, 1.6, -2.4, 10.0, -5.0, 2, 0x40, 9)
    seq, tipo, carga, _ = leer_trama(trama_telemetria(3, t))
    assert len(carga) == 31
    t2 = leer_telemetria(carga)
    assert t2.t_us == 123456 and t2.estado == 2 and t2.fallas == 0x40 and abs(t2.pan_med - 1.5) < 1e-6
    assert t2.nombre_estado == "LAZO" and "pérdida de pasos" in t2.texto_fallas


def test_historia_y_reloj():
    h = HistoriaAngulos(extrapolacion_max_s=0.010)
    for i in range(10):
        h.agregar(i * 5_000_000, i * 1.0, -i * 0.5)          # cada 5 ms
    pan, tilt = h.interpolar(12_500_000)
    assert abs(pan - 2.5) < 1e-9 and abs(tilt + 1.25) < 1e-9
    assert h.interpolar(45_000_000 + 20_000_000) is None     # fuera del historial
    r = RelojESP32()
    a = r.a_rpi(2 ** 32 - 1000, 10_000_000_000)
    b = r.a_rpi(4000, 10_000_000_000 + 5_000_000)            # desborde de micros()
    assert abs((b - a) - 5_000_000) < 1000


class _SerialFalso:
    """Puerto serie de mentira: entrega telemetría como el ESP32 y acepta escrituras."""
    def __init__(self, datos):
        self.datos, self.escrito = bytearray(datos), bytearray()

    @property
    def in_waiting(self):
        return len(self.datos)

    def read(self, n):
        import time as _t
        if not self.datos:
            _t.sleep(0.002)
            return b""
        n = min(n, 40)
        out, self.datos = bytes(self.datos[:n]), self.datos[n:]
        return out

    def write(self, b):
        self.escrito += b

    def close(self):
        pass


def _tramas(b):
    """Todas las tramas válidas (tipo, carga) de un flujo de bytes."""
    out, buf = [], bytes(b)
    while True:
        seq, tipo, carga, buf = leer_trama(buf)
        if seq is None:
            return out
        out.append((tipo, carga))


def _telemetria_falsa(estado=1):
    datos = b"# AS5600 pan: OK\n"
    for i in range(40):                                      # 200 ms de telemetría a 200 Hz
        datos += trama_telemetria(i, Telemetria(i * 5000, 0.1 * i, -0.05 * i, 0, 0, 0, 0, estado, 0, 0))
        if i == 20:
            datos += b"\xAA\x55basura"                     # trama corrupta en medio
    return datos


def test_enlace_trama_con_serial_falso():
    import time as _t
    enl = EnlaceTrama(P.enlace, habilitar=True, puerto_serie=_SerialFalso(_telemetria_falsa()))
    _t.sleep(0.2)
    assert enl.tramas_rx == 40, enl.tramas_rx
    assert enl.telemetria.estado == 1 and abs(enl.telemetria.pan_med - 3.9) < 1e-5
    assert any("AS5600" in x for x in enl.textos)
    assert enl.listo() or not enl.ok()                       # RETENCION: listo mientras haya telemetría
    enl.enviar_consigna(1.0, 2.0)
    tr = _tramas(enl.s.escrito)
    assert tr[0] == (TIPO_COMANDO, bytes([CMD_HABILITAR]))
    assert tr[-1][0] == TIPO_CONSIGNA_THETA
    enl._corriendo = False


def test_modo_observar_nunca_manda_consignas():
    #! Hallazgo crítico de la revisión del 21-10: sin --habilitar, ni una consigna.
    import time as _t
    enl = EnlaceTrama(P.enlace, habilitar=False, puerto_serie=_SerialFalso(_telemetria_falsa()))
    for _ in range(5):
        enl.enviar_consigna(10.0, 5.0, 1.0, 1.0)
        enl.retener()
        _t.sleep(0.05)
    tr = _tramas(enl.s.escrito)
    assert tr and all(t == (TIPO_COMANDO, bytes([CMD_DESHABILITAR])) for t in tr), tr
    enl._corriendo = False


def test_reinicio_del_esp32_y_trama_cortada():
    r = RelojESP32()
    r.a_rpi(5_000_000, 10_000_000_000)
    b = r.a_rpi(1000, 10_010_000_000)                        # micros() volvió atrás: reinicio
    assert r.reinicios == 1 and abs(b - 10_010_000_000) < 1000
    t = trama_consigna_theta(1, 1.0, 2.0)
    mala = bytearray(t); mala[6] ^= 0xFF
    _, _, _, resto = leer_trama(bytes(mala) + b"\xAA")      # un 0xAA suelto al final se conserva
    assert resto == b"\xAA"


def test_instante_por_fila_persiana_rodante():
    from pt.camara import Cuadro
    c = Cuadro(np.zeros((480, 640), np.uint8), 1_000_000, 0, 0, exp_ns=2_000_000,
               lectura_ns=12_000_000, alto=480)
    assert c.instante(0) == 1_000_000 + 1_000_000
    assert c.instante(240) == 1_000_000 + 1_000_000 + 6_000_000
    assert c.instante(None) == c.instante(240)


def test_modelo_pid_t2_reproduce_polos_del_pdf():
    # pid_t_2.pdf §8: pan (Kp=5, Ki=6,25) y tilt (Kp=20, Ki=100), ζ = 0,05
    pp = sorted(polos_lazo_cerrado(PAN, 5, 6.25), key=lambda z: (z.real, z.imag))
    assert abs(pp[0].real + 4.60) < 0.01 and abs(abs(pp[0].imag) - 141.8) < 0.1
    assert abs(sorted(p.real for p in pp if abs(p.imag) < 1e-9)[0] + 2.60) < 0.01
    pt_ = polos_lazo_cerrado(TILT, 20, 100)
    assert any(abs(p.real + 58.35) < 0.05 and abs(abs(p.imag) - 1365.0) < 0.5 for p in pt_)
    assert abs(PAN.kp_max - 14.2) < 0.05 and abs(TILT.kp_max - 136.7) < 0.1


def test_modelo_escalon_converge():
    s = simular_escalon(PAN, 5, 6.25, 10.0, duracion_s=4.0, omega_max=math.inf, alfa_max=math.inf,
                        cuantizar=False, banda_integral=math.inf, banda_muerta=0.0)
    m = metricas_escalon(s.t, s.theta, 0.0, 10.0)
    assert abs(m["error_final_deg"]) < 0.05 and 5 < m["sobrepaso_pct"] < 25


def test_frenado_evita_sobrepaso_grande():
    # Revisión del 21-10: sin tope de frenado ni banda integral, tilt se pasaba 27,8° en 60°.
    for p, kp, ki, esc in ((TILT, 10, 25, 60.0), (PAN, 3, 2.25, 120.0), (PAN, 5, 6.25, 60.0)):
        s = simular_escalon(p, kp, ki, esc, duracion_s=6.0)
        assert s.theta.max() - esc < 1.0, (kp, esc, s.theta.max() - esc)



def test_detector_luz_flash_grande_y_pixel_caliente():
    """DetectorLuz (de luz_2.py): mancha saturada de 22 px de diámetro + un píxel caliente."""
    from pt.deteccion import DetectorLuz
    from pt.parametros import DeteccionLuz
    H, W = 480, 640
    vv, uu = np.mgrid[0:H, 0:W]
    det = DetectorLuz(DeteccionLuz())
    for (u0, w0) in [(400.3, 120.7), (405.8, 126.2), (90.5, 400.25)]:
        img = np.full((H, W), 20, np.uint8)
        d = np.hypot(uu - u0, vv - w0)
        img[d <= 11] = 255                              # flash saturado
        borde = (d > 11) & (d < 14)
        img[borde] = 180
        img[50, 600] = 255                              # píxel caliente aislado
        r = det.procesar(img, usar_ventana=True)
        if (u0, w0) == (90.5, 400.25):                  # salto grande: debe rechazarse por salto
            assert not r.valido and "salto" in r.motivo, r
            det.reiniciar()
            r = det.procesar(img, usar_ventana=True)
        assert r.valido, r.motivo
        assert abs(r.u - u0) < 0.6 and abs(r.w - w0) < 0.6, (r.u, r.w, u0, w0)
    vacia = np.full((H, W), 30, np.uint8)
    assert not det.procesar(vacia).valido

def test_monitor_red_sirve_y_exporta():
    """MON-1 / MON-2: el servidor arranca, entrega config, flujo (sin NaN) y CSV."""
    import json
    import socket
    import urllib.request
    from pt.monitor_red import ServidorMonitor, NOMBRES
    with socket.socket() as s:                       # puerto libre
        s.bind(("127.0.0.1", 0))
        puerto = s.getsockname()[1]
    srv = ServidorMonitor(puerto=puerto, host="127.0.0.1", hz=50, imagen_hz=0, segundos=1, fps=80,
                          config={"fps": 80.0, "cx": 319.5, "cy": 239.5})
    srv.iniciar()
    try:
        nan = float("nan")
        for k in range(100):                         # más filas que la historia (80): se descartan las viejas
            fila = [k / 80, k, 1, 320.0, 240.0, 0.5, 0.5, 0.06, 0.06, 1.0, 2.0, 1.1, 2.1, nan, nan,
                    3.0, -3.0, 18.0, 1.0, "SEGUIMIENTO"]
            assert len(fila) == len(NOMBRES)
            srv.publicar_fila(tuple(fila))
        srv.publicar_estado({"modo": "SEGUIMIENTO", "lat_ms": nan})
        base = f"http://127.0.0.1:{puerto}"
        cfg = json.loads(urllib.request.urlopen(base + "/config", timeout=2).read())
        assert [c["nombre"] for c in cfg["columnas"]] == NOMBRES
        est = json.loads(urllib.request.urlopen(base + "/estado", timeout=2).read())
        assert est["lat_ms"] is None                 # NaN -> null (JSON válido)
        r = urllib.request.urlopen(base + "/flujo", timeout=2)
        linea = r.readline().decode()
        r.close()
        msg = json.loads(linea[len("data: "):])
        assert msg["e"]["modo"] == "SEGUIMIENTO" and msg["f"][-1][1] == 99 and msg["f"][-1][13] is None
        csv_txt = urllib.request.urlopen(base + "/historial.csv", timeout=2).read().decode().splitlines()
        assert csv_txt[0].split(",") == NOMBRES and len(csv_txt) == 1 + 80
        assert urllib.request.urlopen(base + "/", timeout=2).read().startswith(b"<!doctype html>")
    finally:
        srv.detener()


def _ajustes_de_prueba(ruta=None):
    from pt.ajustes import Ajuste, Ajustes
    lista = [Ajuste("exposicion_us", "Exposición", "Cámara", "int", 2000, 100, 12500, 100, "µs"),
             Ajuste("ganancia", "Ganancia", "Cámara", "float", 1.0, 1.0, 10.0, 0.1),
             Ajuste("detector", "Detector", "Objetivo", "opcion", "rojo", opciones=("rojo", "luz", "avion")),
             Ajuste("luz.umbral", "Umbral", "Detector", "int", 220, 1, 255, 1, detector="luz"),
             Ajuste("rojo.v_umbral", "Umbral V", "Detector", "int", 150, 129, 255, 1, detector="rojo"),
             Ajuste("feedforward", "FF", "Predicción", "bool", False, en_perfil=False)]
    return Ajustes(lista, {"luz": {"detector": "luz", "exposicion_us": 3000, "clave_de_otra_corrida": 1}}, ruta)


def test_ajustes_validan_tipo_rango_y_clave():
    """Lo que no está declarado, o está fuera de rango, no llega al lazo."""
    aj = _ajustes_de_prueba()
    ok, mal = aj.pedir({"exposicion_us": 4000.0, "ganancia": 99, "detector": "radar", "feedforward": 1,
                        "habilitar": True, "luz.umbral": 200.5, "rojo.v_umbral": float("nan")})
    assert ok == {"exposicion_us": 4000} and isinstance(ok["exposicion_us"], int)
    assert set(mal) == {"ganancia", "detector", "feedforward", "habilitar", "luz.umbral", "rojo.v_umbral"}
    assert aj.pedir([1, 2])[0] == {} and aj.pedir(None)[0] == {}
    assert aj.valores["exposicion_us"] == 2000              # pedir no aplica: sólo encola
    assert aj.pendientes() == [("exposicion_us", 4000, "")] and aj.pendientes() == []
    aj.confirmar("exposicion_us", 4000)
    assert aj.valores["exposicion_us"] == 4000 and aj.estado()["v"] == 1


def test_ajustes_perfiles_aplicar_y_guardar():
    import json
    import tempfile
    with tempfile.TemporaryDirectory() as d:
        ruta = os.path.join(d, "perfiles.json")
        aj = _ajustes_de_prueba(ruta)
        ok, mal = aj.pedir_perfil("luz", "prueba")
        assert ok == {"detector": "luz", "exposicion_us": 3000} and mal == {}   # la clave ajena se omite
        pend = aj.pendientes()
        assert [p[0] for p in pend] == ["detector", "exposicion_us", "_perfil"]  # el detector va primero
        for clave, valor, origen in pend:
            aj.confirmar(clave, valor, origen)
        assert aj.perfil_activo == "luz" and not aj.perfil_modificado
        aj.confirmar("luz.umbral", 180)
        assert aj.perfil_modificado
        assert aj.pedir_perfil("no_existe")[1]
        assert not aj.guardar_perfil("../etc")[0]            # el nombre no puede ser una ruta
        assert aj.guardar_perfil("flash")[0]
        guardado = json.load(open(ruta, encoding="utf-8"))["flash"]
        #* Se guarda lo común y lo del detector activo; no el umbral de otro detector ni lo global.
        assert guardado == {"exposicion_us": 3000, "ganancia": 1.0, "detector": "luz", "luz.umbral": 180}
        assert "flash" in _ajustes_de_prueba(ruta).perfiles  # otra corrida lo vuelve a cargar
        aj.guardar_perfil("luz")                             # regrabar conserva las claves que esta corrida no maneja
        assert aj.perfiles["luz"]["clave_de_otra_corrida"] == 1 and aj.perfiles["luz"]["luz.umbral"] == 180


def test_monitor_red_post_de_ajustes():
    """Ruta de escritura del tablero: valida, encola y nunca aplica por su cuenta."""
    import json
    import socket
    import urllib.error
    import urllib.request
    from pt.monitor_red import ServidorMonitor

    def pedir(base, cuerpo, tipo="application/json"):
        datos = cuerpo if isinstance(cuerpo, bytes) else json.dumps(cuerpo).encode()
        req = urllib.request.Request(base + "/ajustes", data=datos, headers={"Content-Type": tipo}, method="POST")
        try:
            r = urllib.request.urlopen(req, timeout=2)
            return r.status, json.loads(r.read())
        except urllib.error.HTTPError as e:
            return e.code, json.loads(e.read())

    servidores = []
    try:
        bases = []
        for aj in (_ajustes_de_prueba(), None):
            with socket.socket() as s:
                s.bind(("127.0.0.1", 0))
                puerto = s.getsockname()[1]
            srv = ServidorMonitor(puerto=puerto, host="127.0.0.1", imagen_hz=0, config={"fps": 80.0}, ajustes=aj)
            srv.iniciar()
            servidores.append(srv)
            bases.append(f"http://127.0.0.1:{puerto}")
        base, base_ro = bases
        aj = servidores[0].ajustes
        d = json.loads(urllib.request.urlopen(base + "/ajustes", timeout=2).read())
        assert d["habilitado"] and d["val"]["detector"] == "rojo" and d["perfiles"] == ["luz"]
        assert json.loads(urllib.request.urlopen(base + "/config", timeout=2).read())["ajustable"] is True
        assert pedir(base, {"valores": {"exposicion_us": 5000}}) == (200, {"ok": True, "aceptados": {"exposicion_us": 5000}, "rechazados": {}})
        assert aj.pendientes() == [("exposicion_us", 5000, "127.0.0.1")]
        codigo, r = pedir(base, {"valores": {"exposicion_us": 999999, "habilitar": True}})
        assert codigo == 400 and not r["ok"] and set(r["rechazados"]) == {"exposicion_us", "habilitar"}
        assert pedir(base, {"valores": {"exposicion_us": 5000}}, tipo="text/plain")[0] == 415   # formulario de otra página
        assert pedir(base, b"{no es json")[0] == 400
        assert pedir(base, {"valores": {"x": "y" * 5000}})[0] == 413
        assert pedir(base, {"perfil": "luz"})[0] == 200 and len(aj.pendientes()) == 3
        assert aj.pendientes() == [] and aj.valores["exposicion_us"] == 2000   # nada se aplicó sin el lazo
        #* Sólo lectura (--monitor-solo-lectura): no hay ajustes y el POST se rechaza.
        assert json.loads(urllib.request.urlopen(base_ro + "/ajustes", timeout=2).read()) == {"habilitado": False}
        assert pedir(base_ro, {"valores": {"exposicion_us": 5000}})[0] == 403
    finally:
        for srv in servidores:
            srv.detener()


def test_ajustes_en_vivo_cambio_de_objetivo():
    """El lazo aplica lo pedido: otro detector vuelve a BÚSQUEDA; λ y umbrales cambian sin reiniciar."""
    import argparse
    import main as programa
    from pt.ajustes import Ajustes
    from pt.control import ReferenciaVisual
    from pt.deteccion import DetectorLaserRojo, DetectorLuz

    class CamaraFalsa:
        pedidos = []

        def ajustar(self, **kw):
            self.pedidos.append(kw)

    Pp = Parametros()
    a = argparse.Namespace(detector="rojo")
    dets = programa.crear_detectores(Pp)
    assert set(dets) == set(programa.DETECTORES)                             # incluye los dos por forma (requieren OpenCV)
    ref = ReferenciaVisual(Pp, Geometria.desde_parametros(Pp))
    sup = Supervisor(Pp.supervisor)
    sup.estado = Estado.SEGUIMIENTO
    cam = CamaraFalsa()
    aj = Ajustes(programa.lista_de_ajustes(a, Pp, con_camara=True))
    vivo = programa.AjustesEnVivo(aj, a, Pp, cam, dets, ref, sup)
    rls_antes = ref.est.eu.rls

    assert aj.pedir({"lam": 0.5})[1]                                         # bajo el piso de λ: rechazado
    aj.pedir({"lam": 0.9, "rojo.v_umbral": 165, "exposicion_us": 4000, "color_rojo": 2.4, "feedforward": True,
              "sigma_min_deg": 0.3})
    det = vivo.aplicar(dets["rojo"], 1.0)
    assert det is dets["rojo"] and sup.estado == Estado.SEGUIMIENTO          # nada de esto interrumpe el seguimiento
    assert Pp.prediccion.lam == 0.9 and ref.est.eu.rls is rls_antes and ref.est.eu.rls.lam == 0.9 and ref.est.ew.rls.lam == 0.9
    assert Pp.deteccion_roja.v_umbral == 165 and Pp.lazo.usar_feedforward is True
    assert ref.est.eu.sigma_min == 0.3 and ref.est.ew.sigma_min == 0.3
    assert {"exposicion_us": 4000} in cam.pedidos and {"ganancias_color": (2.4, Pp.captura.ganancias_color[1])} in cam.pedidos
    assert aj.valores["lam"] == 0.9 and aj.valores["exposicion_us"] == 4000

    aj.pedir({"detector": "avion_rojo", "avion_rojo.min_pix": 12})           # avión por color (restituido 19-11)
    det = vivo.aplicar(det, 1.5)
    assert det is dets["avion_rojo"] and Pp.deteccion_avion.min_pix == 12
    aj.pedir({"detector": "avion", "avion.contraste_min": 40, "avion.polaridad": "claro"})
    det = vivo.aplicar(det, 2.0)
    assert det is dets["avion"] and a.detector == "avion" and det.p is Pp.forma_avion
    assert Pp.forma_avion.contraste_min == 40 and Pp.forma_avion.polaridad == "claro"
    assert aj.pedir({"avion.polaridad": "rojo"})[1]                          # opción inexistente: rechazada
    assert sup.estado == Estado.BUSQUEDA and "cambio de objetivo" in sup.bitacora[-1][3]
    assert ref.est.eu.rls is not rls_antes and ref.est.eu.rls.lam == 0.9     # estimador nuevo, con el λ vigente
    assert ref.est.eu.sigma_min == 0.3                                       # y con el piso de gating vigente

    #! Si la cámara rechaza un control, el lazo sigue y el valor anterior queda vigente.
    def falla(**kw):
        raise RuntimeError("control rechazado")
    cam.ajustar = falla
    aj.pedir({"ganancia": 3.0})
    assert vivo.aplicar(det, 3.0) is det and aj.valores["ganancia"] == Pp.captura.ganancia


def test_registro_se_parte_en_tramos_por_detector_y_feedforward():
    """Una corrida con cambios desde el tablero se analiza por tramos (herramientas/analizar_registro.py)."""
    from herramientas.analizar_registro import partir_en_tramos
    filas = ([{"detector": "rojo", "ff": "0"}] * 5 + [{"detector": "avion", "ff": "0"}] * 7
             + [{"detector": "avion", "ff": "1"}] * 4)
    assert partir_en_tramos(filas) == [(0, 5, "rojo", 0), (5, 12, "avion", 0), (12, 16, "avion", 1)]
    #* Registros anteriores al 17-11 no traen esas columnas: quedan como un solo tramo.
    assert partir_en_tramos([{"valido": "1"}] * 9) == [(0, 9, "", None)]
    from pt.registro import COLUMNAS
    assert {"detector", "exp_us", "ganancia", "lam", "ff"} <= set(COLUMNAS)


def test_ganancias_sim_y_comparacion_por_grupos():
    """--ganancias-sim cambia sólo el PI simulado; el grupo A de la comparación es el de config.h."""
    from pt.enlace import EnlaceSimulado
    from herramientas.comparar_ganancias_ff import GRUPOS, mejora
    ganancias = lambda enl: [(c.kp, c.ki) for c in enl.ctl]
    assert ganancias(EnlaceSimulado(Parametros())) == [GRUPOS["A"]["pan"], GRUPOS["A"]["tilt"]]
    b = GRUPOS["B"]
    enl = EnlaceSimulado(Parametros(), kp=(b["pan"][0], b["tilt"][0]), ki=(b["pan"][1], b["tilt"][1]))
    assert ganancias(enl) == [(5.0, 6.25), (20.0, 100.0)]
    import main as programa
    argv, sys.argv = sys.argv, ["main.py", "--enlace", "simulado", "--ganancias-sim", "5", "6.25", "20", "100"]
    try:
        assert programa.argumentos().ganancias_sim == [5.0, 6.25, 20.0, 100.0]
    finally:
        sys.argv = argv
    casos = {("simulado", "A", 0): {"res": {"e_pan": 3.0}}, ("simulado", "A", 1): {"res": {"e_pan": 0.5}}}
    assert mejora(casos, "simulado", "A", "e_pan") == 6.0
    assert mejora(casos, "medido", "A", "e_pan") is None          # sin datos de laboratorio todavía


def test_fijar_ganancias_confirma_con_la_respuesta_del_firmware():
    """herramientas/fijar_ganancias.py: manda 'k <eje> <Kp> <Ki>' y exige la confirmación del ESP32."""
    from herramientas.fijar_ganancias import fijar

    class SerialFalso:
        def __init__(self, responde):
            self.responde, self.tx, self.rx = responde, b"", b""

        def reset_input_buffer(self):
            self.rx = b""

        def write(self, b):
            self.tx += b
            if self.responde:                # igual que aviso() en src/main.cpp, comando k
                _, eje, kp, ki = b.decode().split()
                self.rx = f"# {eje}: Kp={float(kp):.3f} 1/s  Ki={float(ki):.3f} 1/s^2\r\n".encode()

        def read(self, n):
            b, self.rx = self.rx, b""
            return b

    s = SerialFalso(True)
    assert fijar(s, "pan", 5.0, 6.25, espera=0.02) and s.tx == b"k pan 5 6.25\n"
    assert not fijar(SerialFalso(False), "tilt", 20.0, 100.0, espera=0.02)     # main.py corriendo: sin respuesta


def _seguir(pp, medicion, n=200, piso=0.1):
    """Estimador2D + Supervisor sobre medicion(k) -> (pan, tilt). Devuelve la lista de (Estimacion, estado)."""
    from pt.prediccion import Estimador2D
    est, sup, salida = Estimador2D(pp, sigma_min=piso), Supervisor(Parametros().supervisor), []
    for k in range(n):
        t = k / 80.0
        e = est.actualizar_xy(t, True, *medicion(k), t + 0.02)
        salida.append((e, sup.paso(t, True, e.confianza)))
    return est, salida


def test_reinicio_informado_no_pasa_por_perdida():
    """Tras los rechazos, el estimador nuevo parte con esas mediciones: confianza > 0 y sin PÉRDIDA."""
    salto = lambda k: (15.0 * k / 80 + (3.0 if k >= 100 else 0.0), 5.0 * k / 80)      # salto real de 3° en pan
    pp = Parametros().prediccion
    assert pp.reinicio_informado and pp.gating_conjunto
    est, s = _seguir(pp, salto)
    estados = [(e.estado_u, e.estado_w) for e, _ in s[100:104]]
    assert estados == [("rechazada", "rechazada")] * 3 + [("reinicio", "aceptada")]   # pan se reinicia; tilt sigue
    assert all(e.confianza > 0.5 for e, _ in s[10:]) and all(st != Estado.PERDIDA for _, st in s)
    assert est.eu.rls.listo() and est.ew.rls.n_valid > 100                             # tilt conserva su historia
    assert abs(s[110][0].u - (15.0 * (110 / 80 + 0.02) + 3.0)) < 0.05                  # ya sigue la trayectoria nueva
    assert abs(s[104][0].vu - 15.0) < 1.0                                              # y la velocidad (ω_ff) no se corta

    #* Con los cambios apagados se reproduce lo anterior: estimador desde cero, confianza 0 y PÉRDIDA.
    pp = Parametros().prediccion
    pp.reinicio_informado, pp.gating_conjunto, pp.gracia_gating = False, False, 0
    _, s = _seguir(pp, salto)
    assert s[103][0].estado_u == "reinicio" and s[103][0].confianza == 0.0
    assert any(st == Estado.PERDIDA for _, st in s[100:110])


def test_gating_conjunto_y_piso():
    """Decisión única para los dos ejes, sin estrechar el umbral: cada eje conserva k·max(σ, piso)."""
    pp = Parametros().prediccion
    k_g, piso = pp.k_gating, 0.1
    recta = lambda k: (15.0 * k / 80, 5.0 * k / 80)                # sin ruido: σ ≈ 0, manda el piso

    def con_desvio(dp, dt):
        return lambda k: (recta(k)[0] + (dp if k == 100 else 0.0), recta(k)[1] + (dt if k == 100 else 0.0))

    #* Aberrante sólo en tilt: se rechaza la medición completa, y pan no la incorpora.
    est, s = _seguir(pp, con_desvio(0.0, 1.1 * k_g * piso), n=101)
    assert (s[100][0].estado_u, s[100][0].estado_w) == ("rechazada", "rechazada") and s[100][0].d_gating > 1.0
    assert abs(est.eu.t_ult_valida - 99 / 80) < 1e-9 and 0.5 < s[100][0].confianza < 1.0
    #* Justo bajo el umbral de un eje, o en diagonal bajo el umbral de cada eje: se acepta (como antes).
    for dp, dt in ((0.9 * k_g * piso, 0.0), (0.9 * k_g * piso, 0.9 * k_g * piso)):
        _, s = _seguir(pp, con_desvio(dp, dt), n=101)
        assert s[100][0].estado_u == "aceptada" and 0.85 < s[100][0].d_gating < 1.0
    #* El piso se puede cambiar en caliente (tablero): con el doble, el mismo aberrante se acepta.
    _, s = _seguir(pp, con_desvio(0.0, 1.1 * k_g * piso), n=101, piso=2 * piso)
    assert s[100][0].estado_w == "aceptada"
    #* La confianza mira los dos ejes: si tilt no está listo, es 0 aunque pan lo esté.
    est, s = _seguir(pp, recta, n=50)
    est.ew.reiniciar()
    assert est.actualizar_xy(50 / 80, True, *recta(50)).confianza == 0.0


def test_oclusion_tope_de_aceleracion():
    """t_acel_max_s > 0: pasado ese tiempo sin medición se extrapola en línea recta, sin escalón."""
    from pt.prediccion import EstimadorEje
    parabola = lambda t: 2.0 + 10.0 * t + 40.0 * t * t             # aceleración de 80 °/s²
    pp = Parametros().prediccion
    assert pp.t_acel_max_s == 0.0                                   # apagado por defecto (ver parametros.py)

    def estimador(tope):
        p = Parametros().prediccion
        p.t_acel_max_s = tope
        e = EstimadorEje(p, sigma_min=0.1)
        for k in range(80):
            e.actualizar(k / 80.0, parabola(k / 80.0), True)
        return e, 79 / 80.0

    e, t0 = estimador(0.0)                                          # sin tope: la parábola completa
    assert abs(e.predecir(t0 + 0.3) - parabola(t0 + 0.3)) < 0.02
    e, t0 = estimador(0.04)
    assert abs(e.predecir(t0 + 0.03) - parabola(t0 + 0.03)) < 0.01  # dentro del tope: igual que antes
    v = e.velocidad(t0 + 0.04)
    assert abs(v - (10.0 + 80.0 * (t0 + 0.04))) < 0.5 and e.velocidad(t0 + 0.3) == v      # velocidad congelada
    p = [e.predecir(t0 + s) for s in (0.04, 0.10, 0.20, 0.30)]
    assert abs((p[1] - p[0]) - v * 0.06) < 1e-9 and abs((p[3] - p[2]) - v * 0.10) < 1e-9  # recta desde el tope
    assert abs(e.predecir(t0 + 0.04 + 1e-6) - e.predecir(t0 + 0.04 - 1e-6) - v * 2e-6) < 1e-6   # sin escalón de posición


def test_ajustes_en_vivo_del_predictor():
    """El tablero puede apagar cada cambio del 17-11 sin reiniciar main.py."""
    import argparse
    import main as programa
    from pt.ajustes import Ajustes
    from pt.control import ReferenciaVisual
    Pp = Parametros()
    a = argparse.Namespace(detector="rojo")
    ref = ReferenciaVisual(Pp, Geometria.desde_parametros(Pp))
    sup = Supervisor(Pp.supervisor)
    aj = Ajustes(programa.lista_de_ajustes(a, Pp, con_camara=False))
    vivo = programa.AjustesEnVivo(aj, a, Pp, None, {"rojo": DetectorLaser(Pp.deteccion)}, ref, sup)
    aceptados, rechazados = aj.pedir({"reinicio_informado": False, "gating_conjunto": False, "t_acel_max_s": 0.05})
    assert not rechazados
    vivo.aplicar(None, 1.0)
    pr = ref.est.pp
    assert (pr.reinicio_informado, pr.gating_conjunto, pr.t_acel_max_s) == (False, False, 0.05)
    assert aj.pedir({"t_acel_max_s": 0.5})[1]                       # fuera de rango
    from pt.registro import COLUMNAS
    assert {"gating_d", "sigma_pan", "sigma_tilt"} <= set(COLUMNAS)


#* Figura SÓLO para las pruebas (una flecha): no es una plantilla del producto. Las vistas del
#* avión se aprenden del avión real (formas.json); aquí se prueba el mecanismo con otra figura.
_FLECHA = np.array([(0.0, 1.0), (0.55, 0.25), (0.18, 0.25), (0.18, -1.0), (-0.18, -1.0), (-0.18, 0.25), (-0.55, 0.25)])


def _banco_con_flecha(ruta=None):
    from pt import formas as fm
    banco = fm.BancoDeFormas(ruta)
    banco.guardar("prueba_flecha", fm.descriptor(_FLECHA))
    return banco


def _cuadro_con(pol, tam, centro, giro=0.4, aplastar=(1.0, 0.8), fondo=150, nivel=45, extra=()):
    """Cuadro Y de 640x480 con una figura oscura (y otras en `extra`) sobre un fondo claro con degradado."""
    import cv2
    from pt import formas as fm
    img = np.tile(np.linspace(fondo - 12, fondo + 12, 640, dtype=np.float32), (480, 1))
    px = fm.transformar(pol, tam, giro, (0.0, 0.0), aplastar)
    px += np.asarray(centro, dtype=np.float64) - np.asarray(fm.momentos(px)[1])     # centro de área en `centro`
    for p in (px,) + tuple(extra):
        cv2.fillPoly(img, [np.round(p * 16).astype(np.int32)], float(nivel), cv2.LINE_AA, 4)
    return np.clip(cv2.GaussianBlur(img, (0, 0), 0.8), 0, 255).astype(np.uint8)


def test_formas_descriptor_de_fourier_invariante():
    """pt/formas.py: el descriptor no cambia con posición, tamaño, giro ni inclinación de una figura plana."""
    from pt import formas as fm
    banco = _banco_con_flecha()
    avion = _FLECHA
    A, (cx, cy), C = fm.momentos(np.array([(0, 0), (2, 0), (2, 1), (0, 1)]))        # rectángulo de 2 x 1
    assert abs(A - 2) < 1e-12 and abs(cx - 1) < 1e-12 and abs(cy - 0.5) < 1e-12
    assert abs(C[0, 0] - 4 / 12) < 1e-12 and abs(C[1, 1] - 1 / 12) < 1e-12 and abs(C[0, 1]) < 1e-12
    for tam, giro, centro, aplastar in ((40, 0.3, (100, 50), (1, 1)), (300, 2.1, (-20, 900), (1, 1)),
                                        (120, 4.0, (0, 0), (0.4, 1.0)), (80, 1.0, (5, 5), (1.0, 0.5))):
        d = fm.descriptor(fm.transformar(avion, tam, giro, centro, aplastar))
        assert fm.distancia(d, banco.plantillas["prueba_flecha"]) < 0.02
    assert fm.distancia(fm.descriptor(avion[::-1]), banco.plantillas["prueba_flecha"]) < 0.01   # sentido de recorrido
    elipse = fm.transformar(fm.poligono("circulo"), 100, 0.7, (0, 0), (1.0, 0.35))
    assert fm.distancia(fm.descriptor(elipse), banco.plantillas["circulo"]) < 0.01            # toda elipse es un círculo inclinado
    assert abs(fm.alargamiento(elipse) - 1 / 0.35) < 0.02
    cuadrado = np.array([(0, 0), (1, 0), (1, 1), (0, 1)], dtype=float)
    assert fm.distancia(fm.descriptor(cuadrado), banco.plantillas["circulo"]) > 0.10
    assert fm.distancia(fm.descriptor(cuadrado), banco.plantillas["prueba_flecha"]) > 0.30
    assert fm.distancia(banco.plantillas["prueba_flecha"], banco.plantillas["circulo"]) > 0.40
    assert banco.mejor(fm.descriptor(fm.transformar(avion, 90, 1.2)), ("prueba",))[0] == "prueba_flecha"
    #* Las incorporadas son sólo siluetas GEOMÉTRICAS, para el objeto no identificado: ninguna es
    #* un avión (las vistas del avión se aprenden). Y cada una debe quedar lejos de las demás, o el
    #* nombre que informa el detector no significa nada.
    assert set(fm.INCORPORADAS) == {"circulo", "triangulo", "cuadrado", "pentagono", "hexagono", "estrella"}
    assert not any(n.startswith("avion") for n in fm.INCORPORADAS)   # no hay aviones genéricos incorporados
    assert fm.distancia(fm.descriptor(cuadrado), banco.plantillas["cuadrado"]) < 0.01   # el cuadrado de arriba
    for n in ("triangulo", "cuadrado", "estrella"):                  # las que se distinguen con ruido real
        otras = [fm.distancia(banco.plantillas[n], banco.plantillas[m]) for m in fm.INCORPORADAS if m != n]
        assert min(otras) > 0.10, (n, min(otras))
    assert banco.mejor(fm.descriptor(avion), ("avion",)) == (None, math.inf)   # sin vistas aprendidas del avión


def test_banco_de_formas_aprende_y_guarda():
    """El banco parte sin vistas del avión; las aprendidas se guardan en formas.json y se vuelven a leer."""
    import tempfile
    from pt import formas as fm
    ruta = os.path.join(tempfile.mkdtemp(), "formas.json")
    banco = fm.BancoDeFormas(ruta)
    assert banco.de_la_familia("avion") == {}                        # nada incorporado: hay que aprender
    d = fm.descriptor(_FLECHA) * 1.1
    banco.guardar("avion_lado", d)
    otro = fm.BancoDeFormas(ruta)                                    # se vuelve a leer del archivo
    assert set(otro.de_la_familia("avion")) == {"avion_lado"} and "avion_lado" in otro.aprendidas
    assert np.allclose(otro.plantillas["avion_lado"], d, atol=1e-5)
    assert set(otro.de_la_familia("circulo")) == {"circulo"}        # otra familia: sin cambios
    try:
        banco.guardar("../fuera", d)
        assert False
    except ValueError:
        pass


def test_detector_por_forma_reconoce_lo_aprendido():
    """DetectorForma: encuentra la figura aprendida entre otras, sin usar color, y no inventa detecciones."""
    import dataclasses
    from pt import formas as fm
    from pt.deteccion import DetectorForma
    Pp = Parametros()
    banco = _banco_con_flecha()
    det = DetectorForma(dataclasses.replace(Pp.forma_avion, formas=("prueba",)), banco)
    ovni = DetectorForma(Pp.forma_ovni, banco)
    cuadrado = np.array([(-1, -1), (1, -1), (1, 1), (-1, 1)], dtype=float)
    otra = fm.transformar(cuadrado, 80, 0.0, (105.0, 85.0), (1.0, 0.55))       # otra figura oscura: no es la flecha
    rng = np.random.default_rng(2)
    for _ in range(8):                                               # la flecha, girada y de distinto tamaño, junto a un rectángulo
        c = (float(rng.uniform(260, 520)), float(rng.uniform(200, 380)))
        img = _cuadro_con(_FLECHA, float(rng.uniform(80, 130)), c, giro=float(rng.uniform(0, 6.28)), extra=(otra,))
        det.reiniciar()
        r = det.procesar(img, usar_ventana=False)                    # sólo recibe el plano Y
        assert r.valido and r.forma == "prueba_flecha" and r.dist <= det.p.dist_max
        assert np.hypot(r.u - c[0], r.w - c[1]) < 3.0
    img = _cuadro_con(cuadrado, 80, (105.0, 85.0), giro=0.0, aplastar=(1.0, 0.55))
    det.reiniciar()
    r = det.procesar(img, usar_ventana=False)                        # sin la flecha: no hay detección válida
    assert not r.valido and "ninguna figura parecida" in r.motivo
    img = _cuadro_con(fm.poligono("circulo"), 70, (320.0, 240.0), aplastar=(1.0, 0.5))
    r = ovni.procesar(img, usar_ventana=False)
    assert r.valido and r.forma == "circulo" and np.hypot(r.u - 320, r.w - 240) < 2.0
    det.reiniciar()
    r = det.procesar(img, usar_ventana=False)                        # un disco no es la flecha
    assert not r.valido and "ninguna figura parecida" in r.motivo
    #* En SEGUIMIENTO trabaja en la ventana alrededor de la detección anterior.
    img = _cuadro_con(_FLECHA, 100, (400.0, 260.0))
    det.reiniciar()
    r1 = det.procesar(img, usar_ventana=True)
    r2 = det.procesar(img, usar_ventana=True)
    assert r1.valido and r2.valido and abs(r1.u - r2.u) < 0.5 and abs(r1.w - r2.w) < 0.5
    #* Sin vistas aprendidas del avión no hay detección, y se dice por qué; aun así la figura se
    #* mide, que es lo que usa aprender_forma.py para aprender la PRIMERA vista.
    sin = DetectorForma(Pp.forma_avion)
    r = sin.procesar(img, usar_ventana=False)
    assert not r.valido and "sin plantillas de avion" in r.motivo
    sin.detalle = []
    for con, g, signo in sin._contraste(np.ascontiguousarray(img), 1):
        sin._candidatos_de(con, 1, 0, 0, img.shape, g, signo)
    assert sin.detalle and fm.distancia(sin.detalle[0]["descriptor"], banco.plantillas["prueba_flecha"]) < sin.p.dist_max


def test_fuente_sintetica_con_silueta():
    """--objeto circulo: la fuente dibuja una silueta sin color y su centro de área es la verdad."""
    from pt.deteccion import DetectorForma, DetectorLaserRojo
    Pp = Parametros()
    src = FuenteSintetica(640, 480, 80, 0.2, objeto="circulo", fondo=150, oclusiones=(), falsos=())
    det, rojo = DetectorForma(Pp.forma_ovni), DetectorLaserRojo(Pp.deteccion_roja)
    for c in src:
        r = det.procesar(c.img, usar_ventana=True, v=c.v)
        assert r.valido and np.hypot(r.u - c.verdad[0], r.w - c.verdad[1]) < 1.5
        assert not rojo.procesar(c.img, usar_ventana=False, v=c.v).valido          # no hay nada rojo que detectar
    try:
        FuenteSintetica(640, 480, 80, 0.2, objeto="avion")                         # el avión ya no se simula
        assert False
    except KeyError:
        pass


def test_cambiar_de_detector_trae_su_perfil():
    """Elegir otro detector en el tablero aplica el perfil de ese objetivo; lo escrito en el pedido manda."""
    from pt.ajustes import perfil_de
    aj = _ajustes_de_prueba()
    assert perfil_de(aj.perfiles, "luz") == "luz" and perfil_de(aj.perfiles, "avion") is None
    assert perfil_de({"otro": {"detector": "rojo"}, "laser": {"detector": "rojo"}}, "rojo") == "laser"
    ok, mal = aj.pedir({"detector": "luz"}, "tablero")
    assert ok == {"detector": "luz", "exposicion_us": 3000} and mal == {}
    pend = aj.pendientes()
    assert [p[0] for p in pend] == ["detector", "exposicion_us", "_perfil"] and pend[-1][1] == "luz"
    for clave, valor, origen in pend:
        aj.confirmar(clave, valor, origen)
    assert aj.perfil_activo == "luz" and not aj.perfil_modificado
    assert aj.pedir({"detector": "luz"})[0] == {"detector": "luz"}           # mismo detector: no se repone el perfil
    aj.pendientes()
    aj.confirmar("detector", "rojo")
    assert aj.pedir({"detector": "luz", "exposicion_us": 5000})[0] == {"detector": "luz", "exposicion_us": 5000}
    aj.pendientes()
    assert aj.pedir({"detector": "avion"})[0] == {"detector": "avion"}       # sin perfil para ese detector: sólo cambia
    aj.pendientes()
    aj.detector_trae_perfil = False                                          # main.py --sin-perfil
    assert aj.pedir({"detector": "luz"})[0] == {"detector": "luz"}
    assert aj.pedir_perfil("luz")[0] == {"detector": "luz", "exposicion_us": 3000}   # el botón de perfil sigue igual


def test_perfil_del_avion_completo_y_dentro_de_rango():
    """El perfil «avion» cabe en los rangos del tablero y, al elegir el detector, repone cámara, umbrales y λ."""
    import argparse
    import json
    import main as programa
    from pt.ajustes import Ajustes
    from pt.control import ReferenciaVisual
    from pt.parametros import PERFILES

    class CamaraFalsa:
        def __init__(self):
            self.pedidos = []

        def ajustar(self, **kw):
            self.pedidos.append(kw)

    Pp = Parametros()
    a = argparse.Namespace(detector="rojo", exposicion=None, ganancia=None)
    aj = Ajustes(programa.lista_de_ajustes(a, Pp, con_camara=True), PERFILES)      # sin archivo: la tabla de parametros.py
    for clave, valor in PERFILES["avion"].items():
        assert clave in aj.specs and aj.validar(clave, valor)[0], clave
    with open(programa.RUTA_PERFILES, encoding="utf-8") as f:
        del_archivo = json.load(f).get("avion", {})
    for clave, valor in del_archivo.items():                                       # lo que el equipo regrabe debe seguir en rango
        assert clave not in aj.specs or aj.validar(clave, valor)[0], clave
    #* Los valores por defecto del detector son los del perfil: las herramientas (sin tablero) miden lo mismo.
    for clave, valor in PERFILES["avion"].items():
        if clave.startswith("avion.") and clave != "avion.salto_activo":
            assert getattr(Pp.forma_avion, clave.split(".", 1)[1]) == valor, clave

    dets = programa.crear_detectores(Pp)
    ref = ReferenciaVisual(Pp, Geometria.desde_parametros(Pp))
    sup = Supervisor(Pp.supervisor)
    cam = CamaraFalsa()
    vivo = programa.AjustesEnVivo(aj, a, Pp, cam, dets, ref, sup)
    aj.pedir({"lam": 0.9, "avion.alargamiento_max": 3.0, "avion.dist_max": 0.4, "ganancia": 1.5})   # lo que dejó otro objetivo
    det = vivo.aplicar(dets["rojo"], 1.0)
    assert Pp.forma_avion.alargamiento_max == 3.0 and ref.est.eu.rls.lam == 0.9
    aj.pedir({"detector": "avion"}, "tablero")
    det = vivo.aplicar(det, 2.0)
    assert det is dets["avion"] and aj.perfil_activo == "avion" and not aj.perfil_modificado
    assert {"exposicion_us": 8000} in cam.pedidos and cam.pedidos[-3:] != [] and {"ganancia": 4.0} in cam.pedidos
    assert Pp.forma_avion.alargamiento_max == 8.0 and Pp.forma_avion.dist_max == 0.18 and Pp.forma_avion.contraste_min == 12
    assert ref.est.eu.rls.lam == 0.80 and ref.est.ew.rls.lam == 0.80 and aj.valores["ganancia"] == 4.0


def test_perfil_al_partir_respeta_la_linea_de_comandos():
    """Al partir con la cámara, el perfil fija exposición y ganancia antes de abrirla; lo dado por comando manda."""
    import argparse
    import json
    import main as programa
    with open(programa.RUTA_PERFILES, encoding="utf-8") as f:
        perfil = json.load(f)["avion"]
    Pp = Parametros()
    nombre, excluir = programa.perfil_de_inicio(argparse.Namespace(detector="avion", exposicion=None, ganancia=None), Pp)
    assert nombre == "avion" and excluir == ()
    assert Pp.captura.exposicion_us == perfil["exposicion_us"] and Pp.captura.ganancia == perfil["ganancia"]
    Pp = Parametros()
    Pp.captura.exposicion_us = 4000                                           # --exposicion 4000
    nombre, excluir = programa.perfil_de_inicio(argparse.Namespace(detector="avion", exposicion=4000, ganancia=None), Pp)
    assert excluir == ("exposicion_us",) and Pp.captura.exposicion_us == 4000 and Pp.captura.ganancia == perfil["ganancia"]
    assert programa.perfil_de_inicio(argparse.Namespace(detector="brillo", exposicion=None, ganancia=None), Parametros())[0] is None



def test_detector_avion_rojo():
    from pt.deteccion import DetectorAvionRojo
    det = DetectorAvionRojo(Parametros())
    v = np.full((240, 320), 128, dtype=np.uint8)
    v[118:123, 158:163] = 220                    # mancha roja de 5x5 en el plano V (media resolución)
    r = det.procesar(None, usar_ventana=False, v=v)
    assert r.valido and abs(r.u - 320) < 1.5 and abs(r.w - 240) < 1.5   # centro en el cuadro completo
    assert not det.procesar(None, usar_ventana=False, v=np.full((240, 320), 128, np.uint8)).valido
    #* Su perfil existe, se encuentra por el nombre del detector y todos sus valores pasan la validación.
    import argparse
    import main as programa
    from pt.ajustes import Ajustes, perfil_de
    from pt.parametros import PERFILES
    aj = Ajustes(programa.lista_de_ajustes(argparse.Namespace(detector="rojo"), Parametros(), con_camara=True), PERFILES)
    assert perfil_de(aj.perfiles, "avion_rojo") == "avion_rojo"
    assert all(c in aj.specs and aj.validar(c, v)[0] for c, v in PERFILES["avion_rojo"].items())
    assert perfil_de(aj.perfiles, "avion") == "avion"                     # el del avión por forma no cambia


# ---------------------------------------------------------------------------
# Mando desde el tablero (19-11-2026): ESP32 de mentira que respeta las reglas del firmware
# ---------------------------------------------------------------------------
class _ESP32Falso:
    """Puerto serie que se comporta como el firmware esp32_pan_tilt en lo que importa al mando:
    telemetría sólo mientras recibe tramas, consola de texto IGNORADA con el enlace activo
    (ENLACE_ACTIVO_MS), watchdog de consignas y los comandos p, k, z y t."""

    def __init__(self, activo_s=0.25):
        import threading
        self.activo_s = activo_s
        self.estado, self.fallas = 0, 0
        self.gan = {"pan": [3.0, 2.25], "tilt": [10.0, 25.0]}
        self.t_trama, self.t_consigna, self.t_tel = None, 0.0, 0.0
        self.rx, self.tx, self.linea = bytearray(), bytearray(), bytearray()
        self.tramas, self.aceptadas, self.ignoradas = [], [], []
        self.ref, self.seq = [0.0, 0.0], 0
        self._lock = threading.Lock()

    def _activo(self):
        import time as _t
        return self.t_trama is not None and (_t.monotonic() - self.t_trama) < self.activo_s

    def _generar(self):
        import time as _t
        ahora = _t.monotonic()
        with self._lock:
            if self.estado == 2 and ahora - self.t_consigna > 0.1:
                self.estado = 1                              # watchdog: sin consigna -> RETENCION
            if self._activo() and ahora - self.t_tel >= 0.005:
                self.t_tel, self.seq = ahora, (self.seq + 1) & 0xFF
                self.tx += trama_telemetria(self.seq, Telemetria(int(ahora * 1e6) & 0xFFFFFFFF, self.ref[0], self.ref[1],
                                                                 self.ref[0], self.ref[1], 0, 0, self.estado, self.fallas, 0))

    @property
    def in_waiting(self):
        self._generar()
        return len(self.tx)

    def read(self, n):
        import time as _t
        self._generar()
        with self._lock:
            if self.tx:
                out = bytes(self.tx[:n])
                del self.tx[:n]
                return out
        _t.sleep(0.002)
        return b""

    def write(self, b):
        import time as _t
        with self._lock:
            self.rx += b
            while self.rx:
                if self.rx[0] == 0xAA:
                    seq, tipo, carga, resto = leer_trama(bytes(self.rx))
                    if seq is None and len(resto) == len(self.rx):
                        return
                    self.rx = bytearray(resto)
                    if seq is not None:
                        self.t_trama = _t.monotonic()
                        self.tramas.append((self.t_trama, tipo, carga))
                        self._trama(tipo, carga)
                    continue
                c = self.rx.pop(0)
                if c in (10, 13):
                    if self.linea:
                        texto = self.linea.decode()
                        self.linea.clear()
                        if self._activo():
                            self.ignoradas.append(texto)          # el firmware la descarta
                        else:
                            self.aceptadas.append((_t.monotonic(), texto))
                            self._texto(texto.split())
                else:
                    self.linea.append(c)

    def _trama(self, tipo, carga):
        import time as _t
        from pt.enlace import CMD_RETENER
        if tipo == TIPO_COMANDO:
            if carga[0] == CMD_HABILITAR:
                self.estado, self.fallas = 1, 0
            elif carga[0] == CMD_DESHABILITAR:
                self.estado = 0
            elif carga[0] == CMD_RETENER and self.estado == 2:
                self.estado = 1
        elif tipo == TIPO_CONSIGNA_THETA and self.estado in (1, 2):
            self.estado, self.t_consigna = 2, _t.monotonic()
            self.ref = list(struct.unpack("<ffff", carga)[:2])

    def _texto(self, p):
        if p[0] == "p":
            for eje in ("pan", "tilt"):
                self.tx += (f"#  {eje:<4s} med=  +0.000 ref=  +0.000 w=  +0.00 pasos=  +0.000 raw=  10 cero=  10 "
                            f"Kp={self.gan[eje][0]:.2f} Ki={self.gan[eje][1]:.2f} st=0x20 i2c_err=0 EN={int(self.estado in (1, 2))}\n").encode()
        elif p[0] == "k":
            self.gan[p[1]] = [float(p[2]), float(p[3])]
            self.tx += f"# {p[1]}: Kp={float(p[2]):.3f} 1/s  Ki={float(p[3]):.3f} 1/s^2\n".encode()
        elif p[0] == "z":
            self.tx += (b"# cero fijado y GUARDADO\n" if self.estado == 0 else b"# z: primero 'e 0' (deshabilitado)\n")
        elif p[0] == "t":
            self.tx += (f"# prueba de signos {p[1]}: ordenado +3.00 deg | sensor +3.01 deg\n".encode() if self.estado == 1
                        else b"# t: primero 'e 1' (estado RETENCION)\n")

    def close(self):
        pass


def _esperar(cond, t_max=2.0):
    import time as _t
    fin = _t.monotonic() + t_max
    while _t.monotonic() < fin:
        if cond():
            return True
        _t.sleep(0.005)
    return False


def test_mando_ventana_de_consola_respeta_el_silencio():
    """Ganancias por la consola del firmware: el enlace calla lo necesario, la línea se acepta y todo sigue solo."""
    import time as _t
    esp = _ESP32Falso(activo_s=0.25)
    enl = EnlaceTrama(P.enlace, habilitar=False, puerto_serie=esp, silencio_consola_s=0.30)
    try:
        assert _esperar(lambda: enl.telemetria is not None) and enl.ok() and not enl.puede_mover
        #* Escrita sin esperar, con el enlace activo, el firmware la descarta: por eso existe la ventana.
        esp.write(b"k pan 9 9\n")
        assert esp.ignoradas == ["k pan 9 9"] and esp.gan["pan"] == [3.0, 2.25]
        ok, _ = enl.fijar_ganancias("pan", 5.0, 6.25)
        assert ok and enl.consola_pendiente
        siempre_ok, t0 = True, _t.monotonic()
        while enl.consola_pendiente and _t.monotonic() - t0 < 3.0:
            enl.enviar_consigna(0.0, 0.0)                    # lo que hace el lazo en cada cuadro
            siempre_ok = siempre_ok and enl.ok()             # el silencio de la ventana no es "enlace caído"
            _t.sleep(0.005)
        assert not enl.consola_pendiente and not enl.en_consola and siempre_ok
        (t_linea, linea), = esp.aceptadas
        assert linea.startswith("k pan 5.0000 6.2500") and esp.gan["pan"] == [5.0, 6.25]
        antes = [t for (t, _, _) in esp.tramas if t < t_linea]
        assert t_linea - max(antes) >= 0.25                  # calló más que ENLACE_ACTIVO antes de escribir
        assert _esperar(lambda: enl.ganancias.get("pan") == (5.0, 6.25))   # leída de la respuesta del firmware
        assert any(x.startswith("> k pan") for x in enl.textos)
        n = len(esp.tramas)
        enl.enviar_consigna(0.0, 0.0)
        _t.sleep(0.25)
        enl.enviar_consigna(0.0, 0.0)
        assert len(esp.tramas) > n and enl.ok()              # el enlace binario se retomó solo
        assert not enl.consola("x\ny")[0] and not enl.consola("á")[0] and not enl.consola("")[0]
        #! Dos líneas seguidas: entre una y otra el enlace binario se retoma. Sin esa pausa el ESP32
        #! pasaría más de 5 s sin consignas y cortaría los drivers (DESHABILITAR_SIN_ENLACE_MS).
        assert enl.consola("p", 0.2)[0] and enl.consola("e", 0.2)[0]
        t0 = _t.monotonic()
        while enl.consola_pendiente and _t.monotonic() - t0 < 5.0:
            enl.enviar_consigna(0.0, 0.0)
            _t.sleep(0.005)
        (_, _), (t_p, l_p), (t_e, l_e) = esp.aceptadas
        assert l_p == "p" and l_e == "e" and not esp.ignoradas[1:]
        assert any(t_p < t < t_e for (t, _, _) in esp.tramas)   # hubo tramas entre las dos líneas
    finally:
        enl._corriendo = False


def test_mando_habilitar_cortar_y_latido():
    """Motores desde el tablero: habilitar manda consignas, cortar deja de mandarlas, y el latido mantiene la telemetría."""
    import time as _t
    esp = _ESP32Falso(activo_s=0.25)
    enl = EnlaceTrama(P.enlace, habilitar=False, puerto_serie=esp, silencio_consola_s=0.30)
    try:
        assert _esperar(lambda: enl.telemetria is not None)
        enl.enviar_consigna(5.0, 1.0)
        assert not any(tp == TIPO_CONSIGNA_THETA for (_, tp, _) in esp.tramas) and esp.estado == 0   # observar: ni una consigna
        assert enl.habilitar()[0] and enl.puede_mover
        assert _esperar(lambda: enl.telemetria.estado == 1)
        enl.enviar_consigna(5.0, 1.0)
        assert _esperar(lambda: enl.telemetria.estado == 2) and esp.ref == [5.0, 1.0] and not enl.en_falla()
        assert enl.deshabilitar()[0] and not enl.puede_mover
        assert _esperar(lambda: enl.telemetria.estado == 0)
        n = sum(tp == TIPO_CONSIGNA_THETA for (_, tp, _) in esp.tramas)
        enl.enviar_consigna(9.0, 9.0)
        assert sum(tp == TIPO_CONSIGNA_THETA for (_, tp, _) in esp.tramas) == n and not enl.en_falla()   # cortado no es falla
        _t.sleep(0.45)                                       # nadie manda nada: el ESP32 deja de enviar telemetría
        assert not enl.ok()
        t0 = _t.monotonic()
        while _t.monotonic() - t0 < 0.5:
            enl.latido()
            _t.sleep(0.01)
        assert enl.ok() and esp.estado == 0                  # el latido la recupera sin mover nada
    finally:
        enl._corriendo = False


def test_supervisor_sale_de_modo_seguro_sin_reiniciar():
    """MODO_SEGURO: con motores cortados se rearma solo cuando el enlace vuelve; con motores, sólo a mano."""
    Pp = Parametros()
    sup = Supervisor(Pp.supervisor, con_actuadores=True)
    for k in range(3):
        sup.paso(0.01 * k, False, 0.0, enlace_ok=True, homing_ok=True)
    assert sup.estado == Estado.BUSQUEDA
    sup.paso(0.1, False, 0.0, enlace_ok=False)
    assert sup.estado == Estado.MODO_SEGURO and sup.falla == "enlace caído"
    sup.paso(0.2, False, 0.0, enlace_ok=True, rearme_auto=False)
    sup.paso(5.0, False, 0.0, enlace_ok=True, rearme_auto=False)
    assert sup.estado == Estado.MODO_SEGURO                  # motores habilitados: no sale solo (D21)
    sup.paso(5.1, False, 0.0, enlace_ok=True, rearme_auto=True)
    sup.paso(5.5, False, 0.0, enlace_ok=False, rearme_auto=True)   # volvió a caer: el plazo parte de nuevo
    sup.paso(5.6, False, 0.0, enlace_ok=True, rearme_auto=True)
    sup.paso(6.5, False, 0.0, enlace_ok=True, rearme_auto=True)
    assert sup.estado == Estado.MODO_SEGURO
    sup.paso(6.7, False, 0.0, enlace_ok=True, rearme_auto=True)    # 1 s seguido sano
    assert sup.estado == Estado.INICIALIZACION and "causa despejada" in sup.bitacora[-1][3]
    sup.paso(6.8, False, 0.0, enlace_ok=False, falla_actuador=True)   # plazo de gracia: aún no se juzga
    assert sup.estado == Estado.INICIALIZACION
    sup.paso(7.05, False, 0.0, enlace_ok=True, homing_ok=True)        # repite el arranque
    sup.paso(7.06, False, 0.0, enlace_ok=True, homing_ok=True)
    assert sup.estado == Estado.BUSQUEDA
    #* Falla del ESP32 con motores: rearme manual. Si la causa sigue, vuelve a MODO_SEGURO y lo dice.
    sup.paso(8.0, False, 0.0, enlace_ok=True, falla_actuador=True)
    assert sup.estado == Estado.MODO_SEGURO and sup.rearmar(8.0)
    sup.paso(8.1, False, 0.0, enlace_ok=True, falla_actuador=True)    # la telemetría todavía trae el estado viejo
    assert sup.estado == Estado.INICIALIZACION
    sup.paso(8.4, False, 0.0, enlace_ok=True, falla_actuador=True)    # pasó el plazo y la falla sigue
    assert sup.estado == Estado.MODO_SEGURO and "ESP32" in sup.bitacora[-1][3]
    assert sup.rearmar(8.5)
    sup.paso(8.9, False, 0.0, enlace_ok=True, homing_ok=True, falla_actuador=False)
    sup.paso(9.0, False, 0.0, enlace_ok=True, homing_ok=True, falla_actuador=False)
    assert sup.estado == Estado.BUSQUEDA and not sup.rearmar(9.1)


def test_mando_valida_y_ejecuta_en_el_lazo():
    """pt/mando.py valida y encola; MandoEnVivo ejecuta: referencia manual, ganancias (simuladas) y grabación."""
    import csv
    import tempfile
    import main as programa
    from pt.control import ReferenciaVisual
    from pt.enlace import EnlaceSimulado
    from pt.mando import Mando, ACCIONES
    from pt.registro import Grabacion, COLUMNAS
    Pp = Parametros()
    m = Mando(Pp.lazo.lim_pan_deg, Pp.lazo.lim_tilt_deg)
    for malo in ({"accion": "apagar"}, {"accion": "ganancias", "eje": "pan", "kp": True, "ki": 1},
                 {"accion": "ganancias", "eje": "x", "kp": 1, "ki": 1}, {"accion": "ganancias", "eje": "pan", "kp": 1e9, "ki": 1},
                 {"accion": "referencia", "pan": 61.0, "tilt": 0}, {"accion": "referencia", "pan": float("nan"), "tilt": 0},
                 {"accion": "grabar", "etiqueta": "../x"}, {"accion": "habilitar", "de_mas": 1}, "habilitar", None):
        assert not m.pedir(malo)[0], malo
    assert m.pendientes() == [] and {"habilitar", "deshabilitar", "rearmar", "cero", "ganancias", "referencia", "grabar"} <= set(ACCIONES)
    assert {"kp_pan", "ki_pan", "kp_tilt", "ki_tilt", "manual", "experimento"} <= set(COLUMNAS)

    enl = EnlaceSimulado(Pp)
    enl.avanzar_hasta(1_000_000_000)
    sup = Supervisor(Pp.supervisor)
    sup.estado = Estado.SEGUIMIENTO
    ref = ReferenciaVisual(Pp, Geometria.desde_parametros(Pp))
    ref.ref_retencion = (40.0, 20.0)                         # referencia vieja del seguimiento
    det = DetectorLaser(Pp.deteccion)
    with tempfile.TemporaryDirectory() as d:
        grab = Grabacion(d)
        vivo = programa.MandoEnVivo(m, enl, sup, ref, grab)
        vivo.archivos = {}
        for pedido in ({"accion": "ganancias", "eje": "tilt", "kp": 20, "ki": 100}, {"accion": "referencia", "pan": 10, "tilt": -5},
                       {"accion": "grabar", "etiqueta": "B_con_ff"}, {"accion": "estado"}):
            assert m.pedir(pedido, "prueba")[0]
        vivo.aplicar(det, 1.0)
        assert vivo.manual == (10.0, -5.0) and enl.ganancias["tilt"] == (20.0, 100.0) and grab.activa
        est = vivo.estado()
        assert est["manual"] == [10.0, -5.0] and est["motores"] and est["grab"]["etiqueta"] == "B_con_ff" and len(est["hist"]) == 4
        assert "no hay ESP32" in est["hist"][-1][2]             # la consola no existe en el enlace simulado: se dice
        grab.fila(k=1, kp_tilt=20.0, manual=1, experimento=grab.etiqueta)
        m.pedir({"accion": "detener_grabacion"})
        m.pedir({"accion": "seguimiento"})
        vivo.aplicar(det, 2.0)
        assert vivo.manual is None and sup.estado == Estado.BUSQUEDA and not grab.activa
        (nombre, ruta, filas, etq), = grab.hechas
        assert nombre.startswith("exp_B_con_ff_") and filas == 1 and nombre in vivo.archivos
        with open(ruta, newline="") as f:
            fila, = list(csv.DictReader(f))
        assert fila["experimento"] == "B_con_ff" and fila["manual"] == "1" and float(fila["kp_tilt"]) == 20.0
        #* Habilitar parte reteniendo donde está la plataforma, no en la referencia vieja.
        enl.habilitar = lambda: (True, "ok")
        m.pedir({"accion": "habilitar"})
        vivo.aplicar(det, 3.0)
        assert ref.ref_retencion is None


def test_main_por_defecto_segun_el_equipo():
    """'python3 main.py' a secas: en la RPi, cámara + ESP32 + tablero sin fin; en el PC, sintética sin actuadores."""
    import argparse
    import importlib.util
    import main as programa
    base = dict(fuente=None, enlace=None, duracion=None, monitor=False, sin_monitor=False)
    real = importlib.util.find_spec
    try:
        importlib.util.find_spec = lambda nombre, *a, **k: None if nombre == "picamera2" else real(nombre, *a, **k)
        a = programa.resolver_por_defecto(argparse.Namespace(**base))
        assert (a.fuente, a.enlace, a.duracion, a.monitor) == ("sintetica", "nulo", 10.0, False)
        importlib.util.find_spec = lambda nombre, *a, **k: object() if nombre == "picamera2" else real(nombre, *a, **k)
        a = programa.resolver_por_defecto(argparse.Namespace(**base))
        assert (a.fuente, a.enlace, a.duracion, a.monitor, a.enlace_pedido) == ("camara", "trama", 0.0, True, None)
        a = programa.resolver_por_defecto(argparse.Namespace(**{**base, "sin_monitor": True, "duracion": 20.0, "enlace": "nulo"}))
        assert (a.fuente, a.enlace, a.duracion, a.monitor) == ("camara", "nulo", 20.0, False)
        a = programa.resolver_por_defecto(argparse.Namespace(**{**base, "enlace": "simulado"}))
        assert (a.fuente, a.enlace) == ("sintetica", "simulado")   # las herramientas de simulación siguen igual en la RPi
    finally:
        importlib.util.find_spec = real


# ---------------------------------------------------------------------------
# Detector rojo en modo "local" (01-12-2026): contraste con el entorno
# ---------------------------------------------------------------------------
def _pared_con_sombra(laser=None, led=None):
    """Pared de 640x480: mitad izquierda iluminada con tinte rojizo (Y=180, V=152), mitad derecha
    en sombra (Y=40, V=133). laser=(u, w, dV, dY): punto gaussiano. led=(u, w, dV): rojo sin brillo."""
    H, W = 480, 640
    y = np.full((H, W), 40.0, np.float32)
    y[:, :W // 2] = 180.0
    v = np.full((H // 2, W // 2), 133.0, np.float32)
    v[:, :W // 4] = 152.0
    rng = np.random.default_rng(1)
    y += rng.normal(0, 2, y.shape)
    v += rng.normal(0, 1, v.shape)
    for punto, con_brillo in ((laser, True), (led, False)):
        if punto is None:
            continue
        u, w, dv = punto[:3]
        yy, xx = np.mgrid[0:H, 0:W]
        g = np.exp(-((xx - u) ** 2 + (yy - w) ** 2) / (2 * 3.0 ** 2))
        if con_brillo:
            y += punto[3] * g
        vv, vx = np.mgrid[0:H // 2, 0:W // 2]
        v += dv * np.exp(-((2 * vx + 0.5 - u) ** 2 + (2 * vv + 0.5 - w) ** 2) / (2 * 3.0 ** 2))
    return np.clip(y, 0, 255).astype(np.uint8), np.clip(v, 0, 255).astype(np.uint8)


def _p_local(**kw):
    import copy
    p = copy.copy(Parametros().deteccion_roja)
    p.modo = "local"
    for k, x in kw.items():
        setattr(p, k, x)
    return p


def test_detector_rojo_local_pared_iluminada_y_en_sombra():
    # Con umbral absoluto no hay un valor que sirva: el tinte de la pared iluminada (V=152) supera
    # 150, y el láser en la sombra (133 + 14 ≈ 147) no lo alcanza.
    abs_ = DetectorLaserRojo(Parametros().deteccion_roja)
    y, v = _pared_con_sombra()
    assert abs_.procesar(y, False, v).valido                                       # falso positivo
    y, v = _pared_con_sombra(laser=(480, 240, 14, 40))
    r = DetectorLaserRojo(Parametros().deteccion_roja).procesar(y, False, v)
    assert not r.valido or math.hypot(r.u - 480, r.w - 240) > 50           # no encuentra el láser
    # Modo local: sin láser no hay nada (ni siquiera en el borde de la sombra) ...
    y, v = _pared_con_sombra()
    r = DetectorLaserRojo(_p_local()).procesar(y, False, v)
    assert not r.valido and "contraste" in r.motivo, r.motivo
    # ... y el láser se encuentra en la sombra y en la zona iluminada, con error subpíxel.
    for (u, w, dv, dy) in ((480, 240, 22, 40), (160, 300, 22, 60), (330, 120, 22, 40)):
        y, v = _pared_con_sombra(laser=(u, w, dv, dy))
        r = DetectorLaserRojo(_p_local()).procesar(y, usar_ventana=False, v=v)
        assert r.valido, (u, w, r.motivo)
        assert math.hypot(r.u - u, r.w - w) < 1.0, (u, w, r.u, r.w)
        assert r.pico >= 15                                  # «Pico» muestra ΔV en modo local


def test_detector_rojo_local_led_sin_brillo_y_ventana():
    # Un punto rojo sin brillo propio (LED o perilla) se descarta por ΔY; con dy_min = 0 pasa.
    y, v = _pared_con_sombra(led=(480, 240, 25))
    r = DetectorLaserRojo(_p_local()).procesar(y, usar_ventana=False, v=v)
    assert not r.valido and "ΔY" in r.motivo, r.motivo
    assert DetectorLaserRojo(_p_local(dy_min=0)).procesar(y, usar_ventana=False, v=v).valido
    # Seguimiento con ventana: el punto cruza de la luz a la sombra sin perderse. Justo sobre un
    # borde de sombra perfectamente nítido el centroide se corre algo más (< 2 px).
    d = DetectorLaserRojo(_p_local())
    for u in range(290, 352, 6):
        y, v = _pared_con_sombra(laser=(u, 200, 22, 40))
        r = d.procesar(y, usar_ventana=True, v=v)
        assert r.valido and abs(r.u - u) < 2.0, (u, r.motivo, r.u)
    # El modo absoluto sigue siendo el de antes por defecto.
    assert Parametros().deteccion_roja.modo == "absoluto"


def test_ajuste_modo_local_desde_el_tablero():
    import argparse
    import main as programa
    from pt.ajustes import Ajustes
    from pt.control import ReferenciaVisual
    Pp = Parametros()
    a = argparse.Namespace(detector="rojo")
    dets = programa.crear_detectores(Pp)
    sup = Supervisor(Pp.supervisor)
    sup.estado = Estado.SEGUIMIENTO
    aj = Ajustes(programa.lista_de_ajustes(a, Pp, con_camara=True))
    vivo = programa.AjustesEnVivo(aj, a, Pp, None, dets, ReferenciaVisual(Pp, Geometria.desde_parametros(Pp)), sup)
    assert aj.pedir({"rojo.modo": "relativo"})[1]                    # opción inexistente: rechazada
    assert aj.pedir({"rojo.dv_min": 0})[1] and aj.pedir({"rojo.radio_fondo": 100})[1]
    aj.pedir({"rojo.modo": "local", "rojo.dv_min": 25, "rojo.dy_min": 0, "rojo.radio_fondo": 8})
    det = vivo.aplicar(dets["rojo"], 1.0)
    p = Pp.deteccion_roja
    assert det.p is p and (p.modo, p.dv_min, p.dy_min, p.radio_fondo) == ("local", 25, 0, 8)
    assert sup.estado == Estado.SEGUIMIENTO                          # cambiar el modo no interrumpe el seguimiento
    aj.pedir({"rojo.modo": "absoluto"})
    vivo.aplicar(det, 1.1)
    assert p.modo == "absoluto"


# ---------------------------------------------------------------------------
# Avión rojo en modo "local" (01-12-2026): contraste con el entorno, como el láser
# ---------------------------------------------------------------------------
def _v_avion(avion=None):
    """Plano V 320x240: mitad izquierda iluminada con tinte rojizo (V=152), mitad derecha en sombra
    (V=133). avion=(uc, wc, dV) en px del plano V: elipse de 17 x 10 px (el avión a ~2 m).
    Devuelve (v, centro esperado en px del cuadro completo, con la convención del detector: 2·V)."""
    rng = np.random.default_rng(2)
    v = np.full((240, 320), 133.0, np.float32)
    v[:, :160] = 152.0
    v += rng.normal(0, 1, v.shape)
    centro = None
    if avion is not None:
        uc, wc, dv = avion
        yy, xx = np.mgrid[0:240, 0:320]
        m = ((xx - uc) / 8.5) ** 2 + ((yy - wc) / 5.0) ** 2 <= 1.0
        v[m] += dv
        centro = (2.0 * xx[m].mean(), 2.0 * yy[m].mean())
    return np.clip(v, 0, 255).astype(np.uint8), centro


def _det_avion_local(**kw):
    from pt.deteccion import DetectorAvionRojo
    Pp = Parametros()
    Pp.deteccion_avion.modo = "local"
    for k, x in kw.items():
        setattr(Pp.deteccion_avion, k, x)
    return DetectorAvionRojo(Pp)


def test_detector_avion_rojo_local_luz_y_sombra():
    from pt.deteccion import DetectorAvionRojo
    # Con umbral absoluto no hay un valor que sirva: el tinte de la zona iluminada (152) le gana
    # o empata al avión en la sombra (133 + 20 = 153).
    Pa = Parametros()
    Pa.deteccion_avion.v_umbral = 150
    v, c = _v_avion((240, 120, 20))
    r = DetectorAvionRojo(Pa).procesar(None, usar_ventana=False, v=v)
    assert not r.valido or math.hypot(r.u - c[0], r.w - c[1]) > 30     # no encuentra el avión
    # Modo local: sin avión no hay nada (ni en el borde de la sombra) ...
    v, _ = _v_avion()
    r = _det_avion_local().procesar(None, usar_ventana=False, v=v)
    assert not r.valido and "contraste" in r.motivo, r.motivo
    # ... y el avión se encuentra en la sombra y en la zona iluminada.
    for av in ((240, 120, 20), (80, 150, 20), (250, 60, 30)):
        v, c = _v_avion(av)
        r = _det_avion_local().procesar(None, usar_ventana=False, v=v)
        assert r.valido, (av, r.motivo)
        assert math.hypot(r.u - c[0], r.w - c[1]) < 1.5, (av, r.u, r.w, c)
        assert r.pico >= 15                                     # «Pico» muestra ΔV


def test_detector_avion_rojo_local_cruza_la_sombra():
    # Centroide binario: al cruzar un borde de sombra perfectamente nítido el error queda bajo 3 px
    # (ponderado por ΔV se iba a ~7 px con este contraste).
    d = _det_avion_local()
    for uc in range(140, 182, 2):                               # cruza el borde luz/sombra (u = 160 en V)
        v, c = _v_avion((uc, 100, 25))
        r = d.procesar(None, usar_ventana=True, v=v)
        assert r.valido and abs(r.u - c[0]) < 3.0, (uc, r.motivo, r.u, c)
    # min_pix sigue valiendo en modo local: una mancha chica no pasa.
    v, _ = _v_avion((240, 120, 25))
    assert not _det_avion_local(min_pix=400).procesar(None, usar_ventana=False, v=v).valido
    assert Parametros().deteccion_avion.modo == "absoluto"     # por defecto, como antes


def test_ajuste_modo_local_avion_rojo_desde_el_tablero():
    import argparse
    import main as programa
    from pt.ajustes import Ajustes
    from pt.control import ReferenciaVisual
    Pp = Parametros()
    a = argparse.Namespace(detector="avion_rojo")
    dets = programa.crear_detectores(Pp)
    sup = Supervisor(Pp.supervisor)
    aj = Ajustes(programa.lista_de_ajustes(a, Pp, con_camara=True))
    vivo = programa.AjustesEnVivo(aj, a, Pp, None, dets, ReferenciaVisual(Pp, Geometria.desde_parametros(Pp)), sup)
    assert aj.pedir({"avion_rojo.modo": "relativo"})[1] and aj.pedir({"avion_rojo.radio_fondo": 200})[1]
    aj.pedir({"avion_rojo.modo": "local", "avion_rojo.dv_min": 22, "avion_rojo.radio_fondo": 30})
    det = vivo.aplicar(dets["avion_rojo"], 1.0)
    p = Pp.deteccion_avion
    assert det.p is p and (p.modo, p.dv_min, p.radio_fondo) == ("local", 22, 30)
    assert Pp.deteccion_roja.modo == "absoluto"                 # el láser no se toca


# ---------------------------------------------------------------------------
# BARRIDO: patrón de búsqueda entre PÉRDIDA y BÚSQUEDA (pt/barrido.py, 03-12-2026)
# ---------------------------------------------------------------------------
def _barrido(**cambios):
    from pt.barrido import Barrido
    pb = Parametros().barrido
    for k, v in cambios.items():
        setattr(pb, k, v)
    return Barrido(pb, P.lazo.lim_pan_deg, P.lazo.lim_tilt_deg)


def _correr_barrido(b, pose0=(0.0, 0.0), sigue=True, dt=1 / 80.0, t_max=200.0):
    """Recorre el barrido completo. `sigue`: la plataforma alcanza la referencia (caso ideal)."""
    t, pose, refs = 0.0, pose0, []
    b.iniciar(t, pose)
    while not b.listo and t < t_max:
        t += dt
        r = b.paso(t, pose)
        refs.append(r)
        if sigue:
            pose = r
    return t, refs


def test_barrido_vertices_en_el_orden_pedido():
    """09-12-2026: pasadas horizontales sólo en el medio y arriba, alternando el sentido, y al
    cero. Siempre parte del mismo vértice, esté donde esté la plataforma."""
    b = _barrido()
    v = b.vertices()
    assert b.filas() == [0.0, 25.0]
    assert v == [(-55.0, 0.0), (55.0, 0.0), (55.0, 25.0), (-55.0, 25.0), (0.0, 0.0)]
    b.iniciar(0.0, (30.0, -10.0))
    assert b.vertices() == v
    #* Separación entre pasadas: con 10° caben 4 filas en los 25° de arriba (0, 8,3, 16,7, 25).
    assert len(_barrido(paso_tilt_deg=10.0).filas()) == 4
    #! Los vértices quedan el margen adentro de los límites: el firmware falla a 5° del límite.
    assert all(P.lazo.lim_pan_deg[0] < p < P.lazo.lim_pan_deg[1] for p, _ in v)
    assert all(P.lazo.lim_tilt_deg[0] < q < P.lazo.lim_tilt_deg[1] for _, q in v)


def test_barrido_margen_cambia_el_campo():
    b = _barrido(margen_deg=10.0)
    assert b.vertices()[:3] == [(-50.0, 0.0), (50.0, 0.0), (50.0, 20.0)]
    #* Eje con menos recorrido que dos márgenes (tilt: 60° de recorrido, margen 40): ese eje no
    #* se mueve (una sola pasada en 0°), en vez de invertir los límites. Pan (120°) sigue barriendo.
    v = _barrido(margen_deg=40.0).vertices()
    assert v == [(-20.0, 0.0), (20.0, 0.0), (0.0, 0.0)]


def test_barrido_completo_vuelve_al_centro():
    b = _barrido()
    t, refs = _correr_barrido(b)
    assert b.listo and b.ref == (0.0, 0.0)
    assert refs[-1] == (0.0, 0.0)
    #* Desde el cero: 55° hasta el primer vértice + 2 pasadas de 110° + 25° de subida +
    #* 60,4° de vuelta al cero = 360,4°; a 25 °/s son ~14,4 s.
    assert abs(b.estado()["recorrido_deg"] - 360.4) < 1.0
    assert 13.5 < t < 16.5


def test_barrido_es_una_rampa_sin_saltos():
    """La referencia avanza a velocidad constante: si saltara de vértice en vértice, el eje
    correría a ω_max y el objetivo pasaría en pocos cuadros, con la imagen movida."""
    b = _barrido(vel_deg_s=25.0)
    dt = 1 / 80.0
    _, refs = _correr_barrido(b, dt=dt)
    paso_max = 25.0 * dt * 1.001
    for (p0, t0), (p1, t1) in zip(refs, refs[1:]):
        assert math.hypot(p1 - p0, t1 - t0) <= paso_max


def test_barrido_no_salta_tras_una_pausa_larga():
    """Una pausa del lazo (consola del ESP32, descarga de CSV) no debe mover la referencia
    de golpe: el paso de tiempo está acotado."""
    b = _barrido()
    b.iniciar(0.0, (0.0, 0.0))
    r0 = b.paso(0.01, (0.0, 0.0))
    r1 = b.paso(3.0, (0.0, 0.0))                      # 3 s sin pasar por aquí
    assert math.hypot(r1[0] - r0[0], r1[1] - r0[1]) <= 25.0 * 0.1 + 1e-6


def test_barrido_espera_al_eje_y_no_se_cuelga():
    """Si la plataforma no llega al vértice (eje trabado o motores cortados), se espera a lo
    más espera_max_s por vértice y el barrido termina igual por el tope de duración."""
    b = _barrido(espera_max_s=0.5, max_s=30.0)
    t, _ = _correr_barrido(b, sigue=False)            # la pose nunca se mueve del centro
    assert b.listo and b.ref == (0.0, 0.0) and t <= 30.5


def test_barrido_se_detiene_al_ver_algo():
    """09-12-2026: una detección válida congela la referencia DONDE ESTÁ LA PLATAFORMA (no donde
    iba la referencia) para que la detección se estabilice; si se vuelve a perder, reparte de cero."""
    b = _barrido(t_confirmar_s=0.5)
    dt = 1 / 80.0
    b.iniciar(0.0, (0.0, 0.0))
    t = 0.0
    for _ in range(240):                                  # 3 s barriendo: ya pasó el 1.er vértice
        t += dt
        r = b.paso(t, r if t > dt else (0.0, 0.0))
    pose = (r[0] + 3.0, r[1] + 2.0)                       # la plataforma va atrasada
    t += dt
    r_det = b.paso(t, pose, detectado=True)
    assert r_det == pose and b.en_pausa
    for _ in range(30):                                   # quieta mientras se confirma (0,375 s)
        t += dt
        assert b.paso(t, pose) == pose
    i_antes = b.i
    assert i_antes >= 1                                   # ya iba más allá del primer vértice
    for _ in range(20):                                   # pasados 0,5 s sin ver nada: se perdió
        t += dt
        r = b.paso(t, pose)
    #* Reparte de CERO (primer vértice), no retoma el tramo pendiente.
    assert not b.en_pausa and b.i == 0 and b.reinicios == 1 and r != pose
    v0 = b.vertices()[0]
    assert math.hypot(v0[0] - r[0], v0[1] - r[1]) < math.hypot(v0[0] - pose[0], v0[1] - pose[1])


def test_supervisor_perdida_entra_al_barrido():
    s = Supervisor(P.supervisor)
    t = 0.0
    s.paso(t, False, 0.0)
    for _ in range(P.supervisor.n_adquisicion):
        t += 0.0125
        s.paso(t, True, 1.0)
    assert s.estado == Estado.SEGUIMIENTO
    while s.estado != Estado.PERDIDA:
        t += 0.0125
        s.paso(t, False, 0.5)
    t += P.supervisor.t_reintento_s + 0.1
    s.paso(t, False, 0.0, barrido_ok=True)
    assert s.estado == Estado.BARRIDO
    #* Encontrarlo manda: el barrido se abandona donde iba.
    for _ in range(P.supervisor.n_adquisicion):
        t += 0.0125
        s.paso(t, True, 1.0, barrido_ok=True)
    assert s.estado == Estado.SEGUIMIENTO


def test_supervisor_sin_barrido_se_comporta_como_antes():
    """Con los motores cortados (o el barrido apagado en el tablero), PÉRDIDA pasa directo a
    BÚSQUEDA, igual que antes del 03-12."""
    s = Supervisor(P.supervisor)
    t = 0.0
    s.paso(t, False, 0.0)
    for _ in range(P.supervisor.n_adquisicion):
        t += 0.0125
        s.paso(t, True, 1.0)
    while s.estado != Estado.PERDIDA:
        t += 0.0125
        s.paso(t, False, 0.5)
    t += P.supervisor.t_reintento_s + 0.1
    s.paso(t, False, 0.0, barrido_ok=False)
    assert s.estado == Estado.BUSQUEDA


def _hasta_barrido(s):
    t = 0.0
    s.paso(t, False, 0.0)
    for _ in range(P.supervisor.n_adquisicion):
        t += 0.0125
        s.paso(t, True, 1.0)
    while s.estado != Estado.PERDIDA:
        t += 0.0125
        s.paso(t, False, 0.5)
    t += P.supervisor.t_reintento_s + 0.1
    s.paso(t, False, 0.0, barrido_ok=True)
    assert s.estado == Estado.BARRIDO
    return t


def test_supervisor_barrido_termina_en_busqueda():
    s = Supervisor(P.supervisor)
    t = _hasta_barrido(s)
    s.paso(t + 0.0125, False, 0.0, barrido_ok=True, barrido_listo=True)
    assert s.estado == Estado.BUSQUEDA
    #* En BÚSQUEDA ya no se mueve sola: no vuelve a barrer sin pasar antes por SEGUIMIENTO.
    s.paso(t + 1.0, False, 0.0, barrido_ok=True)
    assert s.estado == Estado.BUSQUEDA


def test_supervisor_barrido_se_interrumpe_si_cortan_los_motores():
    s = Supervisor(P.supervisor)
    t = _hasta_barrido(s)
    s.paso(t + 0.0125, False, 0.0, barrido_ok=False)
    assert s.estado == Estado.BUSQUEDA


def test_ajuste_del_barrido_desde_el_tablero():
    import argparse
    import importlib
    from pt.ajustes import Ajustes
    from pt.control import ReferenciaVisual
    programa = importlib.import_module("main")
    Pp = Parametros()
    a = argparse.Namespace(detector="rojo")
    dets = programa.crear_detectores(Pp)
    sup = Supervisor(Pp.supervisor)
    aj = Ajustes(programa.lista_de_ajustes(a, Pp, con_camara=True))
    vivo = programa.AjustesEnVivo(aj, a, Pp, None, dets, ReferenciaVisual(Pp, Geometria.desde_parametros(Pp)), sup)
    assert aj.pedir({"barrido.vel_deg_s": 500.0})[1]                 # fuera de rango: rechazado
    aj.pedir({"barrido.activo": False, "barrido.vel_deg_s": 40.0, "barrido.margen_deg": 8.0})
    vivo.aplicar(dets["rojo"], 1.0)
    assert (Pp.barrido.activo, Pp.barrido.vel_deg_s, Pp.barrido.margen_deg) == (False, 40.0, 8.0)



def test_registro_apagado_no_escribe_nada():
    """Por defecto main.py no guarda CSV: el Registro inactivo no crea archivo ni carpeta."""
    import tempfile
    from pt.registro import Registro, Grabacion
    with tempfile.TemporaryDirectory() as tmp:
        carpeta = os.path.join(tmp, "registros")
        r = Registro(carpeta, prefijo="prueba", activo=False)
        assert r.ruta is None
        r.fila(k=0, estado="BUSQUEDA", u=1.0)
        r.cerrar()
        assert not os.path.exists(carpeta)         # ni siquiera se crea la carpeta
        #* Las grabaciones del tablero sí escriben, en esa misma carpeta.
        g = Grabacion(carpeta)
        ruta = g.iniciar("caso1")
        g.fila(k=0, estado="SEGUIMIENTO", u=1.0)
        nombre, ruta2, filas = g.detener()
        assert os.path.exists(ruta) and ruta2 == ruta and filas == 1
        #* Y con activo=True vuelve a escribir la corrida entera.
        r2 = Registro(carpeta, prefijo="completa", activo=True)
        r2.fila(k=0, estado="SEGUIMIENTO", u=1.0)
        r2.cerrar()
        assert os.path.exists(r2.ruta) and r2.n == 1


def test_main_sin_registro_por_defecto():
    """La opción --registro es opcional: sin ella a.registro es None; «--registro» solo usa la
    carpeta por defecto y «--registro otra» la indicada."""
    import importlib
    import sys as _sys
    programa = importlib.import_module("main")
    argv = _sys.argv
    try:
        for args, esperado in [([], None), (["--registro"], programa.CARPETA_REGISTROS),
                               (["--registro", "otra/carpeta"], "otra/carpeta")]:
            _sys.argv = ["main.py"] + args
            assert programa.argumentos().registro == esperado, args
    finally:
        _sys.argv = argv



def test_modo_prueba_desde_el_tablero():
    """El ajuste «Modo prueba» apaga el mando de la visión sin tocar detector ni estimador."""
    import argparse
    import importlib
    from pt.ajustes import Ajustes
    from pt.control import ReferenciaVisual
    programa = importlib.import_module("main")
    Pp = Parametros()
    a = argparse.Namespace(detector="rojo")
    dets = programa.crear_detectores(Pp)
    sup = Supervisor(Pp.supervisor)
    aj = Ajustes(programa.lista_de_ajustes(a, Pp, con_camara=True))
    ref = ReferenciaVisual(Pp, Geometria.desde_parametros(Pp))
    vivo = programa.AjustesEnVivo(aj, a, Pp, None, dets, ref, sup)
    assert Pp.lazo.modo_prueba is False
    aj.pedir({"modo_prueba": True})
    det = vivo.aplicar(dets["rojo"], 1.0)
    assert Pp.lazo.modo_prueba is True
    assert det is dets["rojo"] and a.detector == "rojo"      # no cambia el objetivo
    aj.pedir({"modo_prueba": False})
    vivo.aplicar(det, 2.0)
    assert Pp.lazo.modo_prueba is False


def test_la_causa_del_esp32_queda_en_la_bitacora():
    """Con un tope pisado, el tablero debe poder decir CUÁL: el bit de falla no distingue el
    tope físico del límite por software, el texto del firmware sí."""
    s = Supervisor(P.supervisor)
    t = 0.0
    s.paso(t, False, 0.0)
    motivo = "FINAL DE CARRERA pan, tope POSITIVO (theta +59.80 deg)"
    s.paso(t + 0.1, False, 0.0, falla_actuador=True, causa_actuador=motivo)
    assert s.estado == Estado.MODO_SEGURO
    assert s.falla == f"ESP32: {motivo}"
    assert s.bitacora[-1][3] == f"ESP32: {motivo}"
    #* Sin texto (firmware viejo o mensaje perdido) se mantiene el mensaje genérico.
    s2 = Supervisor(P.supervisor)
    s2.paso(0.0, False, 0.0)
    s2.paso(0.1, False, 0.0, falla_actuador=True)
    assert s2.falla == "falla reportada por el ESP32"


def test_falla_del_esp32_se_lee_del_texto():
    """pt/enlace.py reconoce la línea «FALLA 0x..: motivo» que anuncia el firmware."""
    from pt.enlace import _RE_FALLA
    m = _RE_FALLA.search("# FALLA 0x10: FINAL DE CARRERA pan, tope POSITIVO (theta +59.80 deg)")
    assert m and int(m.group(1), 16) == 0x10
    assert m.group(2) == "FINAL DE CARRERA pan, tope POSITIVO (theta +59.80 deg)"
    assert _RE_FALLA.search("# estado=LAZO fallas=0x00 (-)") is None


def test_cadena_de_estados_al_perder_el_objetivo():
    """BÚSQUEDA -> SEGUIMIENTO -> PÉRDIDA (3 s) -> BARRIDO -> BÚSQUEDA, con los tiempos vigentes."""
    ps = P.supervisor
    assert (ps.t_perdida_s, ps.t_reintento_s) == (0.3, 3.0)
    s = Supervisor(ps)
    t, dt = 0.0, 1 / 80.0
    s.paso(t, False, 0.0)
    assert s.estado == Estado.BUSQUEDA
    for _ in range(ps.n_adquisicion):
        t += dt
        s.paso(t, True, 1.0)
    assert s.estado == Estado.SEGUIMIENTO
    t_ult_valida = t
    #* Oclusión: el predictor manda mientras dura SEGUIMIENTO, y se pasa a PÉRDIDA a los 0,3 s.
    while s.estado == Estado.SEGUIMIENTO and t - t_ult_valida < 1.0:
        t += dt
        s.paso(t, False, 1.0)                     # confianza alta: manda t_perdida_s
    assert s.estado == Estado.PERDIDA
    assert abs((t - t_ult_valida) - ps.t_perdida_s) < 2 * dt
    t_perdida = t
    #* En PÉRDIDA aguanta t_reintento_s por si reaparece donde estaba.
    while s.estado == Estado.PERDIDA and t - t_perdida < 10.0:
        t += dt
        s.paso(t, False, 0.0, barrido_ok=True)
    assert s.estado == Estado.BARRIDO
    assert abs((t - t_perdida) - ps.t_reintento_s) < 2 * dt
    #* Barrido completo sin encontrarlo -> de vuelta al centro y a BÚSQUEDA.
    s.paso(t + dt, False, 0.0, barrido_ok=True, barrido_listo=True)
    assert s.estado == Estado.BUSQUEDA



def test_objetivo_virtual_perfiles_y_limites():
    """Prueba con objetivo virtual: perfiles continuos donde corresponde, saltos donde no, y se
    rechaza lo que se saldría de los límites o pasaría ω_max."""
    from pt.objetivo_virtual import Perfil, PruebaVirtual, forma, T_PREVIO_S
    pv = PruebaVirtual((-60.0, 60.0), (-30.0, 30.0), 180.0)
    esc = Perfil("escalon", "pan", "consigna", 10.0, 0.0, 3.0)
    assert forma(esc, -0.01)[0] == 0.0 and forma(esc, 0.0)[0] == 10.0 and forma(esc, 99)[0] == 10.0
    cua = Perfil("cuadrada", "tilt", "consigna", 5.0, 0.5, 4.0)
    assert [forma(cua, x)[1] for x in (0.1, 1.1, 2.1, 3.1)] == [5.0, 0.0, 5.0, 0.0]
    for tipo, eje in (("seno", "pan"), ("triangular", "ambos"), ("circulo", "ambos")):
        p = Perfil(tipo, eje, "camara", 8.0, 0.5, 4.0)
        assert forma(p, 0.0)[:2] == (0.0, 0.0)                   # parte en el origen, sin salto
        ant = forma(p, 0.0)
        for i in range(1, 401):                                  # continuo: pasos chicos
            x = forma(p, 4.0 * i / 400)
            assert abs(x[0] - ant[0]) < 0.5 and abs(x[1] - ant[1]) < 0.5, (tipo, i)
            ant = x
    assert pv.validar(Perfil("seno", "pan", "consigna", 40.0, 1.0, 5.0), (0, 0))       # 251 °/s
    assert pv.validar(Perfil("escalon", "tilt", "consigna", 25.0, 0.0, 3.0), (10, 10))  # tilt a 35°
    assert pv.validar(Perfil("circulo", "pan", "camara", 5.0, 0.5, 4.0), (0, 0))       # círculo: ambos
    assert pv.validar(Perfil("seno", "pan", "camara", 10.0, 0.5, 4.0), (0, 0)) is None
    #* Detener a mitad de camino: retiene donde IBA el objetivo, no donde terminaría el perfil.
    ok, etq = pv.iniciar(100.0, (5.0, 2.0), Perfil("cuadrada", "pan", "consigna", 6.0, 0.5, 6.0))
    assert ok and etq == "cuad_pan_ref_A6_f0p5" and pv.activa
    assert not pv.terminada(100.0 + T_PREVIO_S + 6.0) and pv.terminada(100.0 + T_PREVIO_S + 7.0)
    t_medio = 100.0 + T_PREVIO_S + 1.5                           # medio período en 0
    assert pv.detener(t_medio) == (5.0, 2.0) and not pv.activa


def test_objetivo_virtual_se_ve_con_la_pose_real():
    """Modo cámara: el objetivo se proyecta con la pose del cuadro; la dirección que reconstruye
    la geometría es la del objetivo, y fuera del cuadro no se ve."""
    from pt.objetivo_virtual import Perfil, PruebaVirtual
    geo = Geometria.desde_parametros(Parametros())
    pv = PruebaVirtual((-60.0, 60.0), (-30.0, 30.0))
    pv.iniciar(0.0, (10.0, -5.0), Perfil("seno", "ambos", "camara", 6.0, 0.25, 8.0))
    for t, pose in ((0.5, (10.0, -5.0)), (2.0, (12.0, -3.0)), (3.0, (14.0, 0.0))):
        r = pv.deteccion(t, pose, geo)
        assert r.valido and r.motivo == "virtual"
        pan, tilt = geo.direccion_mundo(r.u, r.w, *pose)
        obj = pv.objetivo(t)
        assert abs(pan - obj[0]) < 1e-6 and abs(tilt - obj[1]) < 1e-6
    assert not pv.deteccion(2.0, (60.0, -5.0), geo).valido         # la cámara mira a otro lado


def test_mando_valida_la_prueba_virtual():
    from pt.mando import Mando
    m = Mando((-60, 60), (-30, 30))
    ok, (acc, args) = m.validar({"accion": "prueba_virtual", "tipo": "seno", "eje": "pan", "modo": "camara",
                                 "amplitud": 10, "frecuencia": 0.5, "duracion": 8})
    assert ok and acc == "prueba_virtual" and args["amplitud"] == 10.0
    assert not m.validar({"accion": "prueba_virtual", "tipo": "chirp", "eje": "pan", "modo": "camara",
                          "amplitud": 10, "frecuencia": 0.5, "duracion": 8})[0]
    assert not m.validar({"accion": "prueba_virtual", "tipo": "seno", "eje": "pan", "modo": "camara",
                          "amplitud": 90, "frecuencia": 0.5, "duracion": 8})[0]
    assert m.validar({"accion": "detener_prueba"})[0]


def test_forma_medicion_en_vivo_dice_que_etapa_falla():
    """09-12-2026: DetectorForma.medida mide la figura principal en cada etapa aunque se descarte,
    y anota la primera condición que no cumple (para ajustar los umbrales desde el tablero)."""
    import cv2
    from pt.deteccion import DetectorForma
    from pt.formas import BancoDeFormas
    Pp = Parametros()
    d = DetectorForma(Pp.forma_ovni, BancoDeFormas())

    def medir(dibujo):
        im = np.full((480, 640), 150, np.uint8)
        dibujo(im)
        im = (im + np.random.default_rng(1).normal(0, 4, im.shape)).clip(0, 255).astype(np.uint8)
        d.reiniciar()
        return d.procesar(im, usar_ventana=False), d.medida

    r, m = medir(lambda im: cv2.circle(im, (300, 240), 25, 60, -1))
    assert r.valido and m["falla"] is None and m["forma"] == "circulo" and m["dist"] < 0.05
    assert 1900 < m["area"] < 2200 and abs(m["u"] - 300) < 1 and m["contraste"] > Pp.forma_ovni.contraste_min
    r, m = medir(lambda im: cv2.ellipse(im, (300, 240), (64, 8), 0, 0, 360, 60, -1))
    assert not r.valido and m["falla"] == "alargamiento" and m["alarg"] > Pp.forma_ovni.alargamiento_max
    assert m["dist"] is not None                       # se mide igual, aunque ya se haya descartado
    r, m = medir(lambda im: cv2.circle(im, (300, 240), 25, 138, -1))
    assert not r.valido and m["falla"] == "contraste" and m["pico"] < Pp.forma_ovni.contraste_min
    r, m = medir(lambda im: cv2.circle(im, (300, 240), 5, 60, -1))      # área 80 px < 150
    assert m["falla"] == "area" and m["area"] < Pp.forma_ovni.area_min


def test_forma_sigue_al_acercar_y_alejar_sin_saltar_a_otra_figura():
    """09-12-2026: al acercar o alejar el objeto su área cambia mucho (×9 en esta prueba). Mientras
    se sigue manda la continuidad (rango de área y núcleo alrededor del tamaño anterior, ventana que
    crece con el objeto), y una figura igual del fondo no le roba la detección."""
    import cv2
    import dataclasses
    from pt.deteccion import DetectorForma
    from pt.formas import BancoDeFormas
    pf = dataclasses.replace(Parametros().forma_ovni, polaridad="oscuro", contraste_min=56, area_min=707,
                             area_max=11320, tam_max_px=123, dist_max=0.06)
    d = DetectorForma(pf, BancoDeFormas())
    radios = [30] * 10 + list(np.linspace(30, 90, 120)) + list(np.linspace(90, 10, 160))
    en_objeto = 0
    for k, r in enumerate(radios):
        im = np.full((480, 640), 150, np.uint8)
        cv2.circle(im, (300, 240), int(r), 60, -1)
        if k >= 10:
            cv2.circle(im, (420, 240), 30, 60, -1)        # otra figura igual, a 120 px
        im = (im + np.random.default_rng(k).normal(0, 4, im.shape)).clip(0, 255).astype(np.uint8)
        res = d.procesar(im, usar_ventana=d.ultimo is not None)
        if res.valido:
            assert math.hypot(res.u - 300, res.w - 240) < 2, (k, r, res.u, res.w)    # nunca la otra
            en_objeto += 1
    assert en_objeto >= 0.97 * len(radios), en_objeto
    #* Al adquirir de nuevo valen los límites del tablero: un objeto de área ×9 no se adquiere.
    d.reiniciar()
    im = np.full((480, 640), 150, np.uint8)
    cv2.circle(im, (300, 240), 90, 60, -1)
    assert not d.procesar(im, usar_ventana=False).valido


def test_banda_muerta_quita_el_ciclo_limite():
    """09-12-2026: con el micropaso (0,1125°) más grueso que el AS5600 (0,088°), el PI sin banda
    muerta hace oscilar al eje quieto entre cuentas; con la banda de config.h queda quieto, con
    error < banda, y un seno con ω_ff se sigue igual."""
    from pt.modelo_eje import ControlEje
    res, up, dt = 360 / 4096, 1.8 / 16, 1e-3

    def quieto(bm):
        c = ControlEje(10, 25, banda_muerta=bm)
        acc, meds = 0.3 / up, []
        for k in range(6000):
            med = round(round(acc) * up / res) * res
            acc += c.paso(0.0, med, 0.0, dt) * dt / up
            if k >= 2000:
                meds.append(med)
        return sum(1 for a, b in zip(meds, meds[1:]) if a != b), meds[-1]

    cambios_sin, _ = quieto(0.0)
    cambios_con, final = quieto(0.15)
    assert cambios_sin > 100 and cambios_con == 0 and abs(final) < 0.15
    #* Seguimiento con feedforward: la banda no lo degrada (error < banda + 1 cuenta).
    c = ControlEje(10, 25)
    th, err = 0.0, 0.0
    for k in range(4000):
        t = k * dt
        ref, wff = 8 * math.sin(math.pi * t), 8 * math.pi * math.cos(math.pi * t)
        th += c.paso(ref, round(th / res) * res, wff, dt) * dt
        if t > 1:
            err = max(err, abs(ref - th))
    assert err < 0.15 + res, err



#* ---- Protecciones y límites del ESP32 (09-12-2026) ------------------------------------------------
def test_config_esp32_tramas_y_enlace():
    """CONFIG / CONFIG_ESP: ida y vuelta; el enlace guarda lo vigente y configurar completa lo que falta."""
    import time as _t
    from pt.enlace import trama_config, trama_config_esp, leer_config, TIPO_CONFIG, PROT_TODAS, PROTECCIONES
    cfg = {"prot": 0x0B, "lim": {"pan": [-45.0, 50.0], "tilt": [-20.0, 25.5]}, "guardados": True}
    _, _, carga, _ = leer_trama(trama_config_esp(3, cfg))
    assert leer_config(carga) == cfg
    _, tipo, carga, _ = leer_trama(trama_config(1))
    assert (tipo, carga) == (TIPO_CONFIG, b"")
    _, _, carga, _ = leer_trama(trama_config(1, 0x05, (-10.0, 10.0), (-5.0, 5.0)))
    assert struct.unpack("<Bffff", carga) == (5, -10.0, 10.0, -5.0, 5.0)
    assert set(PROTECCIONES) == {"topes_pan", "topes_tilt", "limites", "pasos"} and PROT_TODAS == 0x0F
    #* Firmware sin la trama: no se puede configurar y se dice por qué.
    enl = EnlaceTrama(P.enlace, habilitar=False, puerto_serie=_SerialFalso(_telemetria_falsa()))
    try:
        _t.sleep(0.2)
        ok, d = enl.configurar(prot=PROT_TODAS)
        assert enl.config_esp is None and not ok and "firmware" in d
    finally:
        enl._corriendo = False
    enl = EnlaceTrama(P.enlace, habilitar=False, puerto_serie=_SerialFalso(_telemetria_falsa() + trama_config_esp(9, cfg)))
    try:
        assert _esperar(lambda: enl.config_esp is not None)
        assert enl.config_esp == cfg
        assert enl.configurar(prot=PROT_TODAS)[0]                  # sólo protecciones: los límites quedan
        tr = [c for (tp, c) in _tramas(enl.s.escrito) if tp == TIPO_CONFIG]
        assert struct.unpack("<Bffff", tr[-1]) == (PROT_TODAS, -45.0, 50.0, -20.0, 25.5)
        assert enl.configurar(lim_tilt=(-10.0, 12.0))[0]          # sólo tilt: lo demás como está
        tr = [c for (tp, c) in _tramas(enl.s.escrito) if tp == TIPO_CONFIG]
        assert struct.unpack("<Bffff", tr[-1]) == (0x0B, -45.0, 50.0, -10.0, 12.0)
    finally:
        enl._corriendo = False


def test_mando_protecciones_y_limites():
    """El tablero apaga protecciones y cambia límites; la RPi adopta los límites que informa el ESP32."""
    import main as programa
    from pt.barrido import Barrido
    from pt.control import ReferenciaVisual
    from pt.enlace import EnlaceSimulado
    from pt.mando import Mando
    from pt.objetivo_virtual import PruebaVirtual
    from pt.registro import Grabacion
    import tempfile
    Pp = Parametros()
    m = Mando(Pp.lazo.lim_pan_deg, Pp.lazo.lim_tilt_deg)
    todas = {"topes_pan": True, "topes_tilt": True, "limites": True, "pasos": True}
    for malo in ({"accion": "protecciones", **todas, "pasos": 1},            # 1 no es true
                 {"accion": "protecciones", "topes_pan": False},             # faltan las demás
                 {"accion": "limites", "pan_min": -60, "pan_max": 60, "tilt_min": 10, "tilt_max": 9},
                 {"accion": "limites", "pan_min": -95, "pan_max": 60, "tilt_min": -30, "tilt_max": 30},
                 {"accion": "limites", "pan_min": 0, "pan_max": 1, "tilt_min": -30, "tilt_max": 30}):
        assert not m.pedir(malo)[0], malo
    enl = EnlaceSimulado(Pp)
    enl.avanzar_hasta(1_000_000_000)
    sup = Supervisor(Pp.supervisor)
    ref = ReferenciaVisual(Pp, Geometria.desde_parametros(Pp))
    barrido = Barrido(Pp.barrido, Pp.lazo.lim_pan_deg, Pp.lazo.lim_tilt_deg)
    with tempfile.TemporaryDirectory() as d:
        vivo = programa.MandoEnVivo(m, enl, sup, ref, Grabacion(d),
                                    prueba=PruebaVirtual(Pp.lazo.lim_pan_deg, Pp.lazo.lim_tilt_deg))
        lim = programa.LimitesDelESP32(Pp, enl, barrido, vivo)
        assert m.pedir({"accion": "protecciones", **todas, "topes_tilt": False, "pasos": False})[0]
        assert m.pedir({"accion": "limites", "pan_min": -40, "pan_max": 45, "tilt_min": -15, "tilt_max": 20})[0]
        vivo.aplicar(DetectorLaser(Pp.deteccion), 1.0)
        assert enl.config_esp["prot"] == 0x05 and "apagadas topes_tilt, pasos" in m.historial[-2][2]
        lim.actualizar()
        assert Pp.lazo.lim_pan_deg == (-40.0, 45.0) and Pp.lazo.lim_tilt_deg == (-15.0, 20.0)
        assert barrido.lim_tilt == (-15.0, 20.0) and vivo.prueba.lim["pan"] == (-40.0, 45.0)
        assert m.estado()["lim"]["tilt"] == [-15.0, 20.0]
        assert not m.pedir({"accion": "referencia", "pan": 50.0, "tilt": 0.0})[0]   # fuera de los límites nuevos

if __name__ == "__main__":
    fallas = 0
    for nombre, f in list(globals().items()):
        if nombre.startswith("test_") and callable(f):
            try:
                f()
                print(f"OK    {nombre}")
            except Exception as e:
                fallas += 1
                print(f"FALLA {nombre}: {e!r}")
    sys.exit(1 if fallas else 0)
