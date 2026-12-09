"""
objetivo_virtual.py — pruebas del lazo con un objetivo VIRTUAL generado en la RPi (09-12-2026).

Para medir la respuesta del controlador sin un objetivo físico que haga el recorrido: la
trayectoria del objetivo la genera la RPi (escalón, cuadrada, seno, triangular o círculo) y la
plataforma REAL la sigue con sus motores, sensores y firmware. Se lanza desde el tablero
(«Prueba con objetivo virtual») y cada prueba se graba sola en registros/exp_<etiqueta>_<fecha>.csv.

Dos modos:
  - "consigna": θ_ref = θ_obj(t) va directo al ESP32 (ω_ff = dθ_obj/dt si el feedforward está
    activo). Mide el lazo INTERNO (PI del ESP32 + planta): respuesta al escalón clásica, sin
    cámara ni predictor de por medio.
  - "camara": el objetivo se "ve" como si la cámara lo detectara. Con la pose real (AS5600) en el
    instante del cuadro se calcula dónde caería en la imagen (u, w) y eso REEMPLAZA a la detección.
    Recorre todo el lazo de seguimiento: geometría, estimador/predictor, ω_ff, supervisor y la
    latencia real de cada cuadro. Si el objetivo sale del cuadro, no se ve (igual que uno real).

Línea de tiempo de una prueba:  T_PREVIO_S quieto en el origen | movimiento (duracion) | T_FINAL_S
quieto donde terminó. El origen es la posición de la plataforma al apretar «Iniciar». Al
terminar, la plataforma RETIENE donde quedó el objetivo (referencia manual del tablero).
"""
#* Columnas que agrega al CSV: obj_v_pan, obj_v_tilt = posición del objetivo virtual [°] en el
#* instante de exposición del cuadro (la misma base de tiempo que pan_med / tilt_med).
#! La amplitud se valida contra los límites de recorrido de parametros.py DESDE el origen, y la
#! velocidad pico contra ω_max del firmware. El firmware aplica además sus propios topes.
import math
from dataclasses import dataclass

from .deteccion import Resultado

TIPOS = ("escalon", "cuadrada", "seno", "triangular", "circulo")
EJES_PRUEBA = ("pan", "tilt", "ambos")
MODOS = ("consigna", "camara")
_CORTO = {"escalon": "esc", "cuadrada": "cuad", "seno": "seno", "triangular": "tri", "circulo": "circ"}

T_PREVIO_S = 1.0        # quieto antes de partir: línea base y, en modo cámara, tiempo para adquirir
T_FINAL_S = 1.0         # quieto al final, todavía grabando
MARGEN_LIM_DEG = 0.5    # holgura respecto de los límites de recorrido


@dataclass
class Perfil:
    tipo: str
    eje: str
    modo: str
    amplitud: float     # [°] escalón y cuadrada: tamaño del salto; seno, triangular y círculo: amplitud
    frecuencia: float   # [Hz] (no se usa en el escalón)
    duracion: float     # [s] de movimiento (sin contar T_PREVIO_S ni T_FINAL_S)


def forma(p, tau):
    """Desplazamiento respecto del origen y su derivada: (dpan, dtilt, vpan, vtilt) [°, °/s].
    tau = tiempo desde que empieza el movimiento. Antes vale 0 y después de la duración se queda
    en el último valor, quieto."""
    if tau < 0:
        return 0.0, 0.0, 0.0, 0.0
    tau = min(tau, p.duracion)
    A, f = p.amplitud, p.frecuencia
    w = 2 * math.pi * f
    if p.tipo == "circulo":
        #* Parte en el origen y sube: tilt = A(1 − cos). Sin salto inicial de posición.
        x, v = A * math.sin(w * tau), A * w * math.cos(w * tau)
        y, vy = A * (1 - math.cos(w * tau)), A * w * math.sin(w * tau)
        if tau >= p.duracion:
            v = vy = 0.0
        return x, y, v, vy
    if p.tipo == "escalon":
        x, v = A, 0.0
    elif p.tipo == "cuadrada":
        #* Entre 0 y A: todos los saltos son del mismo tamaño, de subida y de bajada.
        x, v = (A if (f * tau) % 1.0 < 0.5 else 0.0), 0.0
    elif p.tipo == "seno":
        x, v = A * math.sin(w * tau), A * w * math.cos(w * tau)
    elif p.tipo == "triangular":
        #* Velocidad constante ±4Af: sirve para ver el error de seguimiento de una rampa.
        fase = (f * tau) % 1.0
        if fase < 0.25:
            x, v = 4 * A * fase, 4 * A * f
        elif fase < 0.75:
            x, v = A * (2 - 4 * fase), -4 * A * f
        else:
            x, v = A * (4 * fase - 4), 4 * A * f
    else:
        raise ValueError(p.tipo)
    if tau >= p.duracion:
        v = 0.0
    if p.eje == "pan":
        return x, 0.0, v, 0.0
    if p.eje == "tilt":
        return 0.0, x, 0.0, v
    return x, x, v, v


def velocidad_pico(p):
    if p.tipo in ("seno", "circulo"):
        return abs(p.amplitud) * 2 * math.pi * p.frecuencia
    if p.tipo == "triangular":
        return 4 * abs(p.amplitud) * p.frecuencia
    return 0.0                       # saltos: los limita el PI del ESP32 (ω_max, α_max)


def etiqueta(p):
    num = lambda x: f"{x:g}".replace(".", "p").replace("-", "m")
    e = f"{_CORTO[p.tipo]}_{p.eje}_{'cam' if p.modo == 'camara' else 'ref'}_A{num(p.amplitud)}"
    if p.tipo != "escalon":
        e += f"_f{num(p.frecuencia)}"
    return e[:32]


class PruebaVirtual:
    def __init__(self, lim_pan, lim_tilt, omega_max=180.0):
        self.lim = {"pan": tuple(lim_pan), "tilt": tuple(lim_tilt)}
        self.omega_max = float(omega_max)
        self.p = None
        self.t0 = None               # [s] inicio de la prueba (empieza T_PREVIO_S)
        self.origen = None           # (pan, tilt) [°]
        self.etiqueta = ""

    @property
    def activa(self):
        return self.p is not None

    @property
    def camara(self):
        return self.p is not None and self.p.modo == "camara"

    def total_s(self, p=None):
        p = p or self.p
        return T_PREVIO_S + p.duracion + T_FINAL_S

    def validar(self, p, origen):
        """None si se puede, o el motivo por el que no."""
        if p.tipo == "circulo" and p.eje != "ambos":
            return "el círculo usa los dos ejes: eje = ambos"
        if p.tipo != "escalon" and p.frecuencia <= 0:
            return "frecuencia > 0"
        vp = velocidad_pico(p)
        if vp > self.omega_max:
            return (f"velocidad pico {vp:.0f} °/s > ω_max {self.omega_max:.0f} °/s: "
                    "bajar la amplitud o la frecuencia")
        #* Recorrido: se muestrea el perfil completo y se compara con los límites desde el origen.
        n = 2000
        ext = {"pan": [0.0, 0.0], "tilt": [0.0, 0.0]}
        for i in range(n + 1):
            dp, dt, _, _ = forma(p, p.duracion * i / n)
            ext["pan"] = [min(ext["pan"][0], dp), max(ext["pan"][1], dp)]
            ext["tilt"] = [min(ext["tilt"][0], dt), max(ext["tilt"][1], dt)]
        for k, (o, (lo, hi)) in zip(("pan", "tilt"), zip(origen, (self.lim["pan"], self.lim["tilt"]))):
            a, b = o + ext[k][0], o + ext[k][1]
            if a < lo + MARGEN_LIM_DEG or b > hi - MARGEN_LIM_DEG:
                return (f"{k} recorrería [{a:+.1f}°, {b:+.1f}°] desde {o:+.1f}°, fuera de los límites "
                        f"[{lo:g}°, {hi:g}°]: bajar la amplitud o mover antes la plataforma")
        return None

    def iniciar(self, t, origen, p):
        motivo = self.validar(p, origen)
        if motivo:
            return False, motivo
        self.p, self.t0 = p, float(t)
        self.origen = (float(origen[0]), float(origen[1]))
        self.etiqueta = etiqueta(p)
        return True, self.etiqueta

    def objetivo(self, t):
        """(pan, tilt, vpan, vtilt) absolutos del objetivo virtual en el instante t [s]."""
        dp, dt, vp, vt = forma(self.p, t - self.t0 - T_PREVIO_S)
        return self.origen[0] + dp, self.origen[1] + dt, vp, vt

    def terminada(self, t):
        return self.activa and (t - self.t0) >= self.total_s()

    def detener(self, t=None):
        """Termina la prueba. Devuelve dónde está el objetivo en t (pan, tilt), o None.
        Sin t (o pasado el final), donde termina el perfil."""
        if not self.activa:
            return None
        fin = self.t0 + self.total_s()
        final = self.objetivo(fin if t is None else min(t, fin))[:2]
        self.p = self.t0 = self.origen = None
        self.etiqueta = ""
        return final

    def deteccion(self, t, pose, geo, t_proc_ms=0.0):
        """Lo que "vería" la cámara: el objetivo virtual proyectado con la pose real del cuadro."""
        pan, tilt = self.objetivo(t)[:2]
        try:
            u, w = geo.mundo_a_pix(pan, tilt, pose[0], pose[1])
        except ZeroDivisionError:
            u = w = float("nan")
        dentro = (u == u and w == w and 0.0 <= u <= geo.ancho - 1 and 0.0 <= w <= geo.alto - 1)
        if not dentro:
            return Resultado(False, motivo="virtual fuera del cuadro", t_proc_ms=t_proc_ms)
        return Resultado(True, u=u, w=w, pico=255, area=1, confianza=1.0, motivo="virtual",
                         t_proc_ms=t_proc_ms)

    def estado(self, t):
        """Para el tablero."""
        if not self.activa:
            return None
        p = self.p
        return {"tipo": p.tipo, "eje": p.eje, "modo": p.modo, "amplitud": p.amplitud,
                "frecuencia": p.frecuencia, "etiqueta": self.etiqueta,
                "t": round(max(0.0, t - self.t0), 1), "total": round(self.total_s(), 1)}
