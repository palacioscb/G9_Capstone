"""
barrido.py — BARRIDO: patrón de búsqueda entre PÉRDIDA y BÚSQUEDA (CS-5, SE-2).

Cuando el objetivo no reaparece en PÉRDIDA, antes de quedarse esperando en BÚSQUEDA la
plataforma recorre su campo de recorrido por si el objetivo salió del cuadro.

Recorrido (09-12-2026): pasadas HORIZONTALES de lado a lado en el MEDIO y ARRIBA (la parte de
abajo no se recorre), y al final vuelta al cero (0°, 0°):

        arriba (t1)    ◄──────────────────────────────┐
                                                      │ sube
        medio  (0°)    ──────────────────────────────►┘
                       ▲
                       └── SIEMPRE parte aquí (extremo izquierdo de la fila del medio)
        ... y al final vuelta a (0°, 0°).

#* Las filas van desde `fila_baja_deg` (0° = el medio) hasta el límite útil de arriba, separadas
#* a lo más `paso_tilt_deg` (25°; el campo vertical de la cámara es ~52°, así que se traslapan).
#* Con el recorrido útil de tilt de ±25° son dos filas: 0° y +25°.
#* Cada barrido parte de cero: mismo primer vértice, sin importar dónde quedó la plataforma.

#* INTERRUPCIÓN (09-12-2026): apenas hay una detección válida, la referencia se CONGELA donde está
#* la plataforma (no donde iba la referencia, que va adelantada). Con la cámara quieta la detección
#* se estabiliza, el supervisor junta sus n_adquisicion cuadros válidos seguidos y pasa a
#* SEGUIMIENTO. Antes el barrido seguía andando: a 25 °/s la detección salía intermitente, el
#* contador volvía a cero con cada cuadro perdido y el objetivo recién se adquiría al terminar el
#* recorrido, ya quieta en el centro. Si en `t_confirmar_s` no vuelve a haber una detección
#* válida, el objetivo se perdió de nuevo: el recorrido REPARTE DE CERO (primer vértice), no
#* retoma el tramo que tenía pendiente. El tope `max_s` sigue contando desde el primer inicio,
#* así que una falsa detección repetida no lo deja barriendo para siempre.

#* La referencia NO salta de vértice en vértice: avanza por el segmento a velocidad constante
#* (vel_deg_s), que es lo que permite ver el objetivo de paso. Un salto haría que el eje
#* corriera a ω_max y el objetivo pasaría barrido en pocos cuadros, con la imagen movida.

#! Los vértices NO son los límites de recorrido: se dejan `margen_deg` adentro. El firmware
#! declara falla si θ_med se sale de [límite − 5°, límite + 5°], y el PI llega al vértice con
#! atraso y algo de sobrepaso: apuntar justo al límite es pedir una falla de límite.
"""
import math


def _lim(x, lo, hi):
    return lo if x < lo else (hi if x > hi else x)


class Barrido:
    """Genera la referencia del barrido. No manda nada: main.py le pide la consigna de cada
    cuadro mientras el supervisor está en BARRIDO."""

    def __init__(self, pb, lim_pan, lim_tilt):
        self.pb = pb
        self.lim_pan, self.lim_tilt = lim_pan, lim_tilt
        self._fijar_campo()
        self.reiniciar()

    def _fijar_campo(self):
        """Toma el margen vigente. Se hace al EMPEZAR cada barrido: cambiarlo desde el tablero a
        mitad de camino movería los vértices con la plataforma en vuelo."""
        m = max(float(self.pb.margen_deg), 0.0)
        #* Margen por los dos lados. Si el recorrido es más chico que 2·margen, el eje no se mueve
        #* (vértices en 0): es preferible a invertir los límites.
        self.pan = self._utiles(self.lim_pan, m)
        self.tilt = self._utiles(self.lim_tilt, m)
        self.paso_tilt = max(float(getattr(self.pb, "paso_tilt_deg", 25.0)), 1.0)
        self.fila_baja = float(getattr(self.pb, "fila_baja_deg", 0.0))

    @staticmethod
    def _utiles(lim, margen):
        lo, hi = float(min(lim)), float(max(lim))
        a, b = lo + margen, hi - margen
        return (0.0, 0.0) if a >= b else (a, b)

    def filas(self):
        """Tilt de cada pasada horizontal, desde fila_baja (el medio) hacia arriba, separadas a lo
        más paso_tilt."""
        t0, t1 = self.tilt
        t0 = _lim(self.fila_baja, t0, t1)        #* la parte de abajo no se recorre
        if t1 - t0 <= 1e-9:
            return [t0]
        n = int(math.ceil((t1 - t0) / self.paso_tilt - 1e-9)) + 1
        return [t0 + (t1 - t0) * k / (n - 1) for k in range(n)]

    def vertices(self):
        """Pasadas horizontales alternando el sentido, subiendo entre una y otra, y vuelta al
        cero. Siempre parte en el extremo izquierdo de la fila más baja (el medio)."""
        a, b = self.pan
        v = []
        for k, f in enumerate(self.filas()):
            ini, fin = (a, b) if k % 2 == 0 else (b, a)
            v += [(ini, f), (fin, f)]
        v.append((0.0, 0.0))
        return v

    # ------------------------------------------------------------------
    def reiniciar(self):
        self.i = 0                    # vértice al que va
        self.ref = None               # referencia vigente [°]
        self.listo = False
        self.t0 = self.t_prev = None  # inicio del barrido y del cuadro anterior
        self.t_vertice = None         # desde cuándo espera que la plataforma llegue al vértice
        self.t_det = None             # última detección válida mientras se barre (pausa)
        self.recorrido = 0.0          # grados recorridos por la referencia [°]
        self.reinicios = 0            # veces que repartió de cero tras perder lo que vio

    def iniciar(self, t, pose):
        """Arranca desde donde está la plataforma (o desde el centro si no hay pose)."""
        self.reiniciar()
        self._fijar_campo()
        self.ref = (float(pose[0]), float(pose[1])) if pose else (0.0, 0.0)
        self.t0 = self.t_prev = t

    @property
    def en_pausa(self):
        return self.t_det is not None

    # ------------------------------------------------------------------
    def paso(self, t, pose, detectado=False):
        """Referencia (pan, tilt) de este cuadro. detectado: hay una detección válida en este
        cuadro (se pausa para confirmarla). Al terminar deja `listo` en True y sigue devolviendo
        el cero, para que la plataforma no quede a medio camino."""
        if self.ref is None:
            self.iniciar(t, pose)
        pb = self.pb
        #! Tope del paso de tiempo: tras una pausa (consola del ESP32, descarga de CSV) dt puede
        #! valer décimas de segundo y la referencia daría un salto. Se avanza a lo más un paso
        #! "normal" por cuadro.
        dt = _lim(t - self.t_prev, 0.0, 0.1)
        self.t_prev = t
        if self.listo:
            return self.ref

        #* Algo a la vista: se congela la referencia donde está la plataforma para confirmarlo.
        if detectado and pose is not None:
            if self.t_det is None:
                self.ref = (float(pose[0]), float(pose[1]))
            self.t_det = t
        if self.t_det is not None:
            if t - self.t_det <= float(getattr(pb, "t_confirmar_s", 0.5)):
                if self.t0 is not None:
                    self.t0 += dt            # la pausa no cuenta para el tope de duración
                self.t_vertice = None
                return self.ref
            #* Se volvió a perder: el recorrido reparte de cero desde donde está la plataforma.
            self.t_det = None
            self.i = 0
            self.reinicios += 1

        #! Tope de duración: si la plataforma no sigue la referencia (motores cortados, un eje
        #! trabado), el barrido no puede quedarse dando vueltas para siempre.
        if self.t0 is not None and (t - self.t0) > pb.max_s:
            return self._terminar()

        vert = self.vertices()
        destino = vert[self.i]
        dp, dtl = destino[0] - self.ref[0], destino[1] - self.ref[1]
        falta = math.hypot(dp, dtl)
        avance = max(float(pb.vel_deg_s), 0.1) * dt
        if falta > avance > 0.0:
            self.ref = (self.ref[0] + dp * avance / falta, self.ref[1] + dtl * avance / falta)
            self.recorrido += avance
            self.t_vertice = None
            return self.ref

        #* La referencia ya está en el vértice. Antes de seguir, se espera a que la PLATAFORMA
        #* llegue: el PI del ESP32 va atrasado (con Kp = 3 y 25 °/s, unos 8°), así que sin esta
        #* espera se cortarían las esquinas y quedaría campo sin mirar.
        self.recorrido += falta
        self.ref = destino
        if self.t_vertice is None:
            self.t_vertice = t
        llego = pose is None or (abs(pose[0] - destino[0]) <= pb.tol_deg
                                 and abs(pose[1] - destino[1]) <= pb.tol_deg)
        if llego or (t - self.t_vertice) > pb.espera_max_s:
            self.i += 1
            self.t_vertice = None
            if self.i >= len(vert):
                return self._terminar()
        return self.ref

    def _terminar(self):
        self.listo = True
        self.t_det = None
        self.i = len(self.vertices())
        self.ref = (0.0, 0.0)          #* siempre termina en el cero
        return self.ref

    # ------------------------------------------------------------------
    def estado(self):
        """Para el tablero y el registro."""
        n = len(self.vertices())
        return {"tramo": min(self.i + 1, n), "tramos": n, "listo": bool(self.listo),
                "pausa": self.en_pausa, "filas": len(self.filas()),
                "ref": list(self.ref) if self.ref else None, "recorrido_deg": round(self.recorrido, 1)}
