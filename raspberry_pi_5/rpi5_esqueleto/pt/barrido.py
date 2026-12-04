"""
barrido.py — BARRIDO: patrón de búsqueda entre PÉRDIDA y BÚSQUEDA (CS-5, SE-2).

Cuando el objetivo no reaparece en PÉRDIDA, antes de quedarse esperando en BÚSQUEDA la
plataforma recorre su campo de recorrido por si el objetivo salió del cuadro:

        (−pan, +tilt) ────────────────► (+pan, +tilt)
              ▲   arriba-izq.              arriba-der. │
              │                                        │
        (−pan, 0) ◄── 1. izquierda                     ▼
              │                                   (+pan, −tilt)
              ▼                                     abajo-der.
        (−pan, −tilt) ◄────────────────────────────────┘
          abajo-izq.  └──► 6. vuelta al centro (0°, 0°)

#* La referencia NO salta de vértice en vértice: avanza por el segmento a velocidad constante
#* (vel_deg_s), que es lo que permite ver el objetivo de paso. Un salto haría que el eje
#* corriera a ω_max y el objetivo pasaría barrido en pocos cuadros, con la imagen movida.
#* Si el objetivo aparece, el supervisor pasa a SEGUIMIENTO y el barrido se abandona donde iba.
#* Si se completa sin encontrarlo, la plataforma vuelve a (0°, 0°) —el centro de la escena— y el
#* supervisor pasa a BÚSQUEDA, donde ya no se mueve sola.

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

    @staticmethod
    def _utiles(lim, margen):
        lo, hi = float(min(lim)), float(max(lim))
        a, b = lo + margen, hi - margen
        return (0.0, 0.0) if a >= b else (a, b)

    def vertices(self):
        """El recorrido pedido: izquierda, arriba-izq., arriba-der., abajo-der., abajo-izq. y
        vuelta al centro."""
        p0, p1 = self.pan
        t0, t1 = self.tilt
        return [(p0, 0.0), (p0, t1), (p1, t1), (p1, t0), (p0, t0), (0.0, 0.0)]

    # ------------------------------------------------------------------
    def reiniciar(self):
        self.i = 0                    # vértice al que va
        self.ref = None               # referencia vigente [°]
        self.listo = False
        self.t0 = self.t_prev = None  # inicio del barrido y del cuadro anterior
        self.t_vertice = None         # desde cuándo espera que la plataforma llegue al vértice
        self.recorrido = 0.0          # grados recorridos por la referencia [°]

    def iniciar(self, t, pose):
        """Arranca desde donde está la plataforma (o desde el centro si no hay pose)."""
        self.reiniciar()
        self._fijar_campo()
        self.ref = (float(pose[0]), float(pose[1])) if pose else (0.0, 0.0)
        self.t0 = self.t_prev = t

    # ------------------------------------------------------------------
    def paso(self, t, pose):
        """Referencia (pan, tilt) de este cuadro. Al terminar deja `listo` en True y sigue
        devolviendo el centro, para que la plataforma no quede a medio camino."""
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
        self.i = len(self.vertices())
        self.ref = (0.0, 0.0)          #* siempre termina mirando al centro de la escena
        return self.ref

    # ------------------------------------------------------------------
    def estado(self):
        """Para el tablero y el registro."""
        n = len(self.vertices())
        return {"tramo": min(self.i + 1, n), "tramos": n, "listo": bool(self.listo),
                "ref": list(self.ref) if self.ref else None, "recorrido_deg": round(self.recorrido, 1)}
