"""
supervisor.py — Supervisor de estados (SE-2 / SE-3), subconjunto para la PoC.

Estados según D19 (siete). En esta etapa se implementan las transiciones de
visión (BÚSQUEDA <-> SEGUIMIENTO <-> PÉRDIDA) y la entrada a MODO_SEGURO por
enlace caído. HOMING se omite mientras no haya finales de carrera ni AS5600.

BARRIDO (03-12-2026), entre PÉRDIDA y BÚSQUEDA: si el objetivo no reaparece, en vez de quedarse
esperando quieta, la plataforma recorre su campo de recorrido por si el objetivo salió del
cuadro (el patrón está en pt/barrido.py). Si aparece, SEGUIMIENTO; si el recorrido termina sin
encontrarlo, la plataforma queda en (0°, 0°) y el supervisor pasa a BÚSQUEDA, donde no se mueve
sola. Sólo se entra al barrido si hay con qué moverse (`barrido_ok`): sin motores habilitados,
PÉRDIDA pasa directo a BÚSQUEDA, como antes.

Salida de MODO_SEGURO (19-11-2026), sin volver a ejecutar main.py:
  - rearmar(): rearme MANUAL desde el tablero (D21). Vuelve a INICIALIZACIÓN y repite el
    arranque; si la causa sigue presente, paso() entra de nuevo a MODO_SEGURO y dice por qué.
  - rearme automático, sólo con los motores cortados (la RPi no está moviendo nada): cuando el
    enlace lleva t_rearme_auto_s sano y el ESP32 no reporta falla. Cubre el caso de encender
    o reiniciar el ESP32 con main.py ya corriendo.

Nota: el diseño fija un ciclo de 20 Hz con eventos enclavados; aquí se evalúa
una vez por cuadro, lo que es equivalente para la PoC (tasa de cámara > 20 Hz).
"""
from enum import Enum


class Estado(str, Enum):
    INICIALIZACION = "INICIALIZACION"
    HOMING = "HOMING"
    BUSQUEDA = "BUSQUEDA"
    BARRIDO = "BARRIDO"
    SEGUIMIENTO = "SEGUIMIENTO"
    PERDIDA = "PERDIDA"
    MODO_SEGURO = "MODO_SEGURO"
    DETENIDO = "DETENIDO"


class Supervisor:
    def __init__(self, ps, con_actuadores=False):
        self.ps = ps
        self.con_actuadores = con_actuadores
        self.estado = Estado.INICIALIZACION
        self.validos_seguidos = 0
        self.t_ult_valida = None
        self.t_entrada = 0.0
        self.bitacora = []          # SE-6: (t, desde, hacia, causa)
        self.falla = None
        self._t_sano = None         # desde cuándo la causa del MODO_SEGURO ya no está
        self._t_rearme = None       # instante del último rearme (plazo de gracia)

    # ------------------------------------------------------------------
    def _ir(self, t, nuevo, causa):
        if nuevo != self.estado:
            self.bitacora.append((t, self.estado.value, nuevo.value, causa))
            self.estado = nuevo
            self.t_entrada = t

    def reconocer_falla(self, t):
        """SE-5: rearme sólo manual (D21)."""
        if self.estado == Estado.MODO_SEGURO:
            self._ir(t, Estado.DETENIDO, "reconocimiento del operador")

    def rearmar(self, t, causa="rearme desde el tablero"):
        """Sale de MODO_SEGURO (o DETENIDO) y repite el arranque: INICIALIZACIÓN -> HOMING ->
        BÚSQUEDA. Devuelve True si había algo que rearmar."""
        if self.estado not in (Estado.MODO_SEGURO, Estado.DETENIDO):
            return False
        self.falla, self._t_sano = None, None
        self.validos_seguidos, self.t_ult_valida = 0, None
        self._t_rearme = t
        self._ir(t, Estado.INICIALIZACION, causa)
        return True

    def reiniciar_busqueda(self, t, causa):
        """Vuelve a BÚSQUEDA desde SEGUIMIENTO, PÉRDIDA o BARRIDO y exige adquirir de nuevo.
        Se usa al cambiar de objetivo desde el tablero: lo que se venía siguiendo ya no vale."""
        self.validos_seguidos = 0
        self.t_ult_valida = None
        if self.estado in (Estado.SEGUIMIENTO, Estado.PERDIDA, Estado.BARRIDO):
            self._ir(t, Estado.BUSQUEDA, causa)

    # ------------------------------------------------------------------
    def paso(self, t, det_valida, confianza, enlace_ok=True, homing_ok=True, falla_actuador=False,
             rearme_auto=False, barrido_ok=False, barrido_listo=False, causa_actuador=""):
        """Una evaluación. t [s]; det_valida: bool; confianza: EP-5 en [0,1].
        homing_ok: el ESP32 entrega posición absoluta válida (AS5600 con telemetría).
        falla_actuador: el ESP32 reporta FALLA (supervisor local, CS-9).
        rearme_auto: se permite salir solo de MODO_SEGURO (motores cortados).
        barrido_ok: se puede barrer ahora (barrido activo, motores habilitados, sin referencia
        manual del tablero). Con False, PÉRDIDA pasa directo a BÚSQUEDA, como antes del 03-12.
        barrido_listo: el barrido terminó su recorrido (pt/barrido.py).
        causa_actuador: motivo exacto que anunció el ESP32 ("FINAL DE CARRERA pan, tope
        POSITIVO (theta +59.80 deg)"). Queda en la bitácora, que es lo que se ve en el tablero:
        el bit de falla no distingue el tope físico del límite por software."""
        ps = self.ps
        if self.estado == Estado.MODO_SEGURO and rearme_auto and enlace_ok and not falla_actuador:
            if self._t_sano is None:
                self._t_sano = t
            elif t - self._t_sano >= getattr(ps, "t_rearme_auto_s", 1.0):
                self.rearmar(t, "causa despejada con los motores cortados")
        else:
            self._t_sano = None
        #* Tras un rearme, el ESP32 tarda unos milisegundos en informar su estado nuevo. Durante
        #* t_gracia_rearme_s no se juzga con la telemetría vieja: si no, el rearme caería de
        #* inmediato otra vez en MODO_SEGURO y habría que pedirlo dos veces.
        if self.estado == Estado.INICIALIZACION and self._t_rearme is not None:
            if t - self._t_rearme < getattr(ps, "t_gracia_rearme_s", 0.3):
                return self.estado
            self._t_rearme = None
        if det_valida:
            self.validos_seguidos += 1
            self.t_ult_valida = t
        else:
            self.validos_seguidos = 0
        t_sin = (t - self.t_ult_valida) if self.t_ult_valida is not None else float("inf")

        # Prioridad: falla > pérdida > adquisición
        if not enlace_ok and self.estado not in (Estado.MODO_SEGURO, Estado.DETENIDO):
            self.falla = "enlace caído"
            self._ir(t, Estado.MODO_SEGURO, self.falla)
            return self.estado
        if falla_actuador and self.estado not in (Estado.MODO_SEGURO, Estado.DETENIDO):
            self.falla = f"ESP32: {causa_actuador}" if causa_actuador else "falla reportada por el ESP32"
            self._ir(t, Estado.MODO_SEGURO, self.falla)
            return self.estado

        e = self.estado
        if e == Estado.INICIALIZACION:
            self._ir(t, Estado.HOMING if self.con_actuadores else Estado.BUSQUEDA,
                     "autodiagnóstico OK" + ("" if self.con_actuadores else " (homing omitido: sin actuadores)"))
        elif e == Estado.HOMING:
            #* Con AS5600 absolutos el homing es leer la posición: basta con telemetría válida.
            #todo Con finales de carrera, agregar la búsqueda de referencia mecánica.
            if homing_ok:
                self._ir(t, Estado.BUSQUEDA, "posición absoluta disponible (AS5600)")
        elif e == Estado.BUSQUEDA:
            if self.validos_seguidos >= ps.n_adquisicion:
                self._ir(t, Estado.SEGUIMIENTO, f"objetivo válido {ps.n_adquisicion} cuadros")
        elif e == Estado.SEGUIMIENTO:
            if t_sin > ps.t_perdida_s:
                self._ir(t, Estado.PERDIDA, f"sin detección {t_sin*1e3:.0f} ms")
            elif confianza < ps.conf_min:
                self._ir(t, Estado.PERDIDA, f"confianza {confianza:.2f}")
        elif e == Estado.PERDIDA:
            if self.validos_seguidos >= ps.n_adquisicion:
                self._ir(t, Estado.SEGUIMIENTO, "reaparición validada")
            elif t - self.t_entrada > ps.t_reintento_s:
                #* Antes de rendirse, recorrer el campo por si el objetivo salió del cuadro.
                if barrido_ok:
                    self._ir(t, Estado.BARRIDO, "sin reaparición: se barre el campo")
                else:
                    self._ir(t, Estado.BUSQUEDA, "sin reaparición")
        elif e == Estado.BARRIDO:
            #* Encontrarlo manda: el barrido se abandona donde iba.
            if self.validos_seguidos >= ps.n_adquisicion:
                self._ir(t, Estado.SEGUIMIENTO, f"objetivo encontrado en el barrido ({ps.n_adquisicion} cuadros)")
            elif barrido_listo:
                self._ir(t, Estado.BUSQUEDA, "barrido completo sin objetivo: de vuelta al centro")
            elif not barrido_ok:
                #! Se cortaron los motores (o el tablero tomó el mando) en pleno barrido.
                self._ir(t, Estado.BUSQUEDA, "barrido interrumpido")
        return self.estado
