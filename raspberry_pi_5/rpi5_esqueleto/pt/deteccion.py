"""
deteccion.py — Procesamiento de imagen (PI-2 a PI-6): detectores de los tres objetivos.

Todos con la misma interfaz `procesar(img, usar_ventana, v=None) -> Resultado`:

  DetectorForma      por FORMA, sobre el plano Y: silueta por contraste local y filtro de
                     figura con descriptores de Fourier (pt/formas.py). Es el detector del
                     AVIÓN y del objeto circular (revisión de los ayudantes, 18-11-2026:
                     "detector de imagen, no de luz"). Requiere OpenCV.
  DetectorLaserRojo  por COLOR, sobre el plano V, con confirmación de brillo en Y
                     (algoritmo de mi_proyecto_camara/laser_op.py). Punto láser. Modo
                     "absoluto" (umbrales fijos) o "local" (contraste con el entorno, 01-12-2026).
  DetectorLuz        por BRILLO con búsqueda por bloques (flash del celular).
  DetectorLaser      por BRILLO, sobre el plano Y (el original del esqueleto).
  DetectorAvionRojo  avión por COLOR rojo (plano V). Anterior a la detección por forma:
                     queda como opción aparte con el nombre "avion_rojo" (restituido 19-11).

Los detectores de punto usan sólo NumPy; el de forma además OpenCV.

  PI-2  recorte a la ventana de interés (seguimiento) o cuadro completo
  PI-3  candidato: pico de brillo (Y) o zona más roja por bloques (V)
  PI-4  la ventana se centra en la detección anterior (asociación trivial: 1 candidato)
  PI-5  centroide subpíxel ponderado alrededor del candidato
  PI-6  validación: área de la mancha y salto máximo respecto del cuadro anterior

El detector "avion" NO usa color ni brillo. El detector por color rojo se retiró el
18-11-2026 y se restituyó el 19-11-2026 como objetivo aparte ("avion_rojo"), sin tocar al
detector por forma. Las vistas del avión se APRENDEN del avión real (herramientas/aprender_forma.py,
quedan en formas.json); no hay siluetas de avión incorporadas.

Pendiente: validar el detector por forma con la cámara de la RPi; corrección de distorsión
aplicada al punto.
"""
#* Por qué el detector rojo es el de trabajo: un rojo puro tiene Y ≈ 0,30·R ≈ 76, bajo el
#* umbral de 180 del detector por brillo (salvo que el centro del punto sature), y
#* cualquier lámpara o reflejo blanco le gana al láser en brillo. En el plano V, una
#* fuente blanca queda en ≈ 128 (neutro) y no dispara.
import time
from dataclasses import dataclass

import numpy as np


@dataclass
class Resultado:
    valido: bool
    u: float = float("nan")     # centroide subpíxel [px]
    w: float = float("nan")
    pico: int = 0               # nivel máximo en la ventana [0..255]
    area: int = 0               # píxeles de la mancha
    confianza: float = 0.0      # [0, 1]
    motivo: str = ""            # por qué se rechazó (diagnóstico PI-8)
    t_proc_ms: float = 0.0
    forma: str = ""             # detector por forma: plantilla más parecida
    dist: float = float("nan")  # y su distancia (0 = idéntica; se acepta si <= dist_max)


class DetectorAvionRojo:
    """Detector de un AVIÓN ROJO en el plano V (Cr) de YUV420,
    con umbral fijo y estructura robusta imitando a DetectorLuz.
    """
    def __init__(self, p_avion):
        self.p = p_avion.deteccion_avion
        self.ultimo = None
        self._idx = np.arange(4096, dtype=np.int64)

    def reiniciar(self):
        self.ultimo = None

    def procesar(self, img, usar_ventana=True, v=None):
        t0 = time.perf_counter()
        
        # Extracción segura y robusta del plano V del búfer YUV420 de Picamera2
        if v is None:
            h_total, stride = img.shape
            h = 480  # Altura nominal
            v_start_row = h + h // 4
            v_end_row = h + h // 2
            v = img[v_start_row:v_end_row, :stride][:, :640 // 2]

        r = self._procesar(v, usar_ventana)
        r.t_proc_ms = (time.perf_counter() - t0) * 1e3
        if r.valido:
            self.ultimo = (r.u, r.w)
        return r

    def _centroide(self, v_mat, cx, cy, umbral=None):
        #* umbral None = modo absoluto (v_umbral sobre V, como siempre). Con un número, v_mat es el
        #* mapa de contraste ΔV del modo local y umbral es dv_min.
        p = self.p
        h, w = v_mat.shape
        r = p.roi_r
        x0, x1 = max(cx - r, 0), min(cx + r + 1, w)
        y0, y1 = max(cy - r, 0), min(cy + r + 1, h)
        win = v_mat[y0:y1, x0:x1]
        if win.size == 0:
            return None

        local = umbral is not None
        if not local:
            umbral = p.v_umbral
        pico = int(win.max())
        if pico < umbral:
            return None

        if local:
            #* Centroide BINARIO: todo píxel sobre dv_min pesa igual. El avión es un objeto extenso y
            #* su centro es el de su figura; ponderar por ΔV lo corre hacia el lado iluminado cuando
            #* cruza el borde de una sombra (ahí el entorno resta contraste a la mitad en sombra).
            q = (win >= np.float32(umbral)).astype(np.float32)
        else:
            q = win.astype(np.int16) - umbral
            np.maximum(q, 0, out=q)
        area = int(np.count_nonzero(q))
        s = float(q.sum()) if local else int(q.sum())
        
        if area < p.min_pix or s <= 0:
            return None
            
        u_v = x0 + float(q.sum(axis=0) @ self._idx[: x1 - x0]) / s
        w_v = y0 + float(q.sum(axis=1) @ self._idx[: y1 - y0]) / s
        
        u_full = u_v * 2.0
        w_full = w_v * 2.0
        return u_full, w_full, pico, area

    def _buscar(self, v_mat, b, x_off=0, y_off=0, v_completa=None, umbral=None):
        if int(v_mat.max()) < (self.p.v_umbral if umbral is None else umbral):
            return None
        h, w = v_mat.shape
        hb, wb = h // b, w // b
        if hb == 0 or wb == 0:
            return None
        if umbral is None:
            suma = v_mat[: hb * b, : wb * b].reshape(hb, b, wb, b).sum(axis=(1, 3), dtype=np.uint32)
        else:
            #* Modo local: sólo suman los píxeles sobre dv_min (el borde de una sombra deja una
            #* franja larga de ΔV bajo que, sumada, podría ganarle al avión).
            fuerte = np.where(v_mat >= umbral, v_mat, 0.0)
            suma = fuerte[: hb * b, : wb * b].reshape(hb, b, wb, b).sum(axis=(1, 3))
        by, bx = divmod(int(suma.argmax()), wb)
        return self._centroide(v_completa, x_off + bx * b + b // 2, y_off + by * b + b // 2, umbral)

    def _procesar(self, v, usar_ventana):
        p = self.p
        H, W = v.shape
        res = None
        umbral = None                                    # modo absoluto
        if getattr(p, "modo", "absoluto") == "local":
            #* Mapa de contraste ΔV sobre todo el plano V (~1 ms): desde aquí se busca igual que en
            #* el modo absoluto, con dv_min en vez de v_umbral. «Pico» pasa a mostrar ΔV.
            d = v.astype(np.float32) - media_caja(v, max(1, int(p.radio_fondo)))
            np.maximum(d, 0.0, out=d)
            v, umbral = d, float(p.dv_min)

        if usar_ventana and self.ultimo is not None:
            m = p.ventana_seguimiento // 2
            uc, wc = int(round(self.ultimo[0] / 2.0)), int(round(self.ultimo[1] / 2.0))
            x0, x1 = max(0, uc - m), min(W, uc + m)
            y0, y1 = max(0, wc - m), min(H, wc + m)
            res = self._buscar(v[y0:y1, x0:x1], p.bloque_ventana, x0, y0, v, umbral)

        if res is None:
            res = self._buscar(v, p.bloque_global, 0, 0, v, umbral)

        if res is None:
            if umbral is not None:
                return Resultado(False, pico=int(v.max()), motivo=f"sin contraste rojo (ΔV máx={float(v.max()):.0f})")
            return Resultado(False, pico=int(v.max()), motivo="sin avion rojo sobre umbral")

        u, w, pico, area = res
        
        if self.ultimo is not None:
            salto = float(np.hypot(u - self.ultimo[0], w - self.ultimo[1]))
            if salto > p.salto_max_px:
                return Resultado(False, u, w, pico, area, motivo=f"salto {salto:.0f} px")
                
        if umbral is not None:
            conf = float(np.clip((pico - umbral) / max(127 - umbral, 1) * 0.5 + 0.5, 0.0, 1.0))
        else:
            conf = float(np.clip((pico - p.v_umbral) / max(255 - p.v_umbral, 1) * 0.5 + 0.5, 0.0, 1.0))
        return Resultado(True, u, w, pico, area, conf)


class DetectorLaser:
    def __init__(self, p_det):
        self.p = p_det
        self.ultimo = None      # (u, w) de la última detección válida

    def reiniciar(self):
        self.ultimo = None

    def procesar(self, img, usar_ventana=True, v=None):
        """img: matriz 2-D uint8 (luminancia, alto x ancho). v se ignora. Devuelve Resultado."""
        t0 = time.perf_counter()
        r = self._procesar(img, usar_ventana)
        r.t_proc_ms = (time.perf_counter() - t0) * 1e3
        if r.valido:
            self.ultimo = (r.u, r.w)
        return r

    # ------------------------------------------------------------------
    def _procesar(self, img, usar_ventana):
        p = self.p
        H, W = img.shape

        # PI-2 / PI-4: ventana de interés
        x0, y0, x1, y1 = 0, 0, W, H
        if usar_ventana and self.ultimo is not None:
            m = p.ventana_seguimiento // 2
            uc, wc = int(round(self.ultimo[0])), int(round(self.ultimo[1]))
            x0, x1 = max(0, uc - m), min(W, uc + m)
            y0, y1 = max(0, wc - m), min(H, wc + m)
        roi = img[y0:y1, x0:x1]

        # PI-3: candidato = pico de brillo
        idx = int(np.argmax(roi))
        wp, up = divmod(idx, roi.shape[1])
        pico = int(roi[wp, up])
        if pico < p.umbral_abs:
            return Resultado(False, pico=pico, motivo="sin pico sobre umbral")

        # PI-5: centroide ponderado en una ventana alrededor del pico
        n = p.medio_lado_mancha
        a0, a1 = max(0, up - n), min(roi.shape[1], up + n + 1)
        b0, b1 = max(0, wp - n), min(roi.shape[0], wp + n + 1)
        parche = roi[b0:b1, a0:a1].astype(np.float32)
        umbral = p.frac_pico * pico
        peso = parche - umbral
        peso[peso < 0] = 0.0
        area = int(np.count_nonzero(peso))
        s = float(peso.sum())
        if s <= 0:
            return Resultado(False, pico=pico, motivo="mancha vacía")
        vv, uu = np.mgrid[b0:b1, a0:a1]
        u = float((peso * uu).sum() / s) + x0
        w = float((peso * vv).sum() / s) + y0

        # PI-6: validación
        if not (p.area_min <= area <= p.area_max):
            return Resultado(False, u, w, pico, area, motivo=f"área {area} fuera de rango")
        if self.ultimo is not None:
            salto = np.hypot(u - self.ultimo[0], w - self.ultimo[1])
            if salto > p.salto_max_px:
                return Resultado(False, u, w, pico, area, motivo=f"salto {salto:.0f} px")

        # confianza simple: contraste del pico respecto del umbral
        fondo = float(np.median(roi[::8, ::8]))
        conf = float(np.clip((pico - fondo) / 255.0 * 2.0, 0.0, 1.0))
        return Resultado(True, u, w, pico, area, conf)


# ===========================================================================
try:
    import cv2 as _cv2                                   # más rápido; si no está, queda NumPy
except ImportError:
    _cv2 = None


def media_caja(a, r):
    """Promedio de `a` en una ventana (2r+1) x (2r+1) centrada en cada píxel. Con OpenCV, filtro
    de caja con el borde replicado; sin OpenCV, imagen integral con la ventana recortada en los
    bordes. Lejos del borde de la imagen ambos dan lo mismo."""
    if _cv2 is not None:
        return _cv2.blur(a.astype(np.float32), (2 * r + 1, 2 * r + 1), borderType=_cv2.BORDER_REPLICATE)
    h, w = a.shape
    ii = np.zeros((h + 1, w + 1), np.int64)
    ii[1:, 1:] = a.astype(np.int64).cumsum(0).cumsum(1)
    fy, fx = np.arange(h), np.arange(w)
    y0, y1 = np.clip(fy - r, 0, h), np.clip(fy + r + 1, 0, h)
    x0, x1 = np.clip(fx - r, 0, w), np.clip(fx + r + 1, 0, w)
    s = ii[y1][:, x1] - ii[y0][:, x1] - ii[y1][:, x0] + ii[y0][:, x0]
    n = (y1 - y0)[:, None] * (x1 - x0)[None, :]
    return (s / n).astype(np.float32)


class DetectorLaserRojo:
    """Detector de láser ROJO por crominancia (plano V del YUV420), de laser_op.py.
    """
    #* Trabaja en el plano V (media resolución: 4 veces menos píxeles) y devuelve el centroide
    #* en píxeles del plano Y. La muestra V (i, j) cubre los píxeles 2j y 2j+1, cuyo centro es
    #* 2j + 0,5 (con la convención de que el píxel entero n tiene su centro en n).
    #* Pasos: búsqueda por bloques (inmune a un píxel caliente) -> centroide ponderado
    #* alrededor del mejor bloque -> confirmación de brillo en Y (descarta ropa o carteles
    #* rojos oscuros) -> validación de área y salto (PI-6, igual que el detector por brillo).

    V_NEUTRO = 128

    def __init__(self, p_roja):
        self.p = p_roja
        self.ultimo = None      # (u, w) de la última detección válida, en px del plano Y

    def reiniciar(self):
        self.ultimo = None

    def procesar(self, img, usar_ventana=True, v=None):
        """img: plano Y (alto x ancho). v: plano V (alto/2 x ancho/2). Devuelve Resultado."""
        t0 = time.perf_counter()
        if v is None:
            r = Resultado(False, motivo="sin plano V (fuente sin color)")
        else:
            r = self._procesar(img, v, usar_ventana)
        r.t_proc_ms = (time.perf_counter() - t0) * 1e3
        if r.valido:
            self.ultimo = (r.u, r.w)
        return r

    # ------------------------------------------------------------------
    def _procesar(self, y, v, usar_ventana):
        p = self.p
        h, w = v.shape

        # PI-2 / PI-4: ventana de interés, en coordenadas del plano V
        x0, y0, x1, y1 = 0, 0, w, h
        if usar_ventana and self.ultimo is not None:
            m = max(p.ventana_seguimiento // 4, p.bloque)       # medio lado en px de V
            uc = int(round((self.ultimo[0] - 0.5) / 2))
            wc = int(round((self.ultimo[1] - 0.5) / 2))
            x0, x1 = max(0, uc - m), min(w, uc + m)
            y0, y1 = max(0, wc - m), min(h, wc + m)
        if getattr(p, "modo", "absoluto") == "local":
            return self._procesar_local(y, v, x0, y0, x1, y1)
        roi = v[y0:y1, x0:x1]
        if roi.size == 0:
            return Resultado(False, motivo="ventana vacía")
        pico_v = int(roi.max())
        if pico_v < p.v_umbral:                       # salida rápida: nada rojo
            return Resultado(False, pico=pico_v, motivo="sin rojo sobre umbral")

        # PI-3: bloque b x b más rojo (suma por bloques)
        b = p.bloque
        hb, wb = roi.shape[0] // b, roi.shape[1] // b
        if hb == 0 or wb == 0:
            idx = int(np.argmax(roi))
            cy, cx = divmod(idx, roi.shape[1])
        else:
            suma = roi[:hb * b, :wb * b].reshape(hb, b, wb, b).sum(axis=(1, 3), dtype=np.uint32)
            by, bx = divmod(int(suma.argmax()), wb)
            cx, cy = bx * b + b // 2, by * b + b // 2

        # PI-5: centroide ponderado en un radio 1,5·b alrededor del bloque
        rad = (3 * b) // 2
        a0, a1 = max(0, cx - rad), min(roi.shape[1], cx + rad)
        c0, c1 = max(0, cy - rad), min(roi.shape[0], cy + rad)
        ven = roi[c0:c1, a0:a1]
        pico = int(ven.max())
        if pico < p.v_umbral:
            return Resultado(False, pico=pico, motivo="bloque rojo sin pico")
        corte = self.V_NEUTRO + p.frac_corte * (pico - self.V_NEUTRO)
        peso = ven.astype(np.float32) - corte
        peso[peso < 0] = 0.0
        area_v = int(np.count_nonzero(peso))
        s = float(peso.sum())
        if s <= 0:
            return Resultado(False, pico=pico, motivo="mancha vacía")
        vv, uu = np.mgrid[c0:c1, a0:a1]
        mx = float((peso * uu).sum() / s) + x0
        my = float((peso * vv).sum() / s) + y0
        u_real, w_real = 2.0 * mx + 0.5, 2.0 * my + 0.5
        area = 4 * area_v                               # en px del plano Y

        # Confirmación de brillo en Y (ventana 7x7)
        if p.y_min > 0:
            ui, wi = int(u_real), int(w_real)
            brillo = int(y[max(wi - 3, 0): wi + 4, max(ui - 3, 0): ui + 4].max())
            if brillo < p.y_min:
                return Resultado(False, u_real, w_real, pico, area, motivo=f"rojo sin brillo (Y={brillo})")

        # PI-6: validación
        if not (p.area_min <= area <= p.area_max):
            return Resultado(False, u_real, w_real, pico, area, motivo=f"área {area} fuera de rango")
        if self.ultimo is not None:
            salto = np.hypot(u_real - self.ultimo[0], w_real - self.ultimo[1])
            if salto > p.salto_max_px:
                return Resultado(False, u_real, w_real, pico, area, motivo=f"salto {salto:.0f} px")

        conf = float(np.clip((pico - self.V_NEUTRO) / 127.0, 0.0, 1.0))
        return Resultado(True, u_real, w_real, pico, area, conf)

    # ------------------------------------------------------------------
    def _procesar_local(self, y, v, x0, y0, x1, y1):
        """Modo "local": el punto debe ser más rojo (ΔV) y más brillante (ΔY) que su ENTORNO.
        Una pared en sombra o con tinte rojizo es pareja (ΔV ≈ 0); el láser destaca en ambos casos.
        El campo `pico` del Resultado lleva ΔV (lo que muestra el tablero en «Pico / área»)."""
        p = self.p
        h, w = v.shape
        r = max(1, int(p.radio_fondo))
        #* El entorno se calcula sobre la ventana AGRANDADA en r: así el borde de la ventana de
        #* seguimiento tiene su entorno completo, igual que en el cuadro completo.
        X0, Y0, X1, Y1 = max(0, x0 - r), max(0, y0 - r), min(w, x1 + r), min(h, y1 + r)
        roi = v[y0:y1, x0:x1]
        if roi.size == 0:
            return Resultado(False, motivo="ventana vacía")
        fondo = media_caja(v[Y0:Y1, X0:X1], r)[y0 - Y0:y1 - Y0, x0 - X0:x1 - X0]
        d = roi.astype(np.float32) - fondo
        np.maximum(d, 0.0, out=d)
        pico_d = float(d.max())
        if pico_d < p.dv_min:
            return Resultado(False, pico=int(pico_d), motivo=f"sin contraste rojo (ΔV={pico_d:.0f})")

        # PI-3: bloque b x b de mayor contraste rojo. Sólo suman los píxeles sobre dv_min: el borde
        #* de una sombra deja una franja LARGA de ΔV bajo que, sumada, le ganaría a un punto chico.
        b = p.bloque
        hb, wb = d.shape[0] // b, d.shape[1] // b
        if hb == 0 or wb == 0:
            cy, cx = divmod(int(np.argmax(d)), d.shape[1])
        else:
            fuerte = np.where(d >= p.dv_min, d, 0.0)
            suma = fuerte[:hb * b, :wb * b].reshape(hb, b, wb, b).sum(axis=(1, 3))
            by, bx = divmod(int(suma.argmax()), wb)
            cx, cy = bx * b + b // 2, by * b + b // 2

        # PI-5: centroide ponderado por el contraste, en un radio 1,5·b alrededor del bloque
        rad = (3 * b) // 2
        a0, a1 = max(0, cx - rad), min(d.shape[1], cx + rad)
        c0, c1 = max(0, cy - rad), min(d.shape[0], cy + rad)
        ven = d[c0:c1, a0:a1]
        pico = float(ven.max())
        if pico < p.dv_min:
            return Resultado(False, pico=int(pico), motivo=f"bloque sin contraste rojo (ΔV={pico:.0f})")
        peso = ven - p.frac_corte * pico
        peso[peso < 0] = 0.0
        area_v = int(np.count_nonzero(peso))
        s = float(peso.sum())
        if s <= 0:
            return Resultado(False, pico=int(pico), motivo="mancha vacía")
        vv, uu = np.mgrid[c0:c1, a0:a1]
        mx = float((peso * uu).sum() / s) + x0
        my = float((peso * vv).sum() / s) + y0
        u_real, w_real = 2.0 * mx + 0.5, 2.0 * my + 0.5
        area = 4 * area_v

        # Contraste de brillo en Y: máximo 7x7 en el punto contra la MEDIANA del entorno
        #* (la mediana no la sube el propio punto, que ocupa poco del entorno).
        if p.dy_min > 0:
            ui, wi = int(u_real), int(w_real)
            brillo = int(y[max(wi - 3, 0): wi + 4, max(ui - 3, 0): ui + 4].max())
            R = 2 * r                                    # mismo entorno, en px del plano Y
            entorno = y[max(wi - R, 0): wi + R + 1, max(ui - R, 0): ui + R + 1]
            dy = brillo - float(np.median(entorno))
            if dy < p.dy_min:
                return Resultado(False, u_real, w_real, int(pico), area,
                                 motivo=f"rojo sin contraste de brillo (ΔY={dy:.0f})")

        # PI-6: validación (igual que el modo absoluto)
        if not (p.area_min <= area <= p.area_max):
            return Resultado(False, u_real, w_real, int(pico), area, motivo=f"área {area} fuera de rango")
        if self.ultimo is not None:
            salto = np.hypot(u_real - self.ultimo[0], w_real - self.ultimo[1])
            if salto > p.salto_max_px:
                return Resultado(False, u_real, w_real, int(pico), area, motivo=f"salto {salto:.0f} px")

        conf = float(np.clip(pico / 64.0, 0.0, 1.0))
        return Resultado(True, u_real, w_real, int(pico), area, conf)


# ===========================================================================
class DetectorLuz:
    """Detector de una FUENTE DE LUZ (flash del celular) en el plano Y. Viene de
    mi_proyecto_camara/luz_2.py (Detector, buscar_zona y centroide_local), con la misma
    interfaz que los otros detectores y la validación PI-6 (área y salto).
    """
    #* Pasos (luz_2): salida rápida si el máximo no llega al umbral -> suma por bloques b×b y
    #* mejor bloque (un píxel caliente aislado no gana a una mancha) -> centroide ponderado con
    #* pesos (Y − 0,7·pico) alrededor del bloque. En SEGUIMIENTO busca primero en una ventana
    #* alrededor de la última detección y, si no encuentra, en el cuadro completo.
    #! Cualquier luz blanca intensa compite (lámparas, ventanas, reflejos): este detector no
    #! distingue color. Para el láser rojo usar DetectorLaserRojo (--detector rojo).

    def __init__(self, p_luz):
        self.p = p_luz
        self.ultimo = None
        self._idx = np.arange(4096, dtype=np.int64)

    def reiniciar(self):
        self.ultimo = None

    def procesar(self, img, usar_ventana=True, v=None):
        t0 = time.perf_counter()
        r = self._procesar(img, usar_ventana)
        r.t_proc_ms = (time.perf_counter() - t0) * 1e3
        if r.valido:
            self.ultimo = (r.u, r.w)
        return r

    def _centroide(self, y, cx, cy):
        p = self.p
        h, w = y.shape
        r = p.radio_centroide
        x0, x1 = max(cx - r, 0), min(cx + r + 1, w)
        y0, y1 = max(cy - r, 0), min(cy + r + 1, h)
        v = y[y0:y1, x0:x1]
        pico = int(v.max())
        if pico < p.umbral:
            return None
        q = v.astype(np.int16) - int(p.frac_corte * pico)
        np.maximum(q, 0, out=q)
        area = int(np.count_nonzero(q))
        s = int(q.sum())
        if area < p.min_pix or s <= 0:
            return None
        u = x0 + float(q.sum(axis=0) @ self._idx[: x1 - x0]) / s
        ww = y0 + float(q.sum(axis=1) @ self._idx[: y1 - y0]) / s
        return u, ww, pico, area

    def _buscar(self, y, b, x_off=0, y_off=0, y_completa=None):
        if int(y.max()) < self.p.umbral:
            return None
        h, w = y.shape
        hb, wb = h // b, w // b
        if hb == 0 or wb == 0:
            return None
        suma = y[: hb * b, : wb * b].reshape(hb, b, wb, b).sum(axis=(1, 3), dtype=np.uint32)
        by, bx = divmod(int(suma.argmax()), wb)
        #* El centroide se calcula en la imagen completa (la mancha puede salirse de la ventana).
        return self._centroide(y_completa, x_off + bx * b + b // 2, y_off + by * b + b // 2)

    def _procesar(self, img, usar_ventana):
        p = self.p
        H, W = img.shape
        res = None
        if usar_ventana and self.ultimo is not None:
            m = p.ventana_seguimiento // 2
            uc, wc = int(round(self.ultimo[0])), int(round(self.ultimo[1]))
            x0, x1 = max(0, uc - m), min(W, uc + m)
            y0, y1 = max(0, wc - m), min(H, wc + m)
            res = self._buscar(img[y0:y1, x0:x1], p.bloque_ventana, x0, y0, img)
        if res is None:
            res = self._buscar(img, p.bloque_global, 0, 0, img)
        if res is None:
            return Resultado(False, pico=int(img.max()), motivo="sin luz sobre umbral")
        u, w, pico, area = res
        if not (p.area_min <= area <= p.area_max):
            return Resultado(False, u, w, pico, area, motivo=f"área {area} fuera de rango")
        if self.ultimo is not None:
            salto = float(np.hypot(u - self.ultimo[0], w - self.ultimo[1]))
            if salto > p.salto_max_px:
                return Resultado(False, u, w, pico, area, motivo=f"salto {salto:.0f} px")
        conf = float(np.clip((pico - p.umbral) / max(255 - p.umbral, 1) * 0.5 + 0.5, 0.0, 1.0))
        return Resultado(True, u, w, pico, area, conf)


# ===========================================================================
class DetectorForma:
    """Detector por FORMA sobre el plano Y: reconoce la silueta del objetivo, no su brillo ni
    su color. Sirve para el avión (plantillas aprendidas 'avion_*') y para el objeto no
    identificado, cuya silueta geométrica se elige en el tablero (círculo, triángulo, cuadrado,
    pentágono, hexágono o estrella).
    """
    #* Requiere OpenCV (ya está en la RPi: lo usan el tablero y los scripts de cámara).
    #* Pasos, sobre la luminancia (no se usa el plano V ni ningún canal de color):
    #*   PI-2  ventana alrededor de la detección anterior, o cuadro completo a media resolución;
    #*   PI-3  segmentación por CONTRASTE LOCAL: realce morfológico (black-hat para objetos más
    #*         oscuros que su entorno, top-hat para más claros). Mide cuánto se separa cada
    #*         píxel del fondo que lo rodea, así que no depende del nivel de luz de la escena
    #*         ni de un degradado de iluminación. Sólo aparecen objetos más angostos que tam_max_px;
    #*   PI-5  contorno de cada mancha y su centroide de área (subpíxel);
    #*   PI-6  filtro de figura: descriptores de Fourier del contorno (pt/formas.py) comparados
    #*         con las plantillas pedidas; además área, alargamiento y salto entre cuadros.
    #! Condiciones de operación (DET-6): el objetivo debe verse completo, contrastar con el fondo
    #! que lo rodea y no tocar otra figura de contraste parecido (una mano, un palo grueso).
    #! Un fondo liso da la silueta más limpia; con fondo recargado suben los rechazos.
    #* Las plantillas del avión no vienen incorporadas: se aprenden del avión real con
    #* herramientas/aprender_forma.py (formas.json). Sin plantillas de su familia, el detector
    #* no entrega detecciones y lo dice en el motivo. Las incorporadas son siluetas geométricas
    #* (círculo, triángulo, cuadrado, pentágono, hexágono, estrella): la del objeto no identificado
    #* se elige en el tablero con el ajuste "ovni.formas".
    #? Sin validar aún con la cámara de la RPi: las plantillas vigentes salen de fotos de celular.

    def __init__(self, p_forma, banco=None):
        import cv2                                   # perezoso: los demás detectores no lo necesitan
        from .formas import BancoDeFormas, descriptor, momentos, normalizar_afin
        self.cv2, self.p = cv2, p_forma
        self.banco = banco if banco is not None else BancoDeFormas()
        self._descriptor, self._momentos, self._normalizar = descriptor, momentos, normalizar_afin
        self._nucleos = {}
        self.ultimo = None
        #* Candidatas del último cuadro, para el tablero y el ajuste en vivo:
        #* (u, w, área, plantilla más parecida, distancia, alargamiento). El alargamiento se
        #* publica porque es el canal de EXCENTRICIDAD, independiente del descriptor: la
        #* normalización afín lo quita de la figura (toda elipse queda círculo) y se mide aparte.
        self.diagnostico = []
        #* Para aprender formas (herramientas/aprender_forma.py): si es una lista, cada figura
        #* medida se agrega como dict con su descriptor y su contorno en píxeles del cuadro.
        self.detalle = None
        #* Medición en vivo para ajustar los umbrales desde el tablero (09-12-2026): lo que midió
        #* la figura principal de la región en cada etapa (contraste, área, ancho, alargamiento,
        #* parecido) y la primera condición que no cumple. None si no hubo nada que medir.
        self.diagnosticar = True
        self.medida = None
        self._med = None
        #* Tamaño de la última detección (área [px], alargamiento), 09-12-2026: la ventana de
        #* seguimiento crece con el objeto y, mientras se sigue, sólo se acepta una figura de tamaño
        #* parecido (al acercarlo o alejarlo cambia de a poco; otra figura del fondo, de golpe).
        self.ultimo_tam = None
        self._tam_aceptado = None
        self._area_lim = None        # (mín, máx) de área vigentes en este cuadro (ver _limites)
        self._tam_max_ef = None      # ancho máximo vigente (núcleo del realce de contraste)

    def _limites(self):
        """Límites de área y de ancho de ESTE cuadro (09-12-2026).
        Al adquirir valen los del tablero (area_min/area_max, tam_max_px). Mientras se sigue manda
        la continuidad: se acepta hasta cambio_area_max veces el área de la última detección,
        aunque se salga del rango, y el núcleo del realce crece con el objeto. Sin esto, al acercar
        o alejar el objeto más allá del rango se perdía y se podía readquirir otra figura."""
        p = self.p
        lo, hi, ancho = p.area_min, p.area_max, p.tam_max_px
        k = float(getattr(p, "cambio_area_max", 0.0) or 0.0)
        if k > 1.0 and self.ultimo_tam and self.ultimo_tam[0] > 0:
            a0, al = self.ultimo_tam[0], max(self.ultimo_tam[1], 1.0)
            lo, hi = min(lo, a0 / k), max(hi, a0 * k)
            #* El realce morfológico sólo ve completo lo más angosto que el núcleo: se deja ~1,3 veces
            #* el diámetro equivalente del objeto, con margen para que crezca al acercarlo.
            ancho = max(ancho, int(1.5 * (a0 * al) ** 0.5) | 1)
        self._area_lim, self._tam_max_ef = (lo, hi), ancho

    def reiniciar(self):
        self.ultimo = None
        self.ultimo_tam = None

    def procesar(self, img, usar_ventana=True, v=None):
        """img: plano Y (alto x ancho, uint8). v se ignora. Devuelve Resultado."""
        t0 = time.perf_counter()
        self._med = None
        self._limites()
        r = self._procesar(img, usar_ventana)
        r.t_proc_ms = (time.perf_counter() - t0) * 1e3
        if r.valido:
            self.ultimo = (r.u, r.w)
            self.ultimo_tam = self._tam_aceptado
        m = self._med
        if m is not None and self.ultimo is not None and "u" in m and not r.valido:
            m["salto"] = round(float(np.hypot(m["u"] - self.ultimo[0], m["w"] - self.ultimo[1])), 1)
        if m is not None and r.motivo.startswith("salto") and m["falla"] is None:
            m["falla"] = "salto"
        if m is not None and r.motivo.startswith("cambio de tama") and m["falla"] is None:
            m["falla"] = "tamano"
        if m is not None and self.ultimo_tam and m.get("area"):
            m["razon_area"] = round(m["area"] / self.ultimo_tam[0], 2)
        self.medida = m
        return r

    # ------------------------------------------------------------------
    def _nucleo(self, k, forma=None):
        cv2 = self.cv2
        forma = cv2.MORPH_RECT if forma is None else forma
        if (k, forma) not in self._nucleos:
            self._nucleos[(k, forma)] = cv2.getStructuringElement(forma, (k, k))
        return self._nucleos[(k, forma)]

    def _contraste(self, gris, esc):
        """Mapas de contraste local (0..255): cuánto se aparta cada píxel de su entorno.
        Uno por polaridad: objetos más oscuros que el fondo y objetos más claros.
        Devuelve [(contraste, gris suavizado, signo)], con signo −1 = oscuro y +1 = claro."""
        cv2, p = self.cv2, self.p
        #* El realce morfológico amplifica el ruido de píxel: se suaviza antes. A media
        #* resolución la reducción ya promedió 2x2, así que basta un suavizado menor.
        g = cv2.GaussianBlur(gris, (5, 5), 0) if esc == 1 else cv2.blur(gris, (3, 3))
        nuc = self._nucleo(max(3, int((self._tam_max_ef or p.tam_max_px) / esc)) | 1)
        #! Las dos polaridades NO se mezclan en un solo mapa: junto a un objeto oscuro con
        #! entrantes (entre el ala y la cola), el fondo claro encerrado aparece como "objeto
        #! claro angosto" y, sumado al avión, le rellena la silueta. Se buscan por separado.
        mapas = []
        if p.polaridad in ("oscuro", "ambos"):
            mapas.append((cv2.morphologyEx(g, cv2.MORPH_BLACKHAT, nuc), g, -1))
        if p.polaridad in ("claro", "ambos"):
            mapas.append((cv2.morphologyEx(g, cv2.MORPH_TOPHAT, nuc), g, +1))
        return mapas

    def _candidatos(self, gris, esc, x0, y0):
        """Figuras de la región `gris` (reducida `esc` veces, con origen (x0, y0) en el cuadro).
        Devuelve (lista de (distancia, u, w, área, plantilla, alargamiento), contraste máximo,
        nº de manchas)."""
        salida, pico, n = [], 0, 0
        for con, g, signo in self._contraste(gris, esc):
            s, pk, nn = self._candidatos_de(con, esc, x0, y0, gris.shape, g, signo)
            salida += s
            pico, n = max(pico, pk), n + nn
        salida.sort(key=lambda s: s[0])
        return salida, pico, n

    def _candidatos_de(self, con, esc, x0, y0, forma_gris, g=None, signo=-1):
        cv2, p = self.cv2, self.p
        pico = int(con.max())
        if pico < p.contraste_min:
            #* Medición en vivo: nada pasa el umbral de contraste; se informa el contraste máximo.
            self._proponer_medida({"pico": pico, "area": 0, "esc": esc, "falla": "contraste"})
            return [], pico, 0
        _, mascara = cv2.threshold(con, p.contraste_min - 1, 255, cv2.THRESH_BINARY)
        contornos, _ = cv2.findContours(mascara, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        e2 = esc * esc
        a_lo, a_hi = self._area_lim or (p.area_min, p.area_max)
        manchas, mayor = [], None
        for c in contornos:
            area = cv2.contourArea(c) * e2
            if mayor is None or area > mayor[0]:
                mayor = (area, c)
            if not (a_lo <= area <= a_hi):
                continue
            manchas.append((area, c, cv2.boundingRect(c)))
        manchas.sort(key=lambda m: -m[0])
        salida = []
        for area, c, caja in manchas[: p.max_candidatos]:
            cand, _ = self._medir(c, area, caja, con, esc, x0, y0, forma_gris, g, signo)
            if cand is not None:
                salida.append(cand)
        #* Medición en vivo (09-12-2026): la mancha MÁS GRANDE de la región se mide entera, aunque
        #* no pase el área, el alargamiento o el parecido, para mostrar en el tablero cuánto midió en
        #* cada etapa y qué condición la descartó. Con el recorte encerrando al objeto, esa mancha es
        #* el objeto. No cambia la detección: sólo se anota.
        if self.diagnosticar and mayor is not None:
            _, reg = self._medir(mayor[1], mayor[0], cv2.boundingRect(mayor[1]), con, esc, x0, y0,
                                 forma_gris, g, signo, diag=True)
            reg["pico"] = pico
            self._proponer_medida(reg)
        return salida, pico, len(manchas)

    def _proponer_medida(self, reg):
        """Se queda con la medición más fina del cuadro (resolución completa antes que reducida) y,
        a igual resolución, con la mancha más grande."""
        m = self._med
        if m is None or reg["esc"] < m["esc"] or (reg["esc"] == m["esc"] and reg["area"] > m["area"]):
            self._med = reg

    def _medir(self, c, area, caja, con, esc, x0, y0, forma_gris, g=None, signo=-1, diag=False):
        """Mide UNA mancha. Devuelve (candidata o None, registro).
        candidata = (distancia, u, w, área, plantilla, alargamiento), sólo si pasa todo.
        registro (sólo con diag=True): lo medido en cada etapa y `falla`, la primera condición que
        no cumple (None si pasa). Con diag=False se sale en el primer descarte, como siempre."""
        cv2, p = self.cv2, self.p
        H, W = forma_gris
        e2 = esc * esc
        bx, by, bw, bh = caja
        a_lo, a_hi = self._area_lim or (p.area_min, p.area_max)
        reg = {"esc": esc, "area": int(area), "ancho": int(min(bw, bh) * esc), "alto_caja": int(max(bw, bh) * esc),
               "falla": None}
        if (a_lo, a_hi) != (p.area_min, p.area_max):
            reg["area_lim"] = [int(a_lo), int(a_hi)]       # ampliado mientras se sigue (continuidad)

        def descarte(motivo):
            if reg["falla"] is None:
                reg["falla"] = motivo

        if not (a_lo <= area <= a_hi):
            descarte("area")
        #* Borde a media altura: la mancha se encontró con el umbral bajo (contraste_min),
        #* que la engorda 1 o 2 px por el desenfoque. La figura se mide donde el gris está
        #* a medio camino (frac_borde) entre el nivel del objeto y el del fondo, que es donde
        #* está el borde real. Sin esto, las alas quedan gruesas y la figura ya no es la misma.
        dentro = np.zeros((bh, bw), np.uint8)
        cv2.drawContours(dentro, [c], -1, 255, -1, offset=(-bx, -by))
        sub = con[by:by + bh, bx:bx + bw]
        pico_m = cv2.minMaxLoc(sub, mask=dentro)[1]
        reg["contraste"] = int(pico_m)
        if g is None:
            umbral = cv2.threshold(sub, max(p.contraste_min, p.frac_borde * pico_m) - 1, 255, cv2.THRESH_BINARY)[1]
        else:
            #* El fondo NO es parejo: en la grabación real del 18-11 iba de 64 a 99 de gris
            #* dentro del cuadro, con el avión en 50. Medir la "mitad" contra el máximo de
            #* contraste recortaba el avión donde el fondo era más oscuro. La mitad se toma
            #* píxel a píxel, contra el fondo LOCAL (el gris más el contraste reconstruye
            #* el fondo que el realce morfológico estimó en ese punto).
            gs = g[by:by + bh, bx:bx + bw].astype(np.float32)
            subf = sub.astype(np.float32)
            nivel = float(np.median(gs[(sub >= 0.7 * pico_m) & (dentro > 0)]))     # gris típico del objeto
            altura = (gs + subf - nivel) if signo < 0 else (nivel - gs + subf)     # |fondo local − objeto|
            umbral = ((subf >= p.frac_borde * altura) * 255).astype(np.uint8)
        figura = np.zeros((bh + 2, bw + 2), np.uint8)
        figura[1:-1, 1:-1] = cv2.bitwise_and(umbral, dentro)
        if p.abrir_frac > 0:
            #* Quitar el palo o hilo que sostiene al avión. La apertura (de tamaño proporcional
            #* a la figura, para no depender de la distancia) borra todo lo delgado: el palo,
            #* pero también las puntas de las alas. Por eso después se devuelve lo que quedó a
            #* menos de k píxeles del cuerpo: las puntas vuelven y del palo sólo queda un muñón.
            k = int(round(p.abrir_frac * (area / e2) ** 0.5)) | 1
            if k >= 3:
                cuerpo = cv2.morphologyEx(figura, cv2.MORPH_OPEN, self._nucleo(k, cv2.MORPH_ELLIPSE))
                figura = cv2.bitwise_and(cv2.dilate(cuerpo, self._nucleo(2 * k + 1, cv2.MORPH_ELLIPSE)), figura)
        if reg["falla"] and not diag:
            return None, reg
        partes, _ = cv2.findContours(figura, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        if not partes:
            descarte("figura vacia")
            return None, reg
        pts = max(partes, key=cv2.contourArea).reshape(-1, 2).astype(np.float64) + (bx - 1, by - 1)
        if len(pts) < 8:
            descarte("figura vacia")
            return None, reg
        #* Cortada por el borde de la región: su figura no es la real. Se revisa DESPUÉS de
        #* la apertura, para que un palo que llega al borde no descarte al avión.
        (fx0, fy0), (fx1, fy1) = pts.min(axis=0), pts.max(axis=0)
        reg["cortada"] = bool(fx0 <= 0 or fy0 <= 0 or fx1 >= W - 1 or fy1 >= H - 1)
        if reg["cortada"]:
            descarte("cortada")
            if not diag:
                return None, reg
        norm = self._normalizar(pts)
        if norm is None:
            descarte("figura vacia")
            return None, reg
        reg["alarg"] = round(float(norm[1]), 2)
        if norm[1] > p.alargamiento_max:
            descarte("alargamiento")
            if not diag:
                return None, reg
        d = self._descriptor(norm[0], afin=False)
        mom = self._momentos(pts)
        if d is None or mom is None:
            descarte("figura vacia")
            return None, reg
        nombre, dist = self.banco.mejor(d, p.formas)
        #* Coordenadas del cuadro completo: el píxel reducido j cubre esc píxeles reales.
        u = x0 + mom[1][0] * esc + (esc - 1) / 2.0
        w = y0 + mom[1][1] * esc + (esc - 1) / 2.0
        reg.update(u=round(u, 1), w=round(w, 1), forma=nombre or "", dist=None if dist is None else round(float(dist), 3))
        #* El detalle se entrega aunque todavía no haya plantillas de la familia (nombre None):
        #* así se puede aprender la PRIMERA vista (aprender_forma.py mide con este mismo código).
        if self.detalle is not None and not diag:
            self.detalle.append({"u": u, "w": w, "area": int(mom[0] * e2), "forma": nombre or "", "dist": dist,
                                 "descriptor": d, "alargamiento": norm[1],
                                 "contorno": np.array([x0, y0]) + pts * esc + (esc - 1) / 2.0})
        if nombre is None:
            descarte("sin plantillas")
            return None, reg
        if dist > p.dist_max:
            descarte("parecido")       #* lo decide _procesar, pero se anota para el tablero
        if reg["falla"] not in (None, "parecido"):
            return None, reg
        return (dist, u, w, int(mom[0] * e2), nombre, norm[1]), reg

    def _lado_ventana(self, tam):
        """Lado de la ventana [px] para un objeto de tamaño `tam` = (área, alargamiento): al menos
        ventana_seguimiento, y unas 4 veces el largo del objeto. Antes era fija (224 px): al
        ACERCAR el objeto, crecía más que la ventana, quedaba "cortado por el borde", se descartaba
        y la búsqueda en el cuadro completo podía quedarse con otra figura."""
        lado = self.p.ventana_seguimiento
        if tam and tam[0] > 0:
            lado = max(lado, int(4.0 * (tam[0] * max(tam[1], 1.0)) ** 0.5))
        return lado

    def _en_ventana(self, img, centro, lado=None):
        """Candidatos a resolución completa en la ventana centrada en `centro`."""
        H, W = img.shape
        m = (lado or self.p.ventana_seguimiento) // 2
        uc, wc = int(round(centro[0])), int(round(centro[1]))
        x0, x1 = max(0, uc - m), min(W, uc + m)
        y0, y1 = max(0, wc - m), min(H, wc + m)
        if x1 - x0 < 16 or y1 - y0 < 16:
            return [], 0, 0
        sub = np.ascontiguousarray(img[y0:y1, x0:x1])
        if (lado or 0) > 320:
            #* Objeto grande (cerca): la ventana pasa de 320 px y procesarla a resolución completa
            #* duplicaba el tiempo del detector. A media resolución el centroide de una figura tan
            #* grande sigue siendo fino (subpíxel sobre cientos de píxeles de contorno).
            chico = self.cv2.resize(sub, (sub.shape[1] // 2, sub.shape[0] // 2), interpolation=self.cv2.INTER_AREA)
            return self._candidatos(chico, 2, x0, y0)
        return self._candidatos(sub, 1, x0, y0)

    def _procesar(self, img, usar_ventana):
        cv2, p = self.cv2, self.p
        H, W = img.shape
        cand, pico, n = [], 0, 0
        if not self.banco.de_la_familia(p.formas):
            #! Sin plantillas no hay con qué comparar. Pasa con el avión si falta formas.json.
            self.diagnostico = []
            return Resultado(False, motivo=f"sin plantillas de {'/'.join(p.formas)}: aprender una vista "
                                           f"(herramientas/aprender_forma.py)")
        self._tam_aceptado = None
        if usar_ventana and self.ultimo is not None:
            cand, pico, n = self._en_ventana(img, self.ultimo, self._lado_ventana(self.ultimo_tam))
            cand = [c for c in cand if c[0] <= p.dist_max]
        if not cand:
            #* Búsqueda en el cuadro completo, reducido: cuesta la cuarta parte. Lo que se
            #* encuentre se vuelve a medir a resolución completa (centroide más fino).
            esc = max(1, int(p.reducir_busqueda))
            chico = cv2.resize(img, (W // esc, H // esc), interpolation=cv2.INTER_AREA) if esc > 1 \
                else np.ascontiguousarray(img)
            cand, pico, n = self._candidatos(chico, esc, 0, 0)
            if esc > 1:
                #* A media resolución la figura sale más tosca: se da un margen de 1,5 veces
                #* para decidir qué volver a medir, y el veredicto se toma a resolución completa.
                for c in [c for c in cand if c[0] <= 1.5 * p.dist_max][:2]:
                    fino = [f for f in self._en_ventana(img, c[1:3], self._lado_ventana((c[3], c[5])))[0]
                            if f[0] <= p.dist_max]
                    if fino:
                        cand = fino
                        break
        self.diagnostico = [(c[1], c[2], c[3], c[4], c[0], c[5]) for c in cand[:5]]
        if not cand:
            if pico < p.contraste_min:
                return Resultado(False, pico=pico, motivo="sin contraste sobre umbral")
            return Resultado(False, pico=pico, motivo="sin figuras del tamaño pedido" if n == 0 else "figuras muy alargadas")
        buenos = [c for c in cand if c[0] <= p.dist_max]
        if not buenos:
            dist, u, w, area, nombre, _ = cand[0]
            return Resultado(False, u, w, pico, area, motivo=f"ninguna figura parecida (mejor: {nombre}, d={dist:.2f})",
                             forma=nombre, dist=dist)
        if self.ultimo is not None:
            cerca = [c for c in buenos if np.hypot(c[1] - self.ultimo[0], c[2] - self.ultimo[1]) <= p.salto_max_px]
            if not cerca:
                dist, u, w, area, nombre, _ = buenos[0]
                salto = float(np.hypot(u - self.ultimo[0], w - self.ultimo[1]))
                return Resultado(False, u, w, pico, area, motivo=f"salto {salto:.0f} px", forma=nombre, dist=dist)
            buenos = cerca
            k = float(getattr(p, "cambio_area_max", 0.0) or 0.0)
            if k > 1.0 and self.ultimo_tam:
                #* Mientras se sigue, sólo una figura de tamaño parecido al de la última detección.
                #* Al acercar o alejar el objeto su área cambia de a poco entre cuadros; si de un
                #* cuadro a otro es k veces mayor o menor, es otra figura que se cruzó.
                a0 = self.ultimo_tam[0]
                mismos = [c for c in buenos if a0 / k <= c[3] <= a0 * k]
                if not mismos:
                    dist, u, w, area, nombre, _ = buenos[0]
                    return Resultado(False, u, w, pico, area, motivo=f"cambio de tamaño ×{area / a0:.1f}",
                                     forma=nombre, dist=dist)
                #* Entre varias, la de tamaño más parecido (el objeto que se venía siguiendo).
                buenos = sorted(mismos, key=lambda c: abs(np.log(c[3] / a0)))
        dist, u, w, area, nombre, alarg = buenos[0]
        self._tam_aceptado = (area, alarg)
        conf = float(np.clip(1.0 - dist / max(p.dist_max, 1e-6), 0.0, 1.0)) * 0.5 + 0.5
        return Resultado(True, u, w, pico, area, conf, forma=nombre, dist=dist)
