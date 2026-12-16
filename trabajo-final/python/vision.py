"""Vision artificial simulada (fase 4): una camara cenital encuentra la pieza.

Cadena: render sintetico de la mesa -> calibracion con marcadores -> deteccion por color ->
punto de agarre en metros. Todo con OpenCV (cv2) y numpy.

Supuestos declarados (no medidos):
- Camara pinhole, sin distorsion, 640 x 480 px, f = 800 px, a 1.0 m sobre la mesa, mirando
  hacia abajo, centrada en (0.32, 0) m. La pose real tiene una guinada de 3 grados y una
  inclinacion de 1.5 grados respecto de la ideal: el programa no las conoce.
- La imagen derecha es -y del mundo y la imagen hacia abajo es -x (vista desde arriba).
- La pieza es un cubo de 0.04 m de lado cuya cara superior esta a z = 0.06 m, la altura del
  punto de agarre A del pick and place (Z_TAPA). La camara la ve con sus caras laterales.
- El brazo esta retirado: no aparece en la imagen que se toma antes de moverse.
- Seis marcadores verdes de posicion conocida, sobre una placa a la altura de la tapa. Asi
  la homografia de la calibracion es la del plano donde esta el punto que se mide.
- Ruido: gaussiano de 4 niveles por canal, desenfoque de 0.8 px y luz distinta por imagen
  (ganancia 0.7 a 1.25 y gradiente de hasta 20 %).
"""

import numpy as np
import cv2

import dinamica as dn

CAMARA = {"ancho": 640, "alto": 480, "f": 800.0, "cx": 320.0, "cy": 240.0,
          "centro": np.array([0.32, 0.0, 1.0]), "yaw_deg": 3.0, "incl_deg": 1.5}
Z_TAPA = 0.06  # m, altura de la cara superior de la pieza = z del punto A
LADO_PIEZA = 0.04  # m
LADO_MARCADOR = 0.03  # m
# Marcadores (x, y) de la placa: 2 filas (x) por 3 columnas (y), posicion conocida.
MARCADORES = np.array([[0.50, 0.25], [0.50, 0.0], [0.50, -0.25],
                       [0.10, 0.25], [0.10, 0.0], [0.10, -0.25]])
SIGMA_RUIDO = 4.0
SIGMA_DESENFOQUE = 0.8
SHIFT = 4  # bits sub-pixel al dibujar poligonos

COLOR_MESA = (160, 170, 175)  # BGR
COLOR_OBSTACULO = (150, 110, 90)
COLOR_MARCADOR = (60, 170, 40)
COLOR_PIEZA = (35, 35, 205)
FACTOR_LATERAL = 0.55  # las caras laterales de la pieza reciben menos luz


def _rotacion(cam):
    """Mundo -> camara: ejes (derecha, abajo, adelante) = (-y, -x, -z) mas la pose perturbada."""
    r0 = np.array([[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
    a, b = np.deg2rad(cam["yaw_deg"]), np.deg2rad(cam["incl_deg"])
    rz = np.array([[np.cos(a), -np.sin(a), 0.0], [np.sin(a), np.cos(a), 0.0], [0.0, 0.0, 1.0]])
    rx = np.array([[1.0, 0.0, 0.0], [0.0, np.cos(b), -np.sin(b)], [0.0, np.sin(b), np.cos(b)]])
    return rx @ rz @ r0


def proyectar(xyz, cam):
    """Pixeles (n, 2) de puntos del mundo (n, 3): u = f Xc / Zc + cx, v = f Yc / Zc + cy."""
    xc = (np.atleast_2d(xyz) - cam["centro"]) @ _rotacion(cam).T
    return np.column_stack([cam["f"] * xc[:, 0] / xc[:, 2] + cam["cx"],
                            cam["f"] * xc[:, 1] / xc[:, 2] + cam["cy"]])


def _poligono(img, xyz, color, cam):
    pts = np.round(proyectar(xyz, cam) * (1 << SHIFT)).astype(np.int32)
    cv2.fillConvexPoly(img, pts, color, lineType=cv2.LINE_AA, shift=SHIFT)


def _cuadrado(centro, lado, z, yaw=0.0):
    c, s = np.cos(yaw), np.sin(yaw)
    r = np.array([[c, -s], [s, c]])
    esq = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]) * lado / 2 @ r.T + centro
    return np.column_stack([esq, np.full(4, z)])


def _caja(img, x, y, z0, z1, color_lado, color_tapa, cam):
    base = np.array([[x[0], y[0]], [x[1], y[0]], [x[1], y[1]], [x[0], y[1]]])
    abajo = np.column_stack([base, np.full(4, z0)])
    arriba = np.column_stack([base, np.full(4, z1)])
    for i in range(4):
        j = (i + 1) % 4
        _poligono(img, np.array([abajo[i], abajo[j], arriba[j], arriba[i]]), color_lado, cam)
    _poligono(img, arriba, color_tapa, cam)


def renderizar(cam, pieza_xy, rng, yaw=0.0, z_marcadores=Z_TAPA, obstaculo=None):
    """Imagen BGR uint8 de la mesa: mesa, obstaculo, marcadores y (si pieza_xy) la pieza roja.

    pieza_xy: (x, y) del centro de la pieza en m, o None. yaw: giro de la pieza (rad).
    rng pone el ruido, la luz y la textura: misma semilla, misma imagen."""
    if obstaculo is None:
        obstaculo = {"x": (0.2, 0.45), "y": (-0.05, 0.05), "z": (0.0, 0.15)}
    w, h = cam["ancho"], cam["alto"]
    img = np.empty((h, w, 3), np.float32)
    img[:] = COLOR_MESA
    img += cv2.GaussianBlur(rng.normal(0, 6, (h, w)).astype(np.float32), (0, 0), 6)[..., None]
    img = np.clip(img, 0, 255).astype(np.uint8)
    cl = tuple(int(v * 0.7) for v in COLOR_OBSTACULO)
    _caja(img, obstaculo["x"], obstaculo["y"], 0.0, obstaculo["z"][1], cl, COLOR_OBSTACULO, cam)
    for m in MARCADORES:
        _poligono(img, _cuadrado(m, LADO_MARCADOR, z_marcadores), COLOR_MARCADOR, cam)
    if pieza_xy is not None:
        c, s = np.cos(yaw), np.sin(yaw)
        r = np.array([[c, -s], [s, c]])
        esq = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]) * LADO_PIEZA / 2 @ r.T + np.asarray(pieza_xy)
        abajo = np.column_stack([esq, np.zeros(4)])
        arriba = np.column_stack([esq, np.full(4, Z_TAPA)])
        lat = tuple(int(v * FACTOR_LATERAL) for v in COLOR_PIEZA)
        for i in range(4):
            j = (i + 1) % 4
            _poligono(img, np.array([abajo[i], abajo[j], arriba[j], arriba[i]]), lat, cam)
        _poligono(img, arriba, COLOR_PIEZA, cam)
    img = cv2.GaussianBlur(img, (0, 0), SIGMA_DESENFOQUE).astype(np.float32)
    # Luz: ganancia global y gradiente lineal, distintos en cada imagen.
    g = rng.uniform(0.7, 1.25)
    a, b = rng.uniform(-0.2, 0.2, 2)
    uu, vv = np.meshgrid(np.arange(w) / w - 0.5, np.arange(h) / h - 0.5)
    img *= (g * (1 + a * uu + b * vv))[..., None]
    img += rng.normal(0, SIGMA_RUIDO, img.shape)
    return np.clip(img, 0, 255).astype(np.uint8)


def _centroides(mascara, area_min):
    """Centroides (por momentos) de los contornos con area >= area_min, mayor primero."""
    cont, _ = cv2.findContours(mascara, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    cont = sorted((c for c in cont if cv2.contourArea(c) >= area_min), key=cv2.contourArea,
                  reverse=True)
    out = []
    for c in cont:
        m = cv2.moments(c)
        out.append((m["m10"] / m["m00"], m["m01"] / m["m00"]))
    return np.array(out).reshape(-1, 2)


def _mascara_color(img, color):
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    if color == "rojo":  # el tono rojo cruza el 0: dos rangos (0-10 y 170-180)
        m = cv2.inRange(hsv, (0, 120, 50), (10, 255, 255)) | cv2.inRange(hsv, (170, 120, 50),
                                                                         (180, 255, 255))
    else:
        m = cv2.inRange(hsv, (40, 100, 40), (85, 255, 255))
    return cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))


def calibrar(imagen):
    """Homografia pixel -> metros (plano de los marcadores) con cv2.findHomography.

    Detecta los marcadores verdes, los ordena en la rejilla 2 x 3 (filas por v, columnas
    por u) y los empareja con MARCADORES, de posicion conocida. No usa la pose de la camara."""
    c = _centroides(_mascara_color(imagen, "verde"), 30.0)
    if len(c) != len(MARCADORES):
        raise ValueError("Se esperaban %d marcadores y hay %d." % (len(MARCADORES), len(c)))
    c = c[np.argsort(c[:, 1])]  # v creciente: primero la fila de x grande
    filas = [c[:3][np.argsort(c[:3, 0])], c[3:][np.argsort(c[3:, 0])]]  # u creciente: y grande a chico
    pix = np.vstack(filas)
    h, _ = cv2.findHomography(pix, MARCADORES, 0)
    return h


def detectar(imagen):
    """Centroide en pixeles (u, v) de la pieza roja, o None si no hay.

    Umbral en HSV (rojo con dos rangos de tono), apertura 3 x 3, contorno de mayor area y
    momentos. Dentro de la mascara, si las caras laterales (mas oscuras) se ven, se queda con
    la tapa: la clase brillante de Otsu sobre V, solo si las dos clases distan mas de 25 %."""
    hsv = cv2.cvtColor(imagen, cv2.COLOR_BGR2HSV)
    m = _mascara_color(imagen, "rojo")
    cont, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if not cont:
        return None
    mayor = max(cont, key=cv2.contourArea)
    if cv2.contourArea(mayor) < 100.0:
        return None
    blob = np.zeros_like(m)
    cv2.drawContours(blob, [mayor], -1, 255, -1)
    v = hsv[..., 2]
    vals = v[blob > 0].reshape(-1, 1)
    umbral, _ = cv2.threshold(vals.astype(np.uint8), 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    alta, baja = vals[vals > umbral], vals[vals <= umbral]
    if len(alta) and len(baja) and baja.mean() < 0.75 * alta.mean():
        blob = blob & (v > umbral).astype(np.uint8) * 255
        blob = cv2.morphologyEx(blob, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        cont, _ = cv2.findContours(blob, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        if not cont:
            return None
        mayor = max(cont, key=cv2.contourArea)
    mo = cv2.moments(mayor)
    return np.array([mo["m10"] / mo["m00"], mo["m01"] / mo["m00"]])


def pixel_a_metros(h, uv):
    """(n, 2) pixeles -> (n, 2) metros (x, y) del plano calibrado, con la homografia h."""
    pts = np.asarray(uv, dtype=np.float64).reshape(-1, 1, 2)
    return cv2.perspectiveTransform(pts, h).reshape(-1, 2)


def animar_con_camara(res, tarea, p, cam, h, pieza_xy, ruta, fps=25, dpi=70, tiempos=None,
                      semilla=0):
    """Video: imagen de la camara (con la deteccion marcada) junto al brazo en 3D.

    res: control.simular_lazo con la tarea construida del punto detectado. pieza_xy: posicion
    verdadera de la pieza (x, y); la camara la ve moverse con la pinza entre agarre y suelta.
    Reusa demo.posiciones, demo.pieza y demo._caja; no cambia demo.animar ni demo.main."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import animation
    import demo

    t = res["t"]
    if tiempos is None:
        tiempos = np.arange(0.0, t[-1] + 1e-9, 1.0 / fps)
    marcos = np.searchsorted(t, np.asarray(tiempos, dtype=float))
    marcos = marcos[marcos < len(t)]
    verdadera = np.array([pieza_xy[0], pieza_xy[1], Z_TAPA])
    tarea_v = dict(tarea, xyz=dict(tarea["xyz"], A=verdadera))
    xyz = np.array([dn.punta(q, p) for q in res["q"]])
    i_s = min(int(np.searchsorted(t, tarea["t_suelta"])), len(t) - 1)
    soltada = xyz[i_s].copy()
    soltada[2] = tarea["xyz"]["B"][2]
    # La deteccion se hace una vez, en la imagen del primer cuadro (la pieza aun en su sitio).
    img0 = renderizar(cam, pieza_xy, np.random.default_rng(semilla))
    uv = detectar(img0)
    det = pixel_a_metros(h, uv[None, :])[0]
    def pz_de(i):
        return demo.pieza(t[i], xyz[i], tarea_v, soltada)

    fig = plt.figure(figsize=(9.6, 4.4))
    ax_c = fig.add_subplot(1, 2, 1)
    ax_c.axis("off")
    im = ax_c.imshow(img0[..., ::-1])
    ax_c.plot(*uv, "+", color="lime", markersize=18, mew=2)
    ax_c.add_patch(plt.Circle(uv, 28, fill=False, color="lime", lw=1.5))
    ax_c.set_title("Camara: pieza detectada en (%.1f, %.1f) mm" % (det[0] * 1e3, det[1] * 1e3),
                   fontsize=9)
    ax = fig.add_subplot(1, 2, 2, projection="3d")
    demo._caja(ax, tarea["obstaculo"])
    for nombre in ("A", "B"):
        a = tarea["xyz"][nombre]
        ax.scatter(*a, marker="x", color="k", s=40)
        ax.text(a[0], a[1], a[2] - 0.04, nombre)
    brazo, = ax.plot([], [], [], "-o", lw=4, color="tab:blue", markersize=5)
    traza, = ax.plot([], [], [], "-", lw=1.2, color="tab:orange")
    caja_pieza, = ax.plot([], [], [], "s", color="tab:red", markersize=8)
    texto = ax.text2D(0.02, 0.95, "", transform=ax.transAxes, fontsize=9)
    ax.set(xlim=(-0.05, 0.5), ylim=(-0.3, 0.3), zlim=(0.0, 0.45), xlabel="x (m)", ylabel="y (m)",
           zlabel="z (m)", title="Brazo: va al punto detectado")
    ax.view_init(elev=28, azim=-25)

    def dibujar(n):
        i = marcos[n]
        pos = demo.posiciones(res["q"][i], p)
        brazo.set_data_3d(pos[:, 0], pos[:, 1], pos[:, 2])
        traza.set_data_3d(xyz[:i + 1:10, 0], xyz[:i + 1:10, 1], xyz[:i + 1:10, 2])
        pz = pz_de(i)
        caja_pieza.set_data_3d([pz[0]], [pz[1]], [pz[2]])
        im.set_data(renderizar(cam, pz[:2], np.random.default_rng(semilla))[..., ::-1])
        texto.set_text("t = %.2f s" % t[i])
        return [brazo, traza, caja_pieza, texto, im]

    anim = animation.FuncAnimation(fig, dibujar, frames=len(marcos), blit=False)
    escritor = animation.PillowWriter(fps=fps) if ruta.endswith(".gif") \
        else animation.FFMpegWriter(fps=fps, bitrate=1200)
    anim.save(ruta, writer=escritor, dpi=dpi)
    plt.close(fig)
