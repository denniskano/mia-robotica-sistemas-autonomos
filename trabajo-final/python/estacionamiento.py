"""Estacionamiento en reversa de un robot movil tipo auto con logica difusa (fase 4).

Marco: el fondo de la cochera esta en y = 0 y la boca en y = FONDO; el eje de la cochera es
x = 0. Estado (x, y, fi) del centro del eje trasero: fi es el angulo del robot respecto del eje
de la cochera (0 = derecho, con el frente hacia afuera). Modelo cinematico de Ackermann, sin
deslizamiento, con velocidad v (negativa en reversa) y direccion delta:
    x' = -v sin(fi),   y' = v cos(fi),   fi' = v tan(delta) / BATALLA

Dos tablas de inferencia: la direccion sale de (fi, x) con las 49 reglas del ejercicio de clase y la velocidad sale de la
distancia al fondo con 4 reglas. Si al llegar a la boca el robot viene corrido o torcido, sale
hacia adelante enderezandose y vuelve a intentar.
"""

import numpy as np

import tabla_clase as tc
from difusa import SistemaMamdani

# Robot (m): supuestos de un robot didactico; el temario no da medidas.
BATALLA = 0.25
LARGO, ANCHO, VOLADIZO = 0.40, 0.24, 0.08   # voladizo: del eje trasero a la cola
DELTA_MAX = np.deg2rad(30.0)
VEL_DIRECCION = np.deg2rad(90.0)            # rad/s, rapidez del servo de direccion
V_MAX = 0.20                                # m/s

# Cochera (m)
ANCHO_COCHERA, FONDO = 0.40, 0.50
Y_META = VOLADIZO + 0.05                    # la cola queda a 5 cm del fondo

T_CONTROL = 0.05                            # s, periodo del controlador
TOL_X, TOL_FI, TOL_Y = 0.03, np.deg2rad(5.0), 0.01

# ---- tablas de inferencia ----
# La tabla y las 7 x 7 x 7 particiones son las del ejercicio de clase (tabla_clase.py). Alli el
# plano esta girado media vuelta: el robot retrocede hacia y = 100, x = 50 es el eje y phi = 90
# es derecho. Entonces x_clase - 50 = -x (a escala) y phi - 90 = fi.
ESCALA = BATALLA / tc.BATALLA                # m por unidad de longitud de clase
PICOS_X = ESCALA * (np.array(tc.PICOS_X) - 50.0)            # m, para -x
PICOS_FI = np.deg2rad(np.array(tc.PICOS_PHI) - 90.0)
PICOS_DELTA = np.deg2rad(tc.PICOS_DELTA)
TABLA_DIRECCION = tc.TABLA                   # filas fi (RB a LB), columnas -x (LE a RI); 0 a 6

CONJ_DIST = ("CERO", "CERCA", "MEDIA", "LEJOS")
CONJ_VEL = ("PARAR", "LENTO", "MEDIO", "RAPIDO")
PICOS_DIST = (0.0, 0.10, 0.40, 1.0)                        # m, hasta Y_META
PICOS_VEL = (0.0, 0.06, 0.12, 0.20)                        # m/s
TABLA_VELOCIDAD = np.arange(4)                             # cuanto mas lejos, mas rapido

DIRECCION = SistemaMamdani([PICOS_FI, PICOS_X], TABLA_DIRECCION, PICOS_DELTA)
# El universo de salida es simetrico alrededor de cero para que PARAR tenga centroide cero.
VELOCIDAD = SistemaMamdani([PICOS_DIST], TABLA_VELOCIDAD + 3,
                           [-v for v in PICOS_VEL[:0:-1]] + list(PICOS_VEL))


def direccion_difusa(x, fi, sistema=DIRECCION):
    """Angulo de direccion (rad) en reversa segun la tabla de 49 reglas."""
    return float(np.clip(tc.GANANCIA * sistema.inferir(fi, -x), -DELTA_MAX, DELTA_MAX))


def velocidad_difusa(distancia):
    """Rapidez (m/s) segun la distancia que falta."""
    return max(VELOCIDAD.inferir(max(distancia, 0.0)), 0.0)


# Control lineal saturado, para comparar: la mejor de 30 combinaciones de ganancias probadas con
# las mismas posiciones iniciales de ajuste (semilla 6), distintas de las evaluadas.
GANANCIA_X, GANANCIA_FI = 3.0, 1.5           # rad/m, rad/rad


def direccion_lineal(x, fi):
    return float(np.clip(GANANCIA_X * x + GANANCIA_FI * fi, -DELTA_MAX, DELTA_MAX))


def envolver(a):
    """Angulo en (-pi, pi]."""
    return -((-a + np.pi) % (2 * np.pi) - np.pi)


def avanzar(e, delta, v, dt):
    """Integra exactamente el arco de circulo (v y delta constantes durante dt)."""
    x, y, fi = e
    giro = v * np.tan(delta) / BATALLA * dt
    if abs(giro) < 1e-9:
        return np.array([x - v * dt * np.sin(fi), y + v * dt * np.cos(fi), fi + giro])
    r = v * dt / giro
    return np.array([x + r * (np.cos(fi + giro) - np.cos(fi)),
                     y + r * (np.sin(fi + giro) - np.sin(fi)), fi + giro])


def esquinas(e):
    """Las 4 esquinas del robot (4 x 2): cola izquierda, cola derecha, frente derecho, izquierdo."""
    x, y, fi = e
    adelante, lado = np.array([-np.sin(fi), np.cos(fi)]), np.array([np.cos(fi), np.sin(fi)])
    c = np.array([x, y])
    return np.array([c + a * adelante + b * lado for a, b in (
        (-VOLADIZO, -ANCHO / 2), (-VOLADIZO, ANCHO / 2),
        (LARGO - VOLADIZO, ANCHO / 2), (LARGO - VOLADIZO, -ANCHO / 2))])


def choca(e):
    """True si el robot toca el fondo, un lugar vecino o la esquina de la boca."""
    if e[1] > FONDO + LARGO:   # ningun punto del robot esta a mas de LARGO del eje trasero
        return False
    p = esquinas(e)
    if np.any(p[:, 1] < 0.0):
        return True
    if np.any((p[:, 1] < FONDO) & (np.abs(p[:, 0]) > ANCHO_COCHERA / 2)):
        return True
    x, y, fi = e
    for sx in (-1, 1):   # las esquinas de la boca vistas desde el robot
        dx, dy = sx * ANCHO_COCHERA / 2 - x, FONDO - y
        a = -np.sin(fi) * dx + np.cos(fi) * dy
        b = np.cos(fi) * dx + np.sin(fi) * dy
        if -VOLADIZO < a < LARGO - VOLADIZO and abs(b) < ANCHO / 2:
            return True
    return False


# Correccion: la decision se toma antes de que la cola entre en la boca.
Y_DECISION = FONDO + VOLADIZO + 0.12
AVANCE = 1.30                                # m por delante de la boca hasta donde sale
MAX_X_BOCA, MAX_FI_BOCA = 0.05, np.deg2rad(10.0)


def estacionar(inicio, direccion=direccion_difusa, max_correcciones=6, t_max=240.0, ruido=None,
               sigma_x=0.0, sigma_fi=0.0, sesgo_delta=0.0):
    """Simula la maniobra desde inicio = (x, y, fi). Devuelve la historia y el resultado.

    ruido: generador de numpy para el error de medicion (sigma_x en m para x e y, sigma_fi en
    rad); sesgo_delta: error fijo del servo de direccion (rad), desconocido para el control."""
    e = np.array(inicio, dtype=float)
    historia, deltas, vels, modos = [e.copy()], [], [], []
    delta, reversa, correcciones, choque = 0.0, True, 0, False
    llego = False
    for _ in range(int(round(t_max / T_CONTROL))):
        m = e.copy()
        if ruido is not None:
            m += ruido.normal(size=3) * [sigma_x, sigma_x, sigma_fi]
        fi = envolver(m[2])
        distancia = m[1] - Y_META
        if reversa and distancia < TOL_Y / 2:
            llego = True
            break
        torcido = abs(m[0]) > MAX_X_BOCA or abs(fi) > MAX_FI_BOCA
        if reversa and FONDO < m[1] < Y_DECISION and torcido and correcciones < max_correcciones:
            reversa, correcciones = False, correcciones + 1
        elif not reversa and m[1] > FONDO + AVANCE:
            reversa = True
        if reversa:
            orden, v = direccion(m[0], fi), -velocidad_difusa(distancia)
        else:   # hacia adelante el efecto del volante se invierte: solo endereza
            orden, v = -direccion(0.0, fi), V_MAX / 2
        paso = VEL_DIRECCION * T_CONTROL
        delta = float(np.clip(np.clip(orden, delta - paso, delta + paso), -DELTA_MAX, DELTA_MAX))
        for _ in range(5):   # el choque se revisa 5 veces por periodo
            e = avanzar(e, delta + sesgo_delta, v, T_CONTROL / 5)
            choque = choque or choca(e)
        historia.append(e.copy())
        deltas.append(delta)
        vels.append(v)
        modos.append(reversa)
        if choque:
            break
    estado = np.array(historia)
    estado[:, 2] = np.unwrap(estado[:, 2])
    fi = envolver(e[2])
    return {"t": np.arange(len(estado)) * T_CONTROL, "estado": estado, "delta": np.array(deltas),
            "v": np.array(vels), "reversa": np.array(modos, dtype=bool), "choque": bool(choque),
            "correcciones": correcciones, "error_x": float(abs(e[0])), "error_fi": float(abs(fi)),
            "largo": float(np.sum(np.abs(vels)) * T_CONTROL),
            "exito": bool(llego and not choque and abs(e[0]) < TOL_X and abs(fi) < TOL_FI)}
