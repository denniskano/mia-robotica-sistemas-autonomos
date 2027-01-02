"""Ejercicio de clase: estacionar en reversa con una tabla de inferencia de 7 x 7 (fase 4).

Particiones, modelo y pasos de fuzzycarz_modificado.m (material del curso); lo que se disena es la
tabla. Unidades de clase: x en [0, 100], el robot retrocede hacia y = 100 y phi es el angulo de
avance (90 = derecho). Por paso:
    phi -= (R / BATALLA) tan(delta),   x += R cos(phi),   y += R sin(phi)
Inferencia de Mamdani: minimo, maximo y centroide; el angulo se multiplica por 1.5 y se satura en
50 grados. Todo esta vectorizado: una fila por posicion inicial.
"""

import numpy as np

BATALLA, R, Y_FIN, PASOS = 12.0, 0.5, 100.0, 600
GANANCIA, DELTA_MAX = 1.5, 50.0

# (inicio, pico, fin) de cada triangulo; los extremos de x y de delta saturan.
NOMBRES_X = ("LE", "LEC", "LC", "CE", "RC", "RIC", "RI")
RANGOS_X = ((-50, 10, 25), (22, 30, 38), (35, 42, 49), (48, 50, 52), (51, 58, 65), (62, 70, 78), (75, 90, 150))
NOMBRES_PHI = ("RB", "RU", "RV", "VE", "LV", "LU", "LB")
RANGOS_PHI = ((-95, -45, 10), (-10, 22.5, 55), (45, 66.5, 88), (70, 90, 110), (92, 113.5, 135),
              (125, 157.5, 190), (170, 222.5, 275))
NOMBRES_DELTA = ("NB", "NM", "NS", "ZE", "PS", "PM", "PB")      # indices 0 a 6
RANGOS_DELTA = ((-60, -60, -15), (-25, -15.5, -6), (-12, -6.5, -1), (-5, 0, 5), (1, 6.5, 12),
                (6, 15.5, 25), (15, 60, 60))
PICOS_X = tuple(r[1] for r in RANGOS_X)
PICOS_PHI = (-45, 22.5, 66.5, 90, 113.5, 157.5, 225)            # 222.5 en clase; 225 es el simetrico
PICOS_DELTA = tuple(r[1] for r in RANGOS_DELTA)

# Filas: phi de RB a LB. Columnas: x de LE a RI. Valor: particion de delta, de 0 (NB, volante a la
# izquierda a fondo) a 6 (PB); 3 es volante recto. Salio de buscar, entre las tablas simetricas y
# monotonas, la que llega mas centrada y derecha (fase4_tabla_clase.buscar).
TABLA = np.array([[4, 2, 1, 0, 0, 0, 0],
                  [4, 2, 1, 0, 0, 0, 0],
                  [6, 5, 2, 0, 0, 0, 0],
                  [6, 6, 5, 3, 1, 0, 0],
                  [6, 6, 6, 6, 4, 1, 0],
                  [6, 6, 6, 6, 5, 4, 2],
                  [6, 6, 6, 6, 5, 4, 2]])

# BaseReg que trae el codigo de clase como punto de partida, pasada de 1..7 a 0..6.
TABLA_INICIAL = np.array([[1, 1, 1, 5, 5, 5, 5],
                          [6, 6, 6, 1, 1, 1, 7],
                          [6, 6, 6, 1, 1, 1, 1],
                          [5, 5, 5, 4, 1, 1, 1],
                          [6, 6, 6, 2, 2, 2, 2],
                          [6, 6, 6, 2, 2, 2, 2],
                          [1, 1, 1, 6, 6, 6, 6]]) - 1

TOL_X, TOL_PHI = 1.5, 5.0      # el lugar y el robot miden 6 de ancho; entre lugares hay 3


def _triangulo(v, a, b, c):
    sube = (v - a) / (b - a) if b > a else np.full_like(v, np.inf)
    baja = (c - v) / (c - b) if c > b else np.full_like(v, np.inf)
    return np.clip(np.minimum(sube, baja), 0.0, 1.0)


def pertenencias_x(x):
    mu = np.array([_triangulo(x, *r) for r in RANGOS_X])
    mu[0, x < PICOS_X[0]] = 1.0
    mu[-1, x > PICOS_X[-1]] = 1.0
    return mu


def pertenencias_phi(phi):
    return np.array([_triangulo(phi, *r) for r in RANGOS_PHI])


def pertenencias_delta(u):
    return np.array([_triangulo(u, *r) for r in RANGOS_DELTA])


def inferir(x, phi, tabla, paso=0.1):
    """Angulo del volante (grados) para cada (x, phi); x ya va referido a una meta en 50."""
    x, phi = np.atleast_1d(np.asarray(x, float)), np.atleast_1d(np.asarray(phi, float))
    u = np.linspace(-50.0, 50.0, int(round(100 / paso)) + 1)
    w = np.minimum(pertenencias_phi(phi)[:, None], pertenencias_x(x)[None])   # 7 x 7 x n
    mu = np.zeros((len(x), len(u)))
    for s, forma in enumerate(pertenencias_delta(u)):
        alfa = np.max(w, axis=(0, 1), where=(np.asarray(tabla) == s)[:, :, None], initial=0.0)
        mu = np.maximum(mu, np.minimum(alfa[:, None], forma))
    area = mu.sum(axis=1)
    centro = (mu @ u) / np.where(area > 0, area, 1.0)
    return np.clip(GANANCIA * centro, -DELTA_MAX, DELTA_MAX)


def estacionar(inicios, tabla, paso=0.1):
    """inicios: filas (x, y, phi en grados, x deseado). Devuelve el recorrido (pasos x n x 3, NaN
    despues de llegar) y un resumen: error de x, error de phi, llego y exito por fila."""
    x, y, phi, meta = np.atleast_2d(np.asarray(inicios, float)).T.copy()
    rad = np.deg2rad(phi)
    sigue = np.ones(len(x), bool)
    recorrido = [np.c_[x, y, np.rad2deg(rad)]]
    for _ in range(PASOS):
        delta = inferir(x[sigue] + 50.0 - meta[sigue], np.rad2deg(rad[sigue]), tabla, paso)
        a = rad[sigue] - R / BATALLA * np.tan(np.deg2rad(delta))
        a = np.where(a > 1.5 * np.pi, a - 2 * np.pi, a)
        a = np.where(a < -0.5 * np.pi, a + 2 * np.pi, a)
        rad[sigue] = a
        x[sigue] += R * np.cos(a)
        y[sigue] += R * np.sin(a)
        recorrido.append(np.where(sigue[:, None], np.c_[x, y, np.rad2deg(rad)], np.nan))
        sigue &= y <= Y_FIN
        if not sigue.any():
            break
    ex, ephi = x - meta, np.rad2deg(rad) - 90.0
    exito = ~sigue & (np.abs(ex) < TOL_X) & (np.abs(ephi) < TOL_PHI)
    return np.array(recorrido), {"error_x": ex, "error_phi": ephi, "llega": ~sigue, "exito": exito}


def inicios_al_azar(n, semilla):
    """Los rangos que pide el codigo de clase: x y meta en [20, 80], y en [20, 40], phi en [-90, 270]."""
    r = np.random.default_rng(semilla)
    return np.c_[r.uniform(20, 80, n), r.uniform(20, 40, n), r.uniform(-90, 270, n), r.uniform(20, 80, n)]
