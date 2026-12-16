"""IA B: identificacion del residuo de dinamica inversa con una MLP (S16).

La planta real difiere del modelo nominal (rigidez, amortiguamiento, friccion de Coulomb
y la carga en la pinza). La red aprende dtau = tau_real - tau_nominal a partir de
(q, qd, qdd, pinza) medidos sobre trayectorias de excitacion multiseno, y se usa como
prealimentacion en el par calculado: tau = par_nominal(q, qd, a) + red(q, qd, qdd_d, pinza).
"""

import numpy as np

import control as ct
import dinamica as dn
from mlp import MLP

# Region de operacion (rad): cubre la tarea S9 y el movimiento del paper.
REGION = np.deg2rad([[-90.0, 90.0], [-30.0, 90.0], [-120.0, 30.0]])
MASA_CARGA = 0.04
N_ARMONICOS = 5
F_MIN, F_MAX = 0.05, 0.5  # Hz
DT_MUESTREO = 0.02  # s, 50 Hz
DURACION = 10.0  # s por trayectoria


def planta_real(p):
    """Planta 'real' S16: k x 0.7, c x 1.4 y friccion de Coulomb 0.05 tanh(qd/0.01) N m."""
    pr = dict(p)
    pr["k"] = 0.7 * np.asarray(p["k"])
    pr["c"] = 1.4 * np.asarray(p["c"])
    pr["friccion_coulomb"] = np.full(3, 0.05)
    pr["vel_friccion"] = 0.01
    return pr


def excitacion(t, rng):
    """Multiseno por articulacion dentro de REGION. Devuelve q, qd, qdd de forma (3, n).

    q_i = c_i + sum_j a_ij sin(2 pi f_ij t + fase_ij), con sum_j |a_ij| <= distancia de c_i
    al borde de la region, asi que nunca sale de ella."""
    t = np.asarray(t, dtype=float)
    q, qd, qdd = (np.zeros((3, t.size)) for _ in range(3))
    for i, (lo, hi) in enumerate(REGION):
        c = rng.uniform(lo + 0.1 * (hi - lo), hi - 0.1 * (hi - lo))
        margen = 0.98 * min(c - lo, hi - c) * rng.uniform(0.4, 1.0)
        pesos = rng.dirichlet(np.ones(N_ARMONICOS))
        w = 2 * np.pi * rng.uniform(F_MIN, F_MAX, N_ARMONICOS)
        fase = rng.uniform(0.0, 2 * np.pi, N_ARMONICOS)
        q[i] = c
        for a, wj, fj in zip(margen * pesos, w, fase):
            s, co = np.sin(wj * t + fj), np.cos(wj * t + fj)
            q[i] += a * s
            qd[i] += a * wj * co
            qdd[i] -= a * wj**2 * s
    return q, qd, qdd


def muestras_trayectorias(n_tray, p, pr, masa, rng):
    """Muestras (q, qd, qdd, pinza) -> dtau sin ruido de n_tray trayectorias multiseno sobre la
    planta pr (con la carga 'masa' cuando pinza = 1). La mitad lleva la carga."""
    prc = ct.con_carga(pr, masa)
    t = np.arange(0.0, DURACION, DT_MUESTREO)
    X, Y = [], []
    for j in range(n_tray):
        pinza = float(j % 2)
        q, qd, qdd = excitacion(t, rng)
        planta = prc if pinza else pr
        for k in range(t.size):
            tr = dn.par(q[:, k], qd[:, k], qdd[:, k], planta)
            tn = dn.par(q[:, k], qd[:, k], qdd[:, k], p)
            X.append(np.concatenate([q[:, k], qd[:, k], qdd[:, k], [pinza]]))
            Y.append(tr - tn)
    return np.array(X), np.array(Y)


def generar_dataset(n_tray, p, semilla, ruido=0.01, masa=MASA_CARGA):
    """Muestras (q, qd, qdd, pinza) -> dtau de n_tray trayectorias multiseno.

    La mitad de las trayectorias lleva la carga (pinza = 1). Al par medido se le suma
    ruido gaussiano de desviacion 'ruido' N m."""
    rng = np.random.default_rng(semilla)
    X, Y = muestras_trayectorias(n_tray, p, planta_real(p), masa, rng)
    return X, Y + ruido * rng.standard_normal(Y.shape)


def entrenar_residuo(p, n_tray=60, n_val=12, epocas=300, semilla=0, lote=128, tasa=2e-3):
    """Entrena la red 10-64-64-3 sobre el residuo. Devuelve (modelo, historia)."""
    X, Y = generar_dataset(n_tray, p, semilla)
    Xv, Yv = generar_dataset(n_val, p, semilla + 1000)
    modelo = MLP([10, 64, 64, 3], semilla=semilla)
    historia = modelo.entrenar(X, Y, Xv, Yv, epocas=epocas, lote=lote, tasa=tasa, semilla=semilla)
    return modelo, historia


def compensacion_red(modelo, tarea):
    """Hook para control.ley_par_calculado: pinza = 1 entre t_agarre y t_suelta."""
    def comp(t, q, qd, qdd_ref):
        pinza = 1.0 if tarea["t_agarre"] <= t < tarea["t_suelta"] else 0.0
        return modelo.predecir(np.concatenate([q, qd, qdd_ref, [pinza]]))
    return comp


def compensacion_deseada(modelo, tarea):
    """Como compensacion_red pero la red recibe la referencia (q_d, qd_d, qdd_d), no la
    medicion: el ruido del sensor no entra en la prealimentacion (fase 3)."""
    def comp(t, q, qd, qdd_ref):
        qr, qdr, qddr = ct.referencia(t, tarea)
        pinza = 1.0 if tarea["t_agarre"] <= t < tarea["t_suelta"] else 0.0
        return modelo.predecir(np.concatenate([qr, qdr, qddr, [pinza]]))
    return comp


def tarea_paper():
    """Movimiento del paper (S6) como tarea de un tramo de 2 s mas 1 s quieto, sin carga."""
    q0, qf = dn.MOVIMIENTO_PAPER
    return {"puntos": np.array([q0, qf]), "duraciones": np.array([2.0]),
            "t_tramos": np.array([0.0, 2.0]), "tf": 3.0,
            "t_agarre": np.inf, "t_suelta": 3.0, "masa_carga": 0.0}


def planta_en_tarea(pr, tarea, masa=None):
    """p_planta(t) de la planta real con la carga 'masa' (por defecto la de la tarea)."""
    masa = tarea["masa_carga"] if masa is None else masa
    prc = ct.con_carga(pr, masa)
    return lambda t: prc if tarea["t_agarre"] <= t < tarea["t_suelta"] else pr
