"""Parte discreta del lazo: modelo linealizado, retenedor de orden cero y plano z.

Mismo enfoque que Clase 11/Softsensor1.m del curso ([Ak, Bk] = c2d(A, B, dt), x = Ak x + Bk u):

1. Se linealiza el brazo alrededor de un punto de reposo q0 (qd = 0, el termino de
   Coriolis es de segundo orden y desaparece):
       D0 dq'' + c dq' + (K + dG/dq) dq = dtau
   con estado x = [dq, dq'] queda x' = A x + B u, u = dtau.
2. El retenedor de orden cero (ZOH) mantiene u constante durante el periodo T, asi que
   la discretizacion es exacta: Ak = e^(A T), Bk = int_0^T e^(A s) ds B. Se calcula con
   la matriz aumentada de Van Loan: e^([[A, B], [0, 0]] T) = [[Ak, Bk], [0, I]].
3. Cada controlador linealizado es u[k] = -Kx y[k] + Kz z[k] (y = estado medido, z la
   integral del PID). El lazo cerrado discreto es estable si todos sus polos estan dentro
   del circulo unitario |z| < 1.

Nunca se reimplementan D, G ni la ley de control: se reusan dinamica.py y control.py.
"""

import numpy as np

import dinamica as dn

CONTROLADORES = ("pd_g", "ct", "pid")
NOMBRES = {"pd_g": "PD + G", "ct": "Par calculado", "pid": "Par calculado PID"}


def expm(M):
    """Exponencial de matriz por escalado y cuadrado con serie de Taylor (numpy no la trae)."""
    M = np.asarray(M, dtype=float)
    norma = np.linalg.norm(M, 1)
    s = max(0, int(np.ceil(np.log2(norma / 0.5)))) if norma > 0.5 else 0
    X = M / 2**s
    E = np.eye(M.shape[0])
    termino = np.eye(M.shape[0])
    for i in range(1, 20):
        termino = termino @ X / i
        E = E + termino
    for _ in range(s):
        E = E @ E
    return E


def c2d_zoh(A, B, T):
    """Discretizacion exacta con retenedor de orden cero, como c2d(A, B, T) de MATLAB."""
    n, m = B.shape
    M = np.zeros((n + m, n + m))
    M[:n, :n] = A
    M[:n, n:] = B
    E = expm(M * T)
    return E[:n, :n], E[:n, n:]


def jacobiano_gravedad(q0, p, h=1e-6):
    """dG/dq en q0 por diferencias centrales sobre dinamica.gravedad, N m/rad."""
    J = np.zeros((3, 3))
    for j in range(3):
        d = np.zeros(3)
        d[j] = h
        J[:, j] = (dn.gravedad(q0 + d, p) - dn.gravedad(q0 - d, p)) / (2 * h)
    return J


def linealizar(q0, p):
    """(A, B) del brazo en reposo en q0: x = [dq, dq'], u = dtau."""
    D0 = dn.masa(q0, p)
    rigidez = np.diag(p["k"]) + jacobiano_gravedad(q0, p)
    Dinv = np.linalg.inv(D0)
    A = np.zeros((6, 6))
    A[:3, 3:] = np.eye(3)
    A[3:, :3] = -Dinv @ rigidez
    A[3:, 3:] = -Dinv @ np.diag(p["c"])
    B = np.vstack([np.zeros((3, 3)), Dinv])
    return A, B


def ganancia_lineal(controlador, q0, p_modelo, g):
    """(Kx, Kz) de la ley linealizada u = -Kx x + Kz z alrededor de q0 con referencia fija.

    pd_g: tau = Kp e + Kd ed + G(q) + k q (control.ley_pd_g).
    ct y pid: tau = D(q) a + C qd + G + k q + c qd con a = -Kp dq - Kd dq' (+ Ki z)
    (control.ley_par_calculado y ley_par_calculado_pid). Kz es None si no hay integral."""
    rigidez = np.diag(p_modelo["k"]) + jacobiano_gravedad(q0, p_modelo)
    if controlador == "pd_g":
        return np.hstack([np.diag(g["kp_pd"]) - rigidez, np.diag(g["kd_pd"])]), None
    D0 = dn.masa(q0, p_modelo)
    sufijo = "ct" if controlador == "ct" else "pid"
    Kx = np.hstack([D0 @ np.diag(g["kp_" + sufijo]) - rigidez,
                    D0 @ np.diag(g["kd_" + sufijo]) - np.diag(p_modelo["c"])])
    Kz = D0 @ np.diag(g["ki_pid"]) if controlador == "pid" else None
    return Kx, Kz


def lazo_cerrado_discreto(controlador, T, q0, p_planta, p_modelo, g, retardo=0):
    """Matriz del lazo cerrado discreto con ZOH de periodo T.

    retardo = 1 usa la medicion del paso anterior (el sensor de la fase 3). El PID integra
    z[k+1] = z[k] - T dq_medido[k], como ley_par_calculado_pid. Estado [x, x_prev?, z?]."""
    A, B = linealizar(q0, p_planta)
    Ak, Bk = c2d_zoh(A, B, T)
    Kx, Kz = ganancia_lineal(controlador, q0, p_modelo, g)
    n = 6 + 6 * retardo + (3 if Kz is not None else 0)
    F = np.zeros((n, n))
    y = slice(6, 12) if retardo else slice(0, 6)   # estado que ve el controlador
    F[:6, :6] = Ak
    F[:6, y] += -Bk @ Kx
    if retardo:
        F[6:12, :6] = np.eye(6)
    if Kz is not None:
        iz = slice(n - 3, n)
        F[:6, iz] = Bk @ Kz
        F[iz, iz] = np.eye(3)
        F[iz, y.start:y.start + 3] = -T * np.eye(3)
    return F


def lazo_cerrado_continuo(controlador, q0, p_planta, p_modelo, g):
    """Matriz del lazo cerrado continuo (sin retenedor), para comparar polos."""
    A, B = linealizar(q0, p_planta)
    Kx, Kz = ganancia_lineal(controlador, q0, p_modelo, g)
    if Kz is None:
        return A - B @ Kx
    F = np.zeros((9, 9))
    F[:6, :6] = A - B @ Kx
    F[:6, 6:] = B @ Kz
    F[6:, :3] = -np.eye(3)
    return F


def radio_espectral(F):
    return float(np.max(np.abs(np.linalg.eigvals(F))))


def periodo_limite(controlador, q0, p_planta, p_modelo, g, retardo=0, t_min=1e-4, t_max=0.2):
    """Menor T con |z| >= 1 (barrido logaritmico y biseccion), s; inf si no lo encuentra."""
    rho = lambda T: radio_espectral(
        lazo_cerrado_discreto(controlador, T, q0, p_planta, p_modelo, g, retardo))
    grilla = np.geomspace(t_min, t_max, 200)
    estable = [rho(T) < 1.0 for T in grilla]
    if all(estable):
        return float("inf")
    i = estable.index(False)
    if i == 0:
        return float(t_min)
    a, b = grilla[i - 1], grilla[i]
    for _ in range(50):
        m = 0.5 * (a + b)
        a, b = (m, b) if rho(m) < 1.0 else (a, m)
    return float(0.5 * (a + b))


def fase_retenedor_deg(w, T):
    """Atraso de fase del retenedor a la frecuencia w (rad/s): el ZOH es un retardo de T/2."""
    return float(np.rad2deg(w * T / 2))
