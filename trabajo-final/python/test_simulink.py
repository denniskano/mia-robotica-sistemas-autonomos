"""Pruebas del diagrama de matlab/simular_fase4_simulink.m, repetido bloque por bloque.

No reemplazan correrlo en Simulink: comprueban que el diagrama es el mismo lazo que
control.simular_lazo y que la tabla de Denavit-Hartenberg da la punta del robot.

Correr desde la raiz del repositorio:
    python -m unittest discover -s trabajo-final/python -v
"""

import unittest

import numpy as np

import control as ct
import dinamica as dn

P = dn.parametros()
TAREA = ct.tarea_tres_puntos(P)
T = 1e-3
WN = 40.0
KP, KD, KI = 3 * WN**2, 3 * WN, WN**3


def dh(theta, d, a, sa):
    """Bloque "Cinematica directa": matriz DH con alfa = 0 (sa = 0) o 90 grados (sa = 1)."""
    ca = 1 - sa
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c, -s * ca, s * sa, a * c], [s, c * ca, -c * sa, a * s],
                     [0.0, sa, ca, d], [0.0, 0.0, 0.0, 1.0]])


def punta_dh(q):
    return (dh(q[0], P["l1"], 0, 1) @ dh(q[1], 0, P["l2"], 0) @ dh(q[2], 0, P["l3"], 0))[:3, 3]


def simular_diagrama(tarea, activar=1):
    """Un PID por articulacion, par calculado, limite, retenedor y dos integradores con ode4."""
    cargada = ct.con_carga(P, tarea["masa_carga"])
    x = np.r_[tarea["puntos"][0], np.zeros(3)]
    integral = np.zeros(3)
    qs = [x[:3]]
    for n in range(round(tarea["tf"] / T)):
        q, v = x[:3], x[3:]
        q_ref, v_ref, a_ref = ct.referencia(n * T, tarea)
        if not activar:   # cara no reconocida: la referencia es home
            q_ref, v_ref, a_ref = tarea["puntos"][0], np.zeros(3), np.zeros(3)
        e, ep = q_ref - q, v_ref - v
        u = np.array([KP * e[i] + KI * integral[i] + KD * ep[i] for i in range(3)])
        integral = integral + T * e
        tau = dn.masa(q, P) @ (a_ref + u) + dn.coriolis(q, v, P) @ v + dn.gravedad(q, P) + P["k"] * q + P["c"] * v
        tau = np.clip(tau, -5.0, 5.0)
        planta = cargada if activar and any(a <= n * T < b for a, b in tarea["cargas"]) else P

        def f(z):
            par = tau - dn.coriolis(z[:3], z[3:], planta) @ z[3:] - dn.gravedad(z[:3], planta)
            return np.r_[z[3:], np.linalg.solve(dn.masa(z[:3], planta), par - planta["k"] * z[:3] - planta["c"] * z[3:])]

        k1 = f(x)
        k2 = f(x + T / 2 * k1)
        k3 = f(x + T / 2 * k2)
        k4 = f(x + T * k3)
        x = x + T / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        qs.append(x[:3])
    return np.array(qs)


class TestDiagramaSimulink(unittest.TestCase):
    def test_denavit_hartenberg_da_la_punta(self):
        rng = np.random.default_rng(3)
        for q in rng.uniform(P["limites"][:, 0], P["limites"][:, 1], (200, 3)):
            np.testing.assert_allclose(punta_dh(q), dn.punta(q, P), atol=1e-12)

    def test_el_diagrama_es_el_mismo_lazo_que_simular_lazo(self):
        corta = dict(TAREA, tf=1.0)   # incluye el agarre en 0.5 s
        ganancias = ct.ganancias(P, TAREA)
        res = ct.simular_lazo(ct.ley_par_calculado_pid(corta, P, ganancias), corta, P)
        np.testing.assert_allclose(simular_diagrama(corta), res["q"], atol=1e-12)

    def test_sin_activacion_el_robot_se_sostiene_en_home(self):
        q = simular_diagrama(dict(TAREA, tf=1.0), activar=0)
        np.testing.assert_allclose(q, np.tile(TAREA["puntos"][0], (len(q), 1)), atol=1e-12)

    def test_ganancias_equivalentes_en_par_en_home(self):
        # Los valores que imprime el script y cita el informe.
        d = np.diag(dn.masa(TAREA["puntos"][0], P))
        np.testing.assert_allclose(d * KP, [25.831, 107.165, 14.544], atol=5e-4)


if __name__ == "__main__":
    unittest.main()
