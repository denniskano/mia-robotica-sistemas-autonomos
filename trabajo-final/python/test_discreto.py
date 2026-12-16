"""Pruebas de la parte discreta: retenedor de orden cero, modelo linealizado y plano z.

Correr desde la raiz del repositorio:
    python -m unittest discover -s trabajo-final/python -v

Oraculos independientes: la discretizacion del doble integrador tiene forma cerrada; la
exactitud del ZOH se contrasta con RK4 fino; el modelo lineal y las ganancias se contrastan
con diferencias finitas de dinamica.aceleracion y de las leyes reales de control.py.
"""

import unittest

import numpy as np

import control as ct
import dinamica as dn
import discreto as dz

P = dn.parametros()
TAREA = ct.tarea_pick_and_place(P)
G = ct.ganancias(P, TAREA)
Q_HOME = TAREA["puntos"][0]
Q_A = TAREA["puntos"][2]
P_CARGA = ct.con_carga(P, TAREA["masa_carga"])


def _rk4_lineal(A, B, x, u, T, n=2000):
    h = T / n
    f = lambda xi: A @ xi + B @ u
    for _ in range(n):
        k1 = f(x); k2 = f(x + h / 2 * k1); k3 = f(x + h / 2 * k2); k4 = f(x + h * k3)
        x = x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    return x


class TestRetenedor(unittest.TestCase):
    def test_expm_contra_formas_cerradas(self):
        np.testing.assert_allclose(dz.expm(np.array([[-3.0]])), [[np.exp(-3.0)]], rtol=1e-12)
        w = 7.0
        R = dz.expm(np.array([[0.0, -w], [w, 0.0]]))
        np.testing.assert_allclose(R, [[np.cos(w), -np.sin(w)], [np.sin(w), np.cos(w)]], atol=1e-11)

    def test_c2d_del_doble_integrador(self):
        # Doble integrador: Ak = [[1, T], [0, 1]], Bk = [[T^2/2], [T]].
        T = 0.02
        Ak, Bk = dz.c2d_zoh(np.array([[0.0, 1.0], [0.0, 0.0]]), np.array([[0.0], [1.0]]), T)
        np.testing.assert_allclose(Ak, [[1.0, T], [0.0, 1.0]], atol=1e-14)
        np.testing.assert_allclose(Bk, [[T**2 / 2], [T]], atol=1e-14)

    def test_zoh_es_exacto_con_entrada_constante(self):
        A, B = dz.linealizar(Q_HOME, P)
        T = 5e-3
        Ak, Bk = dz.c2d_zoh(A, B, T)
        x0 = np.array([0.01, -0.02, 0.03, 0.1, -0.2, 0.05])
        u = np.array([0.3, -0.1, 0.2])
        np.testing.assert_allclose(Ak @ x0 + Bk @ u, _rk4_lineal(A, B, x0, u, T), atol=1e-10)

    def test_atraso_de_fase_del_retenedor(self):
        # El ZOH equivale a un retardo de T/2: a wn = 40 rad/s y 1 kHz atrasa 1.15 grados.
        self.assertAlmostEqual(dz.fase_retenedor_deg(40.0, 1e-3), np.rad2deg(0.02), places=12)


class TestModeloLineal(unittest.TestCase):
    def test_linealizacion_contra_dinamica_no_lineal(self):
        A, B = dz.linealizar(Q_A, P)
        tau0 = dn.par(Q_A, np.zeros(3), np.zeros(3), P)  # par que mantiene el reposo
        h = 1e-6
        for j in range(6):
            dx = np.zeros(6); dx[j] = h
            f = lambda s: dn.aceleracion(Q_A + s * dx[:3], s * dx[3:], tau0, P)
            np.testing.assert_allclose((f(1) - f(-1)) / (2 * h), A[3:, j], rtol=1e-5, atol=1e-4)
        for j in range(3):
            du = np.zeros(3); du[j] = h
            d = (dn.aceleracion(Q_A, np.zeros(3), tau0 + du, P)
                 - dn.aceleracion(Q_A, np.zeros(3), tau0 - du, P)) / (2 * h)
            np.testing.assert_allclose(d, B[3:, j], rtol=1e-6)

    def test_ganancias_lineales_contra_las_leyes_reales(self):
        fija = dict(TAREA, puntos=np.tile(Q_A, (8, 1)))
        leyes = {"pd_g": lambda x: ct.ley_pd_g(0.0, x, fija, P, G),
                 "ct": lambda x: ct.ley_par_calculado(0.0, x, fija, P, G)}
        x0 = np.concatenate([Q_A, np.zeros(3)])
        h = 1e-6
        for nombre, ley in leyes.items():
            Kx, Kz = dz.ganancia_lineal(nombre, Q_A, P, G)
            self.assertIsNone(Kz)
            for j in range(6):
                dx = np.zeros(6); dx[j] = h
                np.testing.assert_allclose((ley(x0 + dx) - ley(x0 - dx)) / (2 * h), -Kx[:, j],
                                           rtol=1e-5, atol=1e-6, err_msg=nombre)

    def test_par_calculado_continuo_tiene_polos_en_menos_wn(self):
        for nombre, n in (("ct", 6), ("pid", 9)):
            s = np.linalg.eigvals(dz.lazo_cerrado_continuo(nombre, Q_HOME, P, P, G))
            self.assertEqual(len(s), n)
            # Polos multiples: el error numerico crece como eps^(1/multiplicidad).
            np.testing.assert_allclose(s.real, -G["wn"], atol=0.05)
            np.testing.assert_allclose(s.imag, 0.0, atol=0.05)


class TestPlanoZ(unittest.TestCase):
    def test_polos_discretos_son_e_a_la_sT_con_T_chico(self):
        T = 1e-4
        for nombre in dz.CONTROLADORES:
            s = np.linalg.eigvals(dz.lazo_cerrado_continuo(nombre, Q_A, P_CARGA, P, G))
            z = np.linalg.eigvals(dz.lazo_cerrado_discreto(nombre, T, Q_A, P_CARGA, P, G))
            np.testing.assert_allclose(np.sort(np.abs(z)), np.sort(np.abs(np.exp(s * T))),
                                       atol=2e-3, err_msg=nombre)

    def test_a_1_kHz_los_tres_son_estables_con_carga(self):
        for q0 in (Q_HOME, Q_A):
            for nombre in dz.CONTROLADORES:
                for retardo in (0, 1):
                    F = dz.lazo_cerrado_discreto(nombre, 1e-3, q0, P_CARGA, P, G, retardo)
                    self.assertLess(dz.radio_espectral(F), 1.0, msg=(nombre, retardo))

    def test_periodo_limite_y_efecto_del_retardo(self):
        lim = {c: dz.periodo_limite(c, Q_HOME, P, P, G) for c in dz.CONTROLADORES}
        self.assertLess(lim["pid"], lim["pd_g"])
        self.assertLess(lim["pd_g"], lim["ct"])
        self.assertGreater(lim["pid"], 10e-3)  # 1 kHz deja un margen de mas de 10 veces
        for c in dz.CONTROLADORES:
            T = lim[c]
            self.assertLess(dz.radio_espectral(dz.lazo_cerrado_discreto(c, 0.99 * T, Q_HOME, P, P, G)), 1.0)
            self.assertGreater(dz.radio_espectral(dz.lazo_cerrado_discreto(c, 1.01 * T, Q_HOME, P, P, G)), 1.0)
            self.assertLess(dz.periodo_limite(c, Q_HOME, P, P, G, retardo=1), T)


class TestSimularLazoConPeriodo(unittest.TestCase):
    def setUp(self):
        self.corta = dict(TAREA, tf=0.2)
        self.llamadas = []

        def ley(t, x):
            self.llamadas.append(t)
            return ct.ley_par_calculado(t, x, self.corta, P, G)
        self.ley = ley

    def test_periodo_por_defecto_no_cambia_el_lazo(self):
        a = ct.simular_lazo(self.ley, self.corta, P)
        n = len(self.llamadas)
        b = ct.simular_lazo(self.ley, self.corta, P, periodo=1e-3)
        self.assertEqual(n, len(a["t"]))
        self.assertEqual(len(self.llamadas), 2 * n)
        for k in ("t", "q", "qd", "q_ref", "tau"):
            np.testing.assert_array_equal(a[k], b[k])

    def test_el_retenedor_mantiene_el_par_durante_el_periodo(self):
        res = ct.simular_lazo(self.ley, self.corta, P, periodo=5e-3)
        self.assertEqual(len(res["t"]), 201)                     # RK4 sigue a 1 ms
        np.testing.assert_allclose(self.llamadas, np.arange(0, 201, 5) * 1e-3, atol=1e-12)
        tau = res["tau"]
        for k in range(0, 200, 5):
            np.testing.assert_array_equal(tau[k:k + 5], np.tile(tau[k], (5, 1)))
        self.assertTrue(np.any(tau[5] != tau[4]))                # cambia al muestrear

    def test_periodo_que_no_es_multiplo_de_dt_falla(self):
        with self.assertRaisesRegex(ValueError, "multiplo entero de dt"):
            ct.simular_lazo(self.ley, self.corta, P, periodo=2.5e-3)
        with self.assertRaisesRegex(ValueError, "multiplo entero de dt"):
            ct.simular_lazo(self.ley, self.corta, P, periodo=1e-4)


if __name__ == "__main__":
    unittest.main()
