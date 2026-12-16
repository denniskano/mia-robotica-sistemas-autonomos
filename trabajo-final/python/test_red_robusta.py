"""Pruebas de la red robusta: IA B reentrenada con robots sorteados.

Correr desde la raiz del repositorio:
    python -m unittest discover -s trabajo-final/python -v
"""

import unittest

import numpy as np

import control as ct
import dinamica as dn
import identificacion as idn
import robustez as rb

P = dn.parametros()
TAREA = ct.tarea_pick_and_place(P)


class _Eco:
    """Modelo falso: devuelve ceros."""
    def predecir(self, X):
        return np.zeros(3)


class TestDatasetRobusto(unittest.TestCase):
    def test_semillas_de_entrenamiento_disjuntas_del_montecarlo(self):
        self.assertNotEqual(rb.SEMILLA_ENTRENAMIENTO, 0)  # el Monte Carlo usa (0, i)
        mc = {(0, i) for i in range(100)}
        entrenamiento = {(rb.SEMILLA_ENTRENAMIENTO, i) for i in range(100)}
        validacion = {(rb.SEMILLA_VALIDACION, i) for i in range(100)}
        self.assertFalse(mc & entrenamiento)
        self.assertFalse(mc & validacion)
        self.assertFalse(entrenamiento & validacion)

    def test_determinista_por_semilla(self):
        X1, Y1 = rb.generar_dataset_robusto(2, 2, P, rb.SEMILLA_ENTRENAMIENTO)
        X2, Y2 = rb.generar_dataset_robusto(2, 2, P, rb.SEMILLA_ENTRENAMIENTO)
        np.testing.assert_array_equal(X1, X2)
        np.testing.assert_array_equal(Y1, Y2)
        X3, _ = rb.generar_dataset_robusto(2, 2, P, rb.SEMILLA_ENTRENAMIENTO + 1)
        self.assertFalse(np.array_equal(X1, X3))

    def test_el_objetivo_es_el_residuo_del_robot_sorteado(self):
        X, Y = rb.generar_dataset_robusto(2, 2, P, rb.SEMILLA_ENTRENAMIENTO, ruido=0.0)
        n = X.shape[0] // 2  # muestras por robot
        for i in range(2):
            pp, masa = rb.planta_perturbada(P, np.random.default_rng([rb.SEMILLA_ENTRENAMIENTO, i]))
            ppc = ct.con_carga(pp, masa)
            for x, y in zip(X[i * n:(i + 1) * n][::151], Y[i * n:(i + 1) * n][::151]):
                q, qd, qdd, pinza = x[:3], x[3:6], x[6:9], x[9]
                real = dn.par(q, qd, qdd, ppc if pinza else pp)
                np.testing.assert_allclose(y, real - dn.par(q, qd, qdd, P), atol=1e-12)

    def test_los_robots_difieren_entre_si(self):
        X, Y = rb.generar_dataset_robusto(2, 2, P, rb.SEMILLA_ENTRENAMIENTO, ruido=0.0)
        n = X.shape[0] // 2
        # misma planta nominal pero otro robot: la media del residuo no coincide
        self.assertGreater(np.max(np.abs(Y[:n].mean(axis=0) - Y[n:].mean(axis=0))), 1e-4)


class TestControladoresRobustos(unittest.TestCase):
    def test_los_nombres_nuevos_se_aceptan_y_los_viejos_no_cambian(self):
        g = ct.ganancias(P, TAREA, wn=40.0)
        for c in rb.CONTROLADORES_ROB:
            self.assertIn(c, rb.NOMBRES)
            self.assertTrue(callable(rb._ley(c, TAREA, P, g, _Eco())))
        self.assertEqual(rb.CONTROLADORES, ("pd_g", "ct", "ct_mlp", "ct_pid", "ct_pid_mlp"))
        with self.assertRaises(ValueError):
            rb._ley("no_existe", TAREA, P, g, _Eco())

    def test_la_red_robusta_con_salida_cero_equivale_al_controlador_sin_red(self):
        g = ct.ganancias(P, TAREA, wn=40.0)
        x = np.concatenate([TAREA["puntos"][0], np.zeros(3)])
        a = rb._ley("ct_mlp_rob", TAREA, P, g, _Eco())(0.5, x)
        b = rb._ley("ct", TAREA, P, g, None)(0.5, x)
        np.testing.assert_allclose(a, b)
        a = rb._ley("ct_pid_mlp_rob", TAREA, P, g, _Eco())
        b = rb._ley("ct_pid", TAREA, P, g, None)
        np.testing.assert_allclose(a(0.5, x), b(0.5, x))


if __name__ == "__main__":
    unittest.main()
