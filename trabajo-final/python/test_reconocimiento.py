"""Pruebas del reconocimiento de caras que activa al robot (Clase 11).

Correr desde trabajo-final/python:
    python -m unittest test_reconocimiento -v

Usan caras sinteticas: las fotos del grupo son privadas y no estan en el repositorio.
Oraculo de la red: una iteracion escrita muestra por muestra, como el bucle de
Neuronreconocecaras.m, contra la version vectorizada.
"""

import os
import tempfile
import unittest

import numpy as np

import control as ct
import dinamica as dn
import fase4_caras as f4
import activar_robot
import reconocimiento as rc


def _cara_sintetica(persona, lado=400):
    """Cuadrado blanco con una cara gris; ojos y boca en lugares propios de cada persona."""
    g = np.full((lado, lado), 255, dtype=np.uint8)
    yy, xx = np.mgrid[0:lado, 0:lado]
    elipse = ((yy - lado / 2) / (lado * 0.45)) ** 2 + ((xx - lado / 2) / (lado * 0.35)) ** 2 <= 1
    rng = np.random.default_rng(100 + persona)
    g[elipse] = np.clip(150 + rng.normal(0, 8, elipse.sum()), 0, 254).astype(np.uint8)
    ojo_y = 120 + 25 * persona
    sep = 50 + 15 * persona
    for cx in (lado // 2 - sep, lado // 2 + sep):
        g[ojo_y:ojo_y + 30, cx - 20:cx + 20] = 30
    boca = 260 + 10 * persona
    g[boca:boca + 25, lado // 2 - 40 - 10 * persona:lado // 2 + 40] = 40
    return g


def _patrones_profesor(semilla=0):
    rng = np.random.default_rng(semilla)
    return (rng.random((4, 400)) < 0.4).astype(float), np.eye(4)


class TestRedDelProfesor(unittest.TestCase):
    def test_una_iteracion_es_la_de_neuronreconocecaras(self):
        X, Yb = _patrones_profesor()
        red = rc.RedCaras(400, 4, nm=40, bias=True, semilla=3)
        v, w = red.v.copy(), red.w.copy()
        eta = 0.5
        # Bucle de Neuronreconocecaras.m, muestra por muestra.
        dJdw = np.zeros_like(w)
        dJdv = np.zeros_like(v)
        J = 0.0
        for k in range(len(X)):
            entrada = np.append(X[k], 1.0)
            n = 1.0 / (1.0 + np.exp(-(v.T @ entrada)))
            er = w.T @ n - Yb[k]
            J += 0.5 * np.sum(er**2)
            dJdw += np.outer(n, er)
            dJdv += np.outer(entrada, (w @ er) * n * (1 - n))
        J_red = red.entrenar(X, Yb, eta=eta, iteraciones=1)
        np.testing.assert_allclose(red.w, w - eta * dJdw / len(X), atol=1e-12)
        np.testing.assert_allclose(red.v, v - eta * dJdv / len(X), atol=1e-12)
        self.assertAlmostEqual(J_red[0], J, places=10)

    def test_aprende_los_patrones_y_el_error_baja(self):
        X, Yb = _patrones_profesor()
        red = rc.RedCaras(400, 4, semilla=0)
        J = red.entrenar(X, Yb, eta=0.5, iteraciones=2000)
        self.assertLess(J[-1], 0.01 * J[0])
        np.testing.assert_array_equal(np.argmax(red.salida(X), axis=1), [0, 1, 2, 3])

    def test_bias_agrega_una_entrada(self):
        self.assertEqual(rc.RedCaras(400, 3, nm=40, bias=True).v.shape, (401, 40))
        self.assertEqual(rc.RedCaras(400, 3, nm=40, bias=False).v.shape, (400, 40))
        self.assertEqual(rc.RedCaras(400, 3, nm=40).w.shape, (40, 3))

    def test_guardar_y_cargar_conserva_la_red_y_los_nombres(self):
        X, Yb = _patrones_profesor()
        red = rc.RedCaras(400, 4, semilla=1, nombres=["a", "b", "c", "d"], bloque=20, factor=0.85)
        red.entrenar(X, Yb, eta=0.5, iteraciones=50)
        with tempfile.TemporaryDirectory() as d:
            ruta = os.path.join(d, "red.npz")
            red.guardar(ruta, umbral=0.6)
            otra, umbral = rc.RedCaras.cargar(ruta)
        np.testing.assert_allclose(otra.salida(X), red.salida(X))
        self.assertEqual(otra.nombres, ["a", "b", "c", "d"])
        self.assertEqual((otra.bloque, otra.factor, umbral), (20, 0.85, 0.6))


class TestDatos(unittest.TestCase):
    def test_aumentar_mueve_la_cara_sin_perder_el_fondo_blanco(self):
        g = _cara_sintetica(0)
        a1 = rc.aumentar(g, np.random.default_rng(1))
        a1b = rc.aumentar(g, np.random.default_rng(1))
        a2 = rc.aumentar(g, np.random.default_rng(2))
        self.assertEqual((a1.shape, a1.dtype), (g.shape, np.uint8))
        np.testing.assert_array_equal(a1, a1b)          # misma semilla, misma imagen
        self.assertTrue(np.any(a1 != a2))               # otra semilla, otra imagen
        self.assertTrue(np.all(a1[:5, :5] == 255))      # las esquinas siguen blancas
        area = np.mean(g < 255)
        self.assertLess(abs(np.mean(a1 < 255) - area), 0.2 * area)

    def test_vector_es_el_patron_binario_aplanado_por_filas(self):
        g = _cara_sintetica(1)
        x = rc.vector(g, bloque=20, factor=0.85)
        self.assertEqual(x.shape, (400,))
        self.assertTrue(set(np.unique(x)) <= {0.0, 1.0})
        import caras
        p = caras.patron(caras.binarizar(caras.pixelar(caras.ecualizar(g), 20), 0.85))
        np.testing.assert_array_equal(x, p.ravel())
        self.assertEqual(rc.vector(g, bloque=10).shape, (1600,))

    def test_datos_arma_x_y_one_hot_con_aumentos(self):
        caras_por_persona = {"ana": [_cara_sintetica(0)], "beto": [_cara_sintetica(1), _cara_sintetica(2)]}
        X, Yb, etiquetas = rc.datos(caras_por_persona, ["ana", "beto"], n_aumentos=4,
                                    rng=np.random.default_rng(0))
        self.assertEqual(X.shape, (3 * 5, 400))   # cada foto: la original + 4 aumentos
        np.testing.assert_array_equal(etiquetas, [0] * 5 + [1] * 10)
        np.testing.assert_array_equal(Yb, np.eye(2)[etiquetas])


    def test_las_caras_ajenas_entran_con_todas_las_salidas_en_cero(self):
        caras_por_persona = {"ana": [_cara_sintetica(0)], "beto": [_cara_sintetica(1)]}
        X, Yb, etiquetas = rc.datos(caras_por_persona, ["ana", "beto"], n_aumentos=2,
                                    rng=np.random.default_rng(0), ajenos=[_cara_sintetica(2)])
        self.assertEqual(X.shape, (3 * 3, 400))
        np.testing.assert_array_equal(etiquetas, [0] * 3 + [1] * 3 + [-1] * 3)
        np.testing.assert_array_equal(Yb[:3], [[1, 0]] * 3)
        np.testing.assert_array_equal(Yb[6:], np.zeros((3, 2)))


class TestValidacion(unittest.TestCase):
    INTEGRANTES = {"ana": ["a1", "a2"], "beto": ["b1"], "caro": ["c1", "c2"]}
    AJENOS = {"ajeno": ["x1", "x2"], "ajeno2": ["y1"]}

    def test_separar_reconoce_las_carpetas_de_ajenos(self):
        self.assertEqual(f4.separar({**self.INTEGRANTES, **self.AJENOS}), (self.INTEGRANTES, self.AJENOS))

    def test_ningun_pliegue_entrena_con_lo_que_prueba(self):
        casos = f4.pliegues(self.INTEGRANTES, self.AJENOS)
        self.assertEqual(sum(not c[1] for c in casos), 4)   # ana y caro, dos fotos cada una
        self.assertEqual([c[0] for c in casos if c[1]], ["ana", "beto", "caro", "ajeno", "ajeno2"])
        for persona, es_ajeno, integrantes, ajenos, prueba in casos:
            vistas = [g for fotos in (*integrantes.values(), *ajenos.values()) for g in fotos]
            self.assertFalse(set(prueba) & set(vistas))
            self.assertEqual(persona in integrantes, not es_ajeno)
            self.assertNotIn(persona, ajenos)


class TestDecision(unittest.TestCase):
    def test_reconocer_rechaza_si_la_salida_maxima_no_llega_al_umbral(self):
        X, Yb = _patrones_profesor()
        red = rc.RedCaras(400, 4, semilla=0)
        red.entrenar(X, Yb, eta=0.5, iteraciones=2000)
        k, salida = rc.reconocer(red, X[2], umbral=0.5)
        self.assertEqual(k, 2)
        self.assertEqual(salida.shape, (4,))
        k, _ = rc.reconocer(red, X[2], umbral=10.0)
        self.assertIsNone(k)

    def test_calibrar_umbral_separa_conocidos_de_ajenos(self):
        conocidos = np.array([0.9, 0.95, 0.8, 0.85])
        ajenos = np.array([0.3, 0.5, 0.45])
        u, tasas = rc.calibrar_umbral(conocidos, ajenos)
        self.assertGreater(u, 0.5)
        self.assertLessEqual(u, 0.8)
        self.assertEqual((tasas["aceptados"], tasas["rechazados"]), (1.0, 1.0))

    def test_una_cara_confundida_con_otro_integrante_no_cuenta_como_aceptada(self):
        u, tasas = rc.calibrar_umbral([0.9, 0.8, -np.inf, 0.85], [0.3, 0.5])
        self.assertTrue(0.5 < u <= 0.8)
        self.assertEqual((tasas["aceptados"], tasas["rechazados"]), (0.75, 1.0))


class TestActivacion(unittest.TestCase):
    P = dn.parametros()
    TAREA = ct.tarea_pick_and_place(P)

    def test_si_nadie_es_reconocido_el_robot_no_se_mueve(self):
        res, tarea = rc.respuesta_robot(None, self.TAREA, self.P)
        home = self.TAREA["puntos"][0]
        self.assertEqual(len(res["t"]), int(round(self.TAREA["tf"] / 1e-3)) + 1)
        np.testing.assert_array_equal(res["q"], np.tile(home, (len(res["t"]), 1)))
        # El par es el que sostiene al brazo quieto: la aceleracion da cero.
        qpp = dn.aceleracion(home, np.zeros(3), res["tau"][0], self.P)
        np.testing.assert_allclose(qpp, 0.0, atol=1e-9)
        np.testing.assert_array_equal(res["tau"], np.tile(res["tau"][0], (len(res["t"]), 1)))
        self.assertEqual(tarea["t_agarre"], np.inf)      # la pieza se queda en A

    def test_la_senal_para_simulink_es_1_o_0_y_no_lleva_el_nombre(self):
        with tempfile.TemporaryDirectory() as d:
            ruta = os.path.join(d, "activacion.txt")
            for integrante, esperado in (("ana", "1"), (None, "0")):
                activar_robot.escribir_activacion(integrante, ruta)
                with open(ruta) as f:
                    self.assertEqual(f.read().strip(), esperado)

    def test_si_reconoce_a_un_integrante_el_robot_hace_la_tarea(self):
        res, tarea = rc.respuesta_robot(1, self.TAREA, self.P)
        self.assertIs(tarea, self.TAREA)
        m = ct.metricas(res, self.TAREA, self.P)
        self.assertLess(m["error_suelta_mm"], 1.0)        # suelta en B
        self.assertGreater(np.max(np.abs(res["q"] - self.TAREA["puntos"][0])), 0.5)


if __name__ == "__main__":
    unittest.main()
