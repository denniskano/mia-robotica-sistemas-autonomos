"""Pruebas de la tarea de tres puntos A -> B -> C (fase 4).

Correr desde la raiz del repositorio:
    python -m unittest discover -s trabajo-final/python -v
"""

import unittest

import numpy as np

import control as ct
import demo
import dinamica as dn
import fase4_tres_puntos as f4
import identificacion as idn
import reconocimiento as rc
import robustez as rb

P = dn.parametros()
AB = ct.tarea_pick_and_place(P)
ABC = ct.tarea_tres_puntos(P)
G = ct.ganancias(P, ABC)


class _RedPinza:
    """Red falsa: devuelve la entrada 'pinza' en las tres articulaciones."""

    def predecir(self, x):
        return np.full(3, x[-1])


class TestTarea(unittest.TestCase):
    def test_pasa_por_a_b_y_c_en_los_agarres_y_las_sueltas(self):
        self.assertEqual(ABC["cargas"], [(0.5, 3.0), (3.5, 7.0)])
        self.assertAlmostEqual(ABC["tf"], 10.0)
        for t, nombre in ((0.5, "A"), (3.0, "B"), (3.5, "B"), (7.0, "C")):
            q, qd, _ = ct.referencia(t, ABC)
            np.testing.assert_allclose(dn.punta(q, P), ABC["xyz"][nombre], atol=1e-12)
            np.testing.assert_allclose(qd, 0.0, atol=1e-12)

    def test_a_es_home_y_ahi_empieza_y_termina_dentro_de_los_limites(self):
        np.testing.assert_allclose(ABC["xyz"]["A"], dn.punta(np.deg2rad([0.0, 90.0, -90.0]), P), atol=1e-12)
        np.testing.assert_allclose(dn.punta(ABC["puntos"][0], P), ABC["xyz"]["A"], atol=1e-12)
        np.testing.assert_allclose(ABC["puntos"][0], ABC["puntos"][-1])
        self.assertTrue(np.all(ABC["puntos"] >= P["limites"][:, 0]))
        self.assertTrue(np.all(ABC["puntos"] <= P["limites"][:, 1]))

    def test_la_referencia_no_toca_el_obstaculo_ni_la_mesa(self):
        q = np.array([ct.referencia(t, ABC)[0] for t in np.arange(0.0, ABC["tf"], 0.01)])
        self.assertFalse(rb.dentro_obstaculo(q, ABC, P))
        self.assertGreater(min(dn.punta(qi, P)[2] for qi in q), 0.059)

    def test_baja_a_b_igual_que_la_tarea_a_b(self):
        for t in np.arange(0.0, 1.0, 0.1):
            np.testing.assert_allclose(ct.referencia(2.0 + t, ABC)[0], ct.referencia(5.0 + t, AB)[0], atol=1e-12)


class TestCarga(unittest.TestCase):
    CASOS = ((0.4, False), (0.5, True), (2.9, True), (3.0, False), (3.4, False),
             (3.5, True), (6.9, True), (7.0, False), (9.0, False))

    def test_lleva_la_pieza_solo_entre_cada_agarre_y_su_suelta(self):
        planta = idn.planta_en_tarea(P, ABC)
        red = _RedPinza()
        cero = np.zeros(3)
        for t, cargado in self.CASOS:
            m3 = P["m3"] + (ABC["masa_carga"] if cargado else 0.0)
            self.assertEqual(ct.en_carga(t, ABC), cargado)
            self.assertAlmostEqual(ct.params_planta(t, ABC, P)["m3"], m3)
            self.assertAlmostEqual(planta(t)["m3"], m3)
            for comp in (idn.compensacion_red(red, ABC), idn.compensacion_deseada(red, ABC)):
                np.testing.assert_allclose(comp(t, cero, cero, cero), float(cargado))

    def test_la_tarea_a_b_carga_igual_que_antes(self):
        for t, cargado in ((2.4, False), (2.5, True), (5.9, True), (6.0, False), (8.0, False)):
            self.assertEqual(ct.en_carga(t, AB), cargado)

    def test_el_lazo_simula_con_la_carga_de_los_dos_viajes(self):
        corta = dict(ABC, tf=0.3, cargas=[(0.0, 0.1), (0.2, 0.3)])
        ley = lambda t, x: ct.ley_par_calculado(t, x, corta, P, G)
        res = ct.simular_lazo(ley, corta, P)
        pc = ct.con_carga(P, ABC["masa_carga"])
        manual = ct.simular_lazo(ley, corta, P,
                                 p_planta=lambda t: pc if (t < 0.1 or 0.2 <= t < 0.3) else P)
        np.testing.assert_array_equal(res["q"], manual["q"])


class TestSueltas(unittest.TestCase):
    def test_error_en_cada_suelta(self):
        t = np.arange(0.0, ABC["tf"] + 1e-9, 0.1)
        q_ref = np.array([ct.referencia(ti, ABC)[0] for ti in t])
        q = q_ref.copy()
        q[np.isclose(t, 7.0)] += [0.01, 0.0, 0.0]   # solo falla en C
        en_b, en_c = ct.errores_suelta({"t": t, "q": q, "q_ref": q_ref}, ABC, P)
        self.assertAlmostEqual(en_b, 0.0)
        self.assertAlmostEqual(en_c, 1e3 * 0.01 * np.hypot(0.12, 0.32), places=2)

    def test_en_a_b_coincide_con_la_metrica_de_siempre(self):
        ley = lambda t, x: ct.ley_pd_g(t, x, AB, P, G)
        res = ct.simular_lazo(ley, AB, P, dt=2e-3)
        self.assertEqual(ct.errores_suelta(res, AB, P), [ct.metricas(res, AB, P)["error_suelta_mm"]])


    def test_el_exito_exige_soltar_bien_en_b_y_en_c(self):
        planta = idn.planta_real(P)
        m = rb.evaluar_corrida("ct_pid", P, ABC, planta, 0.04, G, None, None, ruido=False, dt=2e-3)
        self.assertEqual(len(m["errores_suelta_mm"]), 2)
        self.assertEqual(m["errores_suelta_mm"][-1], m["error_suelta_mm"])
        self.assertTrue(m["exito"])
        original = ct.errores_suelta
        ct.errores_suelta = lambda *a: [9.0, 0.1]    # falla en B y acierta en C
        try:
            m = rb.evaluar_corrida("ct_pid", P, ABC, planta, 0.04, G, None, None, ruido=False, dt=2e-3)
        finally:
            ct.errores_suelta = original
        self.assertFalse(m["exito"])


    def test_distancia_al_agarrar_en_a_y_en_b(self):
        t = np.arange(0.0, ABC["tf"] + 1e-9, 0.1)
        q = np.array([ct.referencia(ti, ABC)[0] for ti in t])
        q[np.isclose(t, 3.5)] += [0.01, 0.0, 0.0]   # llega corrido al segundo agarre
        en_a, en_b = f4.distancias_agarre({"t": t, "q": q}, ABC, P)
        self.assertAlmostEqual(en_a, 0.0)
        self.assertAlmostEqual(en_b, 1e3 * 0.01 * np.hypot(0.32, 0.18), places=2)


class TestPieza(unittest.TestCase):
    def test_reposa_en_a_viaja_reposa_en_b_viaja_y_queda_en_c(self):
        punta = np.array([0.1, 0.2, 0.3])
        en_b, en_c = np.array([0.31, -0.17, 0.06]), np.array([0.11, -0.31, 0.06])
        for t, donde in ((0.2, ABC["xyz"]["A"]), (2.0, punta), (3.2, en_b), (5.0, punta), (8.0, en_c)):
            np.testing.assert_allclose(demo.pieza(t, punta, ABC, [en_b, en_c]), donde)


class TestCaraActivaTresPuntos(unittest.TestCase):
    def test_el_robot_de_la_cara_hace_los_tres_puntos(self):
        _, tarea = rc.parametros_robot()
        self.assertEqual(tarea["cargas"], ABC["cargas"])
        self.assertIn("C", tarea["xyz"])

    def test_reconocido_suelta_en_b_y_en_c(self):
        res, tarea = rc.respuesta_robot(0, ABC, P, dt=2e-3)
        self.assertLess(max(ct.errores_suelta(res, tarea, P)), 1.0)

    def test_ajeno_el_robot_no_se_mueve_y_la_pieza_queda_en_a(self):
        res, tarea = rc.respuesta_robot(None, ABC, P)
        np.testing.assert_array_equal(res["q"], np.tile(ABC["puntos"][0], (len(res["t"]), 1)))
        for t in (0.0, 2.0, 3.2, 5.0, 10.0):
            np.testing.assert_allclose(demo.pieza(t, np.zeros(3), tarea, []), ABC["xyz"]["A"])


if __name__ == "__main__":
    unittest.main()
