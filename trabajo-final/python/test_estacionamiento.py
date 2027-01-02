"""Pruebas de la logica difusa y del estacionamiento del robot movil (fase 4).

Correr desde la raiz del repositorio:
    python -m unittest discover -s trabajo-final/python -v
"""

import unittest

import numpy as np

import difusa as df
import estacionamiento as es
import tabla_clase as tc


class TestMotorDifuso(unittest.TestCase):
    PICOS = [-2.0, 0.0, 1.0, 4.0]

    def test_pertenencias_triangulares_que_suman_uno(self):
        np.testing.assert_allclose(df.pertenencias(0.25, self.PICOS), [0, 0.75, 0.25, 0])
        np.testing.assert_allclose(df.pertenencias(1.0, self.PICOS), [0, 0, 1, 0])
        for x in np.linspace(-5, 6, 40):
            self.assertAlmostEqual(df.pertenencias(x, self.PICOS).sum(), 1.0)

    def test_fuera_del_universo_satura_en_el_conjunto_extremo(self):
        np.testing.assert_allclose(df.pertenencias(-9.0, self.PICOS), [1, 0, 0, 0])
        np.testing.assert_allclose(df.pertenencias(9.0, self.PICOS), [0, 0, 0, 1])

    def test_mamdani_minimo_maximo_y_centroide_a_mano(self):
        # Dos conjuntos de salida: 0 en -1 y 1 en +1. Activaciones 0.25 y 0.75.
        sis = df.SistemaMamdani([[0.0, 1.0]], np.array([0, 1]), [-1.0, 1.0], n=4001)
        u = np.linspace(-1, 1, 4001)
        mu = np.maximum(np.minimum(0.25, (1 - u) / 2), np.minimum(0.75, (1 + u) / 2))
        self.assertAlmostEqual(sis.inferir(0.75), np.sum(u * mu) / np.sum(mu), places=10)

    def test_la_regla_usa_el_minimo_de_los_antecedentes(self):
        sis = df.SistemaMamdani([[0.0, 1.0], [0.0, 1.0]], np.array([[0, 1], [1, 1]]), [-1.0, 1.0])
        np.testing.assert_allclose(sis.activaciones(0.7, 0.4), [[0.3, 0.3], [0.6, 0.4]])

    def test_regla_que_falta_no_aporta_y_sin_reglas_la_salida_es_cero(self):
        sis = df.SistemaMamdani([[0.0, 1.0]], np.array([-1, 2]), [-1.0, 0.0, 1.0])
        completo = df.SistemaMamdani([[0.0, 1.0]], np.array([2, 2]), [-1.0, 0.0, 1.0])
        self.assertEqual(sis.inferir(0.0), 0.0)
        self.assertAlmostEqual(sis.inferir(1.0), completo.inferir(1.0))

    def test_tabla_de_tamano_equivocado(self):
        with self.assertRaises(ValueError):
            df.SistemaMamdani([[0.0, 1.0]], np.zeros((2, 2), int), [-1.0, 1.0])


class TestTabla(unittest.TestCase):
    def test_49_reglas_con_las_7_salidas_antisimetricas_y_monotonas(self):
        t = es.TABLA_DIRECCION
        self.assertEqual(t.shape, (7, 7))
        self.assertEqual(sorted(set(t.ravel())), list(range(7)))
        np.testing.assert_array_equal(t, 6 - t[::-1, ::-1])      # izquierda y derecha son espejo
        self.assertTrue(np.all(np.diff(t, axis=0) >= 0) and np.all(np.diff(t, axis=1) <= 0))
        self.assertEqual(t[3, 3], 3)                             # en el objetivo, volante recto

    def test_en_los_picos_la_salida_es_el_centroide_de_la_celda(self):
        picos = np.rad2deg(es.PICOS_DELTA)
        limites = np.r_[picos[0], picos, picos[-1]]
        for i, fi in enumerate(es.PICOS_FI):
            for j, x in enumerate(-es.PICOS_X):
                k = es.TABLA_DIRECCION[i, j]                     # centroide: media de los vertices
                esperado = np.clip(1.5 * limites[k:k + 3].mean(), -30, 30)
                self.assertAlmostEqual(np.rad2deg(es.direccion_difusa(x, fi)), esperado, delta=0.15)

    def test_direccion_nula_en_el_objetivo_y_antisimetrica(self):
        self.assertAlmostEqual(es.direccion_difusa(0.0, 0.0), 0.0, places=12)
        for x, fi in ((0.1, 0.2), (-0.4, 1.0), (1.3, -2.0)):
            self.assertAlmostEqual(es.direccion_difusa(x, fi), -es.direccion_difusa(-x, -fi), places=10)
            self.assertLessEqual(abs(es.direccion_difusa(x, fi)), es.DELTA_MAX)

    def test_velocidad_cero_al_llegar_y_crece_con_la_distancia(self):
        v = [es.velocidad_difusa(d) for d in (0.0, 0.1, 0.3, 1.0, 3.0)]
        self.assertAlmostEqual(v[0], 0.0, places=12)
        self.assertTrue(np.all(np.diff(v) >= -1e-12) and v[-1] > 0.1)


class TestEjercicioDeClase(unittest.TestCase):
    def test_el_marco_de_clase_es_el_nuestro_girado_media_vuelta(self):
        # Mismo movimiento: x_clase - 50 = -x / escala, y_clase = 100 - y / escala, phi = fi + 90.
        e, delta = np.array([0.3, 1.5, 0.4]), 0.2
        n = es.avanzar(e, delta, -tc.R * es.ESCALA, 1.0)
        phi = e[2] + np.pi / 2 - tc.R / tc.BATALLA * np.tan(delta)
        self.assertAlmostEqual(n[2] + np.pi / 2, phi, places=12)
        self.assertAlmostEqual(-(n[0] - e[0]) / es.ESCALA, tc.R * np.cos(phi), places=2)
        self.assertAlmostEqual(-(n[1] - e[1]) / es.ESCALA, tc.R * np.sin(phi), places=2)

    def test_particiones_cubren_todo_el_rango(self):
        self.assertTrue(np.all(tc.pertenencias_x(np.linspace(0, 100, 501)).max(axis=0) > 0))
        self.assertTrue(np.all(tc.pertenencias_phi(np.linspace(-90, 270, 721)).max(axis=0) > 0))
        self.assertTrue(np.all(tc.pertenencias_delta(np.linspace(-50, 50, 501)).max(axis=0) > 0))

    def test_inferencia_a_mano(self):
        # En x = 50, phi = 90 solo actua la regla central: volante recto.
        self.assertAlmostEqual(tc.inferir(50, 90, tc.TABLA)[0], 0.0, places=9)
        # En x = 70, phi = 90 solo actua (VE, RIC) -> 0 (NB): recorte pleno en [-50, 50].
        u = np.linspace(-50, 50, 1001)
        mu = np.clip((-15 - u) / 45, 0, 1)
        self.assertAlmostEqual(tc.inferir(70, 90, tc.TABLA)[0], max(1.5 * (u @ mu) / mu.sum(), -50), places=6)

    def test_la_tabla_disenada_estaciona_y_la_inicial_no(self):
        inicios = tc.inicios_al_azar(60, 3)
        self.assertGreater(tc.estacionar(inicios, tc.TABLA, 0.5)[1]["exito"].mean(), 0.95)
        self.assertLess(tc.estacionar(inicios, tc.TABLA_INICIAL, 0.5)[1]["exito"].mean(), 0.2)


class TestRobotMovil(unittest.TestCase):
    def test_marcha_atras_derecho_entra_a_la_cochera(self):
        e = es.avanzar(np.array([0.0, 1.0, 0.0]), 0.0, -0.2, 1.0)
        np.testing.assert_allclose(e, [0.0, 0.8, 0.0], atol=1e-12)

    def test_con_direccion_fija_describe_el_circulo_de_ackermann(self):
        delta, radio = np.deg2rad(20), es.BATALLA / np.tan(np.deg2rad(20))
        e = np.array([0.0, 1.0, 0.0])
        for _ in range(400):
            e = es.avanzar(e, delta, -0.2, 0.01)
        giro = 0.2 * 4.0 / radio
        self.assertAlmostEqual(e[2], -giro, places=8)            # marcha atras: fi baja
        cuerda = np.hypot(e[0], e[1] - 1.0)
        self.assertAlmostEqual(cuerda, 2 * radio * np.sin(giro / 2), places=6)

    def test_choque_con_el_vecino_el_fondo_y_la_esquina(self):
        self.assertFalse(es.choca(np.array([0.0, es.Y_META, 0.0])))
        self.assertFalse(es.choca(np.array([0.0, 2.0, 1.0])))
        self.assertTrue(es.choca(np.array([0.15, 0.2, 0.0])))    # invade el lugar del vecino
        self.assertTrue(es.choca(np.array([0.0, 0.02, 0.0])))    # toca el fondo
        # La esquina de la boca queda dentro del robot aunque ninguna de sus esquinas choque.
        self.assertTrue(es.choca(np.array([es.ANCHO_COCHERA / 2 - 0.17, es.FONDO, np.pi / 2])))


class TestEstacionar(unittest.TestCase):
    def test_estaciona_desde_varias_posiciones(self):
        for x, y, grados in ((0.0, 2.0, 0), (1.0, 2.0, 0), (-1.0, 2.0, 60), (0.5, 1.8, -90)):
            r = es.estacionar([x, y, np.deg2rad(grados)])
            self.assertTrue(r["exito"], (x, y, grados))
            self.assertFalse(r["choque"])
            self.assertLess(abs(r["estado"][-1, 0]), es.TOL_X)
            self.assertLess(abs(r["estado"][-1, 2]), es.TOL_FI)

    def test_espejo_izquierda_derecha(self):
        a = es.estacionar([0.8, 2.0, np.deg2rad(40)])
        b = es.estacionar([-0.8, 2.0, np.deg2rad(-40)])
        np.testing.assert_allclose(a["estado"] * [1, 0, 1], -b["estado"] * [1, 0, 1], atol=1e-6)
        np.testing.assert_allclose(a["estado"][:, 1], b["estado"][:, 1], atol=1e-6)

    def test_si_llega_torcido_sale_y_vuelve_a_intentar(self):
        cerca = [0.6, 1.0, 0.0]
        sin = es.estacionar(cerca, max_correcciones=0)
        con = es.estacionar(cerca)
        self.assertFalse(sin["exito"])
        self.assertTrue(con["exito"])
        self.assertGreaterEqual(con["correcciones"], 1)

    def test_respeta_los_limites_de_direccion_y_velocidad(self):
        r = es.estacionar([1.0, 1.5, np.deg2rad(80)])
        self.assertLessEqual(np.max(np.abs(r["delta"])), es.DELTA_MAX + 1e-12)
        self.assertLessEqual(np.max(np.abs(np.diff(r["delta"]))), es.VEL_DIRECCION * es.T_CONTROL + 1e-12)
        self.assertLessEqual(np.max(np.abs(r["v"])), es.V_MAX + 1e-12)


class TestLimitesDeLaTabla(unittest.TestCase):
    def test_volante_en_los_limites_que_cita_el_informe(self):
        x = [0, 25, 50, 75, 100]
        esperado = {-90: [9.8, -9.8, -50, -50, -50], 0: [9.8, -9.8, -50, -50, -50], 90: [50, 50, 0, -50, -50],
                    180: [50, 50, 50, 9.8, -9.8], 270: [50, 50, 50, 9.7, -9.7]}
        for phi, delta in esperado.items():
            np.testing.assert_allclose(tc.inferir(x, [phi] * 5, tc.TABLA), delta, atol=0.051)

    def test_siempre_hay_una_regla_activa(self):
        x, phi = np.meshgrid(np.linspace(0, 100, 101), np.linspace(-90, 270, 361))
        fuerza = np.minimum(tc.pertenencias_x(x.ravel()).max(axis=0), tc.pertenencias_phi(phi.ravel()).max(axis=0))
        self.assertGreater(fuerza.min(), 0.0)


if __name__ == "__main__":
    unittest.main()
