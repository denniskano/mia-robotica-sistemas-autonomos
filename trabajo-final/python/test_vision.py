"""Pruebas de la vision artificial simulada (fase 4).

Correr desde la raiz del repositorio:
    python -m unittest discover -s trabajo-final/python -v
"""

import inspect
import os
import tempfile
import unittest

import numpy as np

import cinematica as ci
import control as ct
import demo
import dinamica as dn
import vision as vs

P = dn.parametros()
CAM_RECTA = dict(vs.CAMARA, yaw_deg=0.0, incl_deg=0.0)


class TestProyeccion(unittest.TestCase):
    def test_nadir_cae_en_el_punto_principal(self):
        c = vs.CAMARA
        uv = vs.proyectar(np.array([[c["centro"][0], c["centro"][1], 0.0]]), CAM_RECTA)[0]
        np.testing.assert_allclose(uv, [c["cx"], c["cy"]], atol=1e-9)

    def test_desplazamiento_lateral_es_f_por_d_sobre_altura(self):
        c = CAM_RECTA
        x0, y0 = c["centro"][:2]
        uv = vs.proyectar(np.array([[x0, y0 + 0.1, 0.0], [x0 + 0.1, y0, 0.0]]), c)
        # La imagen derecha es -y del mundo y la imagen hacia abajo es -x.
        np.testing.assert_allclose(uv[0], [c["cx"] - c["f"] * 0.1 / c["centro"][2], c["cy"]], atol=1e-9)
        np.testing.assert_allclose(uv[1], [c["cx"], c["cy"] - c["f"] * 0.1 / c["centro"][2]], atol=1e-9)

    def test_mas_cerca_de_la_camara_se_ve_mas_grande(self):
        a = vs.proyectar(np.array([[0.4, 0.2, 0.0], [0.4, 0.3, 0.0]]), CAM_RECTA)
        b = vs.proyectar(np.array([[0.4, 0.2, 0.5], [0.4, 0.3, 0.5]]), CAM_RECTA)
        self.assertGreater(np.linalg.norm(b[1] - b[0]), np.linalg.norm(a[1] - a[0]))


class TestCalibracion(unittest.TestCase):
    def test_homografia_de_marcadores_recupera_posiciones_en_el_plano(self):
        rng = np.random.default_rng(3)
        img = vs.renderizar(vs.CAMARA, None, rng)
        h = vs.calibrar(img)
        # Puntos del plano de la tapa: se proyectan con la pose verdadera solo para el oraculo.
        xy = np.array([[0.30, 0.15], [0.40, 0.25], [0.25, 0.10], [0.35, 0.20]])
        uv = vs.proyectar(np.column_stack([xy, np.full(4, vs.Z_TAPA)]), vs.CAMARA)
        np.testing.assert_allclose(vs.pixel_a_metros(h, uv), xy, atol=1.5e-3)

    def test_no_usa_la_pose_verdadera(self):
        self.assertNotIn("vs.CAMARA", inspect.getsource(vs.calibrar))
        self.assertEqual(list(inspect.signature(vs.calibrar).parameters)[:1], ["imagen"])


class TestDeteccion(unittest.TestCase):
    def test_pieza_renderizada_se_ubica_en_pocos_mm(self):
        rng = np.random.default_rng(4)
        h = vs.calibrar(vs.renderizar(vs.CAMARA, None, rng))
        for xy in ([0.32, 0.18], [0.27, 0.12], [0.39, 0.24], [0.30, 0.22]):
            img = vs.renderizar(vs.CAMARA, np.array(xy), rng, yaw=rng.uniform(0, np.pi / 2))
            uv = vs.detectar(img)
            self.assertIsNotNone(uv)
            est = vs.pixel_a_metros(h, uv[None, :])[0]
            self.assertLess(np.linalg.norm(est - xy), 3e-3)

    def test_sin_pieza_no_detecta(self):
        img = vs.renderizar(vs.CAMARA, None, np.random.default_rng(5))
        self.assertIsNone(vs.detectar(img))

    def test_reproducible_con_la_semilla(self):
        a = vs.renderizar(vs.CAMARA, np.array([0.3, 0.2]), np.random.default_rng(9))
        b = vs.renderizar(vs.CAMARA, np.array([0.3, 0.2]), np.random.default_rng(9))
        np.testing.assert_array_equal(a, b)


class TestTareaDetectada(unittest.TestCase):
    def test_con_a_por_defecto_la_tarea_no_cambia(self):
        base = ct.tarea_pick_and_place(P)
        otra = ct.tarea_pick_and_place(P, A=base["xyz"]["A"])
        np.testing.assert_array_equal(otra["puntos"], base["puntos"])
        np.testing.assert_array_equal(otra["t_tramos"], base["t_tramos"])
        for k in base["xyz"]:
            np.testing.assert_array_equal(otra["xyz"][k], base["xyz"][k])

    def test_la_inversa_se_puede_cambiar_y_el_punto_a_llega_a_la_pieza(self):
        a = np.array([0.28, 0.13, 0.06])
        t = ct.tarea_pick_and_place(P, A=a, ik=lambda x, p: ci.inversa_dls(x, [0.5, 0.7, -1.2], p)[0])
        np.testing.assert_allclose(t["xyz"]["A"], a)
        np.testing.assert_allclose(t["xyz"]["sobreA"], a + [0.0, 0.0, 0.16])
        np.testing.assert_allclose(dn.punta(t["puntos"][2], P), a, atol=1e-9)
        np.testing.assert_allclose(dn.punta(t["puntos"][1], P), a + [0.0, 0.0, 0.16], atol=1e-9)
        np.testing.assert_allclose(t["xyz"]["B"], ct.tarea_pick_and_place(P)["xyz"]["B"])


class TestVideo(unittest.TestCase):
    def test_animar_de_la_demo_conserva_su_firma(self):
        self.assertEqual(list(inspect.signature(demo.animar).parameters),
                         ["series", "tarea", "p", "ruta", "fps", "dpi", "vista", "tiempos"])

    def test_escribe_un_gif_con_la_camara(self):
        corta = dict(ct.tarea_pick_and_place(P), tf=0.2)
        g = ct.ganancias(P, corta)
        res = ct.simular_lazo(lambda t, x: ct.ley_par_calculado(t, x, corta, P, g), corta, P,
                              p_planta=lambda t: P)
        rng = np.random.default_rng(1)
        h = vs.calibrar(vs.renderizar(vs.CAMARA, None, rng))
        with tempfile.TemporaryDirectory() as d:
            ruta = os.path.join(d, "v.gif")
            vs.animar_con_camara(res, corta, P, vs.CAMARA, h, np.array([0.32, 0.18]), ruta,
                                 fps=10, dpi=50, tiempos=[0.0, 0.1, 0.2])
            self.assertGreater(os.path.getsize(ruta), 1000)


if __name__ == "__main__":
    unittest.main()
