"""Pruebas del preprocesado de caras (Clase 11, metodo de mario2.m).

Correr desde trabajo-final/python:
    python -m unittest test_caras -v
"""

import unittest

import numpy as np

import caras


def _imagen_sintetica(alto=240, ancho=200, semilla=0):
    """Fondo con textura y una 'cara' oscura eliptica en el centro (RGB uint8)."""
    rng = np.random.default_rng(semilla)
    img = rng.integers(150, 230, size=(alto, ancho, 3)).astype(np.uint8)
    img[:, :, 0] = 200  # fondo amarillento, distinto de la cara
    yy, xx = np.mgrid[0:alto, 0:ancho]
    elipse = ((yy - alto / 2) / (alto * 0.3)) ** 2 + ((xx - ancho / 2) / (ancho * 0.25)) ** 2 <= 1
    img[elipse] = (60, 40, 30)
    return img, elipse


class TestPasosDelProfesor(unittest.TestCase):
    def test_canal_verde_es_el_gris_de_mario2(self):
        img = np.zeros((2, 3, 3), dtype=np.uint8)
        img[:, :, 1] = 77
        g = caras.canal_verde(img)
        self.assertEqual(g.shape, (2, 3))
        self.assertTrue(np.all(g == 77))

    def test_recortar_blanco_quita_los_margenes_de_255(self):
        g = np.full((50, 40), 255, dtype=np.uint8)
        g[10:30, 5:15] = 90
        r = caras.recortar_blanco(g)
        self.assertEqual(r.shape, (20, 10))
        self.assertTrue(np.all(r == 90))

    def test_recortar_blanco_sin_nada_que_no_sea_blanco_falla(self):
        with self.assertRaises(ValueError):
            caras.recortar_blanco(np.full((5, 5), 255, dtype=np.uint8))

    def test_pixelar_promedia_bloques_y_descarta_el_sobrante(self):
        g = np.array([[0, 2, 10, 10, 99],
                      [4, 6, 10, 10, 99],
                      [1, 1, 3, 3, 99]], dtype=np.uint8)
        p = caras.pixelar(g, 2)
        np.testing.assert_array_equal(p, [[3, 10]])

    def test_binarizar_usa_la_formula_de_mario2(self):
        g = np.array([[200, 100, 255, 0]], dtype=np.uint8)
        # 255*round(I/255*f): con f = 0.85, 200 -> 0.667 -> 255 y 100 -> 0.333 -> 0
        np.testing.assert_array_equal(caras.binarizar(g, 0.85), [[255, 0, 255, 0]])
        # con f = 0.99 el corte baja: 130/255*0.99 = 0.505 -> 255
        np.testing.assert_array_equal(caras.binarizar(np.array([[130]]), 0.99), [[255]])

    def test_patron_es_uno_en_negro_y_cero_en_blanco(self):
        bn = np.array([[0, 255], [255, 0]])
        np.testing.assert_array_equal(caras.patron(bn), [[1, 0], [0, 1]])

    def test_igualar_lleva_todas_las_fotos_al_mismo_tamano(self):
        for forma in [(300, 180), (90, 120), (401, 399)]:
            g = np.full(forma, 128, dtype=np.uint8)
            self.assertEqual(caras.igualar(g, 400).shape, (400, 400))


class TestFondoYCara(unittest.TestCase):
    def test_detectar_cara_en_una_imagen_vacia_devuelve_none(self):
        self.assertIsNone(caras.detectar_cara(np.full((200, 200, 3), 128, dtype=np.uint8)))

    def test_elige_el_recuadro_mas_confiable_y_no_el_mas_grande(self):
        recuadros = np.array([[29, 11, 421, 421], [92, 170, 356, 356]])
        self.assertEqual(caras.elegir_recuadro(recuadros, np.array([2.1, 8.5])), (92, 170, 356, 356))
        self.assertEqual(caras.elegir_recuadro(recuadros, np.array([[8.5], [2.1]])), (29, 11, 421, 421))
        self.assertIsNone(caras.elegir_recuadro((), ()))

    def test_quitar_fondo_deja_blanco_puro_y_conserva_la_cara(self):
        img, elipse = _imagen_sintetica()
        rect = (30, 20, 140, 200)  # x, y, ancho, alto: contiene la elipse
        out = caras.quitar_fondo(img, rect)
        self.assertEqual(out.shape, img.shape)
        fondo = ~elipse
        frac_fondo_blanco = np.mean(np.all(out[fondo] == 255, axis=1))
        frac_cara_conservada = np.mean(np.all(out[elipse] == img[elipse], axis=1))
        self.assertGreater(frac_fondo_blanco, 0.95)
        self.assertGreater(frac_cara_conservada, 0.95)

    def test_preprocesar_da_un_patron_binario_del_tamano_pedido(self):
        img, _ = _imagen_sintetica()
        pasos = caras.preprocesar(img, rect=(30, 20, 140, 200), lado=400, bloque=20, factor=0.85)
        self.assertEqual(pasos["patron"].shape, (20, 20))
        self.assertTrue(set(np.unique(pasos["patron"])) <= {0, 1})
        # la elipse oscura tiene que dejar pixeles negros en el patron
        self.assertGreater(pasos["patron"].sum(), 50)


class TestIluminacion(unittest.TestCase):
    SOMBRA = {"piel": np.s_[110:150, 55:95], "ojo": np.s_[81:89, 66:79]}
    LUZ = {"piel": np.s_[110:150, 105:145], "ojo": np.s_[81:89, 121:134]}

    def _cara_con_luz_lateral(self):
        """Cuadrado blanco con una cara de piel texturada: lado izquierdo en sombra.

        Cada lado tiene un 'ojo' 25 niveles mas oscuro que la piel de su lado."""
        rng = np.random.default_rng(0)
        g = np.full((200, 200), 255.0)
        g[40:160, 50:100] = 60    # piel en sombra
        g[40:160, 100:150] = 140  # piel iluminada
        g[80:90, 65:80] = 35      # ojo en sombra
        g[80:90, 120:135] = 115   # ojo iluminado
        cara = g < 255
        g[cara] += rng.normal(0, 10, cara.sum())  # textura de la piel
        return np.clip(g, 0, 254).astype(np.uint8)

    @staticmethod
    def _contraste(g, zona):
        return float(g[zona["piel"]].mean() - g[zona["ojo"]].mean())

    def test_ecualizar_mantiene_el_fondo_blanco_y_la_cara_debajo_de_255(self):
        g = self._cara_con_luz_lateral()
        e = caras.ecualizar(g)
        cara = g < 255
        self.assertEqual(e.shape, g.shape)
        self.assertEqual(e.dtype, np.uint8)
        self.assertTrue(np.all(e[~cara] == 255))       # el fondo sigue blanco puro
        self.assertLessEqual(int(e[cara].max()), 254)  # la cara nunca se confunde con el fondo

    def test_ecualizar_sube_el_contraste_local_en_sombra_y_en_luz(self):
        g = self._cara_con_luz_lateral()
        e = caras.ecualizar(g)
        for zona in (self.SOMBRA, self.LUZ):
            # CLAHE trabaja por zonas: el ojo se separa mas de la piel de su mismo lado
            self.assertGreater(self._contraste(e, zona), 1.3 * self._contraste(g, zona))

    def test_preprocesar_aplica_clahe_por_defecto_y_se_puede_apagar(self):
        img, _ = _imagen_sintetica()
        rect = (30, 20, 140, 200)
        con = caras.preprocesar(img, rect=rect)
        np.testing.assert_array_equal(con["ecualizada"], caras.ecualizar(con["igualada"]))
        np.testing.assert_array_equal(con["pixelada"], caras.pixelar(con["ecualizada"], 20))
        sin = caras.preprocesar(img, rect=rect, clahe=False)
        np.testing.assert_array_equal(sin["ecualizada"], sin["igualada"])
        np.testing.assert_array_equal(sin["pixelada"], caras.pixelar(sin["igualada"], 20))


if __name__ == "__main__":
    unittest.main()
