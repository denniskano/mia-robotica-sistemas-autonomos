"""Preprocesado de caras para el reconocimiento con red neuronal (Clase 11).

Sigue los pasos de mario2.m del profesor:
  1. gris = canal verde de la foto (I1(:,:,2));
  2. recorte de los margenes de blanco puro (primer pixel < 255 desde cada borde);
  3. pixelado promediando bloques de 10x10 o 20x20;
  4. blanco y negro con 255*round(I/255*f), f = 0.85, 0.90 o 0.99.

El metodo del profesor necesita fondo blanco puro. Para fotos comunes se agrega un
paso previo: se detecta la cara (clasificador Haar de OpenCV), se separa la cabeza
del fondo con GrabCut y el fondo se pone en 255. Tambien se lleva cada cara a un
mismo tamano (cuadrado de 'lado' pixeles) antes de pixelar, para que todas las
fotos den una matriz del mismo tamano.

La luz de cada foto es distinta (de frente, de costado, mas oscura). Con el umbral fijo
de mario2.m una cara oscura queda toda negra. Por eso, antes de pixelar, se ecualiza el
contraste de la cara con CLAHE (ecualizacion adaptativa por zonas de OpenCV): cada zona
se corrige por separado, asi el lado en sombra recupera sus rasgos.

Convencion de Neuronreconocecaras.m: pixel negro = 1, pixel blanco = 0.
"""

import cv2
import numpy as np

FACTORES = (0.85, 0.90, 0.99)  # umbrales de mario2.m
_CASCADA = cv2.data.haarcascades + "haarcascade_frontalface_default.xml"


def _redondear(x):
    """round de MATLAB para valores >= 0 (mitad hacia arriba, no al par)."""
    return np.floor(np.asarray(x, dtype=float) + 0.5)


def reducir(img, max_lado=800):
    """Achica la foto para que su lado mayor sea max_lado (no agranda)."""
    alto, ancho = img.shape[:2]
    escala = max_lado / max(alto, ancho)
    if escala >= 1.0:
        return img.copy()
    return cv2.resize(img, (round(ancho * escala), round(alto * escala)), interpolation=cv2.INTER_AREA)


def elegir_recuadro(recuadros, confianzas):
    """Recuadro de mayor confianza; None si no hay. A veces Haar devuelve dos para la misma
    cara y el mas grande esta corrido: por eso no se elige por tamano."""
    if len(recuadros) == 0:
        return None
    x, y, w, h = recuadros[int(np.argmax(np.ravel(confianzas)))]
    return int(x), int(y), int(w), int(h)


def detectar_cara(img):
    """Rectangulo (x, y, ancho, alto) de la cara mas confiable, o None si no hay."""
    gris = cv2.cvtColor(img, cv2.COLOR_RGB2GRAY)
    lado_min = max(24, int(0.1 * min(gris.shape)))
    clasificador = cv2.CascadeClassifier(_CASCADA)
    recuadros, _, confianzas = clasificador.detectMultiScale3(
        gris, scaleFactor=1.1, minNeighbors=5, minSize=(lado_min, lado_min), outputRejectLevels=True)
    return elegir_recuadro(recuadros, confianzas)


def rect_cabeza(rect_cara):
    """Caja del ovalo de la cabeza a partir del rectangulo de la cara de Haar.

    La caja de Haar va de la frente a la boca; el ovalo sube para tomar el pelo y
    baja hasta el menton. Puede salirse de la imagen (la mascara se recorta sola)."""
    x, y, w, h = rect_cara
    cx, cy = x + 0.5 * w, y + 0.45 * h
    a, b = 0.55 * w, 0.85 * h
    return int(round(cx - a)), int(round(cy - b)), int(round(2 * a)), int(round(2 * b))


def _ovalo(forma, rect, escala=1.0):
    """Mascara booleana de la elipse inscrita en rect (escalada desde su centro)."""
    x, y, w, h = rect
    cx, cy = x + w / 2.0, y + h / 2.0
    a, b = escala * w / 2.0, escala * h / 2.0
    yy, xx = np.mgrid[0:forma[0], 0:forma[1]]
    return ((xx - cx) / a) ** 2 + ((yy - cy) / b) ** 2 <= 1.0


def quitar_fondo(img, rect, iteraciones=5):
    """Pone en 255 todo lo que no es la cabeza: GrabCut dentro del ovalo inscrito en rect.

    Fuera del ovalo es fondo seguro; el ovalo a la mitad de tamano es cara segura;
    GrabCut decide el resto. Los pixeles que quedan se limitan a 254 para que el
    recorte de mario2.m (busca pixeles < 255) no los confunda con fondo."""
    mascara = np.full(img.shape[:2], cv2.GC_BGD, np.uint8)
    mascara[_ovalo(img.shape, rect)] = cv2.GC_PR_FGD
    mascara[_ovalo(img.shape, rect, 0.5)] = cv2.GC_FGD
    fondo_m = np.zeros((1, 65), np.float64)
    frente_m = np.zeros((1, 65), np.float64)
    cv2.grabCut(img, mascara, None, fondo_m, frente_m, iteraciones, cv2.GC_INIT_WITH_MASK)
    frente = (mascara == cv2.GC_FGD) | (mascara == cv2.GC_PR_FGD)
    # quedarse con la mancha mas grande (la cabeza) y rellenar sus huecos
    n, etiquetas, stats, _ = cv2.connectedComponentsWithStats(frente.astype(np.uint8), 8)
    if n > 1:
        mayor = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
        frente = etiquetas == mayor
        cerrada = cv2.morphologyEx(frente.astype(np.uint8), cv2.MORPH_CLOSE,
                                   np.ones((5, 5), np.uint8))
        frente = cerrada.astype(bool)
    out = np.full_like(img, 255)
    out[frente] = np.minimum(img[frente], 254)
    return out


def canal_verde(img):
    """Gris como en mario2.m: el canal verde de la imagen RGB."""
    return np.asarray(img)[:, :, 1].copy()


def recortar_blanco(gris):
    """Recorta filas y columnas de los bordes que son todas 255 (como mario2.m)."""
    no_blanco = np.asarray(gris) < 255
    filas = np.flatnonzero(no_blanco.any(axis=1))
    cols = np.flatnonzero(no_blanco.any(axis=0))
    if filas.size == 0:
        raise ValueError("la imagen es toda blanca: no hay cara que recortar")
    return np.asarray(gris)[filas[0]:filas[-1] + 1, cols[0]:cols[-1] + 1]


def igualar(gris, lado=400):
    """Lleva la cara a un cuadrado de lado x lado: completa con blanco y escala."""
    gris = np.asarray(gris, dtype=np.uint8)
    alto, ancho = gris.shape
    n = max(alto, ancho)
    cuadrado = np.full((n, n), 255, dtype=np.uint8)
    y0, x0 = (n - alto) // 2, (n - ancho) // 2
    cuadrado[y0:y0 + alto, x0:x0 + ancho] = gris
    return cv2.resize(cuadrado, (lado, lado), interpolation=cv2.INTER_AREA)


def ecualizar(gris, clip=2.0, zonas=4):
    """CLAHE sobre la cara: contraste por zonas, el fondo sigue en 255 y la cara <= 254."""
    gris = np.asarray(gris, dtype=np.uint8)
    clahe = cv2.createCLAHE(clipLimit=clip, tileGridSize=(zonas, zonas)).apply(gris)
    return np.where(gris < 255, np.minimum(clahe, 254), 255).astype(np.uint8)


def pixelar(gris, bloque):
    """Promedia bloques de bloque x bloque (redondeado) y descarta el sobrante del borde."""
    g = np.asarray(gris, dtype=float)
    f = (g.shape[0] // bloque) * bloque
    c = (g.shape[1] // bloque) * bloque
    medias = g[:f, :c].reshape(f // bloque, bloque, c // bloque, bloque).mean(axis=(1, 3))
    return _redondear(medias).astype(np.uint8)


def binarizar(gris, factor):
    """Blanco y negro de mario2.m: 255*round(I/255*factor)."""
    return (255 * _redondear(np.asarray(gris, dtype=float) / 255.0 * factor)).astype(np.uint8)


def patron(bn):
    """Matriz de Neuronreconocecaras.m: negro = 1, blanco = 0."""
    return (np.asarray(bn) == 0).astype(np.uint8)


def preprocesar(img, rect=None, lado=400, bloque=20, factor=0.85, max_lado=800, clahe=True):
    """Todos los pasos para una foto RGB. Devuelve un dict con cada imagen intermedia.

    rect (x, y, ancho, alto) es la zona de la cabeza en la foto ya reducida; si es
    None se detecta la cara y se agranda para incluir pelo y menton. clahe=False
    salta la ecualizacion y deja el metodo de mario2.m tal cual."""
    img = reducir(np.asarray(img, dtype=np.uint8), max_lado)
    if rect is None:
        cara = detectar_cara(img)
        if cara is None:
            raise ValueError("no se detecto ninguna cara en la foto")
        rect = rect_cabeza(cara)
    sin_fondo = quitar_fondo(img, rect)
    gris = canal_verde(sin_fondo)
    recortada = recortar_blanco(gris)
    igualada = igualar(recortada, lado)
    ecualizada = ecualizar(igualada) if clahe else igualada
    pixelada = pixelar(ecualizada, bloque)
    bn = binarizar(pixelada, factor)
    return {"original": img, "rect": rect, "sin_fondo": sin_fondo, "gris": gris,
            "recortada": recortada, "igualada": igualada, "ecualizada": ecualizada,
            "pixelada": pixelada,
            "bn": bn, "patron": patron(bn)}
