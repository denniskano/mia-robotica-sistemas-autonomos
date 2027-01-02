"""Reconocimiento de caras que activa al robot (Clase 11).

1. Red: la misma de Neuronreconocecaras.m. Entrada = patron binario aplanado por filas
   (negro = 1), capa oculta sigmoidea de nm neuronas, salida lineal one-hot (una salida
   por integrante), bias opcional en la entrada, descenso de gradiente por lotes con
   J = 1/2 sum(error^2). Neuroncarasvalida.m elige la salida mayor.
2. Otra foto del mismo integrante tambien tiene que reconocerse. Con pocas fotos por
   persona, el entrenamiento se completa con copias levemente giradas, escaladas,
   corridas y con otra luz de cada foto (aumentos).
3. Una persona ajena no tiene salida propia: la red igual elige a alguien. Por eso se
   entrena tambien con caras ajenas, con objetivo 0 en todas las salidas, y se agrega un
   umbral: si la salida mayor no lo alcanza, la cara se rechaza y el robot no se mueve.
4. Si la cara se reconoce, el robot hace la tarea con el par calculado PID (fase 3).
"""

import cv2
import numpy as np

import caras
import control as ct
import dinamica as dn


def _sigmoide(m):
    """Sigmoidea 1 del profesor; el recorte solo evita el overflow de exp (|m| > 60 ya es 0 o 1)."""
    return 1.0 / (1.0 + np.exp(-np.clip(m, -60.0, 60.0)))


class RedCaras:
    """MLP de Neuronreconocecaras.m: v (entradas x nm), w (nm x salidas)."""

    def __init__(self, ne, ns, nm=40, bias=True, semilla=0, nombres=None, bloque=20, factor=0.85):
        rng = np.random.default_rng(semilla)
        self.bias = bool(bias)
        self.v = 0.2 * (rng.random((ne + self.bias, nm)) - 0.5)
        self.w = 0.2 * (rng.random((nm, ns)) - 0.5)
        self.nombres = list(nombres) if nombres is not None else [str(i + 1) for i in range(ns)]
        self.bloque, self.factor = int(bloque), float(factor)

    def _entrada(self, X):
        X = np.atleast_2d(np.asarray(X, dtype=float))
        return np.hstack([X, np.ones((len(X), 1))]) if self.bias else X

    def salida(self, X):
        """Salidas lineales (n, ns) para patrones X (n, ne)."""
        return _sigmoide(self._entrada(X) @ self.v) @ self.w

    def entrenar(self, X, Yb, eta=0.5, iteraciones=10000):
        """Descenso de gradiente por lotes, igual que el bucle del profesor. Devuelve J."""
        entrada = self._entrada(X)
        Yb = np.asarray(Yb, dtype=float)
        nx = len(entrada)
        J = np.zeros(iteraciones)
        for it in range(iteraciones):
            n = _sigmoide(entrada @ self.v)
            er = n @ self.w - Yb
            J[it] = 0.5 * np.sum(er**2)
            dJdw = n.T @ er
            dJdv = entrada.T @ ((er @ self.w.T) * n * (1 - n))
            self.w -= eta * dJdw / nx
            self.v -= eta * dJdv / nx
        return J

    def guardar(self, ruta, umbral):
        np.savez(ruta, v=self.v, w=self.w, bias=self.bias, nombres=np.array(self.nombres),
                 bloque=self.bloque, factor=self.factor, umbral=umbral)

    @classmethod
    def cargar(cls, ruta):
        """(red, umbral) desde un .npz de guardar()."""
        d = np.load(ruta)
        red = cls(1, 1, nm=d["w"].shape[0], bias=bool(d["bias"]), nombres=[str(s) for s in d["nombres"]],
                  bloque=int(d["bloque"]), factor=float(d["factor"]))
        red.v, red.w = d["v"].copy(), d["w"].copy()
        return red, float(d["umbral"])


def aumentar(gris, rng, giro_deg=6.0, escala=0.06, corrimiento=0.03, gamma=(0.75, 1.33)):
    """Otra 'foto' de la misma cara: giro, escala, corrimiento y luz al azar; fondo en 255."""
    gris = np.asarray(gris, dtype=np.uint8)
    lado = gris.shape[0]
    M = cv2.getRotationMatrix2D((lado / 2, lado / 2), rng.uniform(-giro_deg, giro_deg),
                                1.0 + rng.uniform(-escala, escala))
    M[:, 2] += rng.uniform(-corrimiento, corrimiento, 2) * lado
    g = cv2.warpAffine(gris, M, (lado, lado), flags=cv2.INTER_LINEAR,
                       borderMode=cv2.BORDER_CONSTANT, borderValue=255)
    cara = g < 250                       # los bordes suavizados del warp vuelven al fondo
    luz = 254.0 * (g / 254.0) ** rng.uniform(*gamma)
    return np.where(cara, np.clip(luz, 0, 254), 255).astype(np.uint8)


def vector(gris, bloque=20, factor=0.85):
    """Pasos de mario2.m desde la cara igualada: CLAHE, pixelado, umbral y patron aplanado."""
    bn = caras.binarizar(caras.pixelar(caras.ecualizar(gris), bloque), factor)
    return caras.patron(bn).ravel().astype(float)


def datos(caras_por_persona, nombres, n_aumentos, rng, bloque=20, factor=0.85, ajenos=()):
    """(X, Yb, etiquetas): cada foto aporta su patron y n_aumentos copias aumentadas.

    ajenos: caras de personas fuera del grupo; su fila de Yb es toda 0 y su etiqueta, -1."""
    X, etiquetas = [], []
    grupos = [(k, caras_por_persona[nombre]) for k, nombre in enumerate(nombres)] + [(-1, ajenos)]
    for k, fotos in grupos:
        for gris in fotos:
            for i in range(n_aumentos + 1):
                g = gris if i == 0 else aumentar(gris, rng)
                X.append(vector(g, bloque, factor))
                etiquetas.append(k)
    etiquetas = np.array(etiquetas)
    Yb = (etiquetas[:, None] == np.arange(len(nombres))).astype(float)
    return np.array(X), Yb, etiquetas


def reconocer(red, x, umbral):
    """(indice del integrante o None si se rechaza, salidas de la red)."""
    y = red.salida(x)[0]
    k = int(np.argmax(y))
    return (k if y[k] >= umbral else None), y


def calibrar_umbral(conocidos, ajenos):
    """Umbral sobre la salida mayor que maximiza (aceptados + rechazados) / 2.

    conocidos: salida mayor de caras de integrantes (-inf si la red eligio a otro: ningun
    umbral la vuelve un acierto); ajenos: de personas fuera del grupo.
    Entre umbrales igual de buenos elige el punto medio del intervalo."""
    conocidos, ajenos = np.asarray(conocidos, float), np.asarray(ajenos, float)
    candidatos = np.unique(np.concatenate([conocidos, ajenos, [np.inf]]))
    puntaje = np.array([(np.mean(conocidos >= u) + np.mean(ajenos < u)) / 2 for u in candidatos])
    mejores = np.flatnonzero(puntaje == puntaje.max())
    i = mejores[len(mejores) // 2]
    u = candidatos[i]
    if i > 0 and np.isfinite(u):
        u = 0.5 * (candidatos[i - 1] + u)   # entre el ajeno mas alto y el conocido mas bajo
    return float(u), {"aceptados": float(np.mean(conocidos >= u)),
                      "rechazados": float(np.mean(ajenos < u))}


def respuesta_robot(reconocido, tarea, p, dt=1e-3):
    """(resultado de simulacion, tarea) segun la decision de la red.

    Integrante reconocido: par calculado PID sobre la tarea con la carga. Rechazo: el
    robot se queda en home, con el par que lo sostiene, y la pieza no se mueve de A."""
    if reconocido is None:
        n = int(round(tarea["tf"] / dt)) + 1
        t = np.arange(n) * dt
        home = np.tile(tarea["puntos"][0], (n, 1))
        sosten = dn.gravedad(home[0], p) + p["k"] * home[0]
        quieta = dict(tarea, t_agarre=np.inf, t_suelta=np.inf, cargas=[])
        return {"t": t, "q": home, "qd": np.zeros((n, 3)), "q_ref": home.copy(),
                "tau": np.tile(sosten, (n, 1))}, quieta
    g = ct.ganancias(p, tarea)
    ley = ct.ley_par_calculado_pid(tarea, p, g, dt=dt)
    return ct.simular_lazo(ley, tarea, p, dt=dt), tarea


def parametros_robot():
    """(parametros, tarea) del robot que activa la cara: el recorrido A -> B -> C."""
    p = dn.parametros()
    return p, ct.tarea_tres_puntos(p)
