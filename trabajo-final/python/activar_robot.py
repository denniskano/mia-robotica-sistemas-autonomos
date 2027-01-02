"""La cara activa al robot: si la red reconoce a un integrante, el robot hace la tarea.

Correr desde la raiz del repositorio (antes, fase4_caras.py tiene que haber entrenado):
    python trabajo-final/python/activar_robot.py FOTO.jpg [CARPETA_FOTOS] [SALIDA.gif]

1. Preprocesa la foto como mario2.m (Haar, fondo blanco, gris, CLAHE, pixelado, umbral).
2. La red de Neuronreconocecaras.m elige al integrante de salida mayor.
3. Si esa salida alcanza el umbral, el robot hace el recorrido A -> B -> C con el par
   calculado PID. Si no la alcanza, o si no hay una cara de frente, el robot no se mueve.
Guarda la animacion en SALIDA (por defecto CARPETA_FOTOS/activacion_<foto>.gif) y la senal
para Simulink en matlab/activacion.txt: 1 si reconocio a un integrante, 0 si no.
"""

import os
import sys

import numpy as np

import caras
import demo
import reconocimiento as rc
from caras_pasos import cargar
from fase4_caras import AQUI, FOTOS

ACTIVACION = os.path.join(os.path.dirname(AQUI), "matlab", "activacion.txt")


def decidir(foto, red, umbral):
    """(integrante o None, salidas de la red o None, motivo) para una foto RGB."""
    try:
        igualada = caras.preprocesar(foto, clahe=False)["igualada"]
    except ValueError:
        return None, None, "no se detecto una cara de frente"
    k, y = rc.reconocer(red, rc.vector(igualada, red.bloque, red.factor), umbral)
    if k is None:
        return None, y, "salida mayor %.2f < umbral %.2f: persona ajena" % (y.max(), umbral)
    return red.nombres[k], y, "salida %.2f >= umbral %.2f" % (y[k], umbral)


def escribir_activacion(integrante, ruta=ACTIVACION):
    """Senal que lee matlab/simular_fase4_simulink.m: 1 mueve el robot, 0 lo deja en home."""
    with open(ruta, "w") as f:
        f.write("%d\n" % (integrante is not None))


def main():
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    ruta_foto = sys.argv[1]
    carpeta = sys.argv[2] if len(sys.argv) > 2 else FOTOS
    nombre_foto = os.path.splitext(os.path.basename(ruta_foto))[0]
    salida = sys.argv[3] if len(sys.argv) > 3 else os.path.join(carpeta, "activacion_%s.gif" % nombre_foto)

    red, umbral = rc.RedCaras.cargar(os.path.join(carpeta, "modelo_caras.npz"))
    integrante, y, motivo = decidir(cargar(ruta_foto), red, umbral)
    if y is not None:
        print("Salidas de la red:", ", ".join("%s %.2f" % (n, v) for n, v in zip(red.nombres, y)))
    escribir_activacion(integrante)
    print("Senal para Simulink: %d (%s)" % (integrante is not None, ACTIVACION))
    p, tarea = rc.parametros_robot()
    k = None if integrante is None else red.nombres.index(integrante)
    res, tarea_vista = rc.respuesta_robot(k, tarea, p)
    if integrante is None:
        titulo = "No reconocido: el robot no se mueve"
    else:
        titulo = "Reconocido: %s - el robot va de A a B y a C" % integrante
    print("%s (%s)" % (titulo, motivo))
    demo.animar([(titulo, res)], tarea_vista, p, salida, fps=10, dpi=70)
    print("Animacion guardada en", salida)
    return integrante


if __name__ == "__main__":
    main()
