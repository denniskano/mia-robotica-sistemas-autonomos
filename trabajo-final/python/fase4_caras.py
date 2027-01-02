"""Entrena la red de caras con las fotos del grupo, la valida y calibra el umbral de rechazo.

Correr desde la raiz del repositorio:
    python trabajo-final/python/fase4_caras.py [CARPETA_FOTOS]
CARPETA_FOTOS (por defecto fotos-caras/) tiene una subcarpeta por persona con sus fotos
.jpg. Las que empiezan con "ajeno" (ajeno, ajeno2, ...) son de personas fuera del grupo:
una carpeta por persona. No se sube al repositorio: las fotos son privadas.

Escribe:
- CARPETA_FOTOS/modelo_caras.npz: la red final y su umbral (tambien privado: los pesos
  salen de las caras);
- resultados/caras.json: solo metricas, sin imagenes.

Validacion, siempre con fotos reales que esa red no vio:
1. Integrante: se saca una foto, se entrena con el resto y se prueba con ella.
2. Persona ajena: se entrena sin ninguna foto de esa persona. Se hace con cada ajeno y
   tambien con cada integrante, que al quedar afuera hace de desconocido.
Con esas salidas se calibra el umbral. Las fotos de perfil no las encuentra el detector de
caras de frente y quedan afuera.
"""

import glob
import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor

for _v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")   # un hilo por proceso: las redes se entrenan en paralelo

import numpy as np

import caras
import reconocimiento as rc
from caras_pasos import cargar

AQUI = os.path.dirname(os.path.abspath(__file__))
FOTOS = os.path.join(os.path.dirname(os.path.dirname(AQUI)), "fotos-caras")
NM, BIAS, ETA, ITERACIONES = 40, True, 0.5, 10000
BLOQUE, FACTOR = 20, 0.85
N_AUMENTOS = 20
SEMILLA = 0


def leer_caras(carpeta):
    """({persona: [cara igualada 400x400]}, {persona: [archivo]}, [omitidas])."""
    por_persona, archivos, omitidas = {}, {}, []
    for sub in sorted(d for d in glob.glob(os.path.join(carpeta, "*")) if os.path.isdir(d)):
        persona = os.path.basename(sub)
        for ruta in sorted(glob.glob(os.path.join(sub, "*.jpg")) + glob.glob(os.path.join(sub, "*.jpeg"))):
            try:
                igualada = caras.preprocesar(cargar(ruta), clahe=False)["igualada"]
            except ValueError:
                omitidas.append(os.path.relpath(ruta, carpeta).replace("\\", "/"))
                continue
            por_persona.setdefault(persona, []).append(igualada)
            archivos.setdefault(persona, []).append(os.path.basename(ruta))
    return por_persona, archivos, omitidas


def separar(por_persona):
    """(integrantes, ajenos): dos diccionarios {persona: caras}, segun el nombre de la carpeta."""
    ajenos = {n: g for n, g in por_persona.items() if n.lower().startswith("ajeno")}
    return {n: g for n, g in por_persona.items() if n not in ajenos}, ajenos


def entrenar(integrantes, ajenos):
    """(red, J) entrenada con las caras del grupo y, con objetivo 0, las ajenas."""
    nombres = sorted(integrantes)
    X, Yb, _ = rc.datos(integrantes, nombres, N_AUMENTOS, np.random.default_rng(SEMILLA), BLOQUE, FACTOR,
                        ajenos=[g for n in sorted(ajenos) for g in ajenos[n]])
    red = rc.RedCaras(X.shape[1], len(nombres), nm=NM, bias=BIAS, semilla=SEMILLA,
                      nombres=nombres, bloque=BLOQUE, factor=FACTOR)
    return red, red.entrenar(X, Yb, eta=ETA, iteraciones=ITERACIONES)


def pliegues(integrantes, ajenos):
    """Lista de (persona, es_ajeno, integrantes de entrenamiento, ajenos, caras de prueba)."""
    casos = []
    for n in sorted(integrantes):
        fotos = integrantes[n]
        for i in range(len(fotos) if len(fotos) > 1 else 0):
            casos.append((n, False, dict(integrantes, **{n: fotos[:i] + fotos[i + 1:]}), ajenos, [fotos[i]]))
        casos.append((n, True, {m: g for m, g in integrantes.items() if m != n}, ajenos, fotos))
    for n in sorted(ajenos):
        casos.append((n, True, integrantes, {m: g for m, g in ajenos.items() if m != n}, ajenos[n]))
    return casos


def probar(caso):
    """[(elegido, salida mayor)] de las caras de prueba de un pliegue."""
    _, _, integrantes, ajenos, prueba = caso
    red, _ = entrenar(integrantes, ajenos)
    y = red.salida(np.array([rc.vector(g, BLOQUE, FACTOR) for g in prueba]))
    return [(red.nombres[int(k)], float(v)) for k, v in zip(y.argmax(axis=1), y.max(axis=1))]


def main():
    carpeta = sys.argv[1] if len(sys.argv) > 1 else FOTOS
    por_persona, _, omitidas = leer_caras(carpeta)
    integrantes, ajenos = separar(por_persona)
    nombres = sorted(integrantes)
    print("Integrantes:", ", ".join("%s (%d)" % (n, len(integrantes[n])) for n in nombres))
    print("Personas ajenas:", ", ".join("%s (%d)" % (n, len(ajenos[n])) for n in sorted(ajenos)) or "ninguna")
    print("Sin cara de frente (quedan afuera):", ", ".join(omitidas) or "ninguna")
    if len(nombres) < 3 or max(len(g) for g in integrantes.values()) < 2:
        raise SystemExit("hacen falta al menos tres integrantes, y uno de ellos con dos fotos de frente")

    casos = pliegues(integrantes, ajenos)
    procesos = max(1, min(len(casos) + 1, (os.cpu_count() or 2) - 4))
    with ProcessPoolExecutor(procesos) as ex:
        final = ex.submit(entrenar, integrantes, ajenos)
        resultados = list(ex.map(probar, casos))
        red, J = final.result()

    conocidos, del_grupo, de_afuera, por_integrante = [], [], [], {}
    for (n, es_ajeno, *_), salidas in zip(casos, resultados):
        for elegido, v in salidas:
            if not es_ajeno:
                conocidos.append(v if elegido == n else -np.inf)
                por_integrante.setdefault(n, []).append(conocidos[-1])
            else:
                (de_afuera if n in ajenos else del_grupo).append(v)
    conocidos, del_grupo, de_afuera = map(np.array, (conocidos, del_grupo, de_afuera))
    umbral, tasas = rc.calibrar_umbral(conocidos, np.concatenate([del_grupo, de_afuera]))

    bien = int(np.sum(np.isfinite(conocidos)))
    print("\n1. Foto que la red no vio: elige bien %d de %d; ademas pasa el umbral %.2f:" % (bien, len(conocidos), umbral))
    for n in nombres:
        v = np.array(por_integrante.get(n, []))
        print("   %-12s %d de %d" % (n, np.sum(v >= umbral), len(v)) if len(v) else "   %-12s sin segunda foto" % n)
    print("2. Persona que la red no vio: rechazadas")
    print("   integrante que quedo afuera: %d de %d" % (np.sum(del_grupo < umbral), len(del_grupo)))
    print("   ajeno:                       %d de %d" % (np.sum(de_afuera < umbral), len(de_afuera)))

    ruta_modelo = os.path.join(carpeta, "modelo_caras.npz")
    red.guardar(ruta_modelo, umbral)
    print("\nModelo guardado en", ruta_modelo)
    salida = {"integrantes": nombres, "fotos_de_frente": {n: len(integrantes[n]) for n in nombres},
              "personas_ajenas": len(ajenos), "fotos_ajenas": len(de_afuera), "omitidas": len(omitidas),
              "red": {"entradas": int((400 // BLOQUE) ** 2), "ocultas": NM, "bias": BIAS, "eta": ETA,
                      "iteraciones": ITERACIONES, "J_inicial": float(J[0]), "J_final": float(J[-1])},
              "bloque": BLOQUE, "factor": FACTOR, "aumentos_por_foto": N_AUMENTOS, "umbral": umbral,
              "foto_no_vista": {"total": len(conocidos), "elige_bien": bien,
                                "aceptadas": int(np.sum(conocidos >= umbral))},
              "persona_no_vista": {"integrantes_total": len(del_grupo),
                                   "integrantes_rechazados": int(np.sum(del_grupo < umbral)),
                                   "ajenos_total": len(de_afuera),
                                   "ajenos_rechazados": int(np.sum(de_afuera < umbral))}}
    os.makedirs(os.path.join(AQUI, "resultados"), exist_ok=True)
    with open(os.path.join(AQUI, "resultados", "caras.json"), "w") as f:
        json.dump(salida, f, indent=2)
        f.write("\n")


if __name__ == "__main__":
    main()
