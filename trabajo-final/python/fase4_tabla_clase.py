"""Fase 4: disena y evalua la tabla de inferencia de 7 x 7 del ejercicio de clase.

Correr desde la raiz del repositorio:
    python trabajo-final/python/fase4_tabla_clase.py            (evalua; menos de un minuto)
    python trabajo-final/python/fase4_tabla_clase.py --buscar   (repite la busqueda; dos minutos)
Escribe resultados/tabla_clase.json y figuras/f4_tabla_clase.png.
"""

import json
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap
import numpy as np

import tabla_clase as tc

AQUI = os.path.dirname(os.path.abspath(__file__))
N, SEMILLA, SEMILLA_BUSQUEDA = 1000, 1, 6
TABLAS = {"inicial": tc.TABLA_INICIAL, "disenada": tc.TABLA}
EJEMPLOS = ((20, 20, 0, 50), (80, 30, 200, 50), (30, 20, 270, 50), (70, 20, 90, 50))
AZUL, TINTA, GRIS, REJILLA = "#257de0", "#191919", "#666666", "#e7e7e7"
DIVERGENTE = LinearSegmentedColormap.from_list("d", [AZUL, "#efefef", "#f47230"])
PRUEBA = tc.inicios_al_azar(250, SEMILLA_BUSQUEDA)


def costo(tabla):
    """Error final en unidades de la tolerancia: media, mas la cola, mas los que no llegan."""
    _, r = tc.estacionar(PRUEBA, tabla, paso=0.5)
    q = np.hypot(r["error_x"] / tc.TOL_X, r["error_phi"] / tc.TOL_PHI)
    return np.mean(np.minimum(q, 6.0)) + 0.3 * np.percentile(q, 95) + 5.0 * np.mean(~r["llega"])


def vecinas(tabla):
    """Tablas que cambian una celda y su simetrica, y siguen siendo monotonas."""
    for k in range(24):
        i, j = divmod(k, 7)
        for d in (-2, -1, 1, 2):
            t = tabla.copy()
            t[i, j] += d
            t[6 - i, 6 - j] = 6 - t[i, j]
            if t.min() >= 0 and t.max() <= 6 and np.all(np.diff(t, axis=0) >= 0) \
                    and np.all(np.diff(t, axis=1) <= 0):
                yield t


def buscar(reinicios=5):
    """Descenso por celdas desde la tabla de franjas diagonales, con reinicios al azar."""
    r = np.random.default_rng(0)
    i, j = np.indices((7, 7))
    mejor, menor = None, np.inf
    with ProcessPoolExecutor(max(1, min(16, (os.cpu_count() or 2) - 2))) as ex:
        for n in range(reinicios):
            t = np.clip(i - j + 3, 0, 6)
            for _ in range(12 * n):
                v = list(vecinas(t))
                t = v[r.integers(len(v))]
            c = costo(t)
            while True:
                v = list(vecinas(t))
                cs = list(ex.map(costo, v))
                k = int(np.argmin(cs))
                if cs[k] >= c - 1e-6:
                    break
                t, c = v[k], cs[k]
            print("inicio %d: costo %.3f" % (n, c), flush=True)
            if c < menor:
                mejor, menor = t, c
    return mejor, menor


def _parte(args):
    nombre, inicios = args
    r = tc.estacionar(inicios, TABLAS[nombre])[1]
    return np.c_[r["error_x"], r["error_phi"], r["llega"], r["exito"]]


def resumen(f):
    x, phi = np.abs(f[:, 0]), np.abs(f[:, 1])
    return {"llega_pct": 100 * float(f[:, 2].mean()), "exito_pct": 100 * float(f[:, 3].mean()),
            "error_x_mediana": float(np.median(x)), "error_x_p95": float(np.percentile(x, 95)),
            "error_phi_mediana_deg": float(np.median(phi)),
            "error_phi_p95_deg": float(np.percentile(phi, 95))}


def figura(res):
    fig, axs = plt.subplots(1, 3, figsize=(13, 4.4), constrained_layout=True,
                            gridspec_kw={"width_ratios": [1.15, 1, 1]})
    axs[0].imshow(tc.TABLA, cmap=DIVERGENTE, vmin=-0.9, vmax=6.9)
    for i in range(7):
        for j in range(7):
            axs[0].text(j, i, tc.TABLA[i, j], ha="center", va="center", fontsize=13, color=TINTA)
    axs[0].set_xticks(range(7), ["%s\n%g" % z for z in zip(tc.NOMBRES_X, tc.PICOS_X)])
    axs[0].set_yticks(range(7), ["%s  %g" % (n, r[1]) for n, r in zip(tc.NOMBRES_PHI, tc.RANGOS_PHI)])
    axs[0].set(xlabel="x", ylabel="phi (grados)")
    axs[0].set_title("Tabla: 0 = NB ... 3 = ZE ... 6 = PB", fontsize=10, color=TINTA)
    axs[0].tick_params(length=0, colors=GRIS, labelsize=8)
    axs[0].spines[:].set_visible(False)
    for ax, (nombre, tabla) in zip(axs[1:], TABLAS.items()):
        rec, _ = tc.estacionar(EJEMPLOS, tabla)
        ax.plot([0, 100, 100, 0, 0], [0, 0, 100, 100, 0], color=GRIS, lw=1)
        ax.axvline(50, color=GRIS, ls="--", lw=1)
        ax.plot([47, 47, 53, 53], [100, 88, 88, 100], color=TINTA, lw=1.5)
        for k in range(len(EJEMPLOS)):
            ax.plot(rec[:, k, 0], rec[:, k, 1], color=AZUL, lw=1.8)
            ax.plot(*rec[0, k, :2], "o", color=TINTA, ms=5)
        ax.set(xlim=(-5, 105), ylim=(-5, 105), aspect="equal", xlabel="x", ylabel="y")
        ax.set_title("%s: %.1f %% bien estacionados" % (
            {"inicial": "Tabla del codigo inicial", "disenada": "Tabla disenada"}[nombre],
            res[nombre]["exito_pct"]), fontsize=10, color=TINTA)
        ax.spines[["top", "right"]].set_visible(False)
        ax.tick_params(colors=GRIS, labelsize=8)
        ax.grid(True, color=REJILLA, lw=0.7)
    os.makedirs(os.path.join(AQUI, "figuras"), exist_ok=True)
    fig.savefig(os.path.join(AQUI, "figuras", "f4_tabla_clase.png"), dpi=150, facecolor="white")
    plt.close(fig)


def main():
    t0 = time.time()
    if "--buscar" in sys.argv:
        t, c = buscar()
        print(t, "\ncosto %.3f; la de tabla_clase.TABLA tiene %.3f" % (c, costo(tc.TABLA)))
    inicios = tc.inicios_al_azar(N, SEMILLA)
    with ProcessPoolExecutor(max(1, min(16, (os.cpu_count() or 2) - 2))) as ex:
        res = {n: resumen(np.vstack(list(ex.map(_parte, [(n, p) for p in np.array_split(inicios, 40)]))))
               for n in TABLAS}
    print("%-10s %8s %8s %16s %18s" % ("Tabla", "Llega %", "Bien %", "|x| med/p95", "|phi| med/p95"))
    for n, r in res.items():
        print("%-10s %8.1f %8.1f %8.2f / %5.2f %9.2f / %5.2f" % (n, *r.values()))
    _, r = tc.estacionar(EJEMPLOS, tc.TABLA)
    print("\nEjemplos (deben coincidir con simular_fase4_tabla_clase.m)")
    for e, x, phi in zip(EJEMPLOS, r["error_x"], r["error_phi"]):
        print("x0 = %3d, y0 = %3d, phi0 = %4d, meta = %3d: error x %8.4f, phi %8.4f" % (*e, x, phi))
    figura(res)
    with open(os.path.join(AQUI, "resultados", "tabla_clase.json"), "w", newline="\n") as f:
        json.dump({"n": N, "semilla": SEMILLA, "semilla_busqueda": SEMILLA_BUSQUEDA,
                   "exito": "|error x| < 1.5 y |error phi| < 5 grados al pasar y = 100",
                   "tabla": tc.TABLA.tolist(), "resultados": res, "ejemplos": [
                       {"inicio": list(e), "error_x": float(x), "error_phi_deg": float(p)}
                       for e, x, p in zip(EJEMPLOS, r["error_x"], r["error_phi"])]}, f, indent=2)
    print("\nTiempo total: %.1f s" % (time.time() - t0))


if __name__ == "__main__":
    main()
