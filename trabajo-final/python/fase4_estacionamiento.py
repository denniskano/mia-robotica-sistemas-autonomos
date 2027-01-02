"""Fase 4: estacionamiento del robot movil con tablas de inferencia difusa.

Correr desde la raiz del repositorio (usa varios procesos; tarda unos cuatro minutos):
    python trabajo-final/python/fase4_estacionamiento.py
Escribe resultados/estacionamiento.json, figuras/f4_*.png y ../demo/estacionamiento.mp4 y .gif
(el mp4 necesita ffmpeg).

1. Ejemplo de inferencia: que reglas se activan en un estado y que angulo sale.
2. Monte Carlo: 300 posiciones iniciales al azar, tabla difusa contra control lineal saturado,
   al primer intento, con correcciones, y con ruido de medicion mas un servo descalibrado.
3. Mapa: exito al primer intento segun el punto de partida.
4. Tolerancia: que pasa si a la tabla le faltan reglas.
5. Limites: posiciones iniciales mas lejanas y el doble de error de medicion y de volante.
"""

import json
import os
import time
from concurrent.futures import ProcessPoolExecutor

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import animation
from matplotlib.colors import LinearSegmentedColormap
import numpy as np

import estacionamiento as es
import tabla_clase as tc
from difusa import SistemaMamdani, pertenencias

AQUI = os.path.dirname(os.path.abspath(__file__))
DEMO = os.path.join(os.path.dirname(AQUI), "demo")
N_MC, N_QUITAR = 300, 100
SEMILLA = 1                    # los picos y las ganancias se ajustaron con la semilla 6
SIGMA_X, SIGMA_FI, SESGO = 0.01, np.deg2rad(1.0), np.deg2rad(2.0)
QUITAR = (0, 5, 10, 15, 20)    # reglas que se borran al azar de las 49
MAPA_X, MAPA_Y = np.linspace(-1.5, 1.5, 13), np.linspace(1.0, 2.5, 7)
MAPA_FI = np.deg2rad(np.arange(-180, 180, 30))
EJEMPLO = (0.20, np.deg2rad(-20.0))
DIRECCIONES = {"difusa": es.direccion_difusa, "lineal": es.direccion_lineal}
NOMBRES = {"difusa": "Tabla difusa", "lineal": "Lineal saturado"}
CONDICIONES = {"primer_intento": "Al primer\nintento", "correcciones": "Con\ncorrecciones",
               "ruido": "Correcciones,\nruido y sesgo"}

AZUL, NARANJA, TINTA, GRIS, REJILLA = "#257de0", "#f47230", "#191919", "#666666", "#e7e7e7"
COLOR = {"difusa": AZUL, "lineal": NARANJA}
DIVERGENTE = LinearSegmentedColormap.from_list("d", [AZUL, "#efefef", NARANJA])
AZULES = LinearSegmentedColormap.from_list("a", ["#ffffff", "#84b9f3", "#257de0", "#0e3d7e"])


def _ruta(sub, nombre):
    os.makedirs(os.path.join(AQUI, sub), exist_ok=True)
    return os.path.join(AQUI, sub, nombre)


def _figura(fig, nombre):
    fig.savefig(_ruta("figuras", nombre), dpi=150, facecolor="white", bbox_inches="tight")
    plt.close(fig)


def inicio(i):
    r = np.random.default_rng([SEMILLA, i])
    return [r.uniform(-1.5, 1.5), r.uniform(1.0, 2.5), r.uniform(-np.pi, np.pi)]


def limite(args):
    """Fuera de lo evaluado: "lejos" (|x| <= 3, y <= 4 m) o "error_doble"."""
    i, control, caso = args
    if caso == "lejos":
        r = np.random.default_rng([SEMILLA + 3, i])
        s = [r.uniform(-3.0, 3.0), r.uniform(1.0, 4.0), r.uniform(-np.pi, np.pi)]
        return _fila(es.estacionar(s, DIRECCIONES[control]))
    return _fila(es.estacionar(inicio(i), DIRECCIONES[control], ruido=np.random.default_rng([SEMILLA + 1, i]),
                               sigma_x=2 * SIGMA_X, sigma_fi=2 * SIGMA_FI, sesgo_delta=2 * SESGO))


def _fila(r):
    return {"exito": r["exito"], "choque": r["choque"], "correcciones": r["correcciones"],
            "error_x_mm": 1000 * r["error_x"], "error_fi_deg": float(np.rad2deg(r["error_fi"])),
            "tiempo_s": float(r["t"][-1]), "largo_m": r["largo"]}


def corrida(args):
    i, control, condicion = args
    extra = {"max_correcciones": 0} if condicion == "primer_intento" else {}
    if condicion == "ruido":
        extra = {"ruido": np.random.default_rng([SEMILLA + 1, i]), "sigma_x": SIGMA_X,
                 "sigma_fi": SIGMA_FI, "sesgo_delta": SESGO}
    return _fila(es.estacionar(inicio(i), DIRECCIONES[control], **extra))


def celda_mapa(args):
    x, y, control = args
    return np.mean([es.estacionar([x, y, fi], DIRECCIONES[control], max_correcciones=0)["exito"]
                    for fi in MAPA_FI])


def sin_reglas(args):
    """Borra n reglas al azar de la tabla de direccion y estaciona desde el inicio i."""
    i, n = args
    tabla = es.TABLA_DIRECCION.flatten()
    tabla[np.random.default_rng([SEMILLA + 2, i]).permutation(tabla.size)[:n]] = -1
    s = SistemaMamdani([es.PICOS_FI, es.PICOS_X], tabla.reshape(7, 7), es.PICOS_DELTA)
    return _fila(es.estacionar(inicio(i), lambda x, fi: es.direccion_difusa(x, fi, s)))


def resumen(filas):
    ok = [f for f in filas if f["exito"]]

    def v(k, q):
        return float(np.percentile([f[k] for f in ok], q)) if ok else None
    return {"exito_pct": 100 * float(np.mean([f["exito"] for f in filas])),
            "choques": int(sum(f["choque"] for f in filas)),
            "correcciones_media": float(np.mean([f["correcciones"] for f in filas])),
            "correcciones_max": int(max(f["correcciones"] for f in filas)),
            "error_x_mediana_mm": v("error_x_mm", 50), "error_x_p95_mm": v("error_x_mm", 95),
            "error_fi_p95_deg": v("error_fi_deg", 95), "tiempo_mediana_s": v("tiempo_s", 50),
            "tiempo_p95_s": v("tiempo_s", 95), "largo_mediana_m": v("largo_m", 50)}


def ejemplo():
    """Reglas activas en el estado EJEMPLO, para mostrar la inferencia paso a paso."""
    x, fi = EJEMPLO
    w = es.DIRECCION.activaciones(fi, -x)
    reglas = [{"fi": tc.NOMBRES_PHI[i], "x": tc.NOMBRES_X[j], "fuerza": float(w[i, j]),
               "indice": int(es.TABLA_DIRECCION[i, j]),
               "delta": tc.NOMBRES_DELTA[es.TABLA_DIRECCION[i, j]]} for i, j in np.argwhere(w > 0)]
    return {"x_m": x, "fi_deg": float(np.rad2deg(fi)), "reglas": reglas,
            "delta_deg": float(np.rad2deg(es.direccion_difusa(x, fi)))}


# ---- figuras ----

def _limpiar(ax):
    ax.spines[["top", "right"]].set_visible(False)
    ax.tick_params(colors=GRIS, labelsize=8)
    ax.grid(True, color=REJILLA, lw=0.7)
    ax.set_axisbelow(True)


def _cochera(ax):
    a, f = es.ANCHO_COCHERA / 2, es.FONDO
    ax.plot([-3, -a, -a, a, a, 3], [f, f, 0, 0, f, f], color=TINTA, lw=2)
    ax.fill_between([-3, -a], 0, f, color=REJILLA)
    ax.fill_between([a, 3], 0, f, color=REJILLA)


def _robot(ax, e, **kw):
    p = es.esquinas(e)
    return ax.fill(p[:, 0], p[:, 1], **kw)[0]


def figura_conjuntos():
    fig, axs = plt.subplots(2, 2, figsize=(11, 5), constrained_layout=True)
    datos = (("Corrimiento -x (m)", es.PICOS_X, tc.NOMBRES_X, 1.0),
             ("Angulo fi (grados)", np.rad2deg(es.PICOS_FI), tc.NOMBRES_PHI, 150),
             ("Salida: direccion delta (grados)", np.rad2deg(es.PICOS_DELTA), tc.NOMBRES_DELTA, 60),
             ("Distancia al fondo (m)", es.PICOS_DIST, es.CONJ_DIST, 1.2))
    for ax, (titulo, picos, nombres, lim) in zip(axs.flat, datos):
        u = np.linspace(min(picos[0], -lim) if picos[0] < 0 else 0, lim, 2001)
        for k, (mu, n) in enumerate(zip(pertenencias(u, picos), nombres)):
            if n:
                ax.plot(u, mu, color=AZUL, lw=1.8)
                ax.text(picos[k], 1.03 + 0.10 * (k % 2 if len(nombres) == 7 else 0), n,
                        ha="center", va="bottom", fontsize=8, color=TINTA)
        ax.set(ylim=(0, 1.28), yticks=(0, 0.5, 1), xlim=(u[0], u[-1]))
        ax.set_title(titulo, fontsize=10, color=TINTA)
        _limpiar(ax)
    for ax in axs[:, 0]:
        ax.set_ylabel("Pertenencia", color=GRIS)
    _figura(fig, "f4_difusa_conjuntos.png")


def _dibujar_tabla(ax, fuente=13):
    ax.imshow(es.TABLA_DIRECCION, cmap=DIVERGENTE, vmin=-0.9, vmax=6.9)
    for i in range(7):
        for j in range(7):
            ax.text(j, i, es.TABLA_DIRECCION[i, j], ha="center", va="center",
                    fontsize=fuente, color=TINTA)
    ax.set_xticks(range(7), ["%s\n%.2f" % (c, v) for c, v in zip(tc.NOMBRES_X, es.PICOS_X)])
    ax.set_yticks(range(7), ["%s  %g" % (c, v) for c, v in
                             zip(tc.NOMBRES_PHI, np.rad2deg(es.PICOS_FI))])
    ax.set_xticks(np.arange(-0.5, 7), minor=True)
    ax.set_yticks(np.arange(-0.5, 7), minor=True)
    ax.grid(which="minor", color="white", lw=2)
    ax.tick_params(which="both", length=0, colors=GRIS, labelsize=8)
    ax.spines[:].set_visible(False)
    ax.set_xlabel("-x (m)", color=GRIS)
    ax.set_ylabel("fi (grados)", color=GRIS)


def figura_tabla():
    fig, axs = plt.subplots(1, 2, figsize=(11, 4.8), constrained_layout=True)
    _dibujar_tabla(axs[0])
    axs[0].set_title("Tabla de clase: 0 = NB, 3 = recto, 6 = PB", fontsize=11, color=TINTA)
    x, fi = np.linspace(-1.5, 1.5, 121), np.deg2rad(np.linspace(-180, 180, 121))
    z = np.rad2deg([[es.direccion_difusa(a, b) for a in x] for b in fi])
    m = axs[1].pcolormesh(x, np.rad2deg(fi), z, cmap=DIVERGENTE, vmin=-30, vmax=30, shading="gouraud")
    axs[1].contour(x, np.rad2deg(fi), z, levels=[0], colors=TINTA, linewidths=1.5)
    axs[1].invert_yaxis()
    axs[1].set(xlabel="x (m)", ylabel="fi (grados)", yticks=range(-180, 181, 60))
    axs[1].set_title("Superficie de control (linea: volante recto)", fontsize=11, color=TINTA)
    axs[1].tick_params(colors=GRIS, labelsize=8)
    fig.colorbar(m, ax=axs[1], label="delta (grados)", ticks=(-30, -15, 0, 15, 30))
    _figura(fig, "f4_difusa_tabla.png")


def figura_trayectorias():
    casos = [([1.0, 2.0, 0.0], "x = 1.0, fi = 0"), ([-1.2, 2.2, np.deg2rad(-120)], "x = -1.2, fi = -120"),
             ([0.6, 1.0, 0.0], "x = 0.6, muy cerca"), ([-0.3, 1.6, np.pi], "de frente a la cochera")]
    fig, axs = plt.subplots(1, 4, figsize=(13, 4.4), sharey=True, constrained_layout=True)
    salida = []
    for ax, (s, nombre) in zip(axs, casos):
        r = es.estacionar(s)
        e = r["estado"]
        _cochera(ax)
        for sentido, estilo, texto in ((True, AZUL, "reversa"), (False, NARANJA, "adelante")):
            y = np.where(r["reversa"] == sentido, e[1:, 1], np.nan)
            ax.plot(e[1:, 0], y, color=estilo, lw=2, label=texto)
        for k in np.linspace(0, len(e) - 1, 7).astype(int):
            fin = k == len(e) - 1
            _robot(ax, e[k], facecolor=AZUL if fin else "none", edgecolor=TINTA if fin else GRIS,
                   alpha=0.9 if fin else 0.6, lw=1)
        ax.set(xlim=(-2.2, 1.6), ylim=(-0.05, 2.8), aspect="equal", xlabel="x (m)")
        ax.set_title("%s\n%d %s, %.0f s, error %.1f mm" % (
            nombre, r["correcciones"], "correccion" if r["correcciones"] == 1 else "correcciones",
            r["t"][-1], 1000 * r["error_x"]), fontsize=9, color=TINTA)
        _limpiar(ax)
        salida.append({"inicio": [s[0], s[1], float(np.rad2deg(s[2]))], **_fila(r)})
    axs[0].set_ylabel("y (m)")
    axs[0].legend(loc="upper left", fontsize=8, frameon=False)
    _figura(fig, "f4_estacionamiento_trayectorias.png")
    return salida


def figura_montecarlo(mc, quitar, mapa):
    fig, axs = plt.subplots(1, 3, figsize=(13, 4), constrained_layout=True,
                            gridspec_kw={"width_ratios": [1.2, 1, 1.3]})
    for k, c in enumerate(DIRECCIONES):
        v = [mc[c][q]["exito_pct"] for q in CONDICIONES]
        pos = np.arange(3) + (k - 0.5) * 0.36
        axs[0].bar(pos, v, 0.33, color=COLOR[c], label=NOMBRES[c])
        for x, y in zip(pos, v):
            axs[0].text(x, y + 1, "%.0f" % y, ha="center", fontsize=9, color=TINTA)
    axs[0].set_xticks(range(3), CONDICIONES.values())
    axs[0].set(ylim=(0, 122), yticks=range(0, 101, 25), ylabel="Estacionamientos logrados (%)")
    axs[0].legend(fontsize=8, frameon=False, loc="upper left", ncols=2)
    axs[0].set_title("%d posiciones iniciales al azar" % N_MC, fontsize=10, color=TINTA)
    v = [quitar[n]["exito_pct"] for n in QUITAR]
    axs[1].plot(QUITAR, v, "o-", color=AZUL, lw=2, ms=7)
    for x, y in zip(QUITAR, v):
        axs[1].text(x, y + 4, "%.0f" % y, ha="center", fontsize=9, color=TINTA)
    axs[1].set(ylim=(0, 112), xticks=QUITAR, xlabel="Reglas borradas al azar (de 49)", ylabel="Logrados (%)")
    axs[1].set_title("Si a la tabla le faltan reglas", fontsize=10, color=TINTA)
    for ax in axs[:2]:
        _limpiar(ax)
    axs[0].grid(False, axis="x")
    m = axs[2].pcolormesh(MAPA_X, MAPA_Y, mapa, cmap=AZULES, vmin=0, vmax=100, edgecolors="white", lw=1)
    axs[2].set(xlabel="x inicial (m)", ylabel="y inicial (m)", yticks=MAPA_Y)
    axs[2].tick_params(colors=GRIS, labelsize=8)
    axs[2].set_title("Tabla difusa: exito al primer intento", fontsize=10, color=TINTA)
    fig.colorbar(m, ax=axs[2], label="% de 12 orientaciones")
    _figura(fig, "f4_estacionamiento_montecarlo.png")


def animar(s, ruta, rapidez=4, fps=20, dpi=90):
    """El robot a la izquierda y, a la derecha, las reglas de la tabla que estan activas."""
    r = es.estacionar(s)
    e, n = r["estado"], len(r["delta"])
    fig, (ax, at) = plt.subplots(1, 2, figsize=(10, 5), constrained_layout=True)
    _cochera(ax)
    ax.set(xlim=(-1.4, 1.4), ylim=(-0.05, 2.6), aspect="equal", xlabel="x (m)", ylabel="y (m)")
    _limpiar(ax)
    linea, = ax.plot([], [], color=AZUL, lw=2)
    cuerpo = _robot(ax, e[0], facecolor=AZUL, edgecolor=TINTA, alpha=0.8)
    _dibujar_tabla(at)
    marcas = [[at.add_patch(plt.Rectangle((j - 0.46, i - 0.46), 0.92, 0.92, fill=False,
                                          edgecolor=TINTA, lw=0)) for j in range(7)] for i in range(7)]
    paso = int(round(rapidez / fps / es.T_CONTROL))
    cuadros = list(range(0, n, paso)) + [n - 1] * fps

    def dibujar(k):
        linea.set_data(e[:k + 1, 0], e[:k + 1, 1])
        cuerpo.set_xy(es.esquinas(e[k + 1]))
        fi = es.envolver(e[k, 2])
        w = es.DIRECCION.activaciones(fi, -e[k, 0] if r["reversa"][k] else 0.0)
        for i in range(7):
            for j in range(7):
                marcas[i][j].set_linewidth(5 * w[i, j])
        ax.set_title("t = %.0f s   %s" % (r["t"][k], "reversa" if r["reversa"][k] else
                                          "adelante: se endereza"), fontsize=11, color=TINTA)
        at.set_title("Reglas activas (borde): volante %+.0f grados" % np.rad2deg(r["delta"][k]),
                     fontsize=11, color=TINTA)

    ani = animation.FuncAnimation(fig, dibujar, frames=cuadros)
    escritor = animation.PillowWriter(fps=fps) if ruta.endswith(".gif") else \
        animation.FFMpegWriter(fps=fps, extra_args=["-pix_fmt", "yuv420p"])
    ani.save(ruta, writer=escritor, dpi=dpi)
    plt.close(fig)


def _demo(ext):
    animar([0.6, 1.0, 0.0], os.path.join(DEMO, "estacionamiento." + ext),
           fps=20 if ext == "mp4" else 10, dpi=90 if ext == "mp4" else 70)


def main():
    t0 = time.time()
    casos = [(i, c, q) for c in DIRECCIONES for q in CONDICIONES for i in range(N_MC)]
    puntos = [(x, y, "difusa") for y in MAPA_Y for x in MAPA_X]
    extremos = [(i, c, q) for c in DIRECCIONES for q in ("lejos", "error_doble") for i in range(N_MC)]
    faltas = [(i, n) for n in QUITAR for i in range(N_QUITAR)]
    with ProcessPoolExecutor(max(1, min(18, (os.cpu_count() or 2) - 2))) as ex:
        f_mc = ex.map(corrida, casos, chunksize=15)
        f_mapa = ex.map(celda_mapa, puntos, chunksize=3)
        f_quitar = ex.map(sin_reglas, faltas, chunksize=10)
        f_lim = ex.map(limite, extremos, chunksize=15)
        lim = dict(zip(extremos, f_lim))
        filas, mapa, sin = dict(zip(casos, f_mc)), list(f_mapa), dict(zip(faltas, f_quitar))
    mapa = 100 * np.reshape(mapa, (len(MAPA_Y), len(MAPA_X)))
    mc = {c: {q: resumen([filas[(i, c, q)] for i in range(N_MC)]) for q in CONDICIONES}
          for c in DIRECCIONES}
    quitar = {n: resumen([sin[(i, n)] for i in range(N_QUITAR)]) for n in QUITAR}
    limites = {c: {q: resumen([lim[(i, c, q)] for i in range(N_MC)]) for q in ("lejos", "error_doble")}
               for c in DIRECCIONES}
    ej = ejemplo()

    print("1. Inferencia en x = %.2f m, fi = %.0f grados" % (ej["x_m"], ej["fi_deg"]))
    for r in ej["reglas"]:
        print("   SI fi es %s Y -x es %s ENTONCES delta es %d %s   (fuerza %.3f)" % (
            r["fi"], r["x"], r["indice"], r["delta"], r["fuerza"]))
    print("   centroide: delta = %.2f grados" % ej["delta_deg"])
    print("\n2. Monte Carlo: %d posiciones iniciales" % N_MC)
    print("%-16s %-15s %7s %8s %13s %15s %14s" % (
        "", "", "Exito %", "Choques", "Correcciones", "x med/p95 mm", "t med/p95 s"))
    for c in DIRECCIONES:
        for q in CONDICIONES:
            r = mc[c][q]
            print("%-16s %-15s %7.1f %8d %6.2f, max %d %7.1f / %5.1f %7.0f / %4.0f" % (
                NOMBRES[c], q, r["exito_pct"], r["choques"], r["correcciones_media"],
                r["correcciones_max"], r["error_x_mediana_mm"], r["error_x_p95_mm"],
                r["tiempo_mediana_s"], r["tiempo_p95_s"]))
    print("\n3. Mapa, exito al primer intento (%%): y >= 2.25 m %.0f, y <= 1.25 m %.0f" % (
        mapa[MAPA_Y >= 2.25].mean(), mapa[MAPA_Y <= 1.25].mean()))
    print("\n4. Reglas borradas -> exito: " + ", ".join(
        "%d -> %.0f %%" % (n, quitar[n]["exito_pct"]) for n in QUITAR))

    print("\n5. Limites (con correcciones)")
    for c in DIRECCIONES:
        for q, r in limites[c].items():
            print("%-16s %-12s exito %.1f %%, choques %d, x p95 %.1f mm" % (
                NOMBRES[c], q, r["exito_pct"], r["choques"], r["error_x_p95_mm"]))

    figura_conjuntos()
    figura_tabla()
    ejemplos = figura_trayectorias()
    figura_montecarlo(mc, quitar, mapa)
    with open(_ruta("resultados", "estacionamiento.json"), "w", newline="\n") as f:
        json.dump({"n": N_MC, "semilla": SEMILLA, "ruido": {
            "sigma_x_m": SIGMA_X, "sigma_fi_deg": 1.0, "sesgo_direccion_deg": 2.0},
            "exito": "error x < 3 cm, |fi| < 5 grados, sin tocar paredes ni vecinos",
            "ganancias_lineal": [es.GANANCIA_X, es.GANANCIA_FI], "inferencia": ej,
            "montecarlo": mc, "reglas_borradas": quitar, "limites": limites, "trayectorias": ejemplos,
            "mapa": {"x": MAPA_X.tolist(), "y": MAPA_Y.tolist(), "exito_pct": mapa.round(1).tolist()}},
            f, indent=2)
    os.makedirs(DEMO, exist_ok=True)
    with ProcessPoolExecutor(2) as ex:
        list(ex.map(_demo, ("mp4", "gif")))
    print("\nTiempo total: %.1f s" % (time.time() - t0))


if __name__ == "__main__":
    main()
