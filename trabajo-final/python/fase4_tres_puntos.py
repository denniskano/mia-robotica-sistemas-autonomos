"""Fase 4: recorrido de tres puntos A -> B -> C (temario del trabajo final).

Correr desde la raiz del repositorio (usa varios procesos; tarda unos minutos):
    python trabajo-final/python/fase4_tres_puntos.py
Necesita modelos/residuo.npz (fase2_identificacion.py). Escribe resultados/tres_puntos.json,
figuras/f4_tres_puntos_*.png y demo/tres_puntos.mp4 y .gif.

El robot recibe la pieza en A, que es home, la suelta en B, la vuelve a agarrar y la deja en C.
1. Planta nominal con carga, sin ruido: PD + G, par calculado y par calculado PID. Son los
   numeros que debe imprimir simular_fase4_tres_puntos.m.
2. Monte Carlo: los mismos 100 robots y el mismo ruido de la fase 3. Un robot tiene exito si
   suelta a menos de 5 mm en B y tambien en C.
"""

import json
import os
import time
from concurrent.futures import ProcessPoolExecutor

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

import control as ct
import demo
import dinamica as dn
import identificacion as idn
import robustez as rb

AQUI = os.path.dirname(os.path.abspath(__file__))
N_MC = 100
SEMILLA = 0
NOMINALES = ("pd_g", "ct", "ct_pid")
COLORES = {"pd_g": "tab:red", "ct": "tab:blue", "ct_pid": "tab:green", "ct_pid_mlp": "tab:green"}
FILAS = (("RMSE error punta (mm)", lambda m: m["rmse_punta_mm"]),
         ("Max error punta (mm)", lambda m: m["max_punta_mm"]),
         ("Error al soltar en B (mm)", lambda m: m["errores_suelta_mm"][0]),
         ("Error al soltar en C (mm)", lambda m: m["errores_suelta_mm"][1]),
         ("Max |tau1| (N m)", lambda m: m["max_tau"][0]),
         ("Max |tau2| (N m)", lambda m: m["max_tau"][1]),
         ("Max |tau3| (N m)", lambda m: m["max_tau"][2]),
         ("Tiempo saturado (%)", lambda m: 100 * m["frac_saturacion"]),
         ("Energia (J)", lambda m: m["energia_J"]))


def _figura(fig, nombre):
    fig.tight_layout()
    fig.savefig(os.path.join(AQUI, "figuras", nombre), dpi=150, facecolor="white")
    plt.close(fig)


def corrida(i):
    """El robot i del Monte Carlo de la fase 3 (misma planta y mismo ruido) sobre A -> B -> C."""
    p = dn.parametros()
    tarea = ct.tarea_tres_puntos(p)
    g = ct.ganancias(p, tarea)
    planta, masa = rb.planta_perturbada(p, np.random.default_rng([SEMILLA, i]))
    return {c: rb.evaluar_corrida(c, p, tarea, planta, masa, g, rb._red(),
                                  np.random.default_rng([SEMILLA, i, 1])) for c in rb.CONTROLADORES}


def resumen(filas, c):
    b, cc = np.array([f[c]["errores_suelta_mm"] for f in filas]).T
    maximo = np.array([f[c]["max_punta_mm"] for f in filas])
    par = {}
    for nombre, v in (("suelta_b", b), ("suelta_c", cc), ("max_punta", maximo)):
        par[nombre + "_mediana_mm"] = float(np.median(v))
        par[nombre + "_p95_mm"] = float(np.percentile(v, 95))
    par["exito_pct"] = 100 * float(np.mean([f[c]["exito"] for f in filas]))
    par["saturacion_max_pct"] = 100 * float(max(f[c]["frac_saturacion"] for f in filas))
    par["corridas_con_obstaculo"] = int(sum(f[c]["obstaculo"] for f in filas))
    return par


def simular(controlador, p, tarea, planta=None, semilla=None):
    """(resultado, metricas) de un controlador; con semilla usa el sensor de la fase 3."""
    ley = rb._ley(controlador, tarea, p, ct.ganancias(p, tarea), rb._red())
    if semilla is not None:
        ley = rb.con_sensor(ley, 1e-3, np.random.default_rng(semilla))
    res = ct.simular_lazo(ley, tarea, p, p_planta=idn.planta_en_tarea(planta or p, tarea))
    m = ct.metricas(res, tarea, p)
    m["errores_suelta_mm"] = ct.errores_suelta(res, tarea, p)
    return res, m


def distancias_agarre(res, tarea, p):
    """Distancia (mm) de la punta al punto donde cierra la pinza (A y luego cada destino).

    La simulacion supone un cierre ideal; esta distancia dice si el supuesto es razonable."""
    lugares = ["A"] + tarea["destinos"][:-1]
    return [float(1e3 * np.linalg.norm(dn.punta(res["q"][int(np.argmin(np.abs(res["t"] - agarre)))], p)
                                       - tarea["xyz"][lugar]))
            for lugar, (agarre, _) in zip(lugares, ct.intervalos_carga(tarea))]


def comprobaciones(p, tarea):
    """Dos supuestos del informe: el cierre ideal y la causa del error mayor en C."""
    real = idn.planta_real(p)
    agarre = {c: distancias_agarre(simular(c, p, tarea, planta=real, semilla=0)[0], tarea, p)
              for c in ("pd_g", "ct_pid", "ct_pid_mlp")}
    rigidez = {"real": real, "rigidez_exacta": dict(real, k=p["k"])}
    return {"distancia_al_agarrar_mm": agarre,
            "pd_g_sin_ruido_errores_suelta_mm": {
                n: simular("pd_g", p, tarea, planta=pl)[1]["errores_suelta_mm"] for n, pl in rigidez.items()}}


def figura_recorrido(nominal, tarea, p):
    """Vista de planta del recorrido y error de la punta en el tiempo, planta nominal."""
    fig, axs = plt.subplots(1, 2, figsize=(11, 4.4), gridspec_kw={"width_ratios": [1, 1.5]})
    ob = tarea["obstaculo"]
    axs[0].add_patch(plt.Rectangle((ob["x"][0], ob["y"][0]), ob["x"][1] - ob["x"][0],
                                   ob["y"][1] - ob["y"][0], color="0.75", label="obstaculo"))
    ref = np.array([dn.punta(q, p) for q in nominal["ct_pid"][0]["q_ref"][::10]])
    axs[0].plot(ref[:, 0], ref[:, 1], "k--", lw=1, label="referencia")
    for c in NOMINALES:
        res = nominal[c][0]
        xyz = np.array([dn.punta(q, p) for q in res["q"]])
        xyz_ref = np.array([dn.punta(q, p) for q in res["q_ref"]])
        axs[0].plot(xyz[::10, 0], xyz[::10, 1], color=COLORES[c], lw=1.2, label=rb.NOMBRES[c])
        axs[1].semilogy(res["t"], np.maximum(1e3 * np.linalg.norm(xyz - xyz_ref, axis=1), 1e-3),
                        color=COLORES[c], lw=1.2, label=rb.NOMBRES[c])
    for nombre in ("A", "B", "C"):
        a = tarea["xyz"][nombre]
        axs[0].plot(a[0], a[1], "kx", ms=8, mew=2)
        axs[0].annotate("A = home" if nombre == "A" else nombre, (a[0], a[1]), xytext=(-14 if nombre == "C" else 8, 4), textcoords="offset points", weight="bold")
    axs[0].set(xlabel="x (m)", ylabel="y (m)", title="Recorrido visto desde arriba", aspect="equal",
               xlim=(0.05, 0.5), ylim=(-0.4, 0.25))
    axs[0].legend(fontsize=7, loc="upper left"); axs[0].grid(True, alpha=0.3)
    for k, (agarre, suelta) in enumerate(ct.intervalos_carga(tarea)):
        axs[1].axvspan(agarre, suelta, color="0.9", label="lleva la pieza" if k == 0 else None)
    axs[1].axhline(rb.TOL_SUELTA_MM, color="k", ls=":", lw=1, label="tolerancia 5 mm")
    axs[1].set(xlabel="t (s)", ylabel="Error de la punta (mm)", title="Error (planta nominal con carga)",
               xlim=(0, tarea["tf"]), ylim=(1e-2, 2e2))
    axs[1].legend(fontsize=7, loc="upper right", ncol=2); axs[1].grid(True, which="both", alpha=0.3)
    _figura(fig, "f4_tres_puntos_recorrido.png")


def figura_montecarlo(filas, res):
    """Error al soltar en B y en C, y exito, por controlador."""
    fig, axs = plt.subplots(1, 2, figsize=(11, 4.4), gridspec_kw={"width_ratios": [2.2, 1]})
    n = len(rb.CONTROLADORES)
    for k, (destino, color) in enumerate((("B", "tab:blue"), ("C", "tab:orange"))):
        datos = [[f[c]["errores_suelta_mm"][k] for f in filas] for c in rb.CONTROLADORES]
        cajas = axs[0].boxplot(datos, positions=np.arange(n) + (k - 0.5) * 0.34, widths=0.28,
                               whis=(5, 95), showfliers=False, patch_artist=True,
                               medianprops={"color": "k"})
        for caja in cajas["boxes"]:
            caja.set(facecolor=color, alpha=0.6)
        axs[0].plot([], [], "s", color=color, alpha=0.6, label="al soltar en " + destino)
    axs[0].axhline(rb.TOL_SUELTA_MM, color="tab:red", ls="--", label="tolerancia 5 mm")
    axs[0].set_yscale("log")
    axs[0].set_xticks(range(n), [rb.NOMBRES[c].replace(" + ", "\n+ ") for c in rb.CONTROLADORES], fontsize=8)
    axs[0].set(ylabel="Error de la punta al soltar (mm)", title="%d robots (bigotes p5-p95)" % len(filas))
    axs[0].legend(fontsize=8); axs[0].grid(True, axis="y", which="both", alpha=0.3)
    exito = [res[c]["exito_pct"] for c in rb.CONTROLADORES]
    y = np.arange(n)[::-1]
    axs[1].barh(y, exito, color="tab:green")
    axs[1].set_yticks(y, [rb.NOMBRES[c] for c in rb.CONTROLADORES], fontsize=8)
    for yi, v in zip(y, exito):
        axs[1].text(v + 1, yi, "%.0f %%" % v, va="center", fontsize=8)
    axs[1].set(xlim=(0, 115), xlabel="Exito en B y en C (%)", title="Recorridos completos")
    axs[1].grid(True, axis="x", alpha=0.3)
    _figura(fig, "f4_tres_puntos_montecarlo.png")


def main():
    t0 = time.time()
    p = dn.parametros()
    tarea = ct.tarea_tres_puntos(p)
    nominal = {c: simular(c, p, tarea) for c in NOMINALES}
    print("1. Planta nominal con carga, sin ruido")
    print("%-28s" % "Metrica" + "".join(" %18s" % rb.NOMBRES[c] for c in NOMINALES))
    for rotulo, valor in FILAS:
        print("%-28s" % rotulo + "".join(" %18.4f" % valor(nominal[c][1]) for c in NOMINALES))

    with ProcessPoolExecutor(max(1, min(20, (os.cpu_count() or 2) - 2))) as ex:
        filas = list(ex.map(corrida, range(N_MC)))
    mc = {c: resumen(filas, c) for c in rb.CONTROLADORES}
    print("\n2. Monte Carlo: %d robots, encoder de 12 bits" % N_MC)
    print("%-32s %8s %17s %17s %17s %7s" % ("", "Exito %", "B med/p95", "C med/p95", "Max med/p95", "Sat. %"))
    for c in rb.CONTROLADORES:
        r = mc[c]
        print("%-32s %8.0f %8.2f / %6.2f %8.2f / %6.2f %8.1f / %6.1f %7.1f" % (
            rb.NOMBRES[c], r["exito_pct"], r["suelta_b_mediana_mm"], r["suelta_b_p95_mm"],
            r["suelta_c_mediana_mm"], r["suelta_c_p95_mm"], r["max_punta_mediana_mm"],
            r["max_punta_p95_mm"], r["saturacion_max_pct"]))

    figura_recorrido(nominal, tarea, p)
    figura_montecarlo(filas, mc)

    print("\n3. Demo sobre la planta real con el encoder de 12 bits")
    series, real = [], {}
    for c in ("pd_g", "ct_pid_mlp"):
        res, m = simular(c, p, tarea, planta=idn.planta_real(p), semilla=0)
        print("%-32s error al soltar: B %.2f mm, C %.2f mm" % (rb.NOMBRES[c], *m["errores_suelta_mm"]))
        series.append((rb.NOMBRES[c], res))
        real[c] = m
    otras = comprobaciones(p, tarea)
    print("\n4. Distancia de la punta a la pieza al agarrar en A y en B (mm), planta real")
    for c, d in otras["distancia_al_agarrar_mm"].items():
        print("%-32s %.2f / %.2f" % (rb.NOMBRES[c], *d))
    print("5. PD + G sin ruido, error al soltar en B y en C (mm): la rigidez mal conocida")
    for n, d in otras["pd_g_sin_ruido_errores_suelta_mm"].items():
        print("%-32s %.2f / %.2f" % (n, *d))
    os.makedirs(demo.CARPETA, exist_ok=True)
    demo.animar(series, tarea, p, os.path.join(demo.CARPETA, "tres_puntos.mp4"), fps=25)
    demo.animar(series, tarea, p, os.path.join(demo.CARPETA, "tres_puntos.gif"), fps=10, dpi=70)

    salida = {"puntos": {k: list(map(float, tarea["xyz"][k])) for k in ("A", "B", "C")},
              "duracion_s": tarea["tf"], "cargas_s": tarea["cargas"], "n": N_MC, "semilla": SEMILLA,
              "exito": "error al soltar < %.0f mm en B y en C, punta fuera del obstaculo, "
                       "saturacion <= %.0f %%" % (rb.TOL_SUELTA_MM, 100 * rb.MAX_SATURACION),
              "nominal": {c: nominal[c][1] for c in NOMINALES}, "montecarlo": mc, "planta_real": real,
              "comprobaciones": otras}
    with open(os.path.join(AQUI, "resultados", "tres_puntos.json"), "w") as f:
        json.dump(salida, f, indent=2)
    print("\nTiempo total: %.1f s" % (time.time() - t0))


if __name__ == "__main__":
    main()
