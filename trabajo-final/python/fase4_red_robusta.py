"""Fase 4: la IA B reentrenada con robots sorteados (red robusta).

Correr desde la raiz del repositorio (usa varios procesos; tarda decenas de minutos):
    python trabajo-final/python/fase4_red_robusta.py
Necesita modelos/residuo.npz y resultados/robustez.json (fases 2 y 3). Escribe
modelos/residuo_robusto.npz, resultados/red_robusta.json y figuras/f4_red_robusta_*.png.

La red tiene el mismo formato que la IA B (10-64-64-3), pero aprende de N_ROBOTS robots
sorteados con robustez.TOLERANCIAS (semillas (1000, i)), no del robot identificado. Se mide
con el mismo Monte Carlo de la fase 3 (semillas (0, i), robots que no vio) solo con los dos
controladores nuevos; las cifras de los controladores viejos se leen de robustez.json.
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
import dinamica as dn
import identificacion as idn
import robustez as rb
from fase3_robustez import CLAVES, N_MC, SEMILLA, WN, _resumen
from mlp import MLP

AQUI = os.path.dirname(os.path.abspath(__file__))
# La validacion es minima en la epoca 0 (la red memoriza cada robot de entrenamiento);
# entrenar() conserva los pesos de mejor validacion, asi que 40 epocas dan el mismo modelo
# que 300 y dejan ver como sube la curva.
N_ROBOTS, N_TRAY, N_VAL, EPOCAS = 40, 6, 8, 40
SEMILLA_PRUEBA = 5000  # robots de prueba de la red (ni entrenamiento ni Monte Carlo)
VIEJOS = {"ct_mlp": "Par calculado + MLP", "ct_pid_mlp": "Par calculado PID + MLP deseada"}


def _ruta(sub, nombre):
    os.makedirs(os.path.join(AQUI, sub), exist_ok=True)
    return os.path.join(AQUI, sub, nombre)


def _figura(fig, nombre):
    fig.tight_layout()
    fig.savefig(_ruta("figuras", nombre), dpi=150, facecolor="white")
    plt.close(fig)


def caso(args):
    """Una corrida con la red robusta: planta 'real' o 'nominal', con o sin sensor."""
    controlador, planta, ruido = args
    p = dn.parametros()
    tarea = ct.tarea_pick_and_place(p)
    base = idn.planta_real(p) if planta == "real" else p
    rng = np.random.default_rng([SEMILLA, 99])
    m = rb.evaluar_corrida(controlador, p, tarea, base, 0.04, ct.ganancias(p, tarea, wn=WN),
                           rb._red_robusta(), rng, ruido=ruido)
    return args, {k: m[k] for k in CLAVES}


def main():
    t0 = time.time()
    p = dn.parametros()
    with open(_ruta("resultados", "robustez.json")) as f:
        viejo = json.load(f)

    # ---- entrenamiento ----
    modelo, hist = rb.entrenar_residuo_robusto(p, N_ROBOTS, N_TRAY, N_VAL, EPOCAS, SEMILLA)
    modelo.guardar(rb.RUTA_RED_ROBUSTA)
    t_entrenamiento = time.time() - t0
    print("Entrenamiento: %d robots x %d trayectorias, %d epocas, %.0f s" % (
        N_ROBOTS, N_TRAY, EPOCAS, t_entrenamiento))

    # ---- error del residuo en robots nuevos y en el robot identificado (sin ruido) ----
    viejo_red = MLP.cargar(os.path.join(AQUI, "modelos", "residuo.npz"))
    Xn, Yn = rb.generar_dataset_robusto(10, N_TRAY, p, SEMILLA_PRUEBA, ruido=0.0)
    Xr, Yr = idn.generar_dataset(10, p, SEMILLA_PRUEBA, ruido=0.0)
    rmse = {}
    for nombre, red in (("red_ia_b", viejo_red), ("red_robusta", modelo)):
        rmse[nombre] = {
            "robots_nuevos_Nm": np.sqrt(np.mean((red.predecir(Xn) - Yn) ** 2, axis=0)).tolist(),
            "robot_identificado_Nm": np.sqrt(np.mean((red.predecir(Xr) - Yr) ** 2, axis=0)).tolist()}
    rmse["sin_red_robots_nuevos_Nm"] = np.sqrt(np.mean(Yn ** 2, axis=0)).tolist()
    rmse["sin_red_robot_identificado_Nm"] = np.sqrt(np.mean(Yr ** 2, axis=0)).tolist()
    print("\nRMSE del residuo (N m por articulacion)")
    for k, v in rmse.items():
        print("  %-30s %s" % (k, v if isinstance(v, list) else
                              {a: [round(x, 4) for x in b] for a, b in v.items()}))

    # ---- Monte Carlo ----
    trabajos = max(2, min(20, (os.cpu_count() or 2) - 2))
    casos = [(c, pl, r) for c in rb.CONTROLADORES_ROB
             for pl, r in (("real", False), ("real", True), ("nominal", False))]
    with ProcessPoolExecutor(trabajos) as ex:
        filas = list(ex.map(rb.corrida_mc_robusta, [(i, SEMILLA, WN) for i in range(N_MC)]))
        extra = dict(ex.map(caso, casos))
    resumen = {c: _resumen(filas, c) for c in rb.CONTROLADORES_ROB}
    comparacion = {c: viejo["montecarlo"][c] for c in ("ct", "ct_pid") + tuple(VIEJOS)}
    comparacion.update(resumen)

    print("\nMonte Carlo: %d robots (mismas semillas que la fase 3)" % N_MC)
    print("%-42s %7s %16s %16s %10s %7s" % ("", "Exito %", "Suelta med/p95", "Max med/p95", "Var. par", "Sat. %"))
    for c, r in comparacion.items():
        print("%-42s %7.0f %7.2f / %6.2f %7.1f / %6.1f %10.4f %7.1f" % (
            rb.NOMBRES[c], r["exito_pct"], r["suelta_mediana_mm"], r["suelta_p95_mm"],
            r["max_punta_mediana_mm"], r["max_punta_p95_mm"], r["variacion_par_mediana_Nm"],
            r["saturacion_max_pct"]))

    etiquetas = {("real", False): "planta real, sin ruido", ("real", True): "planta real, encoder 12 bits",
                 ("nominal", False): "planta nominal, sin ruido"}
    print("\nCasos fijos (error al soltar / max, mm)")
    viejos_fijos = {("real", False): lambda n: viejo["sensor"][n]["0.0"],
                    ("real", True): lambda n: viejo["sensor"][n]["0.025"],
                    ("nominal", False): lambda n: viejo["red_en_planta_nominal"][n]}
    fijos = {}
    for (pl, r), et in etiquetas.items():
        fijos[et] = {}
        for c in tuple(VIEJOS) + rb.CONTROLADORES_ROB:
            m = viejos_fijos[(pl, r)](rb.NOMBRES[c]) if c in VIEJOS else extra[(c, pl, r)]
            fijos[et][rb.NOMBRES[c]] = m
            print("  %-30s %-42s %8.2f / %6.2f" % (et, rb.NOMBRES[c], m["error_suelta_mm"], m["max_punta_mm"]))

    salida = {"n": N_MC, "semilla": SEMILLA, "wn": WN,
              "entrenamiento": {"robots": N_ROBOTS, "trayectorias_por_robot": N_TRAY,
                                "robots_validacion": N_VAL, "epocas": EPOCAS,
                                "semilla_robots": rb.SEMILLA_ENTRENAMIENTO,
                                "semilla_validacion": rb.SEMILLA_VALIDACION,
                                "muestras": N_ROBOTS * N_TRAY * int(idn.DURACION / idn.DT_MUESTREO),
                                "mejor_perdida_validacion": float(min(hist["perdida_validacion"])),
                                "mejor_epoca": int(np.argmin(hist["perdida_validacion"])),
                                "historia": {k: [float(x) for x in v] for k, v in hist.items()},
                                "segundos": t_entrenamiento},
              "rmse_residuo": rmse,
              "montecarlo": comparacion,
              "casos_fijos": fijos}
    with open(_ruta("resultados", "red_robusta.json"), "w") as f:
        json.dump(salida, f, indent=2)

    # ---- figuras ----
    orden = ["ct", "ct_mlp", "ct_mlp_rob", "ct_pid", "ct_pid_mlp", "ct_pid_mlp_rob"]
    corto = {"ct": "CT", "ct_mlp": "CT+MLP", "ct_mlp_rob": "CT+MLP\nrob.", "ct_pid": "PID",
             "ct_pid_mlp": "PID+MLP\ndes.", "ct_pid_mlp_rob": "PID+MLP\nrob. des."}
    nombres = [corto[c] for c in orden]
    colores = ["0.6", "tab:blue", "tab:green"] * 2
    fig, axs = plt.subplots(1, 3, figsize=(13, 4.5))
    for ax, clave, tit, log in ((axs[0], "exito_pct", "Agarres exitosos (%)", False),
                                (axs[1], "suelta_mediana_mm", "Error al soltar, mediana (mm)", True),
                                (axs[2], "suelta_p95_mm", "Error al soltar, p95 (mm)", True)):
        v = [comparacion[c][clave] for c in orden]
        ax.bar(range(len(orden)), v, color=colores)
        for x, y in zip(range(len(orden)), v):
            ax.text(x, y, "%.0f" % y if clave == "exito_pct" else "%.1f" % y,
                    ha="center", va="bottom", fontsize=8)
        if log:
            ax.set_yscale("log")
            ax.axhline(rb.TOL_SUELTA_MM, color="tab:red", ls="--", lw=1)
        ax.set_xticks(range(len(orden)), nombres, fontsize=8)
        ax.set_title(tit); ax.grid(True, axis="y", alpha=0.3)
    fig.suptitle("Monte Carlo de %d robots: red de la IA B (azul) y red robusta (verde)" % N_MC)
    _figura(fig, "f4_red_robusta_montecarlo.png")

    fig, axs = plt.subplots(1, 2, figsize=(11, 4))
    for k, v in hist.items():
        axs[0].semilogy(v, label=k.replace("perdida_", ""))
    axs[0].axvline(int(np.argmin(hist["perdida_validacion"])), color="0.5", ls=":", label="pesos conservados")
    axs[0].set(xlabel="Epoca", ylabel="Perdida (MSE normalizado)", title="Entrenamiento de la red robusta")
    axs[0].legend(); axs[0].grid(True, which="both", alpha=0.3)
    ancho = 0.2
    grupos = [("sin_red", "Sin red", "0.6"), ("red_ia_b", "Red IA B", "tab:blue"), ("red_robusta", "Red robusta", "tab:green")]
    for g, (k, et, col) in enumerate(grupos):
        vals = []
        for suf in ("robot_identificado_Nm", "robots_nuevos_Nm"):
            r = rmse["sin_red_" + suf.replace("_Nm", "") + "_Nm"] if k == "sin_red" else rmse[k][suf]
            vals.append(float(np.sqrt(np.mean(np.square(r)))))
        axs[1].bar(np.arange(2) + (g - 1) * ancho * 1.5, vals, ancho * 1.4, label=et, color=col)
    axs[1].set_xticks(range(2), ["Robot identificado", "Robots sorteados nuevos"])
    axs[1].set(ylabel="RMSE del residuo (N m)", title="Error de la red en datos sin ruido")
    axs[1].legend(); axs[1].grid(True, axis="y", alpha=0.3)
    _figura(fig, "f4_red_robusta_residuo.png")
    print("\nTiempo total: %.1f s" % (time.time() - t0))


if __name__ == "__main__":
    main()
