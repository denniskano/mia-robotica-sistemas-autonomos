"""Fase 4: parte discreta del lazo y retenedor de orden cero (ZOH).

Correr desde la raiz del repositorio (usa varios procesos; tarda alrededor de un minuto):
    python trabajo-final/python/fase4_discreto.py
Escribe resultados/discreto.json y figuras/f4_discreto_*.png.

1. Modelo discreto como en la Clase 11 (c2d con ZOH): polos del lazo cerrado en el plano z
   a 1 kHz y periodo limite de estabilidad de cada controlador, con y sin un paso de retardo
   del sensor, en home y en A, sin y con la carga de 0.04 kg.
2. Barrido del periodo de muestreo T sobre la tarea no lineal completa (RK4 sigue a 1 ms y
   el retenedor mantiene el par durante T): contrasta el limite lineal con la simulacion.
"""

import json
import os
import time
from concurrent.futures import ProcessPoolExecutor

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import LogNorm

import control as ct
import dinamica as dn
import discreto as dz

AQUI = os.path.dirname(os.path.abspath(__file__))
T_NOMINAL = 1e-3
T_BARRIDO_MS = (1, 2, 5, 10, 15, 20, 25, 30, 40, 60, 80, 100)
COLORES = {"pd_g": "tab:blue", "ct": "tab:orange", "pid": "tab:green"}


def _ruta(sub, nombre):
    os.makedirs(os.path.join(AQUI, sub), exist_ok=True)
    return os.path.join(AQUI, sub, nombre)


def _figura(fig, nombre):
    fig.tight_layout()
    fig.savefig(_ruta("figuras", nombre), dpi=150, facecolor="white")
    plt.close(fig)


def _ley(controlador, tarea, p, g, T):
    if controlador == "pd_g":
        return lambda t, x: ct.ley_pd_g(t, x, tarea, p, g)
    if controlador == "ct":
        return lambda t, x: ct.ley_par_calculado(t, x, tarea, p, g)
    return ct.ley_par_calculado_pid(tarea, p, g, dt=T)


def caso(args):
    """Tarea completa con carga, controlador muestreado cada T ms."""
    controlador, t_ms = args
    p = dn.parametros()
    tarea = ct.tarea_pick_and_place(p)
    g = ct.ganancias(p, tarea)
    T = t_ms * 1e-3
    res = ct.simular_lazo(_ley(controlador, tarea, p, g, T), tarea, p, periodo=T)
    m = ct.metricas(res, tarea, p)
    return {k: m[k] for k in ("max_punta_mm", "error_suelta_mm", "frac_saturacion")}


def main():
    t0 = time.time()
    p = dn.parametros()
    tarea = ct.tarea_pick_and_place(p)
    g = ct.ganancias(p, tarea)
    p_carga = ct.con_carga(p, tarea["masa_carga"])
    q_home, q_a = tarea["puntos"][0], tarea["puntos"][2]

    # ---- 1. analisis lineal ----
    A, _ = dz.linealizar(q_home, p)
    polos_abiertos = np.linalg.eigvals(A)
    print("1. Modelo lineal en home: polos de la planta sola (1/s):",
          np.array2string(np.sort(polos_abiertos.real), precision=1))
    polos, limites = {}, {}
    for c in dz.CONTROLADORES:
        s = np.linalg.eigvals(dz.lazo_cerrado_continuo(c, q_home, p, p, g))
        z = np.linalg.eigvals(dz.lazo_cerrado_discreto(c, T_NOMINAL, q_home, p, p, g))
        polos[c] = {"s_continuo": sorted([[float(v.real), float(v.imag)] for v in s]),
                    "z_1ms": sorted([[float(v.real), float(v.imag)] for v in z]),
                    "radio_1ms": float(np.max(np.abs(z))),
                    "radio_1ms_retardo": dz.radio_espectral(
                        dz.lazo_cerrado_discreto(c, T_NOMINAL, q_home, p, p, g, retardo=1))}
        limites[c] = {}
        for punto, q0 in (("home", q_home), ("A", q_a)):
            for carga, pp in (("sin carga", p), ("con carga", p_carga)):
                for retardo in (0, 1):
                    clave = "%s, %s, retardo %d" % (punto, carga, retardo)
                    limites[c][clave] = 1e3 * dz.periodo_limite(c, q0, pp, p, g, retardo)

    print("\n   Lazo cerrado a T = 1 ms (home, sin carga): radio espectral max |z|")
    print("%-20s %10s %14s %16s %16s" % ("", "|z| max", "|z| retardo", "T lim (ms)", "T lim ret. (ms)"))
    for c in dz.CONTROLADORES:
        lim = limites[c]
        peor = min(v for k, v in lim.items() if k.endswith("retardo 0"))
        peor_r = min(v for k, v in lim.items() if k.endswith("retardo 1"))
        polos[c]["t_limite_ms"], polos[c]["t_limite_retardo_ms"] = peor, peor_r
        print("%-20s %10.4f %14.4f %16.1f %16.1f" % (dz.NOMBRES[c], polos[c]["radio_1ms"],
                                                     polos[c]["radio_1ms_retardo"], peor, peor_r))
    fases = {str(t): dz.fase_retenedor_deg(g["wn"], t * 1e-3) for t in (1, 5, 10, 20)}
    print("\n   Atraso de fase del retenedor a wn = %.0f rad/s (deg):" % g["wn"],
          ", ".join("T = %s ms: %.2f" % (k, v) for k, v in fases.items()))

    # ---- 2. barrido no lineal ----
    casos = [(c, t) for c in dz.CONTROLADORES for t in T_BARRIDO_MS]
    with ProcessPoolExecutor() as ex:
        barrido = dict(zip(casos, ex.map(caso, casos)))
    print("\n2. Tarea no lineal con carga: error maximo de la punta (mm) / tiempo saturado (%)")
    print("%-20s" % "T (ms)" + "".join("%18s" % dz.NOMBRES[c] for c in dz.CONTROLADORES))
    for t in T_BARRIDO_MS:
        print("%-20d" % t + "".join("%11.1f / %4.0f" % (barrido[(c, t)]["max_punta_mm"],
                                                       100 * barrido[(c, t)]["frac_saturacion"])
                                    for c in dz.CONTROLADORES))

    salida = {"t_nominal_ms": 1e3 * T_NOMINAL, "wn": g["wn"],
              "polos_planta_home": sorted(float(v.real) for v in polos_abiertos),
              "polos": {dz.NOMBRES[c]: polos[c] for c in dz.CONTROLADORES},
              "periodo_limite_ms": {dz.NOMBRES[c]: limites[c] for c in dz.CONTROLADORES},
              "fase_retenedor_deg": fases,
              "barrido": {dz.NOMBRES[c]: {str(t): barrido[(c, t)] for t in T_BARRIDO_MS}
                          for c in dz.CONTROLADORES}}
    with open(_ruta("resultados", "discreto.json"), "w") as f:
        json.dump(salida, f, indent=2)

    # ---- figuras ----
    Ts = np.geomspace(5e-4, 0.12, 120)
    fig, axs = plt.subplots(1, 3, figsize=(13, 4.4))
    circulo = np.exp(1j * np.linspace(0, 2 * np.pi, 400))
    for ax, c in zip(axs, dz.CONTROLADORES):
        ax.plot(circulo.real, circulo.imag, color="0.3", lw=1)
        for T in Ts:
            z = np.linalg.eigvals(dz.lazo_cerrado_discreto(c, T, q_home, p, p, g))
            sc = ax.scatter(z.real, z.imag, c=np.full(len(z), 1e3 * T), cmap="viridis",
                            norm=LogNorm(1e3 * Ts[0], 1e3 * Ts[-1]), s=6)
        z1 = np.linalg.eigvals(dz.lazo_cerrado_discreto(c, T_NOMINAL, q_home, p, p, g))
        ax.plot(z1.real, z1.imag, "kx", ms=8, mew=2, label="T = 1 ms")
        ax.set(xlim=(-1.6, 1.4), ylim=(-1.5, 1.5), aspect="equal", xlabel="Re z", ylabel="Im z",
               title="%s (limite %.0f ms)" % (dz.NOMBRES[c], polos[c]["t_limite_ms"]))
        ax.grid(True, alpha=0.3)
        ax.legend(loc="lower left", fontsize=8)
    fig.colorbar(sc, ax=axs, label="Periodo de muestreo T (ms)", shrink=0.85)
    fig.savefig(_ruta("figuras", "f4_discreto_plano_z.png"), dpi=150, facecolor="white",
                bbox_inches="tight")
    plt.close(fig)

    fig, axs = plt.subplots(1, 2, figsize=(11, 4.2))
    Ts = np.geomspace(5e-4, 0.12, 200)
    for c in dz.CONTROLADORES:
        for retardo, estilo in ((0, "-"), (1, "--")):
            rho = [dz.radio_espectral(dz.lazo_cerrado_discreto(c, T, q_home, p, p, g, retardo))
                   for T in Ts]
            axs[0].semilogx(1e3 * Ts, rho, estilo, color=COLORES[c],
                            label=dz.NOMBRES[c] + (" + retardo" if retardo else ""))
        e = [barrido[(c, t)]["max_punta_mm"] for t in T_BARRIDO_MS]
        axs[1].loglog(T_BARRIDO_MS, e, "o-", color=COLORES[c], label=dz.NOMBRES[c])
        axs[1].axvline(polos[c]["t_limite_ms"], color=COLORES[c], ls=":", lw=1.2)
    axs[0].axhline(1.0, color="tab:red", lw=1)
    axs[0].set(xlabel="Periodo de muestreo T (ms)", ylabel="max |z| del lazo cerrado",
               title="Modelo lineal con ZOH (home)", ylim=(0.6, 1.6))
    axs[0].legend(fontsize=7, loc="upper left")
    axs[1].set(xlabel="Periodo de muestreo T (ms)", ylabel="Error maximo de la punta (mm)",
               title="Tarea no lineal con carga (punteada: limite lineal)")
    axs[1].legend(fontsize=8)
    for ax in axs:
        ax.axvline(1.0, color="0.5", ls=":", lw=1)
        ax.grid(True, which="both", alpha=0.3)
    _figura(fig, "f4_discreto_barrido.png")

    fig, axs = plt.subplots(1, 2, figsize=(11, 4))
    for t_ms, color in ((1, "tab:blue"), (20, "tab:red")):
        T = t_ms * 1e-3
        res = ct.simular_lazo(_ley("ct", tarea, p, g, T), tarea, p, periodo=T)
        ventana = (res["t"] >= 1.40) & (res["t"] <= 1.70)
        axs[0].plot(res["t"][ventana], res["tau"][ventana, 1], drawstyle="steps-post", color=color,
                    label="T = %d ms" % t_ms)
        xyz = np.array([dn.punta(q, p) for q in res["q"]])
        xyz_ref = np.array([dn.punta(q, p) for q in res["q_ref"]])
        axs[1].plot(res["t"], 1e3 * np.linalg.norm(xyz - xyz_ref, axis=1), color=color, lw=1,
                    label="T = %d ms" % t_ms)
    axs[0].set(xlabel="t (s)", ylabel="tau2 (N m)", title="Retenedor de orden cero: par del hombro")
    axs[1].set(xlabel="t (s)", ylabel="Error de la punta (mm)", title="Par calculado, tarea con carga")
    for ax in axs:
        ax.grid(True, alpha=0.3)
        ax.legend(fontsize=8)
    _figura(fig, "f4_discreto_retenedor.png")
    print("\nTiempo total: %.1f s" % (time.time() - t0))


if __name__ == "__main__":
    main()
