"""Fase 4: la camara encuentra la pieza y el brazo la agarra.

Correr desde la raiz del repositorio (usa 2 procesos; tarda unos minutos):
    python trabajo-final/python/fase4_vision.py
Necesita modelos/ik_red.npz y modelos/residuo.npz. Escribe resultados/vision.json,
figuras/f4_vision_*.png y demo/vision_pick.mp4 y .gif.

1. Deteccion: N_DET posiciones al azar de la pieza (region del lado de A, sin chocar con el
   obstaculo); error de la posicion detectada contra la verdadera, en mm. Se compara con
   calibrar en el plano de la mesa (z = 0) sin corregir la altura de la pieza.
2. Agarre: para N_CTRL de esas posiciones, la tarea completa con el punto detectado
   (inversa hibrida red + DLS) y el par calculado PID con la red deseada sobre la planta real
   con encoder de 12 bits. Error de la punta contra la pieza VERDADERA al agarre; exito < 5 mm.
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
import ik_red
from mlp import MLP
import robustez as rb
import vision as vs

AQUI = os.path.dirname(os.path.abspath(__file__))
CARPETA_DEMO = os.path.join(os.path.dirname(AQUI), "demo")
SEMILLA = 0
N_DET = 100
N_CTRL = 50
REGION_X = (0.25, 0.40)  # m, lado de A (A = 0.32, 0.18); y mas de 0.10 libre del obstaculo
REGION_Y = (0.10, 0.26)
TOL_MM = rb.TOL_SUELTA_MM  # 5 mm, el criterio del proyecto


def _ruta(sub, nombre):
    os.makedirs(os.path.join(AQUI, sub), exist_ok=True)
    return os.path.join(AQUI, sub, nombre)


def _figura(fig, nombre):
    fig.tight_layout()
    fig.savefig(_ruta("figuras", nombre), dpi=150, facecolor="white")
    plt.close(fig)


def agarre(args):
    """Trabajo de un proceso: la tarea completa con el punto detectado de la pieza i."""
    i, a_det, verdadera = args
    p = dn.parametros()
    modelo_ik = MLP.cargar(os.path.join(AQUI, "modelos", "ik_red.npz"))
    tarea = ct.tarea_pick_and_place(p, A=np.asarray(a_det),
                                    ik=lambda v, pp: ik_red.inversa_hibrida(v, modelo_ik, pp)[0])
    g = ct.ganancias(p, tarea)
    ley = rb.con_sensor(rb._ley("ct_pid_mlp", tarea, p, g, rb._red()), 1e-3,
                        np.random.default_rng([SEMILLA, i]))
    res = ct.simular_lazo(ley, tarea, p, p_planta=idn.planta_en_tarea(idn.planta_real(p), tarea))
    dt = res["t"][1] - res["t"][0]
    punta = lambda t: dn.punta(res["q"][int(round(t / dt))], p)
    pa, ps = punta(tarea["t_agarre"]), punta(tarea["t_suelta"])
    m = ct.metricas(res, tarea, p)
    return {"i": i, "error_agarre_mm": float(1e3 * np.linalg.norm(pa - verdadera)),
            "error_al_detectado_mm": float(1e3 * np.linalg.norm(pa - np.asarray(a_det))),
            "error_suelta_mm": float(1e3 * np.linalg.norm(ps - tarea["xyz"]["B"])),
            "obstaculo": rb.dentro_obstaculo(res["q"][::10], tarea, p),
            "frac_saturacion": m["frac_saturacion"],
            "dentro_limites": bool(np.all(tarea["puntos"] >= p["limites"][:, 0])
                                   and np.all(tarea["puntos"] <= p["limites"][:, 1]))}


def _resumen(v):
    v = np.asarray(v, dtype=float)
    return {"media": float(v.mean()), "mediana": float(np.median(v)),
            "p95": float(np.percentile(v, 95)), "max": float(v.max())}


def deteccion():
    """Calibra y detecta N_DET piezas al azar. Devuelve (filas, calibracion de referencia)."""
    rng = np.random.default_rng(SEMILLA)
    h = vs.calibrar(vs.renderizar(vs.CAMARA, None, rng))
    h_mesa = vs.calibrar(vs.renderizar(vs.CAMARA, None, rng, z_marcadores=0.0))
    filas = []
    for i in range(N_DET):
        xy = np.array([rng.uniform(*REGION_X), rng.uniform(*REGION_Y)])
        img = vs.renderizar(vs.CAMARA, xy, rng, yaw=rng.uniform(0.0, np.pi / 2))
        uv = vs.detectar(img)
        est = vs.pixel_a_metros(h, uv[None, :])[0]
        est_mesa = vs.pixel_a_metros(h_mesa, uv[None, :])[0]
        filas.append({"i": i, "xy": xy, "det": est, "uv": uv,
                      "error_mm": 1e3 * np.linalg.norm(est - xy),
                      "error_mesa_mm": 1e3 * np.linalg.norm(est_mesa - xy)})
    return filas, h


def figura_camara(h):
    rng = np.random.default_rng(SEMILLA + 7)
    xy = np.array([0.32, 0.18])
    img = vs.renderizar(vs.CAMARA, xy, rng, yaw=0.5)
    uv = vs.detectar(img)
    est = vs.pixel_a_metros(h, uv[None, :])[0]
    fig, ax = plt.subplots(figsize=(7.2, 5.4))
    ax.imshow(img[..., ::-1])
    ax.plot(*uv, "+", color="lime", ms=18, mew=2, label="centroide detectado")
    ax.add_patch(plt.Circle(uv, 28, fill=False, color="lime", lw=1.5))
    mk = vs.proyectar(np.column_stack([vs.MARCADORES, np.full(len(vs.MARCADORES), vs.Z_TAPA)]),
                      vs.CAMARA)
    ax.plot(mk[:, 0], mk[:, 1], "o", mfc="none", mec="k", ms=16, label="marcadores de calibracion")
    ax.set_title("Imagen de la camara: pieza en (%.1f, %.1f) mm, real (%.1f, %.1f) mm"
                 % (est[0] * 1e3, est[1] * 1e3, xy[0] * 1e3, xy[1] * 1e3), fontsize=10)
    ax.axis("off")
    ax.legend(loc="lower right", fontsize=8)
    _figura(fig, "f4_vision_camara.png")


def figura_error(filas):
    e = np.array([f["error_mm"] for f in filas])
    em = np.array([f["error_mesa_mm"] for f in filas])
    xy = np.array([f["xy"] for f in filas]) * 1e3
    fig, ax = plt.subplots(1, 2, figsize=(9.5, 3.8))
    ax[0].hist(e, bins=15, color="tab:blue", edgecolor="white")
    ax[0].axvline(np.percentile(e, 95), color="k", ls="--", lw=1, label="p95 = %.2f mm" % np.percentile(e, 95))
    ax[0].set(xlabel="error de deteccion (mm)", ylabel="piezas", title="Calibrada en el plano de la tapa")
    ax[0].legend(fontsize=8)
    sc = ax[1].scatter(xy[:, 1], xy[:, 0], c=em, cmap="viridis", s=22)
    fig.colorbar(sc, ax=ax[1], label="error (mm)")
    ax[1].set(xlabel="y (mm)", ylabel="x (mm)", title="Calibrada en la mesa (z = 0), sin corregir")
    _figura(fig, "f4_vision_error.png")


def figura_agarre(filas, ctrl):
    por_i = {f["i"]: f for f in filas}
    ed = np.array([por_i[c["i"]]["error_mm"] for c in ctrl])
    ea = np.array([c["error_agarre_mm"] for c in ctrl])
    es = np.array([c["error_suelta_mm"] for c in ctrl])
    fig, ax = plt.subplots(1, 2, figsize=(9.5, 3.8))
    ax[0].scatter(ed, ea, s=22, color="tab:blue")
    lim = max(ed.max(), ea.max()) * 1.1
    ax[0].plot([0, lim], [0, lim], "k--", lw=0.8, label="igual")
    ax[0].set(xlabel="error de la camara (mm)", ylabel="error de la punta al agarre (mm)",
              title="El agarre hereda el error de la camara")
    ax[0].legend(fontsize=8)
    ax[1].hist([ea, es], bins=12, label=["agarre (vs pieza real)", "suelta (vs B)"],
               color=["tab:blue", "tab:orange"])
    ax[1].axvline(TOL_MM, color="r", ls="--", lw=1, label="5 mm")
    ax[1].set(xlabel="error de la punta (mm)", ylabel="corridas", title="Tarea completa con la pieza detectada")
    ax[1].legend(fontsize=8)
    _figura(fig, "f4_vision_agarre.png")


def demo_video(filas, h):
    """Video de la pieza mas alejada de A (la que mas exige a la camara y a la inversa)."""
    p = dn.parametros()
    f = filas[int(np.argmax([np.hypot(*(f["xy"] - [0.32, 0.18])) for f in filas]))]
    a_det = np.array([f["det"][0], f["det"][1], vs.Z_TAPA])
    modelo_ik = MLP.cargar(os.path.join(AQUI, "modelos", "ik_red.npz"))
    tarea = ct.tarea_pick_and_place(p, A=a_det,
                                    ik=lambda v, pp: ik_red.inversa_hibrida(v, modelo_ik, pp)[0])
    g = ct.ganancias(p, tarea)
    ley = rb.con_sensor(rb._ley("ct_pid_mlp", tarea, p, g, rb._red()), 1e-3,
                        np.random.default_rng([SEMILLA, f["i"]]))
    res = ct.simular_lazo(ley, tarea, p, p_planta=idn.planta_en_tarea(idn.planta_real(p), tarea))
    os.makedirs(CARPETA_DEMO, exist_ok=True)
    vs.animar_con_camara(res, tarea, p, vs.CAMARA, h, f["xy"], os.path.join(CARPETA_DEMO, "vision_pick.mp4"),
                         fps=20, dpi=70)
    vs.animar_con_camara(res, tarea, p, vs.CAMARA, h, f["xy"], os.path.join(CARPETA_DEMO, "vision_pick.gif"),
                         fps=8, dpi=55)
    return f["i"]


def main():
    t0 = time.time()
    filas, h = deteccion()
    e = [f["error_mm"] for f in filas]
    print("Deteccion (%d piezas): media %.2f mm, p95 %.2f mm, max %.2f mm"
          % (N_DET, np.mean(e), np.percentile(e, 95), np.max(e)))
    figura_camara(h)
    figura_error(filas)
    trabajos = [(f["i"], np.array([f["det"][0], f["det"][1], vs.Z_TAPA]),
                 np.array([f["xy"][0], f["xy"][1], vs.Z_TAPA])) for f in filas[:N_CTRL]]
    with ProcessPoolExecutor(max_workers=2) as ex:
        ctrl = list(ex.map(agarre, trabajos))
    ea = [c["error_agarre_mm"] for c in ctrl]
    print("Agarre (%d tareas): mediana %.2f mm, p95 %.2f mm, max %.2f mm, exito %.0f %%"
          % (len(ctrl), np.median(ea), np.percentile(ea, 95), np.max(ea),
             100 * np.mean(np.array(ea) < TOL_MM)))
    figura_agarre(filas, ctrl)
    i_video = demo_video(filas, h)
    salida = {
        "supuestos": {"camara": {k: (v.tolist() if hasattr(v, "tolist") else v) for k, v in vs.CAMARA.items()},
                      "z_tapa_m": vs.Z_TAPA, "lado_pieza_m": vs.LADO_PIEZA,
                      "ruido_pixel_sigma": vs.SIGMA_RUIDO, "marcadores_xy_m": vs.MARCADORES.tolist(),
                      "region_x_m": REGION_X, "region_y_m": REGION_Y, "semilla": SEMILLA,
                      "controlador": "par calculado PID + MLP deseada, planta real, encoder 12 bits",
                      "inversa": "hibrida (red + DLS)", "tolerancia_mm": TOL_MM},
        "deteccion": {"n": N_DET, "error_mm": _resumen(e),
                      "error_calibrando_en_la_mesa_mm": _resumen([f["error_mesa_mm"] for f in filas])},
        "agarre": {"n": len(ctrl), "error_agarre_mm": _resumen(ea),
                   "error_al_detectado_mm": _resumen([c["error_al_detectado_mm"] for c in ctrl]),
                   "error_suelta_mm": _resumen([c["error_suelta_mm"] for c in ctrl]),
                   "exito_pct": float(100 * np.mean(np.array(ea) < TOL_MM)),
                   "con_obstaculo": int(sum(c["obstaculo"] for c in ctrl)),
                   "fuera_de_limites": int(sum(not c["dentro_limites"] for c in ctrl)),
                   "frac_saturacion_max": float(max(c["frac_saturacion"] for c in ctrl))},
        "video_pieza": int(i_video),
        "piezas": [{"i": f["i"], "xy_m": f["xy"].tolist(), "detectada_m": f["det"].tolist(),
                    "error_mm": float(f["error_mm"])} for f in filas],
        "corridas": ctrl,
    }
    with open(_ruta("resultados", "vision.json"), "w", encoding="utf-8") as fh:
        json.dump(salida, fh, indent=1)
    print("Listo en %.0f s." % (time.time() - t0))


if __name__ == "__main__":
    main()
