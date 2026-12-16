"""Evaluacion de robustez de los controladores (fase 3, S17).

Monte Carlo alrededor de la planta real identificada en la IA B: tolerancias de fabricacion
(masas, inercias, rigidez, amortiguamiento), friccion y carga variables, y un sensor
realista (ruido en la posicion, velocidad por diferencias filtradas y un paso de retardo).
La red de la IA B se usa tal como se entreno, sin reentrenar. Ademas de los controladores de
la fase 2 se evalua el par calculado con accion integral, solo y con la red alimentada por
la referencia (compensacion deseada).
"""

import os

import numpy as np

import control as ct
import dinamica as dn
import identificacion as idn
from mlp import MLP

AQUI = os.path.dirname(os.path.abspath(__file__))
RUTA_RED = os.path.join(AQUI, "modelos", "residuo.npz")

# Tolerancias relativas alrededor de la planta real; friccion (N m) y carga (kg) absolutas.
TOLERANCIAS = {"masa": 0.10, "k": 0.20, "c": 0.20, "coulomb": (0.02, 0.08), "carga": (0.0, 0.08)}
SIGMA_Q = np.deg2rad(0.025)  # rad: cuantizacion de un encoder de 12 bits, 0.088 deg / sqrt(12)
FC_VELOCIDAD = 20.0  # Hz, corte del filtro de la velocidad
TOL_SUELTA_MM = 5.0
MAX_SATURACION = 0.05
CONTROLADORES = ("pd_g", "ct", "ct_mlp", "ct_pid", "ct_pid_mlp")
NOMBRES = {"pd_g": "PD + G", "ct": "Par calculado", "ct_mlp": "Par calculado + MLP",
           "ct_pid": "Par calculado PID", "ct_pid_mlp": "Par calculado PID + MLP deseada"}


def planta_perturbada(p, rng):
    """Planta real con tolerancias S17. Devuelve (parametros, masa de la carga en kg).

    Cada eslabon tiene un factor de masa que escala tambien su tensor de inercia."""
    pp = idn.planta_real(p)
    tol = TOLERANCIAS
    for j in (1, 2, 3):
        f = 1 + rng.uniform(-tol["masa"], tol["masa"])
        pp["m%d" % j] = pp["m%d" % j] * f
        pp["I%d" % j] = pp["I%d" % j] * f
    pp["k"] = pp["k"] * (1 + rng.uniform(-tol["k"], tol["k"], 3))
    pp["c"] = pp["c"] * (1 + rng.uniform(-tol["c"], tol["c"], 3))
    pp["friccion_coulomb"] = rng.uniform(*tol["coulomb"], 3)
    return pp, float(rng.uniform(*tol["carga"]))


def con_sensor(ley, dt, rng, sigma_q=SIGMA_Q, fc=FC_VELOCIDAD, retardo=1):
    """Envuelve ley(t, x) con un sensor: q con ruido gaussiano, qd por diferencias de la q
    medida filtradas con un pasa bajos de primer orden (corte fc) y 'retardo' pasos entre
    la medicion y la aplicacion del par. Tiene estado: una instancia por simulacion."""
    a = np.exp(-2 * np.pi * fc * dt)
    estado = {"q": None, "qd": None, "cola": []}

    def ley_medida(t, x):
        qm = x[:3] + sigma_q * rng.standard_normal(3)
        if estado["q"] is None:
            estado["qd"] = x[3:].copy()  # arranca en reposo conocido
        else:
            estado["qd"] = a * estado["qd"] + (1 - a) * (qm - estado["q"]) / dt
        estado["q"] = qm
        estado["cola"].append(np.asarray(ley(t, np.concatenate([qm, estado["qd"]])), dtype=float))
        if len(estado["cola"]) > retardo + 1:
            estado["cola"].pop(0)
        return estado["cola"][0]

    return ley_medida


def dentro_obstaculo(q_hist, tarea, p):
    """True si la punta entra en algun instante a la caja del obstaculo."""
    ob = tarea["obstaculo"]
    X = np.array([dn.punta(q, p) for q in q_hist])
    return bool(np.any((X[:, 0] >= ob["x"][0]) & (X[:, 0] <= ob["x"][1])
                       & (X[:, 1] >= ob["y"][0]) & (X[:, 1] <= ob["y"][1]) & (X[:, 2] <= ob["z"][1])))


def variacion_par(tau):
    """Media de |tau_n - tau_(n-1)| por paso, la peor articulacion (N m). Mide el ruido del par."""
    return float(np.max(np.mean(np.abs(np.diff(tau, axis=0)), axis=0)))


def _ley(controlador, tarea, p, g, modelo):
    if controlador == "pd_g":
        return lambda t, x: ct.ley_pd_g(t, x, tarea, p, g)
    if controlador == "ct":
        return lambda t, x: ct.ley_par_calculado(t, x, tarea, p, g)
    if controlador in ("ct_mlp", "ct_mlp_rob"):
        comp = idn.compensacion_red(modelo, tarea)
        return lambda t, x: ct.ley_par_calculado(t, x, tarea, p, g, compensacion=comp)
    if controlador == "ct_pid":
        return ct.ley_par_calculado_pid(tarea, p, g)
    if controlador in ("ct_pid_mlp", "ct_pid_mlp_rob"):
        return ct.ley_par_calculado_pid(tarea, p, g, compensacion=idn.compensacion_deseada(modelo, tarea))
    raise ValueError("controlador desconocido: %s" % controlador)


def evaluar_corrida(controlador, p, tarea, planta, masa, g, modelo, rng, ruido=True, dt=1e-3):
    """Una simulacion: metricas S13 mas variacion_par, obstaculo y exito."""
    ley = _ley(controlador, tarea, p, g, modelo)
    if ruido:
        ley = con_sensor(ley, dt, rng)
    res = ct.simular_lazo(ley, tarea, p, dt=dt, p_planta=idn.planta_en_tarea(planta, tarea, masa))
    m = ct.metricas(res, tarea, p)
    m["variacion_par"] = variacion_par(res["tau"])
    m["obstaculo"] = dentro_obstaculo(res["q"][::10], tarea, p)
    m["exito"] = bool(m["error_suelta_mm"] < TOL_SUELTA_MM and not m["obstaculo"]
                      and m["frac_saturacion"] <= MAX_SATURACION)
    return m


_RED = {}


def _red():
    if "m" not in _RED:
        _RED["m"] = MLP.cargar(RUTA_RED)
    return _RED["m"]


def corrida_mc(args):
    """Trabajo de un proceso: la corrida i del Monte Carlo con los tres controladores.

    La planta sale de la semilla (semilla, i); el ruido del sensor de (semilla, i, 1), el
    mismo para los tres controladores, asi la comparacion es pareada."""
    i, semilla, wn = args
    p = dn.parametros()
    tarea = ct.tarea_pick_and_place(p)
    g = ct.ganancias(p, tarea, wn=wn)
    planta, masa = planta_perturbada(p, np.random.default_rng([semilla, i]))
    fila = {"i": i, "masa_carga": masa}
    for c in CONTROLADORES:
        fila[c] = evaluar_corrida(c, p, tarea, planta, masa, g, _red(),
                                  np.random.default_rng([semilla, i, 1]))
    return fila


# ---- Red robusta: IA B reentrenada con robots sorteados ----
RUTA_RED_ROBUSTA = os.path.join(AQUI, "modelos", "residuo_robusto.npz")
SEMILLA_ENTRENAMIENTO = 1000  # robots de entrenamiento: (1000, i); el Monte Carlo usa (0, i)
SEMILLA_VALIDACION = 2000
CONTROLADORES_ROB = ("ct_mlp_rob", "ct_pid_mlp_rob")
NOMBRES.update({"ct_mlp_rob": "Par calculado + MLP robusta",
                "ct_pid_mlp_rob": "Par calculado PID + MLP robusta deseada"})


def generar_dataset_robusto(n_robots, n_tray, p, semilla, ruido=0.01):
    """Dataset de la IA B sobre n_robots robots sorteados con planta_perturbada.

    El robot i sale de la semilla (semilla, i), con su propia carga; cada uno aporta n_tray
    trayectorias multiseno (la mitad con carga). Mismo formato y ruido que
    identificacion.generar_dataset."""
    X, Y = [], []
    for i in range(n_robots):
        rng = np.random.default_rng([semilla, i])
        pp, masa = planta_perturbada(p, rng)
        Xi, Yi = idn.muestras_trayectorias(n_tray, p, pp, masa, rng)
        X.append(Xi)
        Y.append(Yi)
    X, Y = np.concatenate(X), np.concatenate(Y)
    rng = np.random.default_rng([semilla, n_robots])
    return X, Y + ruido * rng.standard_normal(Y.shape)


def entrenar_residuo_robusto(p, n_robots=40, n_tray=6, n_val=8, epocas=300, semilla=0,
                             lote=128, tasa=2e-3):
    """Entrena la red 10-64-64-3 sobre robots sorteados. Devuelve (modelo, historia)."""
    X, Y = generar_dataset_robusto(n_robots, n_tray, p, SEMILLA_ENTRENAMIENTO)
    Xv, Yv = generar_dataset_robusto(n_val, n_tray, p, SEMILLA_VALIDACION)
    modelo = MLP([10, 64, 64, 3], semilla=semilla)
    historia = modelo.entrenar(X, Y, Xv, Yv, epocas=epocas, lote=lote, tasa=tasa, semilla=semilla)
    return modelo, historia


_RED_ROBUSTA = {}


def _red_robusta():
    if "m" not in _RED_ROBUSTA:
        _RED_ROBUSTA["m"] = MLP.cargar(RUTA_RED_ROBUSTA)
    return _RED_ROBUSTA["m"]


def corrida_mc_robusta(args):
    """Como corrida_mc, con la red robusta y sus dos controladores. Mismas semillas de planta
    y de sensor, asi que la comparacion con los controladores viejos sigue pareada."""
    i, semilla, wn = args
    p = dn.parametros()
    tarea = ct.tarea_pick_and_place(p)
    g = ct.ganancias(p, tarea, wn=wn)
    planta, masa = planta_perturbada(p, np.random.default_rng([semilla, i]))
    fila = {"i": i, "masa_carga": masa}
    for c in CONTROLADORES_ROB:
        fila[c] = evaluar_corrida(c, p, tarea, planta, masa, g, _red_robusta(),
                                  np.random.default_rng([semilla, i, 1]))
    return fila
