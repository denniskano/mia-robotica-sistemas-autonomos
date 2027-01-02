"""Control dinamico del brazo de 3 GDL sobre una tarea de pick and place.

Dos controladores (PD + gravedad y par calculado) sobre el modelo de dinamica.py.
Los controladores usan el modelo nominal sin carga; la planta carga la pieza entre
t_agarre y t_suelta. Lazo digital: el par se calcula en cada paso, se satura y se
mantiene constante (retenedor de orden cero) mientras RK4 integra ese paso.
Nunca se reimplementan D, C, G, la quintica, la punta ni la inversa: se reusan.
"""

import numpy as np

import cinematica as ci
import dinamica as dn

TAU_MAX = 5.0  # N m, supuesto: 1.5x el maximo nominal de la tarea (3.39 N m)


def tarea_pick_and_place(p, A=None, ik=None):
    """Tarea fija S9: home, sobreA, A, sobreA, sobreB, B, sobreB, home.

    A (opcional, fase 4): punto de agarre (3,) distinto del nominal, p. ej. el que detecta la
    camara; sobreA queda 0.16 m encima, como en la tarea fija. ik(xyz, p) -> q (opcional):
    inversa a usar en vez de la geometrica. Sin argumentos la tarea es la de siempre."""
    xyz = {"home": np.array([0.24, 0.0, 0.33]),
           "sobreA": np.array([0.32, 0.18, 0.22]), "A": np.array([0.32, 0.18, 0.06]),
           "sobreB": np.array([0.32, -0.18, 0.22]), "B": np.array([0.32, -0.18, 0.06])}
    if A is not None:
        xyz["A"] = np.asarray(A, dtype=float)
        xyz["sobreA"] = xyz["A"] + np.array([0.0, 0.0, 0.16])
    q_home = np.deg2rad([0.0, 90.0, -90.0])
    if ik is None:
        ik = lambda v, pp: ci.inversa(v, pp, codo=-1, cintura=1)
    q = {k: ik(v, p) for k, v in xyz.items() if k != "home"}
    puntos = np.array([q_home, q["sobreA"], q["A"], q["sobreA"],
                       q["sobreB"], q["B"], q["sobreB"], q_home])
    duraciones = np.array([1.5, 1.0, 1.0, 1.5, 1.0, 1.0, 1.5])
    t_tramos = np.concatenate([[0.0], np.cumsum(duraciones)])
    return {"xyz": xyz, "puntos": puntos, "duraciones": duraciones, "t_tramos": t_tramos,
            "tf": float(t_tramos[-1]), "t_agarre": 2.5, "t_suelta": 6.0, "masa_carga": 0.04,
            "obstaculo": {"x": (0.2, 0.45), "y": (-0.05, 0.05), "z": (-np.inf, 0.15)}}


def tarea_tres_puntos(p):
    """Tarea de tres puntos A -> B -> C (temario del trabajo final), con dos viajes de la pieza.

    A es home, por indicacion del docente: el robot recibe ahi la pieza y no hay otro punto.
    A (agarra a los 0.5 s), sobreB, B (suelta, espera 0.5 s y vuelve a agarrar), sobreB, sobreC,
    C (suelta), sobreC, A. B y sobreB son los de tarea_pick_and_place.
    cargas: intervalos [agarre, suelta) en los que la pinza lleva la pieza; destinos: el punto
    donde la deja en cada uno. t_agarre y t_suelta son el primer agarre y la ultima suelta."""
    ab = tarea_pick_and_place(p)
    xyz = {"home": ab["xyz"]["home"], "A": ab["xyz"]["home"], "sobreB": ab["xyz"]["sobreB"],
           "B": ab["xyz"]["B"], "sobreC": np.array([0.12, -0.32, 0.22]), "C": np.array([0.12, -0.32, 0.06])}
    sobre_c, c = (ci.inversa(xyz[k], p, codo=-1, cintura=1) for k in ("sobreC", "C"))
    a, sobre_b, b = ab["puntos"][0], ab["puntos"][4], ab["puntos"][5]
    puntos = np.array([a, a, sobre_b, b, b, sobre_b, sobre_c, c, sobre_c, a])
    duraciones = np.array([0.5, 1.5, 1.0, 0.5, 1.0, 1.5, 1.0, 1.0, 2.0])
    t_tramos = np.concatenate([[0.0], np.cumsum(duraciones)])
    cargas = [(float(t_tramos[1]), float(t_tramos[3])), (float(t_tramos[4]), float(t_tramos[7]))]
    return dict(ab, xyz=xyz, puntos=puntos, duraciones=duraciones, t_tramos=t_tramos,
                tf=float(t_tramos[-1]), cargas=cargas, destinos=["B", "C"],
                t_agarre=cargas[0][0], t_suelta=cargas[-1][1])


def intervalos_carga(tarea):
    """Intervalos [agarre, suelta) de la pieza: tarea['cargas'], o el unico viaje A -> B."""
    return tarea.get("cargas", [(tarea["t_agarre"], tarea["t_suelta"])])


def en_carga(t, tarea):
    """True si la pinza lleva la pieza en el instante t."""
    return any(agarre <= t < suelta for agarre, suelta in intervalos_carga(tarea))


def referencia(t, tarea):
    """(q_d, qd_d, qdd_d) en el instante t: quintica por tramo; se queda en el final."""
    tb = tarea["t_tramos"]
    if t >= tb[-1]:
        return tarea["puntos"][-1].copy(), np.zeros(3), np.zeros(3)
    i = min(int(np.searchsorted(tb, t, side="right")) - 1, len(tb) - 2)
    q, qd, qdd = dn.quintica(tarea["puntos"][i], tarea["puntos"][i + 1],
                             tarea["duraciones"][i], [t - tb[i]])
    return q[:, 0], qd[:, 0], qdd[:, 0]


def con_carga(p, masa):
    """Parametros con una masa puntual en la punta fusionada al eslabon 3 (S10).

    m3' = m3 + mc; X3' = (m3 X3 + mc l3) / m3'; Steiner en yy y zz de I3."""
    m3, x3, mc = p["m3"], p["cm3"][0], masa
    m3n = m3 + mc
    x3n = (m3 * x3 + mc * p["l3"]) / m3n
    steiner = m3 * (x3 - x3n) ** 2 + mc * (p["l3"] - x3n) ** 2
    pc = dict(p)  # copia: conserva claves extra (p. ej. friccion_coulomb)
    pc["m3"] = m3n
    pc["cm3"] = np.array([x3n, p["cm3"][1], p["cm3"][2]])
    pc["I3"] = p["I3"] + np.diag([0.0, steiner, steiner])
    return pc


def params_planta(t, tarea, p):
    """Parametros de la planta en t: con carga mientras la pinza lleva la pieza."""
    if en_carga(t, tarea):
        return con_carga(p, tarea["masa_carga"])
    return p


def ganancias(p, tarea, wn=40.0, zeta=1.0):
    """Ganancias S12, wn = 40 rad/s y zeta = 1 (amortiguamiento critico: sin sobrepico).

    Kp = wn^2 * inercia y Kd = 2 zeta wn * inercia dan polos dobles en -wn por articulacion.
    PD+G: la inercia es diag(D(q_home)) (aproximacion fija, sin el modelo completo).
    Par calculado: la inercia se cancela con D(q), por eso la identidad.

    Criterio de wn (barrido 15..80 rad/s en la tarea S9 con carga): el menor valor con el
    que el par calculado nominal deja la punta a menos de 5 mm en toda la tarea. Con 15 rad/s
    la carga (+77 % en D33) deja 30 mm; con 40 rad/s, 4.4 mm. El par maximo no cambia
    (lo domina la prealimentacion), no satura y el muestreo de 1 kHz es 157 veces wn/2pi."""
    d = np.diag(dn.masa(tarea["puntos"][0], p)).copy()
    uno = np.ones(3)
    return {"wn": wn, "zeta": zeta,
            "kp_pd": wn**2 * d, "kd_pd": 2 * zeta * wn * d,
            "kp_ct": wn**2 * uno, "kd_ct": 2 * zeta * wn * uno,
            # Par calculado con integral: polos triples en -wn, (s + wn)^3.
            "kp_pid": 3 * wn**2 * uno, "ki_pid": wn**3 * uno, "kd_pid": 3 * wn * uno}


def ley_pd_g(t, x, tarea, p_modelo, g):
    """PD + gravedad: tau = Kp e + Kd ed + G(q) + k q (Lyapunov: V = 1/2 ed'D ed + 1/2 e'Kp e)."""
    q, qd = x[:3], x[3:]
    qr, qdr, _ = referencia(t, tarea)
    return (g["kp_pd"] * (qr - q) + g["kd_pd"] * (qdr - qd)
            + dn.gravedad(q, p_modelo) + p_modelo["k"] * q)


def ley_par_calculado(t, x, tarea, p_modelo, g, compensacion=None):
    """Par calculado: tau = par(q, qd, qdd_d + Kd ed + Kp e) con el modelo.

    compensacion(t, q, qd, qdd_ref) -> dtau (3,), opcional, se suma al par."""
    q, qd = x[:3], x[3:]
    qr, qdr, qddr = referencia(t, tarea)
    a = qddr + g["kd_ct"] * (qdr - qd) + g["kp_ct"] * (qr - q)
    tau = dn.par(q, qd, a, p_modelo)
    if compensacion is not None:
        tau = tau + compensacion(t, q, qd, qddr)
    return tau


def ley_par_calculado_pid(tarea, p_modelo, g, compensacion=None, dt=1e-3, tau_max=TAU_MAX):
    """Par calculado con accion integral (fase 3): devuelve una ley(t, x) con estado.

    a = qdd_d + Kd ed + Kp e + Ki int(e); con el modelo exacto el error cumple
    e''' + Kd e'' + Kp e' + Ki e = 0, polos triples en -wn. La integral anula el error
    permanente de un desajuste lento (resorte mal conocido, carga, friccion). Anti-windup por
    integracion condicional: no integra en los pasos en que el par satura. La integral queda
    en ley.integral. Una instancia por simulacion; simular_lazo la llama una vez por paso."""
    integral = np.zeros(3)

    def ley(t, x):
        q, qd = x[:3], x[3:]
        qr, qdr, qddr = referencia(t, tarea)
        e = qr - q
        a = qddr + g["kd_pid"] * (qdr - qd) + g["kp_pid"] * e + g["ki_pid"] * integral
        tau = dn.par(q, qd, a, p_modelo)
        if compensacion is not None:
            tau = tau + compensacion(t, q, qd, qddr)
        if np.all(np.abs(tau) < tau_max):
            integral[:] += e * dt
        return tau

    ley.integral = integral
    return ley


def saturar(tau, tau_max=TAU_MAX):
    return np.clip(tau, -tau_max, tau_max)


def simular_lazo(ley, tarea, p, dt=1e-3, tau_max=TAU_MAX, p_planta=None, x0=None, periodo=None):
    """Lazo digital: par de x_n y t_n, saturado y constante en el paso; RK4 de un paso.

    ley(t, x) -> tau. La planta usa p_planta(t_n) durante todo el paso.
    periodo: periodo de muestreo del controlador, multiplo de dt (por defecto dt). La ley
    se evalua cada periodo y el retenedor mantiene el par mientras RK4 avanza con dt; asi se
    estudia el muestreo sin cambiar la integracion. Un PID debe crearse con dt = periodo."""
    m = 1
    if periodo is not None:
        m = int(round(periodo / dt))
        if m < 1 or abs(m * dt - periodo) > 1e-9:
            raise ValueError("periodo debe ser un multiplo entero de dt")
    if p_planta is None:
        p_carga = con_carga(p, tarea["masa_carga"])
        p_planta = lambda t: p_carga if en_carga(t, tarea) else p
    n_pasos = int(round(tarea["tf"] / dt))
    t = np.arange(n_pasos + 1) * dt
    if x0 is None:
        x0 = np.concatenate([referencia(0.0, tarea)[0], np.zeros(3)])
    x = np.zeros((n_pasos + 1, 6))
    tau = np.zeros((n_pasos + 1, 3))
    x[0] = x0
    for n in range(n_pasos + 1):
        tau[n] = saturar(ley(t[n], x[n]), tau_max) if n % m == 0 else tau[n - 1]
        if n == n_pasos:
            break
        pp = p_planta(t[n])
        f = lambda xi: np.concatenate([xi[3:], dn.aceleracion(xi[:3], xi[3:], tau[n], pp)])
        k1 = f(x[n])
        k2 = f(x[n] + dt / 2 * k1)
        k3 = f(x[n] + dt / 2 * k2)
        k4 = f(x[n] + dt * k3)
        x[n + 1] = x[n] + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    q_ref = np.array([referencia(ti, tarea)[0] for ti in t])
    return {"t": t, "q": x[:, :3], "qd": x[:, 3:], "q_ref": q_ref, "tau": tau}


def metricas(res, tarea, p, tau_max=TAU_MAX):
    """Metricas S13. Errores articulares en grados, de la punta en mm, energia en J."""
    t, dt = res["t"], res["t"][1] - res["t"][0]
    e = np.rad2deg(res["q"] - res["q_ref"])
    xyz = np.array([dn.punta(q, p) for q in res["q"]])
    xyz_ref = np.array([dn.punta(q, p) for q in res["q_ref"]])
    ep = 1e3 * np.linalg.norm(xyz - xyz_ref, axis=1)
    pot = np.abs(np.sum(res["tau"] * res["qd"], axis=1))
    sat = np.any(np.abs(res["tau"]) >= tau_max - 1e-9, axis=1)
    return {"rmse_q_deg": float(np.sqrt(np.mean(e**2))), "max_q_deg": float(np.max(np.abs(e))),
            "rmse_punta_mm": float(np.sqrt(np.mean(ep**2))), "max_punta_mm": float(np.max(ep)),
            "error_suelta_mm": float(ep[int(np.argmin(np.abs(t - tarea["t_suelta"])))]),
            "max_tau": [float(v) for v in np.max(np.abs(res["tau"]), axis=0)],
            "frac_saturacion": float(np.mean(sat)),
            "energia_J": float(dt * (np.sum(pot) - 0.5 * (pot[0] + pot[-1])))}


def errores_suelta(res, tarea, p):
    """Error de la punta (mm) en cada suelta de la pieza, en el orden de intervalos_carga."""
    errores = []
    for _, suelta in intervalos_carga(tarea):
        i = int(np.argmin(np.abs(res["t"] - suelta)))
        errores.append(float(1e3 * np.linalg.norm(dn.punta(res["q"][i], p) - dn.punta(res["q_ref"][i], p))))
    return errores
