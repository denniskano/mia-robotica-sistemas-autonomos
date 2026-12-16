function res = simular_lazo(ley, tarea, p, dt, tau_max, p_planta, periodo)
%SIMULAR_LAZO Lazo digital con retenedor de orden cero y RK4 de paso fijo.
% En cada paso n: tau = saturar(ley(t_n, x_n)), constante durante el paso; la planta usa
% p_planta(t_n) en todo el paso. ley: handle @(t, x) -> tau 3x1. Por defecto la planta
% lleva la carga entre t_agarre y t_suelta. Espejo de control.simular_lazo.
% periodo (opcional): periodo de muestreo del controlador, multiplo de dt. La ley se evalua
% cada periodo y el retenedor mantiene el par mientras RK4 avanza con dt.
% res: t (1xN), q, qd, q_ref, tau (3xN, tau ya saturado).
if nargin < 4 || isempty(dt), dt = 1e-3; end
if nargin < 5 || isempty(tau_max), tau_max = 5; end
if nargin < 6 || isempty(p_planta)
    p_carga = con_carga(p, tarea.masa_carga);
    p_planta = @(t) params_planta(t, tarea, p, p_carga);
end
m = 1;
if nargin >= 7 && ~isempty(periodo)
    m = round(periodo / dt);
    if m < 1 || abs(m * dt - periodo) > 1e-9
        error('simular_lazo:periodo', 'periodo debe ser un multiplo entero de dt');
    end
end
n_pasos = round(tarea.tf / dt);
t = (0:n_pasos) * dt;
x = zeros(6, n_pasos + 1);
tau = zeros(3, n_pasos + 1);
x(:, 1) = [referencia_tarea(0, tarea); zeros(3, 1)];
for n = 1:n_pasos + 1
    if mod(n - 1, m) == 0
        tau(:, n) = min(max(ley(t(n), x(:, n)), -tau_max), tau_max);
    else
        tau(:, n) = tau(:, n - 1);   % retenedor de orden cero
    end
    if n == n_pasos + 1
        break
    end
    pp = p_planta(t(n));
    f = @(xi) [xi(4:6); aceleracion(xi(1:3), xi(4:6), tau(:, n), pp)];
    k1 = f(x(:, n));
    k2 = f(x(:, n) + dt / 2 * k1);
    k3 = f(x(:, n) + dt / 2 * k2);
    k4 = f(x(:, n) + dt * k3);
    x(:, n + 1) = x(:, n) + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4);
end
q_ref = zeros(3, n_pasos + 1);
for n = 1:n_pasos + 1
    q_ref(:, n) = referencia_tarea(t(n), tarea);
end
res.t = t;
res.q = x(1:3, :);
res.qd = x(4:6, :);
res.q_ref = q_ref;
res.tau = tau;
end

function pp = params_planta(t, tarea, p, p_carga)
if tarea.t_agarre <= t && t < tarea.t_suelta
    pp = p_carga;
else
    pp = p;
end
end
