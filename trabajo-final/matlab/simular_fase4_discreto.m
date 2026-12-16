%% SIMULAR_FASE4_DISCRETO Parte discreta del lazo y retenedor de orden cero (ZOH).
% Correr desde trabajo-final/matlab (junto a las funciones de las fases 1 y 2). Solo MATLAB
% base; si la cuenta tiene Control System Toolbox, ademas compara con c2d.
% Mismo enfoque que Clase 11/Softsensor1.m: [Ak, Bk] = c2d(A, B, dt) y x = Ak x + Bk u.
% 1. Linealiza el brazo en reposo: D0 dq'' + c dq' + (K + dG/dq) dq = dtau.
% 2. Discretiza con ZOH: Ak = e^(A T), Bk = int_0^T e^(A s) ds B (matriz de Van Loan).
% 3. Polos del lazo cerrado en el plano z a 1 kHz y periodo limite de estabilidad.
% 4. Barrido de T sobre la tarea no lineal con simular_lazo(..., periodo).
% Los numeros deben coincidir con python/fase4_discreto.py (python/resultados/discreto.json).
clear; clc; close all

p = parametros_final();
tarea = tarea_pick_and_place(p);
g = ganancias_discreto(p, tarea, 40);
p_carga = con_carga(p, tarea.masa_carga);
q_home = tarea.puntos(:, 1);
q_a = tarea.puntos(:, 3);
T = 1e-3;
nombres = {'PD + G', 'Par calculado', 'Par calculado PID'};
claves = {'pd_g', 'ct', 'pid'};

%% 1. Modelo lineal y discretizacion con ZOH
[A, B] = linealizar(q_home, p);
fprintf('1. Modelo lineal en home: polos de la planta sola (1/s): %s\n', ...
        mat2str(sort(real(eig(A)))', 4));
[Ak, Bk] = c2d_zoh(A, B, T);
if license('test', 'Control_Toolbox') && exist('c2d', 'file')
    sd = c2d(ss(A, B, eye(6), zeros(6, 3)), T, 'zoh');
    fprintf('   c2d de MATLAB contra Van Loan: max |dAk| = %.2e, max |dBk| = %.2e\n', ...
            max(abs(sd.A(:) - Ak(:))), max(abs(sd.B(:) - Bk(:))));
end

%% 2. Plano z a 1 kHz y periodo limite
fprintf('\n   Lazo cerrado a T = 1 ms (home, sin carga): radio espectral max |z|\n');
fprintf('%-20s %10s %14s %16s %16s\n', '', '|z| max', '|z| retardo', 'T lim (ms)', 'T lim ret. (ms)');
puntos = {q_home, q_a};
plantas = {p, p_carga};
lim = zeros(3, 2);
for c = 1:3
    rho = max(abs(eig(lazo_discreto(claves{c}, T, q_home, p, p, g, 0))));
    rho_r = max(abs(eig(lazo_discreto(claves{c}, T, q_home, p, p, g, 1))));
    for r = 0:1
        v = inf;
        for i = 1:2
            for j = 1:2
                v = min(v, periodo_limite(claves{c}, puntos{i}, plantas{j}, p, g, r));
            end
        end
        lim(c, r + 1) = 1e3 * v;
    end
    fprintf('%-20s %10.4f %14.4f %16.1f %16.1f\n', nombres{c}, rho, rho_r, lim(c, 1), lim(c, 2));
end
fprintf('\n   Atraso de fase del retenedor a wn = 40 rad/s (deg): ');
fprintf('T = %d ms: %.2f  ', [1 5 10 20; rad2deg(40 * [1 5 10 20] * 1e-3 / 2)]);
fprintf('\n');

%% 3. Barrido no lineal (PD + G y par calculado; el PID de la fase 3 esta en Python)
T_ms = [1 10 20 40 80];
err = zeros(2, numel(T_ms));
leyes = {@(t, x) ley_pd_g(t, x, tarea, p, g), @(t, x) ley_par_calculado(t, x, tarea, p, g)};
fprintf('\n2. Tarea no lineal con carga: error maximo de la punta (mm)\n');
fprintf('%-10s %16s %16s\n', 'T (ms)', nombres{1}, nombres{2});
for k = 1:numel(T_ms)
    for c = 1:2
        res = simular_lazo(leyes{c}, tarea, p, 1e-3, 5, [], T_ms(k) * 1e-3);
        m = metricas_control(res, tarea, p, 5);
        err(c, k) = m.max_punta_mm;
    end
    fprintf('%-10d %16.1f %16.1f\n', T_ms(k), err(1, k), err(2, k));
end

%% Figuras
colores = [0.00 0.45 0.74; 0.85 0.33 0.10; 0.47 0.67 0.19];
fig1 = figura_clara('Name', 'Plano z a 1 kHz');
th = linspace(0, 2 * pi, 400);
plot(cos(th), sin(th), 'k-')
hold on
for c = 1:3
    z = eig(lazo_discreto(claves{c}, T, q_home, p, p, g, 0));
    plot(real(z), imag(z), 'x', 'Color', colores(c, :), 'MarkerSize', 10, 'LineWidth', 2)
end
axis equal
grid on
xlabel('Re z')
ylabel('Im z')
legend([{'|z| = 1'}, nombres], 'Location', 'southwest')
title('Polos del lazo cerrado con ZOH, T = 1 ms')

fig2 = figura_clara('Name', 'Radio espectral contra T');
Ts = logspace(log10(5e-4), log10(0.12), 150);
for c = 1:3
    for r = 0:1
        rho = arrayfun(@(Ti) max(abs(eig(lazo_discreto(claves{c}, Ti, q_home, p, p, g, r)))), Ts);
        estilo = '-';
        if r == 1, estilo = '--'; end
        semilogx(1e3 * Ts, rho, estilo, 'Color', colores(c, :), 'LineWidth', 1.2)
        hold on
    end
end
yline(1, 'r-')
xline(1, 'k:')
ylim([0.6 1.6])
grid on
xlabel('Periodo de muestreo T (ms)')
ylabel('max |z| del lazo cerrado')
legend('PD + G', 'PD + G + retardo', 'Par calculado', 'Par calculado + retardo', ...
       'PID', 'PID + retardo', 'Location', 'northwest')
title('Estabilidad del lazo discreto (modelo lineal en home)')

if ~exist('figuras', 'dir')
    mkdir('figuras')
end
exportgraphics(fig1, fullfile('figuras', 'f4_01_plano_z.png'), 'Resolution', 150)
exportgraphics(fig2, fullfile('figuras', 'f4_02_radio_espectral.png'), 'Resolution', 150)
fprintf('\nFiguras guardadas en figuras/\n')

%% Funciones locales
function g = ganancias_discreto(p, tarea, wn)
% Espejo de control.ganancias con zeta = 1, incluido el PID de la fase 3.
D = modelo_dinamico(tarea.puntos(:, 1), zeros(3, 1), p);
d = diag(D);
g.wn = wn;
g.kp_pd = wn^2 * d;
g.kd_pd = 2 * wn * d;
g.kp_ct = wn^2 * ones(3, 1);
g.kd_ct = 2 * wn * ones(3, 1);
g.kp_pid = 3 * wn^2 * ones(3, 1);
g.ki_pid = wn^3 * ones(3, 1);
g.kd_pid = 3 * wn * ones(3, 1);
end

function J = jacobiano_gravedad(q0, p)
% dG/dq por diferencias centrales sobre modelo_dinamico, N m/rad.
h = 1e-6;
J = zeros(3);
for j = 1:3
    d = zeros(3, 1);
    d(j) = h;
    [~, ~, Gm] = modelo_dinamico(q0 - d, zeros(3, 1), p);
    [~, ~, Gp] = modelo_dinamico(q0 + d, zeros(3, 1), p);
    J(:, j) = (Gp - Gm) / (2 * h);
end
end

function [A, B] = linealizar(q0, p)
% x = [dq; dq'], u = dtau. En reposo el termino de Coriolis es de segundo orden.
D0 = modelo_dinamico(q0, zeros(3, 1), p);
rigidez = diag(p.k) + jacobiano_gravedad(q0, p);
A = [zeros(3), eye(3); -D0 \ rigidez, -D0 \ diag(p.c)];
B = [zeros(3); inv(D0)];
end

function [Ak, Bk] = c2d_zoh(A, B, T)
% expm([A B; 0 0] T) = [Ak Bk; 0 I]: lo mismo que c2d(A, B, T) con 'zoh'.
n = size(A, 1);
m = size(B, 2);
E = expm([A, B; zeros(m, n + m)] * T);
Ak = E(1:n, 1:n);
Bk = E(1:n, n + 1:end);
end

function [Kx, Kz] = ganancia_lineal(ctrl, q0, p, g)
% Ley linealizada u = -Kx x + Kz z (z: integral del PID).
rigidez = diag(p.k) + jacobiano_gravedad(q0, p);
Kz = [];
if strcmp(ctrl, 'pd_g')
    Kx = [diag(g.kp_pd) - rigidez, diag(g.kd_pd)];
    return
end
D0 = modelo_dinamico(q0, zeros(3, 1), p);
Kx = [D0 * diag(g.(['kp_' ctrl])) - rigidez, D0 * diag(g.(['kd_' ctrl])) - diag(p.c)];
if strcmp(ctrl, 'pid')
    Kz = D0 * diag(g.ki_pid);
end
end

function F = lazo_discreto(ctrl, T, q0, p_planta, p_modelo, g, retardo)
% Espejo de discreto.lazo_cerrado_discreto. Estado [x; x_prev (si retardo); z (si PID)].
[A, B] = linealizar(q0, p_planta);
[Ak, Bk] = c2d_zoh(A, B, T);
[Kx, Kz] = ganancia_lineal(ctrl, q0, p_modelo, g);
n = 6 + 6 * retardo + 3 * ~isempty(Kz);
F = zeros(n);
y = 1:6;
if retardo
    y = 7:12;
    F(7:12, 1:6) = eye(6);
end
F(1:6, 1:6) = Ak;
F(1:6, y) = F(1:6, y) - Bk * Kx;
if ~isempty(Kz)
    iz = n - 2:n;
    F(1:6, iz) = Bk * Kz;
    F(iz, iz) = eye(3);
    F(iz, y(1:3)) = -T * eye(3);
end
end

function Tl = periodo_limite(ctrl, q0, p_planta, p_modelo, g, retardo)
% Menor T con max |z| >= 1: barrido logaritmico y biseccion, s.
rho = @(Ti) max(abs(eig(lazo_discreto(ctrl, Ti, q0, p_planta, p_modelo, g, retardo))));
grilla = logspace(-4, log10(0.2), 200);
i = find(arrayfun(rho, grilla) >= 1, 1);
if isempty(i)
    Tl = inf;
    return
end
a = grilla(i - 1);
b = grilla(i);
for k = 1:50
    mid = (a + b) / 2;
    if rho(mid) < 1
        a = mid;
    else
        b = mid;
    end
end
Tl = (a + b) / 2;
end

function fig = figura_clara(varargin)
% Figura con tema claro (R2025a o posterior) aunque MATLAB Online use el tema oscuro.
fig = figure(varargin{:});
try
    theme(fig, 'light');
catch
end
end
