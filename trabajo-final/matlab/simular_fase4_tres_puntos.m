%% SIMULAR_FASE4_TRES_PUNTOS Recorrido A -> B -> C con PD + G, par calculado y PID no lineal.
% Correr en la carpeta con las funciones de las fases 1 y 2. Solo MATLAB base.
% El robot recibe la pieza en A, que es home, la suelta en B, la vuelve a agarrar y la deja en C.
% Planta: modelo nominal + carga de 0.04 kg mientras lleva la pieza. Los controladores usan
% el modelo sin carga. La tabla debe coincidir con la primera de python/fase4_tres_puntos.py.
% Al final anima el recorrido con el PID. animacion = false la omite.
clear; clc; close all

animacion = true;
fps = 25;
tau_max = 5;
dt = 1e-3;

p = parametros_final();
tarea = tarea_tres_puntos(p);
g = ganancias_control(p, tarea, 40);
nombres = {'PD + G', 'Par calculado', 'Par calculado PID'};
colores = [0.85 0.33 0.10; 0.00 0.45 0.74; 0.20 0.60 0.20];
leyes = {@(t, x) ley_pd_g(t, x, tarea, p, g), @(t, x) ley_par_calculado(t, x, tarea, p, g), ...
         ley_par_calculado_pid(tarea, p, g, dt, tau_max)};
for k = 1:3
    res{k} = simular_lazo(leyes{k}, tarea, p, dt, tau_max);
    m(k) = metricas_control(res{k}, tarea, p, tau_max);
    xyz{k} = punta_robot(res{k}.q, p);
end
t = res{1}.t;
xyz_ref = punta_robot(res{1}.q_ref, p);
[~, i_B] = min(abs(t - tarea.cargas(1, 2)));
[~, i_C] = min(abs(t - tarea.cargas(2, 2)));
for k = 1:3
    ep{k} = 1e3 * sqrt(sum((xyz{k} - xyz_ref).^2, 1));
    en_B(k) = ep{k}(i_B);
    en_C(k) = ep{k}(i_C);
end

%% Tabla
tau = [m.max_tau];   % 3x3: articulacion x controlador
filas = {'RMSE error punta (mm)', [m.rmse_punta_mm]; 'Max error punta (mm)', [m.max_punta_mm]; ...
         'Error al soltar en B (mm)', en_B; 'Error al soltar en C (mm)', en_C; ...
         'Max |tau1| (N m)', tau(1, :); 'Max |tau2| (N m)', tau(2, :); 'Max |tau3| (N m)', tau(3, :); ...
         'Tiempo saturado (%)', 100 * [m.frac_saturacion]; 'Energia (J)', [m.energia_J]};
fprintf('%-28s %18s %18s %18s\n', 'Metrica', nombres{:});
for i = 1:size(filas, 1)
    fprintf('%-28s %18.4f %18.4f %18.4f\n', filas{i, 1}, filas{i, 2});
end

%% Figura: recorrido desde arriba y error de la punta
ob = tarea.obstaculo;
fig = figura_clara('Name', 'Tres puntos', 'Position', [100 100 1100 440]);
subplot(1, 2, 1)
patch(ob.x([1 2 2 1]), ob.y([1 1 2 2]), [0.75 0.75 0.75], 'DisplayName', 'Obstaculo')
hold on
plot(xyz_ref(1, :), xyz_ref(2, :), 'k--', 'DisplayName', 'Referencia')
for k = 1:3
    plot(xyz{k}(1, :), xyz{k}(2, :), 'Color', colores(k, :), 'LineWidth', 1.2, 'DisplayName', nombres{k})
end
for c = 'ABC'
    a = tarea.xyz.(c);
    plot(a(1), a(2), 'kx', 'MarkerSize', 10, 'LineWidth', 2, 'HandleVisibility', 'off')
    text(a(1) + 0.012, a(2) + 0.012, c, 'FontWeight', 'bold')
end
grid on
axis equal
xlabel('x (m)'), ylabel('y (m)')
title('Recorrido visto desde arriba')
legend('Location', 'northwest')
subplot(1, 2, 2)
for k = 1:3
    semilogy(t, max(ep{k}, 1e-3), 'Color', colores(k, :), 'LineWidth', 1.2)
    hold on
end
xline(tarea.cargas(:)', 'k:')
grid on
ylim([1e-2 2e2])
xlabel('t (s)'), ylabel('Error de la punta (mm)')
title('Lleva la pieza entre cada par de lineas')
legend(nombres, 'Location', 'northeast')
guardar_figura(fig, 'f4_tres_puntos_recorrido')

%% Animacion con el PID
if animacion
    q = res{3}.q;
    punta = xyz{3};
    en_mesa = [tarea.xyz.A, [punta(1:2, i_B); tarea.xyz.B(3)], [punta(1:2, i_C); tarea.xyz.C(3)]];
    fig = figura_clara('Name', 'Recorrido A - B - C');
    vx = ob.x([1 2 2 1 1 2 2 1]);
    vy = ob.y([1 1 2 2 1 1 2 2]);
    vz = [0 0 0 0 1 1 1 1] * ob.z(2);
    caras = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
    patch('Vertices', [vx(:), vy(:), vz(:)], 'Faces', caras, 'FaceColor', [0.6 0.6 0.6], ...
        'FaceAlpha', 0.35, 'EdgeColor', [0.3 0.3 0.3]);
    hold on
    plot3(xyz_ref(1, :), xyz_ref(2, :), xyz_ref(3, :), 'k--', 'LineWidth', 0.8)
    for c = 'ABC'
        a = tarea.xyz.(c);
        plot3(a(1), a(2), a(3), 'kx', 'MarkerSize', 10, 'LineWidth', 1.5)
        text(a(1), a(2), a(3) - 0.04, c)
    end
    brazo = plot3(nan, nan, nan, '-o', 'LineWidth', 4, 'Color', colores(2, :), 'MarkerSize', 5);
    traza = plot3(nan, nan, nan, '-', 'Color', [1.0 0.5 0.05], 'LineWidth', 1.2);
    pieza = plot3(nan, nan, nan, 's', 'MarkerSize', 10, 'MarkerFaceColor', 'r', 'MarkerEdgeColor', 'r');
    grid on
    axis([-0.05 0.5 -0.4 0.3 0 0.45])
    daspect([1 1 1])
    view(-60, 22)
    xlabel('x (m)'), ylabel('y (m)'), zlabel('z (m)')
    rotulo = title('');
    for tm = 0:1/fps:t(end)
        tic
        n = min(round(tm / dt) + 1, numel(t));
        r2 = p.l2 * cos(q(2, n));
        codo = [cos(q(1, n)) * r2; sin(q(1, n)) * r2; p.l1 + p.l2 * sin(q(2, n))];
        pos = [[0; 0; 0], [0; 0; p.l1], codo, punta(:, n)];
        set(brazo, 'XData', pos(1, :), 'YData', pos(2, :), 'ZData', pos(3, :))
        set(traza, 'XData', punta(1, 1:10:n), 'YData', punta(2, 1:10:n), 'ZData', punta(3, 1:10:n))
        if en_carga(t(n), tarea)
            pz = punta(:, n);
        else
            pz = en_mesa(:, 1 + sum(t(n) >= tarea.cargas(:, 2)));
        end
        set(pieza, 'XData', pz(1), 'YData', pz(2), 'ZData', pz(3))
        set(rotulo, 'String', sprintf('PID no lineal   t = %.2f s   error = %.2f mm', t(n), ep{3}(n)))
        drawnow
        pause(max(0, 1 / fps - toc))
    end
    guardar_figura(fig, 'f4_tres_puntos_demo')
end

%% Funciones locales
function g = ganancias_control(p, tarea, wn)
% Espejo de control.ganancias con zeta = 1, incluido el PID.
d = diag(modelo_dinamico(tarea.puntos(:, 1), zeros(3, 1), p));
g.kp_pd = wn^2 * d;
g.kd_pd = 2 * wn * d;
g.kp_ct = wn^2 * ones(3, 1);
g.kd_ct = 2 * wn * ones(3, 1);
g.kp_pid = 3 * wn^2 * ones(3, 1);
g.ki_pid = wn^3 * ones(3, 1);
g.kd_pid = 3 * wn * ones(3, 1);
end

function fig = figura_clara(varargin)
% Tema claro (R2025a o posterior); en versiones anteriores las figuras ya son claras.
fig = figure('Color', 'w', varargin{:});
try
    theme(fig, 'light');
catch
end
end

function guardar_figura(fig, nombre)
if ~exist('figuras', 'dir')
    mkdir('figuras')
end
exportgraphics(fig, fullfile('figuras', [nombre, '.png']), 'Resolution', 150)
fprintf('Figura guardada en figuras/%s.png\n', nombre)
end
