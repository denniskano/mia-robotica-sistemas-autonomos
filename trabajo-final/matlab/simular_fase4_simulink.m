%% SIMULAR_FASE4_SIMULINK Control monoarticular de posicion en Simulink: PID no lineal, A -> B -> C.
% Correr desde trabajo-final/matlab. Necesita Simulink (MATLAB Online lo trae).
% Arma el modelo control_monoarticular.slx bloque por bloque, lo simula y lo compara con la
% referencia. A es home. Los numeros deben coincidir con la columna "Par calculado PID" de
% simular_fase4_tres_puntos: es el mismo lazo (control cada 1 ms con retenedor, planta con ode4).
%
% Un PID por articulacion entrega u = qpp_ref + Kp e + Kd ep + Ki int(e). El bloque "Par calculado"
% lo hace no lineal con el modelo dinamico: tau = D(q) u + C(q, qp) qp + G(q) + k q + c qp.
%
% La cara activa el robot: activar_robot.py escribe activacion.txt con 1 (integrante) o 0. Con 1
% hace el recorrido; con 0 el control lo sostiene en home. Sin ese archivo se usa 1.
clear; clc; close all

modelo = 'control_monoarticular';
visor = true;           % dibuja el brazo mientras simula
tiempo_real = true;     % frena la simulacion al ritmo del reloj (R2019b o posterior)

%% Senal del reconocimiento de caras
activar = 1;
if isfile('activacion.txt')
    activar = double(isequal(readmatrix('activacion.txt'), 1));
    fprintf('activacion.txt: %d\n', activar);
else
    fprintf('No hay activacion.txt: se usa activar = 1\n');
end

%% Datos: parametros del paper, tarea y ganancias
p = parametros_final();
tarea = tarea_tres_puntos(p);
T = 1e-3;
wn = 40;                % rad/s
% Con el modelo exacto el par calculado cancela la dinamica y queda, por articulacion,
% e''' + Kd e'' + Kp e' + Ki e = 0. Con (s + wn)^3 = 0 no hay sobrepico:
Kp = 3 * wn^2;
Kd = 3 * wn;
Ki = wn^3;
D_home = modelo_dinamico(tarea.puntos(:, 1), zeros(3, 1), p);
fprintf('Ganancias: Kp = %g 1/s^2, Kd = %g 1/s, Ki = %g 1/s^3\n', Kp, Kd, Ki);
fprintf('Equivalentes en par en home, D(i,i) Kp: %.3f, %.3f, %.3f N m/rad\n\n', diag(D_home) * Kp);

%% Modelo vacio
if bdIsLoaded(modelo)
    close_system(modelo, 0)
end
if isfile([modelo '.slx'])
    delete([modelo '.slx'])   % se vuelve a generar
end
new_system(modelo)
open_system(modelo)
set_param(modelo, 'SolverType', 'Fixed-step', 'Solver', 'ode4', 'FixedStep', num2str(T), ...
    'StartTime', '0', 'StopTime', num2str(tarea.tf))
% Las variables viajan dentro del .slx: se puede abrir y correr sin este script.
espacio = get_param(modelo, 'ModelWorkspace');
datos = struct('T', T, 'Kp', Kp, 'Kd', Kd, 'Ki', Ki, 'tau_max', 5, 'q0', tarea.puntos(:, 1), ...
    'puntos', tarea.puntos, 't_tramos', tarea.t_tramos, 'cargas', tarea.cargas, ...
    'masa_carga', tarea.masa_carga, 'activar', activar);
nombres = fieldnames(datos);
for k = 1:numel(nombres)
    assignin(espacio, nombres{k}, datos.(nombres{k}))
end

%% Trayectoria: referencia articular y pieza en la pinza
bloque('simulink/Sources/Digital Clock', [modelo '/Reloj'], [30 60 80 90], 'SampleTime', 'T')
bloque('simulink/Sources/Constant', [modelo '/Puntos'], [20 120 90 150], 'Value', 'puntos', 'SampleTime', 'inf')
bloque('simulink/Sources/Constant', [modelo '/Tiempos'], [20 180 90 210], 'Value', 't_tramos', 'SampleTime', 'inf')
bloque('simulink/Sources/Constant', [modelo '/Cargas'], [20 240 90 270], 'Value', 'cargas', 'SampleTime', 'inf')
bloque('simulink/Sources/Constant', [modelo '/Cara reconocida'], [20 300 90 330], 'Value', 'activar', 'SampleTime', 'inf')
funcion([modelo '/Trayectoria'], [150 60 270 330], {
    'function [q, qp, qpp, carga] = trayectoria(t, puntos, t_tramos, cargas, activar)'
    '% Quintica por tramo entre los puntos articulares de A (home), B y C.'
    'n = numel(t_tramos) - 1;'
    'i = 1;'
    'for k = 1:n'
    '    if t >= t_tramos(k)'
    '        i = k;'
    '    end'
    'end'
    'tf = t_tramos(i + 1) - t_tramos(i);'
    's = min(max((t - t_tramos(i)) / tf, 0), 1);'
    'dq = puntos(:, i + 1) - puntos(:, i);'
    'q = puntos(:, i) + dq * (10 * s^3 - 15 * s^4 + 6 * s^5);'
    'qp = dq * (30 * s^2 - 60 * s^3 + 30 * s^4) / tf;'
    'qpp = dq * (60 * s - 180 * s^2 + 120 * s^3) / tf^2;'
    'carga = 0;                       % 1 mientras la pinza lleva la pieza'
    'for k = 1:size(cargas, 1)'
    '    if t >= cargas(k, 1) && t < cargas(k, 2)'
    '        carga = 1;'
    '    end'
    'end'
    'if activar < 0.5                 % cara no reconocida: se queda en home'
    '    q = puntos(:, 1);'
    '    qp = zeros(3, 1);'
    '    qpp = zeros(3, 1);'
    '    carga = 0;'
    'end'});
unir(modelo, 'Reloj/1', 'Trayectoria/1')
unir(modelo, 'Puntos/1', 'Trayectoria/2')
unir(modelo, 'Tiempos/1', 'Trayectoria/3')
unir(modelo, 'Cargas/1', 'Trayectoria/4')
unir(modelo, 'Cara reconocida/1', 'Trayectoria/5')

%% Control: un PID por articulacion y el par calculado
c = [modelo '/PID no lineal'];
subsistema(c, [360 60 500 260], {'q_ref', 'qp_ref', 'qpp_ref', 'q', 'qp'}, {'tau'})
bloque('simulink/Math Operations/Sum', [c '/Error'], [140 40 170 70], 'Inputs', '+-')
bloque('simulink/Math Operations/Sum', [c '/Error de velocidad'], [140 140 170 170], 'Inputs', '+-')
bloque('simulink/Signal Routing/Demux', [c '/Demux e'], [220 25 225 85], 'Outputs', '3')
bloque('simulink/Signal Routing/Demux', [c '/Demux ep'], [220 125 225 185], 'Outputs', '3')
bloque('simulink/Signal Routing/Mux', [c '/Mux u'], [480 40 485 170], 'Inputs', '3')
unir(c, 'q_ref/1', 'Error/1')
unir(c, 'q/1', 'Error/2')
unir(c, 'qp_ref/1', 'Error de velocidad/1')
unir(c, 'qp/1', 'Error de velocidad/2')
unir(c, 'Error/1', 'Demux e/1')
unir(c, 'Error de velocidad/1', 'Demux ep/1')
for i = 1:3
    nombre = sprintf('PID articulacion %d', i);
    s = [c '/' nombre];
    subsistema(s, [300, 80 * i - 60, 420, 80 * i - 10], {'e', 'ep'}, {'u'})
    bloque('simulink/Math Operations/Gain', [s '/Kp'], [150 30 200 60], 'Gain', 'Kp')
    bloque('simulink/Discrete/Discrete-Time Integrator', [s '/Integral'], [130 90 180 130], ...
        'IntegratorMethod', 'Integration: Forward Euler', 'SampleTime', 'T', 'InitialCondition', '0')
    bloque('simulink/Math Operations/Gain', [s '/Ki'], [220 95 270 125], 'Gain', 'Ki')
    bloque('simulink/Math Operations/Gain', [s '/Kd'], [150 160 200 190], 'Gain', 'Kd')
    bloque('simulink/Math Operations/Sum', [s '/Suma'], [330 80 360 140], 'Inputs', '+++')
    unir(s, 'e/1', 'Kp/1')
    unir(s, 'e/1', 'Integral/1')
    unir(s, 'Integral/1', 'Ki/1')
    unir(s, 'ep/1', 'Kd/1')
    unir(s, 'Kp/1', 'Suma/1')
    unir(s, 'Ki/1', 'Suma/2')
    unir(s, 'Kd/1', 'Suma/3')
    unir(s, 'Suma/1', 'u/1')
    unir(c, sprintf('Demux e/%d', i), [nombre '/1'])
    unir(c, sprintf('Demux ep/%d', i), [nombre '/2'])
    unir(c, [nombre '/1'], sprintf('Mux u/%d', i))
end
funcion([c '/Par calculado'], [540 60 680 200], {
    'function tau = par_calculado(u_pid, qpp_ref, q, qp)'
    '% Modelo dinamico del brazo: D, C y G de Lagrange, mas resorte k y amortiguador c.'
    'p = parametros_final();'
    '[D, C, G] = modelo_dinamico(q, qp, p);'
    'u = qpp_ref + u_pid;'
    'tau = D * u + C * qp + G + p.k .* q + p.c .* qp;'});
bloque('simulink/Discontinuities/Saturation', [c '/Limite del motor'], [720 115 760 145], ...
    'UpperLimit', 'tau_max', 'LowerLimit', '-tau_max')
unir(c, 'Mux u/1', 'Par calculado/1')
unir(c, 'qpp_ref/1', 'Par calculado/2')
unir(c, 'q/1', 'Par calculado/3')
unir(c, 'qp/1', 'Par calculado/4')
unir(c, 'Par calculado/1', 'Limite del motor/1')
unir(c, 'Limite del motor/1', 'tau/1')

%% Robot: retenedor, dinamica directa e integradores
r = [modelo '/Robot'];
subsistema(r, [600 90 720 210], {'tau', 'carga'}, {'q', 'qp'})
bloque('simulink/Discrete/Zero-Order Hold', [r '/Retenedor'], [100 40 140 70], 'SampleTime', 'T')
bloque('simulink/Sources/Constant', [r '/Masa'], [90 170 150 200], 'Value', 'masa_carga', 'SampleTime', 'inf')
funcion([r '/Dinamica directa'], [200 40 330 200], {
    'function qpp = dinamica_directa(tau, q, qp, carga, masa)'
    '% qpp = D \ (tau - C qp - G - k q - c qp); con la pieza cambia el eslabon 3.'
    'p = parametros_final();'
    'if carga > 0.5'
    '    p = con_carga(p, masa);'
    'end'
    'qpp = aceleracion(q, qp, tau, p);'});
bloque('simulink/Continuous/Integrator', [r '/Integra velocidad'], [390 100 420 130], 'InitialCondition', 'zeros(3, 1)')
bloque('simulink/Continuous/Integrator', [r '/Integra posicion'], [480 100 510 130], 'InitialCondition', 'q0')
unir(r, 'tau/1', 'Retenedor/1')
unir(r, 'Retenedor/1', 'Dinamica directa/1')
unir(r, 'Integra posicion/1', 'Dinamica directa/2')
unir(r, 'Integra velocidad/1', 'Dinamica directa/3')
unir(r, 'carga/1', 'Dinamica directa/4')
unir(r, 'Masa/1', 'Dinamica directa/5')
unir(r, 'Dinamica directa/1', 'Integra velocidad/1')
unir(r, 'Integra velocidad/1', 'Integra posicion/1')
unir(r, 'Integra posicion/1', 'q/1')
unir(r, 'Integra velocidad/1', 'qp/1')

%% Sensores: el control ve q y qp cada T
bloque('simulink/Discrete/Zero-Order Hold', [modelo '/Muestreo q'], [600 300 640 330], 'SampleTime', 'T')
bloque('simulink/Discrete/Zero-Order Hold', [modelo '/Muestreo qp'], [600 360 640 390], 'SampleTime', 'T')
unir(modelo, 'Trayectoria/1', 'PID no lineal/1')
unir(modelo, 'Trayectoria/2', 'PID no lineal/2')
unir(modelo, 'Trayectoria/3', 'PID no lineal/3')
unir(modelo, 'PID no lineal/1', 'Robot/1')
unir(modelo, 'Trayectoria/4', 'Robot/2')
unir(modelo, 'Robot/1', 'Muestreo q/1')
unir(modelo, 'Robot/2', 'Muestreo qp/1')
unir(modelo, 'Muestreo q/1', 'PID no lineal/4')
unir(modelo, 'Muestreo qp/1', 'PID no lineal/5')

%% Cinematica directa: MATLAB Function con las matrices de Denavit-Hartenberg
codigo = {
    'function [punta, codo] = cinematica_directa(q)'
    '% DH: (theta, d, a, alfa) = (q1, l1, 0, 90), (q2, 0, l2, 0), (q3, 0, l3, 0).'
    'p = parametros_final();'
    'T1 = dh(q(1), p.l1, 0, 1);'
    'T2 = T1 * dh(q(2), 0, p.l2, 0);'
    'T3 = T2 * dh(q(3), 0, p.l3, 0);'
    'codo = T2(1:3, 4);'
    'punta = T3(1:3, 4);'
    'end'
    ''
    'function A = dh(theta, d, a, sa)'
    '% sa = sen(alfa), 0 o 1; cos(alfa) = 1 - sa'
    'ca = 1 - sa;'
    'A = [cos(theta), -sin(theta) * ca,  sin(theta) * sa, a * cos(theta)'
    '     sin(theta),  cos(theta) * ca, -cos(theta) * sa, a * sin(theta)'
    '     0,           sa,               ca,              d'
    '     0,           0,                0,               1];'
    'end'};
funcion([modelo '/Cinematica directa'], [800 90 920 150], codigo);
funcion([modelo '/Cinematica referencia'], [800 420 920 480], codigo);
unir(modelo, 'Robot/1', 'Cinematica directa/1')
unir(modelo, 'Trayectoria/1', 'Cinematica referencia/1')
bloque('simulink/Sinks/Terminator', [modelo '/Fin'], [960 455 980 475])
unir(modelo, 'Cinematica referencia/2', 'Fin/1')

%% Visor 3D: llama a dibujar_brazo cada 40 ms
if visor
    funcion([modelo '/Visor 3D'], [1100 60 1200 220], {
        'function visor(punta, codo, carga, t)'
        'coder.extrinsic(''dibujar_brazo'');'
        'dibujar_brazo(punta, codo, carga, t);'});
    senales = {'Cinematica directa/1', 'Cinematica directa/2', 'Trayectoria/4', 'Reloj/1'};
    for k = 1:4
        cuadro = sprintf('Cuadro %d', k);
        bloque('simulink/Discrete/Zero-Order Hold', [modelo '/' cuadro], ...
            [1020, 45 + 40 * k, 1050, 65 + 40 * k], 'SampleTime', '0.04')
        unir(modelo, senales{k}, [cuadro '/1'])
        unir(modelo, [cuadro '/1'], sprintf('Visor 3D/%d', k))
    end
    clear dibujar_brazo   % arranca con una figura nueva
    dibujar_brazo([], [], [], [], tarea, p)
    if tiempo_real
        try
            set_param(modelo, 'EnablePacing', 'on')   % ritmo por defecto: 1 s por segundo
        catch
        end
    end
else
    bloque('simulink/Sinks/Terminator', [modelo '/Fin codo'], [960 125 980 145])
    unir(modelo, 'Cinematica directa/2', 'Fin codo/1')
end

%% Osciloscopios y registro
bloque('simulink/Sinks/Scope', [modelo '/Articulaciones'], [800 230 840 270], 'NumInputPorts', '2')
unir(modelo, 'Trayectoria/1', 'Articulaciones/1')
unir(modelo, 'Robot/1', 'Articulaciones/2')
bloque('simulink/Sinks/Scope', [modelo '/Par'], [600 20 640 60])
unir(modelo, 'PID no lineal/1', 'Par/1')
registro = {'q', 'Robot/1'; 'q_ref', 'Trayectoria/1'; 'tau', 'PID no lineal/1'; ...
            'punta', 'Cinematica directa/1'; 'punta_ref', 'Cinematica referencia/1'};
for k = 1:size(registro, 1)
    b = ['Guarda ' registro{k, 1}];
    bloque('simulink/Sinks/To Workspace', [modelo '/' b], [1000, 240 + 50 * k, 1090, 265 + 50 * k], ...
        'VariableName', registro{k, 1}, 'SaveFormat', 'Timeseries', 'SampleTime', 'T')
    unir(modelo, registro{k, 2}, [b '/1'])
end
save_system(modelo)
fprintf('Modelo guardado en %s.slx\n', modelo);

%% Simulacion
sal = sim(modelo, 'ReturnWorkspaceOutputs', 'on');
serie = sal.get('q');
t = serie.Time(:)';
q = filas(serie);
q_ref = filas(sal.get('q_ref'));
tau = filas(sal.get('tau'));
punta = filas(sal.get('punta'));
punta_ref = filas(sal.get('punta_ref'));
ep = 1e3 * sqrt(sum((punta - punta_ref).^2, 1));   % mm
[~, i_B] = min(abs(t - tarea.cargas(1, 2)));
[~, i_C] = min(abs(t - tarea.cargas(2, 2)));
if activar < 0.5
    movio = 1e3 * max(sqrt(sum((punta - punta(:, 1)).^2, 1)));
    fprintf('\nCara no reconocida: el robot se queda en home (la punta se movio %.4f mm)\n', movio);
end
fprintf('\n%-34s %10.4f\n', 'RMSE error punta (mm)', sqrt(mean(ep.^2)));
fprintf('%-34s %10.4f\n', 'Max error punta (mm)', max(ep));
if activar > 0.5
    fprintf('%-34s %10.4f\n', 'Error al soltar en B (mm)', ep(i_B));
    fprintf('%-34s %10.4f\n', 'Error al soltar en C (mm)', ep(i_C));
end
fprintf('%-34s %10.4f %10.4f %10.4f\n', 'Max |tau| (N m)', max(abs(tau), [], 2));

%% Figura
fig = figure('Color', 'w', 'Name', 'Control en Simulink', 'Position', [80 80 1100 420]);
try
    theme(fig, 'light');
catch
end
subplot(1, 2, 1)
plot(t, rad2deg(q_ref)', 'k--'), hold on
h = plot(t, rad2deg(q)', 'LineWidth', 1.4);
xline(tarea.cargas(:)', 'k:')
grid on, xlabel('t (s)'), ylabel('Angulo (grados)')
legend(h, 'q1', 'q2', 'q3', 'Location', 'best')
title('Referencia (negro) y posicion')
subplot(1, 2, 2)
plot(t, ep, 'LineWidth', 1.4), hold on
xline(tarea.cargas(:)', 'k:')
grid on, xlabel('t (s)'), ylabel('Error de la punta (mm)')
title('Lleva la pieza entre cada par de lineas')
if ~exist('figuras', 'dir')
    mkdir('figuras')
end
exportgraphics(fig, fullfile('figuras', 'f4_simulink.png'), 'Resolution', 150)
try
    print(['-s' modelo], '-dpng', '-r150', fullfile('figuras', 'f4_simulink_modelo.png'))
catch e
    warning('No se pudo guardar la imagen del diagrama: %s', e.message)
end
fprintf('\nFiguras guardadas en figuras/\n');

%% Funciones locales
function bloque(origen, destino, posicion, varargin)
add_block(origen, destino, 'Position', posicion, varargin{:});
end

function unir(sistema, salida, entrada)
add_line(sistema, salida, entrada, 'autorouting', 'on');
end

function subsistema(ruta, posicion, entradas, salidas)
% Subsistema vacio con sus puertos nombrados.
add_block('built-in/Subsystem', ruta, 'Position', posicion);
for k = 1:numel(entradas)
    add_block('built-in/Inport', [ruta '/' entradas{k}], 'Position', [30, 60 * k - 15, 60, 60 * k]);
end
for k = 1:numel(salidas)
    add_block('built-in/Outport', [ruta '/' salidas{k}], 'Position', [820, 60 * k + 60, 850, 60 * k + 75]);
end
end

function funcion(ruta, posicion, lineas)
% Bloque MATLAB Function con el codigo dado. Sus puertos salen de la primera linea.
add_block('simulink/User-Defined Functions/MATLAB Function', ruta, 'Position', posicion);
codigo = strjoin(lineas(:)', newline);
try
    conf = get_param(ruta, 'MATLABFunctionConfiguration');
    conf.FunctionScript = codigo;
catch   % versiones anteriores
    mf = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', ruta);
    mf.Script = codigo;
end
end

function x = filas(serie)
% Datos de un timeseries de 3 senales como matriz 3 x N.
x = squeeze(serie.Data);
if size(x, 1) ~= 3
    x = x';
end
end
