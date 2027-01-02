%% SIMULAR_FASE4_ESTACIONAMIENTO Fase 4: estacionamiento del robot movil con logica difusa.
% Correr desde trabajo-final/matlab. Solo MATLAB base: no usa Fuzzy Logic Toolbox.
% Espejo de python/difusa.py y python/estacionamiento.py. La tabla impresa debe coincidir con
% python/fase4_estacionamiento.py (campo "trayectorias" de python/resultados/estacionamiento.json).
%
% Marco: fondo de la cochera en y = 0, boca en y = fondo, eje en x = 0. Estado [x; y; fi] del
% centro del eje trasero; fi = 0 es el robot derecho con el frente hacia afuera.
clear; clc; close all

%% Robot y cochera (m, rad, s)
c.batalla = 0.25;
c.largo = 0.40;  c.ancho = 0.24;  c.voladizo = 0.08;
c.delta_max = deg2rad(30);  c.vel_direccion = deg2rad(90);  c.v_max = 0.20;
c.ancho_cochera = 0.40;  c.fondo = 0.50;
c.y_meta = c.voladizo + 0.05;
c.T = 0.05;
c.tol_x = 0.03;  c.tol_fi = deg2rad(5);  c.tol_y = 0.01;
c.y_decision = c.fondo + c.voladizo + 0.12;
c.avance = 1.30;
c.max_x_boca = 0.05;  c.max_fi_boca = deg2rad(10);

%% Tabla de inferencia 7 x 7: la del ejercicio de clase (simular_fase4_tabla_clase)
% Salida: 0 NB, 1 NM, 2 NS, 3 ZE (volante recto), 4 PS, 5 PM, 6 PB.
% En clase el plano esta girado media vuelta: la columna es -x y la fila es fi = phi - 90.
nombres_fi = {'RB', 'RU', 'RV', 'VE', 'LV', 'LU', 'LB'};
nombres_x = {'LE', 'LEC', 'LC', 'CE', 'RC', 'RIC', 'RI'};
nombres_delta = {'NB', 'NM', 'NS', 'ZE', 'PS', 'PM', 'PB'};
reglas.tabla = [4 2 1 0 0 0 0
                4 2 1 0 0 0 0
                6 5 2 0 0 0 0
                6 6 5 3 1 0 0
                6 6 6 6 4 1 0
                6 6 6 6 5 4 2
                6 6 6 6 5 4 2];

% Picos de los triangulos. Las distancias van a escala: la batalla de clase mide 12.
reglas.picos_fi = deg2rad([-135 -67.5 -23.5 0 23.5 67.5 135]);
reglas.picos_x = c.batalla / 12 * [-40 -20 -8 0 8 20 40];   % m, para -x
reglas.salida = deg2rad([-60 -15.5 -6.5 0 6.5 15.5 60]);
reglas.ganancia = 1.5;

% Tabla de velocidad: CERO -> PARAR, CERCA -> LENTO, MEDIA -> MEDIO, LEJOS -> RAPIDO
vel.picos_d = [0 0.10 0.40 1.00];
vel.salida = [-0.20 -0.12 -0.06 0 0.06 0.12 0.20];
vel.tabla = 3:6;

%% Un paso de inferencia, regla por regla
x = 0.20;  fi = deg2rad(-20);
w = min(pertenencias(fi, reglas.picos_fi)', pertenencias(-x, reglas.picos_x));
fprintf('Inferencia en x = %.2f m, fi = %.0f grados\n', x, rad2deg(fi));
for i = 1:7
    for j = 1:7
        if w(i, j) > 0
            fprintf('  SI fi es %s Y -x es %s ENTONCES delta es %d %s   (fuerza %.3f)\n', ...
                nombres_fi{i}, nombres_x{j}, reglas.tabla(i, j), nombres_delta{reglas.tabla(i, j) + 1}, w(i, j));
        end
    end
end
fprintf('  centroide: delta = %.2f grados\n\n', rad2deg(direccion_difusa(x, fi, reglas, c)));

%% Cuatro maniobras
inicios = [1.0 2.0 0; -1.2 2.2 deg2rad(-120); 0.6 1.0 0; -0.3 1.6 pi]';
titulos = {'x = 1.0, fi = 0', 'x = -1.2, fi = -120', 'x = 0.6, muy cerca', 'de frente a la cochera'};
res = cell(1, 4);
fprintf('%-24s %6s %8s %13s %12s %14s\n', 'Inicio', 'Exito', 'Choque', 'Correcciones', 'Tiempo (s)', 'Error x (mm)');
for k = 1:4
    res{k} = estacionar(inicios(:, k), reglas, vel, c);
    fprintf('%-24s %6d %8d %13d %12.2f %14.4f\n', titulos{k}, res{k}.exito, res{k}.choque, ...
        res{k}.correcciones, res{k}.t(end), 1000 * res{k}.error_x);
end

%% Figuras
figs = gobjects(0, 1);
nombres = {};
azul = [0.15 0.49 0.88];
naranja = [0.96 0.45 0.19];

figs(end + 1) = figura_clara('Name', 'Maniobras', 'Position', [50 50 1300 420]);
for k = 1:4
    subplot(1, 4, k)
    hold on
    a = c.ancho_cochera / 2;
    plot([-3 -a -a a a 3], c.fondo * [1 1 0 0 1 1], 'k', 'LineWidth', 2)
    e = res{k}.estado;
    y_atras = e(2, 2:end);      y_atras(~res{k}.reversa) = NaN;
    y_adelante = e(2, 2:end);   y_adelante(res{k}.reversa) = NaN;
    h1 = plot(e(1, 2:end), y_atras, 'Color', azul, 'LineWidth', 1.8);
    h2 = plot(e(1, 2:end), y_adelante, 'Color', naranja, 'LineWidth', 1.8);
    for n = round(linspace(1, size(e, 2), 7))
        q = esquinas(e(:, n), c);
        plot(q(1, [1:4 1]), q(2, [1:4 1]), 'Color', [0.5 0.5 0.5])
    end
    axis equal
    xlim([-2.2 1.6]), ylim([-0.05 2.8])
    grid on
    xlabel('x (m)'), ylabel('y (m)')
    title(titulos{k})
    if k == 1
        legend([h1 h2], 'reversa', 'adelante', 'Location', 'northwest')
    end
end
nombres{end + 1} = 'f4_estacionamiento';

figs(end + 1) = figura_clara('Name', 'Superficie de control');
xs = linspace(-1.5, 1.5, 61);
fis = linspace(-180, 180, 61);
z = zeros(61);
for i = 1:61
    for j = 1:61
        z(i, j) = rad2deg(direccion_difusa(xs(j), deg2rad(fis(i)), reglas, c));
    end
end
surf(xs, fis, z, 'EdgeAlpha', 0.2)
xlabel('x (m)'), ylabel('fi (grados)'), zlabel('delta (grados)')
title('Superficie de control de la tabla difusa')
view(-35, 35)
nombres{end + 1} = 'f4_superficie_difusa';

%% Exportar figuras
if ~exist('figuras', 'dir')
    mkdir('figuras')
end
for n = 1:numel(figs)
    exportgraphics(figs(n), fullfile('figuras', [nombres{n}, '.png']), 'Resolution', 150)
end
fprintf('\nFiguras guardadas en figuras/\n')

%% Funciones locales
function w = pertenencias(x, picos)
% Grado de pertenencia de x (escalar) a cada triangulo: 1 en su pico, 0 en los vecinos.
n = numel(picos);
w = zeros(1, n);
x = min(max(x, picos(1)), picos(n));   % los conjuntos extremos saturan
i = min(find(x >= picos, 1, 'last'), n - 1);
w(i + 1) = (x - picos(i)) / (picos(i + 1) - picos(i));
w(i) = 1 - w(i + 1);
end

function y = centroide(fuerza, tabla, picos)
% tabla: indice de la particion de salida de cada regla, desde 0.
% Mamdani: recorta cada conjunto de salida (minimo), los une (maximo) y toma el centroide.
u = linspace(picos(1), picos(end), 241);
mu = zeros(size(u));
for s = 1:numel(picos)
    alfa = max([0; fuerza(tabla == s - 1)]);
    if alfa > 0
        vertice = double(1:numel(picos) == s);
        mu = max(mu, min(alfa, interp1(picos, vertice, u)));
    end
end
y = sum(u .* mu) / sum(mu);
end

function delta = direccion_difusa(x, fi, reglas, c)
w = min(pertenencias(fi, reglas.picos_fi)', pertenencias(-x, reglas.picos_x));
delta = reglas.ganancia * centroide(w, reglas.tabla, reglas.salida);
delta = min(max(delta, -c.delta_max), c.delta_max);
end

function v = velocidad_difusa(d, vel)
w = pertenencias(max(d, 0), vel.picos_d);
v = max(centroide(w(:), vel.tabla(:), vel.salida), 0);
end

function a = envolver(a)
% Angulo en (-pi, pi]
a = -(mod(-a + pi, 2 * pi) - pi);
end

function e = avanzar(e, delta, v, dt, c)
% Arco de circulo exacto con v y delta constantes
giro = v * tan(delta) / c.batalla * dt;
if abs(giro) < 1e-9
    e = e + [-v * dt * sin(e(3)); v * dt * cos(e(3)); giro];
else
    r = v * dt / giro;
    e = [e(1) + r * (cos(e(3) + giro) - cos(e(3)))
         e(2) + r * (sin(e(3) + giro) - sin(e(3)))
         e(3) + giro];
end
end

function q = esquinas(e, c)
% Cola izquierda, cola derecha, frente derecho y frente izquierdo (2 x 4)
adelante = [-sin(e(3)); cos(e(3))];
lado = [cos(e(3)); sin(e(3))];
q = e(1:2) + adelante * [-c.voladizo, -c.voladizo, c.largo - c.voladizo, c.largo - c.voladizo] ...
    + lado * (c.ancho / 2 * [-1 1 1 -1]);
end

function s = choca(e, c)
q = esquinas(e, c);
s = any(q(2, :) < 0) || any(q(2, :) < c.fondo & abs(q(1, :)) > c.ancho_cochera / 2);
for lado = [-1 1]   % las esquinas de la boca vistas desde el robot
    d = [lado * c.ancho_cochera / 2 - e(1); c.fondo - e(2)];
    a = -sin(e(3)) * d(1) + cos(e(3)) * d(2);
    b = cos(e(3)) * d(1) + sin(e(3)) * d(2);
    s = s || (a > -c.voladizo && a < c.largo - c.voladizo && abs(b) < c.ancho / 2);
end
end

function r = estacionar(inicio, reglas, vel, c)
% Entra en reversa; si antes de la boca viene corrido o torcido, sale enderezandose y reintenta.
e = inicio;
n_max = round(240 / c.T);
estado = [e, zeros(3, n_max)];
reversas = true(1, n_max);
delta = 0;  reversa = true;  correcciones = 0;  choque = false;  llego = false;
n = 0;
while n < n_max && ~choque
    fi = envolver(e(3));
    distancia = e(2) - c.y_meta;
    if reversa && distancia < c.tol_y / 2
        llego = true;
        break
    end
    torcido = abs(e(1)) > c.max_x_boca || abs(fi) > c.max_fi_boca;
    if reversa && e(2) > c.fondo && e(2) < c.y_decision && torcido && correcciones < 6
        reversa = false;
        correcciones = correcciones + 1;
    elseif ~reversa && e(2) > c.fondo + c.avance
        reversa = true;
    end
    if reversa
        orden = direccion_difusa(e(1), fi, reglas, c);
        v = -velocidad_difusa(distancia, vel);
    else   % hacia adelante el efecto del volante se invierte: solo endereza
        orden = -direccion_difusa(0, fi, reglas, c);
        v = c.v_max / 2;
    end
    paso = c.vel_direccion * c.T;
    delta = min(max(orden, delta - paso), delta + paso);
    delta = min(max(delta, -c.delta_max), c.delta_max);
    for k = 1:5   % el choque se revisa 5 veces por periodo
        e = avanzar(e, delta, v, c.T / 5, c);
        choque = choque || choca(e, c);
    end
    n = n + 1;
    estado(:, n + 1) = e;
    reversas(n) = reversa;
end
r.t = (0:n) * c.T;
r.estado = estado(:, 1:n + 1);
r.reversa = reversas(1:n);
r.choque = choque;
r.correcciones = correcciones;
r.error_x = abs(e(1));
r.exito = llego && ~choque && r.error_x < c.tol_x && abs(envolver(e(3))) < c.tol_fi;
end

function fig = figura_clara(varargin)
% Tema claro (R2025a o posterior); en versiones anteriores las figuras ya son claras.
fig = figure(varargin{:});
try
    theme(fig, 'light');
catch
end
end
