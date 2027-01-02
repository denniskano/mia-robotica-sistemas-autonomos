%% SIMULAR_FASE4_TABLA_CLASE Estacionamiento en reversa con la tabla de inferencia de 7 x 7.
% Correr desde trabajo-final/matlab. Solo MATLAB base: no usa Fuzzy Logic Toolbox.
% Particiones, modelo y pasos del ejercicio de clase (fuzzycarz_modificado.m); la tabla es la
% disenada en python/fase4_tabla_clase.py. Los errores impresos deben coincidir con los de
% python/resultados/tabla_clase.json.
%
% El robot retrocede hacia y = 100. x: posicion; phi: angulo de avance (90 = derecho); delta: volante.
clear; clc; close all

%% Tabla de inferencia: 49 reglas con 7 particiones de salida, de 0 a 6
% 0 NB, 1 NM, 2 NS, 3 ZE (volante recto), 4 PS, 5 PM, 6 PB
%        LE LEC LC CE RC RIC RI
tabla = [ 4  2  1  0  0  0  0     % RB
          4  2  1  0  0  0  0     % RU
          6  5  2  0  0  0  0     % RV
          6  6  5  3  1  0  0     % VE
          6  6  6  6  4  1  0     % LV
          6  6  6  6  5  4  2     % LU
          6  6  6  6  5  4  2 ];  % LB

%% Particiones: inicio, pico y fin de cada triangulo (los extremos de x saturan)
nombres_x = {'LE', 'LEC', 'LC', 'CE', 'RC', 'RIC', 'RI'};
rangos_x = [-50 10 25; 22 30 38; 35 42 49; 48 50 52; 51 58 65; 62 70 78; 75 90 150];
nombres_phi = {'RB', 'RU', 'RV', 'VE', 'LV', 'LU', 'LB'};
rangos_phi = [-95 -45 10; -10 22.5 55; 45 66.5 88; 70 90 110; 92 113.5 135; 125 157.5 190; 170 222.5 275];
nombres_delta = {'NB', 'NM', 'NS', 'ZE', 'PS', 'PM', 'PB'};
rangos_delta = [-60 -60 -15; -25 -15.5 -6; -12 -6.5 -1; -5 0 5; 1 6.5 12; 6 15.5 25; 15 60 60];

%% Un paso de inferencia, regla por regla
x = 60;  phi = 80;
mx = pertenencias(x, rangos_x, true);
mphi = pertenencias(phi, rangos_phi, false);
fprintf('Inferencia en x = %g, phi = %g grados\n', x, phi);
for i = 1:7
    for j = 1:7
        fuerza = min(mphi(i), mx(j));
        if fuerza > 0
            fprintf('  SI phi es %s Y x es %s ENTONCES delta es %d %s   (fuerza %.3f)\n', ...
                nombres_phi{i}, nombres_x{j}, tabla(i, j), nombres_delta{tabla(i, j) + 1}, fuerza);
        end
    end
end
fprintf('  delta = %.2f grados\n\n', inferir(x, phi, tabla, rangos_x, rangos_phi, rangos_delta));

%% Cuatro maniobras: x inicial, y inicial, phi inicial, x deseado
inicios = [20 20 0 50; 80 30 200 50; 30 20 270 50; 70 20 90 50];
rec = cell(1, 4);
fprintf('%6s %6s %6s %6s %12s %14s\n', 'x0', 'y0', 'phi0', 'meta', 'error x', 'error phi');
for k = 1:4
    rec{k} = estacionar(inicios(k, :), tabla, rangos_x, rangos_phi, rangos_delta);
    fprintf('%6g %6g %6g %6g %12.4f %14.4f\n', inicios(k, :), ...
        rec{k}(1, end) - inicios(k, 4), rec{k}(3, end) - 90);
end

%% Figuras
fig = figura_clara('Name', 'Tabla de clase', 'Position', [60 60 1250 430]);
grupos = {rangos_x, 'x', [0 100]; rangos_phi, 'phi (grados)', [-90 270]; rangos_delta, 'delta (grados)', [-50 50]};
for g = 1:3
    subplot(3, 2, 2 * g - 1)
    r = grupos{g, 1};
    v = linspace(grupos{g, 3}(1), grupos{g, 3}(2), 1001);
    mu = zeros(7, numel(v));
    for n = 1:numel(v)
        mu(:, n) = pertenencias(v(n), r, g ~= 2);
    end
    plot(v, mu, 'LineWidth', 1.3)
    ylim([0 1.1]), grid on
    xlabel(grupos{g, 2})
end
subplot(1, 2, 2)
plot([0 100 100 0 0], [0 0 100 100 0], 'Color', [0.6 0.6 0.6])
hold on
plot([47 47 53 53], [100 88 88 100], 'k', 'LineWidth', 1.5)
colores = lines(4);
for k = 1:4
    plot(rec{k}(1, :), rec{k}(2, :), 'Color', colores(k, :), 'LineWidth', 1.8)
    for n = round(linspace(1, size(rec{k}, 2), 8))
        q = contorno(rec{k}(:, n));
        plot(q(1, :), q(2, :), 'Color', colores(k, :))
    end
end
axis equal, xlim([-10 110]), ylim([-10 110]), grid on
xlabel('x'), ylabel('y'), title('Maniobras con la tabla de 7 x 7')
if ~exist('figuras', 'dir')
    mkdir('figuras')
end
exportgraphics(fig, fullfile('figuras', 'f4_tabla_clase.png'), 'Resolution', 150)
fprintf('\nFigura guardada en figuras/f4_tabla_clase.png\n')

%% Funciones locales
function mu = pertenencias(v, r, satura)
% Pertenencia del escalar v a cada triangulo de r (7 x 3). satura: los extremos valen 1 fuera.
mu = zeros(7, 1);
for i = 1:7
    a = r(i, 1);  b = r(i, 2);  c = r(i, 3);
    if v >= a && v < b
        mu(i) = (v - a) / (b - a);
    elseif v >= b && v < c
        mu(i) = (c - v) / (c - b);
    end
end
if satura && v <= r(1, 2)
    mu(1) = 1;
elseif satura && v >= r(7, 2)
    mu(7) = 1;
end
end

function delta = inferir(x, phi, tabla, rx, rphi, rdelta)
% Mamdani: minimo de los antecedentes, maximo entre reglas y centroide.
fuerza = min(pertenencias(phi, rphi, false), pertenencias(x, rx, true)');
u = -50:0.1:50;
mu = zeros(size(u));
for s = 0:6
    alfa = max([0; fuerza(tabla == s)]);
    a = rdelta(s + 1, 1);  b = rdelta(s + 1, 2);  c = rdelta(s + 1, 3);
    forma = ones(size(u));
    if b > a, forma = min(forma, (u - a) / (b - a)); end
    if c > b, forma = min(forma, (c - u) / (c - b)); end
    mu = max(mu, min(alfa, max(forma, 0)));
end
delta = min(max(1.5 * sum(u .* mu) / sum(mu), -50), 50);
end

function rec = estacionar(s, tabla, rx, rphi, rdelta)
% s = [x y phi meta]. rec: 3 x n con x, y y phi (grados) hasta pasar y = 100.
batalla = 12;  r = 0.5;
x = s(1);  y = s(2);  a = deg2rad(s(3));
rec = [x; y; s(3)];
for n = 1:600
    delta = inferir(x + 50 - s(4), rad2deg(a), tabla, rx, rphi, rdelta);
    a = a - r / batalla * tan(deg2rad(delta));
    if a > 1.5 * pi, a = a - 2 * pi; end
    if a < -0.5 * pi, a = a + 2 * pi; end
    x = x + r * cos(a);
    y = y + r * sin(a);
    rec(:, end + 1) = [x; y; rad2deg(a)]; %#ok<AGROW>
    if y > 100
        break
    end
end
end

function q = contorno(e)
% Robot de 12 x 6 dibujado como en clase: (x, y) es el centro del extremo trasero.
a = deg2rad(e(3));
atras = [cos(a); sin(a)];
lado = [-sin(a); cos(a)];
q = e(1:2) + [lado * 3, -lado * 3, -lado * 3 - 12 * atras, lado * 3 - 12 * atras, lado * 3];
end

function fig = figura_clara(varargin)
% Tema claro (R2025a o posterior); en versiones anteriores las figuras ya son claras.
fig = figure('Color', 'w', varargin{:});
try
    theme(fig, 'light');
catch
end
end
