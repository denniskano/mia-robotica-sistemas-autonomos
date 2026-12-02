function [P, Pcorte] = espacio_trabajo(p, n)
% ESPACIO_TRABAJO  Nube de puntos alcanzables dentro de los límites.
% p: parametros_robot. n: valores por articulación (si falta, 25).
% P: 3 x n^3, cada columna es una punta [x; y; z], m.
% Pcorte: 3 x 2n^2, el corte x = 0 (q1 = ±pi/2), plano y-z.

if nargin < 2
    n = 25;
end
q1 = linspace(p.qmin(1), p.qmax(1), n);
q2 = linspace(p.qmin(2), p.qmax(2), n);
q3 = linspace(p.qmin(3), p.qmax(3), n);
[Q1, Q2, Q3] = ndgrid(q1, q2, q3);
P = posicion(Q1(:)', Q2(:)', Q3(:)', p);

[Q2c, Q3c] = ndgrid(q2, q3);
q2c = Q2c(:)';
q3c = Q3c(:)';
Pcorte = [posicion( pi / 2 * ones(size(q2c)), q2c, q3c, p), ...
          posicion(-pi / 2 * ones(size(q2c)), q2c, q3c, p)];
end

function xyz = posicion(q1, q2, q3, p)
% xyz: puntas de muchas posturas a la vez, 3 x N, m. Ecuaciones (6)-(8).
A = p.l2 * cos(q2) + p.l3 * cos(q2 + q3);   % alcance horizontal, m
xyz = [cos(q1) .* A; ...
       sin(q1) .* A; ...
       p.l1 + p.l2 * sin(q2) + p.l3 * sin(q2 + q3)];
end
