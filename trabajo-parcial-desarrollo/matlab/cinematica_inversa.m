function q = cinematica_inversa(xyz, p, codo, cintura)
% CINEMATICA_INVERSA  Geométrica, dos signos como en la clase 3.
% xyz: punta deseada [x; y; z], m. p: parametros_robot.
% codo: +1 o -1, signo de sin(q3). cintura: +1 usa atan2(py, px); -1 le suma pi.
% q: [q1; q2; q3] en rad. Sale de (6)-(8). Las (9)-(12) del paper no se copian.

x = xyz(1);          % coordenadas de la punta, m
y = xyz(2);
z = xyz(3);
rho = hypot(x, y);   % distancia de la punta al eje z0, m

if rho < 1e-9
    error('robot:ejeQ1', 'La punta está en el eje de q1: q1 no queda determinado.');
end

phi = atan2(y, x);   % ángulo de la proyección horizontal, rad
if cintura > 0
    q1 = phi;        % cintura que mira hacia el punto
else
    q1 = phi + pi;   % cintura opuesta
end

A = x * cos(q1) + y * sin(q1);   % alcance horizontal en el plano del brazo, m
zp = z - p.l1;                   % altura sobre la articulación 2, m
c3 = (A^2 + zp^2 - p.l2^2 - p.l3^2) / (2 * p.l2 * p.l3); % cos(q3)
if abs(c3) > 1 + 1e-9
    error('robot:fueraAlcance', 'Fuera de alcance: el codo no cierra para ese punto.');
end
c3 = max(-1, min(1, c3));          % recorte numérico a [-1, 1]
s3 = codo * sqrt(1 - c3^2);         % sin(q3), con el signo del codo
q3 = atan2(s3, c3);
q2 = atan2(zp, A) - atan2(p.l3 * s3, p.l2 + p.l3 * c3);
q = [q1; q2; q3];
end
