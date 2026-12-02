function [xyz, T, origenes] = cinematica_directa(q, p)
% CINEMATICA_DIRECTA  Punta del antropomórfico de 3 rotativas.
% q: [q1; q2; q3] en rad. p: estructura de parametros_robot.
% xyz: punta [x; y; z] en m, ecuaciones (6)-(8).
% T: matriz homogénea 0T3, 4x4.
% origenes: 3x4, columnas base, articulación 1, articulación 2 y punta, en m.
%   x = cos(q1)*(l2*cos(q2) + l3*cos(q2+q3))
%   y = sin(q1)*(l2*cos(q2) + l3*cos(q2+q3))
%   z = l1 + l2*sin(q2) + l3*sin(q2+q3)

q = q(:);
M01 = dhl(q(1), p.d1, p.a1, p.alpha(1)); % 0T1
M12 = dhl(q(2), p.d2, p.a2, p.alpha(2)); % 1T2
M23 = dhl(q(3), p.d3, p.a3, p.alpha(3)); % 2T3
M02 = M01 * M12;                         % 0T2
T = M02 * M23;                           % 0T3
xyz = T(1:3, 4);                         % traslación de 0T3
origenes = [zeros(3, 1), M01(1:3, 4), M02(1:3, 4), xyz];
end
