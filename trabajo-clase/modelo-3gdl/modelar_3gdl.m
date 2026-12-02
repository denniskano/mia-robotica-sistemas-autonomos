%% Modelo rigido de Lagrange del brazo de 3 GDL de Ramzy et al. (2024)
% Mismo robot que el parcial: tres articulaciones rotativas, z0 vertical,
% q2 y q3 con ejes horizontales paralelos. Largos de la Tabla 2, sin
% cambiar l2. Masas, centros de masa, momentos, k y c tambien de la Tabla 2.
%
% Es el metodo de la clase (Dinamica_E_L_2GDL): energia cinetica con el
% jacobiano lineal y el angular, D, C por simbolos de Christoffel, G por
% la altura. No usa Robotics System Toolbox.
%
% No es el modelo flexible del paper. El paper pone un resorte y un
% amortiguador en cada articulacion; aqui entran como k*q y c*q punto.
% El PDF no imprime la unidad de k ni de c. g = 9.81 es el de los scripts
% de la clase: la Tabla 2 no trae el valor de la gravedad.
%
% Correr el archivo completo. La primera pasada simbolica puede tardar.

clear
clc

%% 1. Parametros de la Tabla 2
l1 = 0.04;          % columna, m
l2 = 0.29;          % eslabon 2, m. No se cambia a 0.295
l3 = 0.240;         % eslabon 3, m

m1 = 0.77189;       % kg
m2 = 0.215;
m3 = 0.14752;

% Centros de masa en el sistema que el paper lista como (X, Y, Z), m.
% Eslabones 2 y 3: solo X es distinta de cero, y cae dentro del largo
% (0.157 < 0.29, 0.125 < 0.24). Se mide desde la articulacion anterior,
% a lo largo del eslabon. El paper lo llama distancia de la articulacion
% al centro de masa.
% Eslabon 1: (0, 0.04, 0.0245). Y1 es igual a l1. Se toma Y1 como altura
% y Z1 como desplazamiento al costado. El paper no nombra esos ejes.
X1 = 0;     Y1 = 0.04;   Z1 = 0.0245;
X2 = 0.157; Y2 = 0;      Z2 = 0;
X3 = 0.125; Y3 = 0;      Z3 = 0;

% Momentos principales, kg m^2. Productos de inercia en cero, como dice el paper.
% I1xx es 2.47e-4. En el PDF la cifra se lee mal si se toma el 3 de la columna de al lado.
I1 = diag([2.47e-4, 1.83e-3, 1.86e-3]);
I2 = diag([3.82e-5, 1.60e-3, 1.59e-3]);
I3 = diag([4.26e-5, 7.45e-4, 7.25e-4]);

k = 1.66 * ones(3, 1);   % rigidez de cada articulacion, unidad no impresa
c = 1.30 * ones(3, 1);   % amortiguamiento, supuesto por los autores, unidad no impresa
g = 9.81;                % m/s^2, gravedad de los scripts de clase

%% 2. Cadena y centros de masa
syms q1 q2 q3 q1d q2d q3d real
q = [q1; q2; q3];
qd = [q1d; q2d; q3d];

% Misma fila DH que el parcial: Rz(theta) * Trans(a,0,d) * Rx(alpha).
T01 = dhl(q1, l1, 0,  pi/2);
T12 = dhl(q2, 0,  l2, 0);
T23 = dhl(q3, 0,  l3, 0);
T02 = T01 * T12;
T03 = T02 * T23;

% Eslabon 1. P pasa (X, Y, Z) a (X, Z, Y) para que Y quede vertical.
P = [1 0 0; 0 0 1; 0 1 0];
R1 = rotz(q1) * P;
p1 = R1 * [X1; Y1; Z1];

% Eslabones 2 y 3: la traslacion de la fila DH se corta en X, no en el largo entero.
T2c = T01 * dhl(q2, 0, X2, 0);
T3c = T02 * dhl(q3, 0, X3, 0);
p2 = T2c(1:3, 4);
R2 = T2c(1:3, 1:3);
p3 = T3c(1:3, 4);
R3 = T3c(1:3, 1:3);

% Punta, para comprobar que la cadena es la de las ecuaciones (6)-(8).
punta = simplify(T03(1:3, 4));
punta_paper = [cos(q1) * (l2*cos(q2) + l3*cos(q2 + q3)); ...
               sin(q1) * (l2*cos(q2) + l3*cos(q2 + q3)); ...
               l1 + l2*sin(q2) + l3*sin(q2 + q3)];

%% 3. Jacobianos
% Lineal: derivada de la posicion del centro de masa respecto de q.
Jv1 = jacobian(p1, q.');
Jv2 = jacobian(p2, q.');
Jv3 = jacobian(p3, q.');

% Angular: el eje de cada articulacion que mueve a ese eslabon.
% z2 coincide con z1 porque alpha2 y alpha3 son cero: los ejes son paralelos.
z0 = [0; 0; 1];
z1 = T01(1:3, 3);
z2 = T02(1:3, 3);
Jw1 = [z0, zeros(3, 1), zeros(3, 1)];
Jw2 = [z0, z1, zeros(3, 1)];
Jw3 = [z0, z1, z2];

%% 4. Matriz de inercia D
% D = sum ( m Jv' Jv + Jw' R I R' Jw ), igual que en el script de 2 GDL.
D = m1 * (Jv1.' * Jv1) + Jw1.' * (R1 * I1 * R1.') * Jw1 ...
  + m2 * (Jv2.' * Jv2) + Jw2.' * (R2 * I2 * R2.') * Jw2 ...
  + m3 * (Jv3.' * Jv3) + Jw3.' * (R3 * I3 * R3.') * Jw3;
D = simplify(D);

%% 5. Coriolis, simbolos de Christoffel
% C(k,j) = sum_i 1/2 * (dDkj/dqi + dDki/dqj - dDij/dqk) * qdi
C = sym(zeros(3));
for k = 1:3
    for j = 1:3
        s = sym(0);
        for i = 1:3
            s = s + 0.5 * (diff(D(k, j), q(i)) + diff(D(k, i), q(j)) - diff(D(i, j), q(k))) * qd(i);
        end
        C(k, j) = s;
    end
end

%% 6. Gravedad
% z0 apunta hacia arriba, asi que la altura es la tercera coordenada.
% El eslabon 1 gira alrededor de la vertical: su altura no cambia y no
% aporta par de gravedad.
g0 = [0; 0; -g];
Ep = -m1 * (g0.' * p1) - m2 * (g0.' * p2) - m3 * (g0.' * p3);
G = simplify([diff(Ep, q1); diff(Ep, q2); diff(Ep, q3)]);

%% 7. Par del motor
% Ecuacion (19) del paper: M qdd + C qd + G = tau + tau_f.
% tau_f es el par de los resortes. El amortiguamiento sale de la funcion
% de Rayleigh que el paper menciona y no desarrolla dentro de (19).
% Pasados a la izquierda, el par que tiene que hacer el motor es:
%   tau = D qdd + C qd + G + k q + c qd
syms q1dd q2dd q3dd real
qdd = [q1dd; q2dd; q3dd];
tau = D * qdd + C * qd + G + k .* q + c .* qd;

%% 8. Numeros en la postura de comprobacion
% q = (0.4, 0.7, -0.8) rad es la postura de comprobacion del parcial,
% no un dato del paper ni de la clase. En grados: cerca de 23, 40 y -46.
% Velocidad y aceleracion en cero: el par que sale es gravedad mas k*q.
qn = [0.4; 0.7; -0.8];
valq = {q1, q2, q3};
numq = {qn(1), qn(2), qn(3)};

err_punta = double(subs(punta - punta_paper, valq, numq));
vars = [q1 q2 q3 q1d q2d q3d q1dd q2dd q3dd];
reposo = [qn(1) qn(2) qn(3) 0 0 0 0 0 0];
% Velocidad solo para que C no salga en cero. No es un dato del paper.
moviendo = [qn(1) qn(2) qn(3) 0.2 -0.1 0.3 0 0 0];

Dn = double(subs(D, valq, numq));
Gn = double(subs(G, valq, numq));
tau_reposo = double(subs(tau, vars, reposo));
tau_mov = double(subs(tau, vars, moviendo));

fprintf('\nError de la punta contra (6)-(8), m:\n')
fprintf('  % .3e  % .3e  % .3e\n', err_punta)
fprintf('\nD en la postura de comprobacion, kg m^2:\n')
disp(Dn)
fprintf('G, N m:\n')
disp(Gn)
fprintf('Par en reposo, N m:\n')
disp(tau_reposo)
fprintf('Par con q punto = (0.2, -0.1, 0.3) rad/s, N m:\n')
disp(tau_mov)
fprintf('D simetrica: max |D-D''| = %.3e\n', max(abs(Dn - Dn'), [], 'all'))

%% Funciones locales
function M = dhl(theta, d, a, alpha)
ct = cos(theta);
st = sin(theta);
ca = cos(alpha);
sa = sin(alpha);
Mrot_z = [ct, -st, 0, 0; st, ct, 0, 0; 0, 0, 1, 0; 0, 0, 0, 1];
transl = [1, 0, 0, a; 0, 1, 0, 0; 0, 0, 1, d; 0, 0, 0, 1];
Mrot_x = [1, 0, 0, 0; 0, ca, -sa, 0; 0, sa, ca, 0; 0, 0, 0, 1];
M = Mrot_z * transl * Mrot_x;
end

function R = rotz(a)
R = [cos(a), -sin(a), 0; sin(a), cos(a), 0; 0, 0, 1];
end
