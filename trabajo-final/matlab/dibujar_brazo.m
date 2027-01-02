function dibujar_brazo(punta, codo, carga, t, tarea, p)
%DIBUJAR_BRAZO Visor 3D del modelo control_monoarticular: brazo, pieza y puntos A, B y C.
% Con 6 argumentos prepara la figura; con 4 dibuja un cuadro (lo llama el bloque "Visor 3D")
% y, si hace falta, la prepara antes.
% El titulo dice en que tramo va: A -> B, B -> C o vuelta a home.
% punta, codo: 3x1, m. carga: 1 si la pinza lleva la pieza. t: s.
persistent h pieza traza viaje   % viaje: 0 en home, 1 A -> B, 2 B -> C
if nargin == 6
    h = preparar(tarea, p);
    pieza = tarea.xyz.A;
    traza = zeros(3, 0);
    viaje = 0;
    return
end
if isempty(h) || (t == 0 && ~ishandle(h.fig))   % el .slx se corrio sin el script
    p = parametros_final();
    h = preparar(tarea_tres_puntos(p), p);
end
if ~ishandle(h.fig)
    return   % figura cerrada a mano: la simulacion sigue
end
if t == 0
    pieza = h.A;
    traza = zeros(3, 0);
    viaje = 0;
end
if carga > 0.5
    pieza = punta;   % al soltarla queda donde estaba la punta
    viaje = find(t >= h.cargas(:, 1), 1, 'last');
    llevando = {'Tramo A -> B', 'Tramo B -> C'};
    tramo = llevando{viaje};
else
    libre = {'En A = home', 'En B: suelta y vuelve a agarrar', 'Termino en C: vuelta a home'};
    tramo = libre{viaje + 1};
end
traza(:, end + 1) = punta;
set(h.brazo, 'XData', [0 0 codo(1) punta(1)], 'YData', [0 0 codo(2) punta(2)], ...
    'ZData', [0 h.l1 codo(3) punta(3)])
set(h.traza, 'XData', traza(1, :), 'YData', traza(2, :), 'ZData', traza(3, :))
set(h.pieza, 'XData', pieza(1), 'YData', pieza(2), 'ZData', pieza(3))
set(h.titulo, 'String', {tramo, sprintf('t = %.2f s   a B: %.1f mm   a C: %.1f mm', t, ...
    1e3 * norm(punta - h.B), 1e3 * norm(punta - h.C))})
drawnow limitrate
end

function h = preparar(tarea, p)
h.fig = figure('Color', 'w', 'Name', 'Visor 3D');
try
    theme(h.fig, 'light');
catch
end
h.l1 = p.l1;
h.A = tarea.xyz.A;
h.B = tarea.xyz.B;
h.C = tarea.xyz.C;
h.cargas = tarea.cargas;
hold on
for c = 'ABC'
    a = tarea.xyz.(c);
    plot3(a(1), a(2), a(3), 'kx', 'MarkerSize', 10, 'LineWidth', 1.5)
    rotulo = c;
    if c == 'A'
        rotulo = 'A = home';
    end
    text(a(1) + 0.02, a(2), a(3) + 0.02, rotulo, 'FontWeight', 'bold')
end
h.traza = plot3(nan, nan, nan, '-', 'Color', [1.0 0.5 0.05], 'LineWidth', 1.2);
h.brazo = plot3(nan, nan, nan, '-o', 'LineWidth', 4, 'Color', [0.00 0.45 0.74], 'MarkerSize', 5);
h.pieza = plot3(nan, nan, nan, 's', 'MarkerSize', 10, 'MarkerFaceColor', 'r', 'MarkerEdgeColor', 'r');
grid on
axis([-0.05 0.5 -0.4 0.3 0 0.45])
daspect([1 1 1])
view(-60, 22)
xlabel('x (m)'), ylabel('y (m)'), zlabel('z (m)')
h.titulo = title('');
end
