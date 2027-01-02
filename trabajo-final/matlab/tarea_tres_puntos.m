function tarea = tarea_tres_puntos(p)
%TAREA_TRES_PUNTOS Recorrido A -> B -> C con dos viajes de la pieza. puntos es 3x10.
% A es home, por indicacion del docente: el robot recibe ahi la pieza y no hay otro punto.
% A (agarra a los 0.5 s), sobreB, B (suelta, espera 0.5 s y vuelve a agarrar), sobreB, sobreC,
% C (suelta), sobreC, A. Espejo de control.tarea_tres_puntos.
% cargas: una fila [agarre, suelta) por viaje; destinos: donde deja la pieza en cada uno.
tarea = tarea_pick_and_place(p);
tarea.xyz.A = tarea.xyz.home;
tarea.xyz = rmfield(tarea.xyz, 'sobreA');
tarea.xyz.sobreC = [0.12; -0.32; 0.22];
tarea.xyz.C = [0.12; -0.32; 0.06];
q_sC = inversa_geometrica(tarea.xyz.sobreC, p, -1, 1);
q_C = inversa_geometrica(tarea.xyz.C, p, -1, 1);
q_A = tarea.puntos(:, 1);
q_sB = tarea.puntos(:, 5);
q_B = tarea.puntos(:, 6);
tarea.puntos = [q_A, q_A, q_sB, q_B, q_B, q_sB, q_sC, q_C, q_sC, q_A];

tarea.duraciones = [0.5, 1.5, 1, 0.5, 1, 1.5, 1, 1, 2];
tarea.t_tramos = [0, cumsum(tarea.duraciones)];
tarea.tf = tarea.t_tramos(end);
tarea.cargas = [0.5, 3.0; 3.5, 7.0];
tarea.destinos = {'B', 'C'};
tarea.t_agarre = tarea.cargas(1, 1);
tarea.t_suelta = tarea.cargas(end, 2);
end
