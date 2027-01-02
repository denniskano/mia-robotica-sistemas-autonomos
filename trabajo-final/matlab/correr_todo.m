function correr_todo()
%CORRER_TODO Ejecuta todos los scripts del trabajo final y guarda la salida.
% Correr desde la carpeta que tiene los .m. Si un script falla, sigue con el siguiente.
% Deja la salida en resultado_matlab.txt y las figuras en figuras/.
scripts = {'simular_fase1', 'simular_fase2_control', 'simular_fase4_discreto', ...
           'simular_fase4_tres_puntos', 'simular_fase4_tabla_clase', ...
           'simular_fase4_estacionamiento', 'simular_fase4_simulink'};
archivo = 'resultado_matlab.txt';
if isfile(archivo)
    delete(archivo)
end
diary(archivo)
cierre = onCleanup(@() diary('off'));
fprintf('MATLAB %s\n', version);

n = numel(scripts);
errores = cell(1, n);
segundos = zeros(1, n);
for i = 1:n
    fprintf('\n===== %s =====\n', scripts{i});
    reloj = tic;
    errores{i} = ejecutar(scripts{i});
    segundos(i) = toc(reloj);
    if ~isempty(errores{i})
        fprintf('\nERROR en %s:\n%s\n', scripts{i}, errores{i});
    end
    drawnow
end

fprintf('\n===== RESUMEN =====\n');
for i = 1:n
    estado = 'OK';
    if ~isempty(errores{i})
        estado = 'ERROR';
    end
    fprintf('%-32s %-6s %6.0f s\n', scripts{i}, estado, segundos(i));
end
fprintf('\nSalida completa en %s\n', archivo);
end

function mensaje = ejecutar(nombre)
% Funcion aparte: cada script empieza con clear y borra las variables de quien lo llama.
try
    eval(nombre)
    mensaje = '';
catch e
    mensaje = getReport(e, 'extended', 'hyperlinks', 'off');
end
end
