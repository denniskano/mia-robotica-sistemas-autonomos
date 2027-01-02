# Guía rápida: correr todo en MATLAB Online

Tiempo: unos 15 minutos. El detalle de cada script está en [`MANUAL-MATLAB.md`](MANUAL-MATLAB.md).

## 1. Subir los archivos

1. Entra en <https://matlab.mathworks.com> con la cuenta de la universidad y abre MATLAB.
2. Arrastra `matlab_final.zip` al panel **Files** (o **Current Folder**), a la izquierda.
3. En la ventana de comandos:

   ```matlab
   unzip('matlab_final.zip', 'final_matlab')
   cd final_matlab
   ```

El ZIP contiene los `.m` de `trabajo-final/matlab/`. Se genera desde la raíz del repositorio con:

```text
git archive --format=zip -o matlab_final.zip HEAD:trabajo-final/matlab
```

## 2. Comprobar que hay Simulink

```matlab
ver simulink
```

Tiene que aparecer una línea con `Simulink` y su versión. Si no aparece, la cuenta no lo incluye: los demás scripts funcionan igual y solo falla el último.

## 3. Ejecutar todo

```matlab
correr_todo
```

Ejecuta los siete scripts seguidos. Se abren y se cierran figuras, y al final queda abierto el robot en Simulink. No hay que tocar nada mientras corre. Si un script falla, sigue con el siguiente.

Al terminar imprime un resumen como este:

```text
===== RESUMEN =====
simular_fase1                    OK         .. s
simular_fase2_control            OK         .. s
simular_fase4_discreto           OK         .. s
simular_fase4_tres_puntos        OK         .. s
simular_fase4_tabla_clase        OK         .. s
simular_fase4_estacionamiento    OK         .. s
simular_fase4_simulink           OK         .. s
```

En la corrida del 29 de diciembre de 2026 (MATLAB R2026b) los siete dieron `OK` en unos dos minutos y medio. La salida está en [`matlab/salida-fase4.md`](matlab/salida-fase4.md). Simulink puede mostrar una advertencia sobre `rpiutils.internal.getLinuxRoot`; se puede ignorar.

## 4. Comparar los números

Están en la ventana de comandos y en `resultado_matlab.txt`. Puede cambiar el último decimal.

| Script | Qué mirar | Valor esperado |
| --- | --- | --- |
| `simular_fase4_discreto` | Radio espectral a 1 ms: PD + G / par calculado / PID | 0.9968 / 0.9683 / 0.9749 |
| `simular_fase4_tres_puntos` | Error al soltar en B y en C con PID (mm) | 0.0663 y 0.0652 |
| `simular_fase4_tabla_clase` | Volante en x = 60, phi = 80 | -41.94 grados |
| `simular_fase4_estacionamiento` | Columna `Exito` | 1 en los cuatro inicios |
| `simular_fase4_simulink` | Error al soltar en B y en C (mm) | 0.0663 y 0.0652 |

## 5. Mostrar que la cara activa el robot

1. Al terminar `correr_todo`, el modelo queda abierto. Si lo cerraste, abre `control_monoarticular.slx` con doble clic en el panel de archivos, desde la carpeta `final_matlab`.
2. En la pestaña **Simulation** pulsa **Run**. El brazo se ve en la figura **Visor 3D**, que puede quedar detrás del modelo: va de A (home) a B y a C en unos 10 s.
3. Doble clic en el bloque **Cara reconocida**, abajo a la izquierda. En **Constant value** cambia `activar` por `0` y pulsa **OK**.
4. Pulsa **Run** otra vez: el brazo se queda quieto en home.
5. Vuelve a escribir `activar` en el bloque. Si MATLAB pregunta al cerrar, no guardes los cambios.

Con la foto de una persona, `python/activar_robot.py` escribe ese 1 o 0 en `activacion.txt`. Los pasos están en la sección 13 del manual.

## 6. Bajar los resultados

```matlab
zip('resultados.zip', {'resultado_matlab.txt', 'control_monoarticular.slx', 'figuras'})
```

Clic derecho sobre `resultados.zip` → **Download**. Si Simulink falló, quita `'control_monoarticular.slx'` de la lista.

## Si algo falla

| Mensaje | Qué hacer |
| --- | --- |
| `Unrecognized function or variable 'correr_todo'` | Falta entrar a la carpeta: `cd final_matlab`. Comprueba con `ls *.m` |
| `new_system` no se reconoce, o falta la licencia de Simulink | La cuenta no incluye Simulink; prueba con la de otro integrante |
| La sesión se cerró por inactividad | Vuelve a entrar, `cd final_matlab` y ejecuta solo los que faltan, por su nombre |
| Cualquier otro `ERROR` | Baja `resultado_matlab.txt`: tiene el mensaje completo y la línea |
