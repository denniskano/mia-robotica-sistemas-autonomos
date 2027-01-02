# Manual: correr el trabajo final en MATLAB Online

Esta guía lleva paso a paso desde bajar los archivos hasta comprobar que MATLAB imprime lo que tiene que imprimir. Al final queda la salida guardada y las cinco figuras listas para el informe.

Para ejecutar todo de una vez, sigue [`GUIA-RAPIDA-MATLAB.md`](GUIA-RAPIDA-MATLAB.md). Este manual explica cada script por separado.

Tiempo: unos 15 minutos la primera vez.

Las secciones 1 a 6 son de la fase 1 (modelo dinámico). La sección 8 agrega el control de la fase 2, la sección 9 la demo animada, la sección 10 el muestreo y el retenedor, y la sección 11 el recorrido de tres puntos; todas reusan la misma carpeta. La sección 12 es el estacionamiento del robot móvil y no depende de las otras.

## 1. Qué hace falta

- Una cuenta de MathWorks con licencia de MATLAB (la de la universidad o la propia). Se entra en <https://matlab.mathworks.com>.
- Un navegador. No hace falta instalar nada.
- Para `simular_fase1` **no hace falta ningún toolbox**.
- Para el modelo simbólico del video (`modelar_3gdl.m`, sección 7) hace falta **Symbolic Math Toolbox**. Para comprobar que la cuenta lo tiene, escribe en la ventana de comandos:

  ```matlab
  license('test', 'Symbolic_Toolbox')
  ```

  Tiene que responder `ans = 1`.

## 2. Bajar los archivos

Hay dos caminos. Elige uno.

**Desde GitHub**

1. Abre el repositorio del grupo. Si el PR más reciente todavía no está aceptado, abre la rama del fork que lo propone: cada una incluye todo lo anterior.
2. Botón verde **Code** → **Download ZIP**.
3. Descomprime el ZIP en tu computadora.

**Desde un clon local**

Si ya tienes el repositorio clonado, actualízalo (`git pull`) y usa esa carpeta.

En los dos casos, los archivos que importan están en `trabajo-final/matlab/`. Son **nueve** archivos `.m`:

| Archivo | Para qué sirve |
| --- | --- |
| `simular_fase1.m` | El script que se corre. Hace las seis comprobaciones |
| `parametros_final.m` | Datos de la Tabla 2 del paper |
| `modelo_dinamico.m` | Calcula D, C y G |
| `par_motor.m` | Dinámica inversa: el par que tiene que hacer el motor |
| `aceleracion.m` | Dinámica directa: la usa `ode45` |
| `energia_total.m` | Energía cinética + gravitatoria + resortes |
| `quintica.m` | Trayectoria articular quíntica |
| `punta_robot.m` | Posición de la punta, ecuaciones (6)–(8) |
| `modelo_paper.m` | La M y la G tal como las imprime el paper, para el contraste |

## 3. Subirlos a MATLAB Online

> **Ojo:** el parcial también tiene una carpeta `matlab/`. Para no mezclar archivos, la fase 1 va en una carpeta propia que se llama `final`.

1. Entra en <https://matlab.mathworks.com> y abre MATLAB.
2. En la ventana de comandos, crea la carpeta y entra en ella:

   ```matlab
   mkdir final
   cd final
   ```

3. En el panel **Current Folder** (a la izquierda) ya tiene que verse la carpeta `final` vacía.
4. Sube los nueve `.m`: arrástralos desde tu computadora al panel **Current Folder**, o usa el botón **Upload** de la pestaña **Home**.
5. Comprueba que están todos:

   ```matlab
   ls *.m
   ```

   Tienen que aparecer los nueve nombres de la tabla.

6. Comprueba que MATLAB encuentra las funciones en esta carpeta:

   ```matlab
   which modelo_dinamico
   ```

   La respuesta tiene que terminar en `/final/modelo_dinamico.m`.

## 4. Ejecutar

Primero activa el registro de la ventana de comandos, para que la salida quede guardada en un archivo:

```matlab
diary salida_fase1.txt
simular_fase1
diary off
```

También puedes abrir `simular_fase1.m` y apretar **Run**, pero así no queda el registro.

Tarda de unos segundos a un minuto: `ode45` corre con tolerancias exigentes. Al terminar se abren cinco figuras (en MATLAB Online aparecen en la pestaña de figuras) y la ventana de comandos cierra con `Figuras guardadas en figuras/`.

## 5. Qué tiene que imprimir

Compara sección por sección. Los números de la izquierda tienen que coincidir en las cifras que se muestran. Donde dice «del orden de», lo que importa es el exponente.

**1. Forma cerrada contra el simbólico**

```text
    0.0248         0         0
         0    0.0298    0.0068
         0    0.0068    0.0030
   max |D - D simbolico|     = 4.4e-05 kg m^2 (el simbolico imprime 4 decimales)
   G = [ 0.0000  0.7542  0.1800] N m, max |dif| = 2.5e-04
   par en reposo = [ 0.6640  1.9162 -1.1480] N m, max |dif| = 2.5e-04
```

Las diferencias de 1e-04 y 1e-05 son normales: el simbólico se comparó con 3 o 4 decimales.

**2. Antisimetría de Ḋ − 2C**

```text
2. max |N + N'| con N = Dpunto - 2C, 20 estados = ...
```

El número tiene que ser menor que `1e-15`. Si sale grande (por ejemplo `1e-03`), C está mal.

**3. Conservación de la energía**

```text
3. Conservacion: E inicial = 2.740616 J, deriva relativa maxima = ...
```

`E inicial` tiene que ser `2.740616`. La deriva relativa tiene que ser menor que `1e-6`. Es la prueba más fuerte de que D, C y G están bien juntas.

**4. Respuesta libre amortiguada**

```text
4. Amortiguado: E de 2.7406 J a 0.1987 J, max aumento entre pasos = ...
```

La energía baja de `2.7406` a cerca de `0.1987` J. El «max aumento» tiene que ser negativo o prácticamente cero (por debajo de `1e-8`): con el amortiguador la energía no puede subir.

**5. Movimiento del ensayo del paper**

```text
5. Movimiento del paper, 2 s
   par inicial = [ 0.000  2.608  0.000] N m
   par final   = [-1.246  1.344 -1.146] N m
   max |tau|   = [ 1.707  2.608  1.600] N m
   par inverso y vuelta por ode45: max |q - q ref| = ...
```

Los tres pares tienen que coincidir. El último error tiene que ser menor que `1e-6` rad.

**6. Contraste con el paper**

```text
6. Contraste con el paper en q = (0.4, 0.7, -0.8) rad
   CoM en M del paper: 0.447 y 0.365 m (eslabones de 0.29 y 0.24 m)
   max |M paper - forma cerrada con CoM en l + X| = ...
   max |G paper - forma cerrada con CoM en l|     = ...
   diag D: nuestra = [0.0248 0.0298 0.0030], paper = [0.0796 0.0991 0.0204] kg m^2
   G:      nuestra = [0.000 0.754 0.180], paper = [0.000 1.134 0.346] N m
   movimiento del paper: max |tau nuestro - tau paper| = [0.077 0.581 0.220] N m
```

Las dos líneas con `...` tienen que ser menores que `1e-15`. Eso prueba que el álgebra del paper es la nuestra con otro centro de masa (ver la sección «Contraste con el modelo del paper» del `LEEME.md`).

### Si algo no coincide

| Síntoma | Causa probable | Qué hacer |
| --- | --- | --- |
| `Unrecognized function or variable 'modelo_dinamico'` | MATLAB no está parado en `final` | `cd final` y volver a correr |
| Falta alguno de los nueve archivos en `ls *.m` | Se subió incompleto | Subir el que falta |
| `which` apunta a otra carpeta (por ejemplo la del parcial) | Hay una función con el mismo nombre en el path | `cd final`; si sigue, `restoredefaultpath` |
| Sección 1 con diferencias mayores que `1e-3` | Se editó `parametros_final.m` | Volver a bajar el archivo del repositorio |
| Sección 2, 3 o 6 con números grandes | Se editó `modelo_dinamico.m` o `modelo_paper.m` | Volver a bajar los archivos |
| Error en `exportgraphics` | Versión de MATLAB anterior a R2020a | MATLAB Online siempre está actualizado; en una instalación vieja, cambiar `exportgraphics` por `saveas` |
| Algún PNG pesa 0 bytes en tu computadora | Se cortó la descarga | Bajar ese PNG otra vez, de a uno. Antes de subirlo, revisar que pese decenas de KB |
| Las figuras salen con fondo negro, en pantalla o en el PNG | Tema oscuro de MATLAB y una copia vieja del script en MATLAB Online | Bajar del repositorio el `simular_fase1.m` y el `simular_fase2_control.m` actuales, reemplazar los de MATLAB Online y volver a correr. Los actuales crean cada figura con tema claro (función `figura_clara` al final del script); en la línea de la primera figura tiene que decir `figura_clara('Name', ...)` |

Si después de eso algo sigue sin coincidir, avisa al grupo con el número de la sección y pega `salida_fase1.txt`.

## 6. Bajar los resultados

En **Current Folder**, dentro de `final`, ahora hay:

- `salida_fase1.txt`: todo lo que se imprimió.
- `figuras/`, con cinco PNG:

| Figura | Qué muestra |
| --- | --- |
| `f1_01_energia_conservada.png` | Deriva de la energía sin amortiguador ni par |
| `f1_02_respuesta_libre.png` | Ángulos y energía con el amortiguador de la Tabla 2 |
| `f1_03_movimiento_paper.png` | Referencia, simulación y par en el ensayo del paper |
| `f1_04_punta_paper.png` | Camino 3D de la punta en ese ensayo |
| `f1_05_contraste_paper.png` | Par con nuestro modelo y con el modelo impreso |

Para bajarlos: clic derecho sobre el archivo o la carpeta → **Download**. Después revisa en tu computadora que cada PNG pese decenas de KB; si alguno pesa 0 bytes, bájalo otra vez.

Para dejarlos en el repositorio, copia el PNG a `trabajo-final/matlab/figuras/` y el texto de `salida_fase1.txt` a `trabajo-final/matlab/salida.md`, como se hizo en el parcial.

## 7. El modelo simbólico del video

`trabajo-clase/modelo-3gdl/modelar_3gdl.m` deriva D, C y G en simbólico. Es el que se explica en el video (`como-hacer-el-video.md`), y la fase 1 se compara contra sus números.

1. Comprueba que tienes Symbolic Math Toolbox (sección 1).
2. Si estás dentro de `final`, sal de ella y crea otra carpeta:

   ```matlab
   cd ..
   mkdir video
   cd video
   ```

3. Sube `modelar_3gdl.m` a `video`, igual que en la sección 3.
4. Córrelo:

   ```matlab
   modelar_3gdl
   ```

   La primera vez tarda: está derivando la matriz de inercia.
5. Tiene que cerrar con:
   - error de la punta contra (6)–(8) en cero o del orden de `1e-16`;
   - `D` igual a la de la sección 1 de arriba;
   - `G` = `0`, `0.754`, `0.180`;
   - par en reposo = `0.664`, `1.916`, `-1.148`;
   - `D simetrica: max |D-D'| = 0`.

Si el par en reposo sale `1.2`, `2.854`, `-2.22`, es la versión vieja del archivo, la que tenía el error de la rigidez `k`. Baja la versión corregida (PR #3).

## 8. La fase 2: control

`simular_fase2_control` corre la tarea de pick and place con los dos controladores (PD + gravedad y par calculado) y la carga de 0,04 kg. Tampoco necesita toolboxes.

1. Deja en la carpeta `final` los nueve `.m` de la fase 1 (secciones 2 y 3). La fase 2 usa `parametros_final`, `modelo_dinamico`, `par_motor`, `aceleracion`, `quintica` y `punta_robot`.
2. Sube a la misma carpeta los diez `.m` de la fase 2, que también están en `trabajo-final/matlab/`:

   | Archivo | Para qué sirve |
   | --- | --- |
   | `simular_fase2_control.m` | El script que se corre |
   | `tarea_pick_and_place.m` | Puntos de paso, tiempos y obstáculo |
   | `inversa_geometrica.m` | Inversa de cada punto de paso (codo abajo) |
   | `referencia_tarea.m` | Quíntica por tramo de la tarea |
   | `con_carga.m` | Suma la carga al eslabón 3 (Steiner) |
   | `ley_pd_g.m` | Controlador PD + gravedad |
   | `ley_par_calculado.m` | Controlador de par calculado |
   | `simular_lazo.m` | Lazo digital a 1 kHz con saturación y Runge–Kutta 4 |
   | `en_carga.m` | Indica si la pinza lleva la pieza en cada instante (la usa `simular_lazo`) |
   | `metricas_control.m` | Errores, par máximo, saturación y energía |

3. Comprueba que están los diecinueve:

   ```matlab
   ls *.m
   ```

4. Ejecuta con registro:

   ```matlab
   diary salida_fase2.txt
   simular_fase2_control
   diary off
   ```

   Tarda de unos segundos a un par de minutos: son dos simulaciones de 8500 pasos.

5. La tabla tiene que coincidir con esta en las cifras que se muestran (es la misma que imprime `python/fase2_control.py`):

   ```text
   Metrica                                    PD + G  Par calculado
   RMSE error articular (deg)                 2.4546         0.3223
   Max error articular (deg)                 10.0303         0.9850
   RMSE error punta (mm)                     23.9851         2.5914
   Max error punta (mm)                      64.4303         4.4061
   Error punta al soltar (mm)                 7.2346         3.3231
   Max |tau1| (N m)                           1.6497         1.8230
   Max |tau2| (N m)                           3.3815         3.3924
   Max |tau3| (N m)                           2.7480         2.9408
   Tiempo saturado (%)                        0.0000         0.0000
   Energia (J)                                5.6428         5.4847
   ```

   Diferencias en el cuarto decimal pueden aparecer por el redondeo de MATLAB. Si el par calculado da unos 30 mm de error máximo de la punta, el script es anterior al ajuste de ganancias: tiene que decir `ganancias_control(p, tarea, 40, 1)`.

6. Se abren cuatro figuras, que quedan en `figuras/`:

   | Figura | Qué muestra |
   | --- | --- |
   | `f2_01_error_articular.png` | Error de cada articulación con los dos controladores |
   | `f2_02_punta_3d.png` | Camino de la punta, puntos de paso y caja del obstáculo |
   | `f2_03_par.png` | Par de cada motor y el límite de ±5 N·m |
   | `f2_04_error_punta.png` | Error de la punta; la carga actúa entre las líneas verticales |

7. Baja `salida_fase2.txt` y los cuatro PNG como en la sección 6, y déjalos en `trabajo-final/matlab/salida-fase2.md` y `trabajo-final/matlab/figuras/`.

Las dos redes neuronales (la inversa y la identificación de la dinámica) sólo están en Python: ver `LEEME.md`, sección «Correr la fase 2».

## 9. La demo animada

`demo_pick_and_place` anima los dos brazos lado a lado, con PD + gravedad y con par calculado, sobre la tarea con la carga. Es la demo para mostrar en vivo en la exposición.

1. Tienen que estar en `final` los diecinueve `.m` de las secciones 3 y 8.
2. Sube `demo_pick_and_place.m`, que está en `trabajo-final/matlab/`.
3. Ejecuta:

   ```matlab
   demo_pick_and_place
   ```

   Primero simula los dos controladores (unos segundos) y después se abre una figura con los dos brazos. La animación dura 8,5 s. La pieza roja reposa en A, viaja con la pinza y queda donde la pinza la soltó. El título de cada brazo muestra el tiempo y el error de la punta.
4. Al terminar, la ventana de comandos tiene que mostrar:

   ```text
   Figura guardada en figuras/f3_demo_matlab.png
   PD + G         pieza a 5.8 mm de B
   Par calculado  pieza a 1.9 mm de B
   ```

   Si usaste `guardar = true`, antes aparece también `Video guardado en demo_pick_and_place.avi`.
5. `figuras/f3_demo_matlab.png` es el último cuadro de la animación, con la pieza ya soltada. Bájalo como en la sección 6 y súbelo a `trabajo-final/matlab/figuras/`.

**Opciones**, al principio del archivo:

- `velocidad = 0.5` la pasa en cámara lenta.
- `guardar = true` escribe además `demo_pick_and_place.avi` en `final`, en vez de mostrar la animación en tiempo real. Usa Motion JPEG, que sí funciona en MATLAB Online. Bájalo como en la sección 6.

Si la animación se ve a saltos en el navegador, es MATLAB Online dibujando. Usa `guardar = true` y muestra el video.

La versión en Python (`python/demo.py`) muestra además el controlador con acción integral y la red, sobre la planta con desajuste y con ruido de sensores. Ya está renderizada en `trabajo-final/demo/pick_and_place.mp4`.

## 10. La parte discreta y el retenedor

`simular_fase4_discreto` hace con el brazo lo mismo que `Softsensor1.m` de la Clase 11: linealiza el modelo, lo discretiza con retenedor de orden cero (lo que hace `c2d`) y estudia el lazo cerrado en el plano z. Después barre el periodo de muestreo sobre la tarea no lineal. Solo usa MATLAB base: la discretización sale de `expm`. Si la cuenta tiene Control System Toolbox, además la compara con `c2d`.

1. Tienen que estar en `final` los diecinueve `.m` de las secciones 3 y 8. La versión nueva de `simular_lazo.m` acepta un séptimo argumento, `periodo`; vuelve a subirla.
2. Sube `simular_fase4_discreto.m`, que está en `trabajo-final/matlab/`.
3. Ejecuta con registro:

   ```matlab
   diary salida_fase4.txt
   simular_fase4_discreto
   diary off
   ```

   Tarda uno o dos minutos: el barrido corre diez simulaciones de la tarea.
4. Los números tienen que coincidir con `python/fase4_discreto.py` (`python/resultados/discreto.json`):

   ```text
   1. Modelo lineal en home: polos de la planta sola (1/s): [-505.5 -240.3 -56.32 -1.284 -1.281 -0.708]

      Lazo cerrado a T = 1 ms (home, sin carga): radio espectral max |z|
                           |z| max    |z| retardo       T lim (ms)  T lim ret. (ms)
   PD + G                   0.9968         0.9968             27.6             18.2
   Par calculado            0.9683         0.9768             78.1             36.8
   Par calculado PID        0.9749         0.9786             16.1              6.7
   ```

   Con Control System Toolbox aparece además una línea `c2d de MATLAB contra Van Loan` con diferencias del orden de 1e-15. El barrido tiene que dar, en milímetros:

   | T (ms) | 1 | 10 | 20 | 40 | 80 |
   | --- | --- | --- | --- | --- | --- |
   | PD + G | 64,4 | 64,9 | 65,4 | 67,7 | 100,4 |
   | Par calculado | 4,4 | 4,5 | 5,7 | 7,6 | 28,8 |

5. Las figuras quedan en `figuras/f4_01_plano_z.png` y `figuras/f4_02_radio_espectral.png`. Bájalas como en la sección 6.

El barrido no lineal de este script cubre PD + G y par calculado; el del PID se corre en Python. El análisis lineal sí incluye los tres.

## 11. El recorrido de tres puntos

`simular_fase4_tres_puntos` hace el recorrido A → B → C (A es home) con PD + gravedad, par calculado y PID no lineal, y al final anima el robot con el PID.

1. Tienen que estar en `final` los diecinueve `.m` de las secciones 3 y 8. Si ya tenías subido `simular_lazo.m`, vuelve a subirlo: cambió.
2. Sube estos tres, que están en `trabajo-final/matlab/`:

   | Archivo | Para qué sirve |
   | --- | --- |
   | `simular_fase4_tres_puntos.m` | El script que se corre |
   | `tarea_tres_puntos.m` | Puntos, tiempos y viajes de la pieza |
   | `ley_par_calculado_pid.m` | El PID no lineal (par calculado con integral) |

3. Ejecuta:

   ```matlab
   simular_fase4_tres_puntos
   ```

   Son tres simulaciones de 10 000 pasos; puede tardar un par de minutos. Después se abre la animación, que dura 10 s.
4. La tabla tiene que coincidir con esta, que es la que imprime `python/fase4_tres_puntos.py`. Pueden aparecer diferencias en el cuarto decimal:

   ```text
   Metrica                                  PD + G      Par calculado  Par calculado PID
   RMSE error punta (mm)                   21.5545             3.1757             0.1695
   Max error punta (mm)                    45.7654             4.8120             1.3989
   Error al soltar en B (mm)                7.0241             3.3231             0.0663
   Error al soltar en C (mm)                7.7829             3.1316             0.0652
   Max |tau1| (N m)                         2.5564             2.6752             2.6729
   Max |tau2| (N m)                         3.1344             3.1385             3.1385
   Max |tau3| (N m)                         2.9340             3.1077             3.0916
   Tiempo saturado (%)                      0.0000             0.0000             0.0000
   Energia (J)                              5.9694             5.8535             5.7896
   ```

5. Quedan dos figuras en `figuras/`: `f4_tres_puntos_recorrido.png` y `f4_tres_puntos_demo.png`. Bájalas junto con la tabla, como en la sección 6.

`animacion = false`, al principio del archivo, omite la animación.

## 12. El estacionamiento del robot móvil (lógica difusa)

Son dos scripts, cada uno en un solo archivo: no necesitan los demás `.m` ni el Fuzzy Logic Toolbox. Usan la misma tabla de 7 × 7, con salidas de 0 a 6.

1. Sube `simular_fase4_tabla_clase.m` y `simular_fase4_estacionamiento.m`, que están en `trabajo-final/matlab/`, a la carpeta `final`.
2. Ejecuta el ejercicio de clase:

   ```matlab
   simular_fase4_tabla_clase
   ```

   Tiene que imprimir:

   ```text
   Inferencia en x = 60, phi = 80 grados
     SI phi es RV Y x es RC ENTONCES delta es 0 NB   (fuerza 0.372)
     SI phi es VE Y x es RC ENTONCES delta es 1 NM   (fuerza 0.500)
     delta = -41.94 grados

       x0     y0   phi0   meta      error x      error phi
       20     20      0     50      -0.4266         2.0000
       80     30    200     50       0.4669        -2.0000
       30     20    270     50       0.1894        -2.0000
       70     20     90     50      -0.5638         2.0000

   Figura guardada en figuras/f4_tabla_clase.png
   ```

3. Ejecuta el robot con medidas, choques y correcciones:

   ```matlab
   simular_fase4_estacionamiento
   ```

   Tiene que imprimir:

   ```text
   Inferencia en x = 0.20 m, fi = -20 grados
     SI fi es RV Y -x es LEC ENTONCES delta es 5 PM   (fuerza 0.133)
     SI fi es RV Y -x es LC ENTONCES delta es 2 NS   (fuerza 0.851)
     SI fi es VE Y -x es LEC ENTONCES delta es 6 PB   (fuerza 0.133)
     SI fi es VE Y -x es LC ENTONCES delta es 5 PM   (fuerza 0.149)
     centroide: delta = 20.00 grados

   Inicio                    Exito   Choque  Correcciones   Tiempo (s)   Error x (mm)
   x = 1.0, fi = 0               1        0             0        19.65         1.9623
   x = -1.2, fi = -120           1        0             1        49.15         1.7683
   x = 0.6, muy cerca            1        0             1        30.60         3.1415
   de frente a la cochera        1        0             0        23.75         5.7015

   Figuras guardadas en figuras/
   ```

   Los números salen de la versión en Python; si la última cifra de una columna cambia en una unidad, es redondeo.

4. Las figuras quedan en `figuras/`: `f4_tabla_clase.png` (particiones y maniobras del ejercicio de clase), `f4_estacionamiento.png` (azul en reversa, naranja hacia adelante) y `f4_superficie_difusa.png` (el ángulo del volante para cada posición y orientación).
5. Para probar otra posición inicial, cambia una fila de `inicios`: x, y en metros y el ángulo en radianes. Para probar otra tabla, cambia las celdas de `tabla` (números de 0 a 6).

## 13. El control en Simulink

`simular_fase4_simulink` arma el modelo `control_monoarticular.slx` bloque por bloque, lo simula y muestra el brazo en 3D mientras va de A (home) a B y a C. Necesita Simulink, que viene en MATLAB Online si la licencia lo incluye. Para saberlo, ejecuta `ver simulink`: tiene que aparecer la versión.

Se ejecutó en MATLAB R2026b el 29 de diciembre de 2026 y dio estos números ([salida](matlab/salida-fase4.md)). Puede mostrar una advertencia sobre `rpiutils.internal.getLinuxRoot`: es de la instalación de MATLAB Online y no cambia el resultado.

1. Tienen que estar en `final` los archivos de las secciones 3, 8 y 11.
2. Sube estos dos, que están en `trabajo-final/matlab/`:

   | Archivo | Para qué sirve |
   | --- | --- |
   | `simular_fase4_simulink.m` | El script que se corre: crea el modelo y lo simula |
   | `dibujar_brazo.m` | El visor 3D, que llama el modelo |

3. Ejecuta:

   ```matlab
   simular_fase4_simulink
   ```

   La primera vez tarda más, porque Simulink compila los bloques MATLAB Function.
4. Tiene que imprimir (pueden aparecer diferencias en el cuarto decimal):

   ```text
   No hay activacion.txt: se usa activar = 1
   Ganancias: Kp = 4800 1/s^2, Kd = 120 1/s, Ki = 64000 1/s^3
   Equivalentes en par en home, D(i,i) Kp: 25.831, 107.165, 14.544 N m/rad

   Modelo guardado en control_monoarticular.slx

   RMSE error punta (mm)                  0.1695
   Max error punta (mm)                   1.3989
   Error al soltar en B (mm)              0.0663
   Error al soltar en C (mm)              0.0652
   Max |tau| (N m)                        2.6729     3.1385     3.0916

   Figuras guardadas en figuras/
   ```

   Son los mismos números de la columna "Par calculado PID" de la sección 11.
5. Baja `control_monoarticular.slx`, que es parte de la entrega, y las dos figuras de `figuras/`: `f4_simulink.png` y `f4_simulink_modelo.png` (el diagrama).

Para mostrarlo en la exposición, abre `control_monoarticular.slx` y pulsa **Run**: los demás `.m` tienen que estar en la misma carpeta. Doble clic en **PID no lineal** muestra los tres PID, uno por articulación; doble clic en **Cinematica directa** muestra las matrices de Denavit-Hartenberg.

### La cara activa el robot

El bloque **Cara reconocida** recibe el resultado del reconocimiento: con 1 el robot hace el recorrido, con 0 se queda en home.

1. En la computadora, `python trabajo-final/python/activar_robot.py FOTO.jpg` escribe `trabajo-final/matlab/activacion.txt` con 1 si reconoció a un integrante y 0 si no.
2. Sube `activacion.txt` a la carpeta de los `.m` y vuelve a ejecutar `simular_fase4_simulink`. La primera línea que imprime es el valor leído. Sin ese archivo usa 1.
3. Con 0 imprime `Cara no reconocida: el robot se queda en home` y el movimiento de la punta, que tiene que ser casi cero.

También se puede mostrar sin el archivo: en el modelo abierto, doble clic en **Cara reconocida**, cambia el valor a 0 y pulsa **Run**.

Al principio del script, `visor = false` quita el dibujo 3D y `tiempo_real = false` simula lo más rápido posible.
