# Trabajo final — desarrollo

Mismo robot del parcial: el brazo de 3 GDL de Ramzy, Hammad y Maged (2024), con los parámetros de la Tabla 2. Esta carpeta lleva el trabajo final por fases. La fase 1 deja el modelo dinámico integrado, simulado y validado, en MATLAB y en Python. La fase 2 agrega el control dinámico sobre una tarea de pick and place y dos aplicaciones de redes neuronales. La fase 3 evalúa la robustez de los controladores y deja una demo animada. La fase 4 agrega el recorrido de tres puntos A → B → C, que se activa con la cara de un integrante, el análisis del lazo discreto con retenedor, una red reentrenada con robots sorteados, el estacionamiento de un robot móvil con lógica difusa y una cámara simulada que ubica la pieza.

## Fase 1: modelo dinámico

\[
\tau = D(q)\,\ddot q + C(q,\dot q)\,\dot q + G(q) + k\,q + c\,\dot q
\]

Es el modelo de Lagrange de `trabajo-clase/modelo-3gdl/modelar_3gdl.m`, simplificado a forma cerrada para poder simular rápido y generar datos para la IA sin Symbolic Math Toolbox:

\[
\begin{aligned}
D_{11} &= I_{1yy} + m_1 Z_1^2 + I_{2xx} s_2^2 + I_{2yy} c_2^2 + m_2 X_2^2 c_2^2 + I_{3xx} s_{23}^2 + I_{3yy} c_{23}^2 + m_3 (l_2 c_2 + X_3 c_{23})^2 \\
D_{22} &= I_{2zz} + m_2 X_2^2 + I_{3zz} + m_3 (l_2^2 + X_3^2 + 2 l_2 X_3 c_3) \\
D_{23} &= I_{3zz} + m_3 (X_3^2 + l_2 X_3 c_3), \qquad D_{33} = I_{3zz} + m_3 X_3^2, \qquad D_{12} = D_{13} = 0 \\
G &= g\,\big[\,0,\; m_2 X_2 c_2 + m_3 (l_2 c_2 + X_3 c_{23}),\; m_3 X_3 c_{23}\,\big]^T
\end{aligned}
\]

\(C\) sale de los símbolos de Christoffel con las derivadas de \(D\). \(D\) no depende de \(q_1\), y \(G_1 = 0\) porque la primera articulación es vertical.

### MATLAB

Para correr todos los scripts de una vez: [`GUIA-RAPIDA-MATLAB.md`](GUIA-RAPIDA-MATLAB.md) (`correr_todo`). La guía paso a paso, con la salida esperada número por número y qué hacer si algo no coincide, está en [`MANUAL-MATLAB.md`](MANUAL-MATLAB.md). En corto: en MATLAB Online, sube los `.m` de `matlab/` a una carpeta propia y, desde esa carpeta, ejecuta:

```matlab
simular_fase1
```

No hace falta ningún toolbox. El script imprime las comprobaciones y guarda cinco figuras en `matlab/figuras/`.

| Archivo | Qué hace |
| --- | --- |
| `parametros_final.m` | Tabla 2, supuestos y límites |
| `modelo_dinamico.m` | \(D\), \(C\), \(G\) y \(\partial D/\partial q\) |
| `par_motor.m` | Dinámica inversa |
| `aceleracion.m` | Dinámica directa, para `ode45` |
| `energia_total.m` | Cinética + gravitatoria + resortes |
| `quintica.m`, `punta_robot.m` | Referencia articular y punta, ecuaciones (6)–(8) |
| `modelo_paper.m` | \(M\) del Apéndice A y \(G\) de la ecuación (22), tal como las imprime el paper |
| `simular_fase1.m` | Las seis comprobaciones y las figuras |

Lo que tiene que imprimir, si el modelo está bien:

1. \(D\), \(G\) y el par en reposo en \(q = (0{,}4;\ 0{,}7;\ -0{,}8)\) rad iguales al simbólico: \(D_{11} = 0{,}0248\), \(D_{22} = 0{,}0298\), \(D_{23} = 0{,}0068\), \(D_{33} = 0{,}0030\); \(G = (0;\ 0{,}754;\ 0{,}180)\) N·m; par en reposo \((0{,}664;\ 1{,}916;\ -1{,}148)\) N·m. Las diferencias son del orden de \(10^{-5}\), porque el simbólico imprime cuatro decimales.
2. \(\dot D - 2C\) antisimétrica: del orden de \(10^{-16}\).
3. Sin amortiguamiento ni par, la energía constante: deriva relativa muy por debajo de \(10^{-6}\).
4. Con el amortiguador de la Tabla 2, la energía baja y nunca sube.
5. Movimiento del ensayo del paper (\(q_1\) de 0° a −43°, \(q_2\) de 90° a 16°, \(q_3\) de 0° a −45°), con una quíntica de 2 s: par inicial \((0;\ 2{,}608;\ 0)\), par final \((-1{,}246;\ 1{,}344;\ -1{,}146)\), \(\max|\tau| = (1{,}707;\ 2{,}608;\ 1{,}600)\) N·m. El par inverso, metido en `ode45`, devuelve la referencia con un error muy pequeño.
6. Contraste con el paper: la \(M\) impresa coincide con la forma cerrada usando el centro de masa en \(l + X\), y la \(G\) impresa coincide usando el centro de masa en \(l\). Las dos diferencias quedan en el redondeo de la máquina, por debajo de \(10^{-15}\). Los números de la comparación están en la sección siguiente.

### Contraste con el modelo del paper

El docente pide que el resultado coincida con lo que reporta el paper. El paper usa **dos centros de masa distintos para el mismo eslabón**:

| Dónde | CoM del eslabón 2 | CoM del eslabón 3 |
| --- | --- | --- |
| \(M\), Apéndice A (A1), (A5), (A6), (A9) | \(l_2 + X_2 = 0{,}447\) m | \(l_3 + X_3 = 0{,}365\) m |
| \(G\), ecuación (22), y potencial (15) | \(l_2 = 0{,}29\) m (punta) | \(l_3 = 0{,}24\) m (punta) |
| Este modelo | \(X_2 = 0{,}157\) m | \(X_3 = 0{,}125\) m |

Con los \(X\) de la Tabla 2, el centro de masa de \(M\) cae fuera de los eslabones, que miden 0,29 y 0,24 m. El de \(G\) cae en la punta, donde no hay masa concentrada: el paper da centros de masa y tensores, no cargas puntuales. Un mismo cuerpo no puede tener dos centros de masa. Por eso este modelo usa \(X\) medido desde la articulación anterior, el único que cae sobre el eslabón y que es el mismo en \(D\) y en \(G\).

Las pruebas `TestContraElPaper` y la sección 6 de `simular_fase1` demuestran que el álgebra del paper es exactamente la de este modelo, con su centro de masa en lugar del nuestro. La diferencia no está en el método: está en dónde se pone la masa.

Lo que cambia, en \(q = (0{,}4;\ 0{,}7;\ -0{,}8)\) rad:

| | Este modelo | Modelo impreso |
| --- | --- | --- |
| diag \(D\), kg·m² | \((0{,}0248;\ 0{,}0298;\ 0{,}0030)\) | \((0{,}0796;\ 0{,}0991;\ 0{,}0204)\) |
| \(G\), N·m | \((0;\ 0{,}754;\ 0{,}180)\) | \((0;\ 1{,}134;\ 0{,}346)\) |

En el movimiento del ensayo, \(\max|\tau_{\text{propio}} - \tau_{\text{paper}}| = (0{,}077;\ 0{,}581;\ 0{,}220)\) N·m.

Erratas del Apéndice A que se leen así:

- (A1) empieza con \(I_{2yy}\), que ya aparece multiplicado por \(C_2^2\). Se lee \(I_{1yy}\), el momento del eslabón 1 respecto del eje vertical. Su término \(m_1 Z_3^2\) se lee \(m_1 Z_1^2\).
- (A8): \(M_{32}\) no es dimensionalmente correcta (masa por largo, no por largo al cuadrado). Se usa \(M_{32} = M_{23}\), porque \(M\) es simétrica.
- (A4): \(M_{21}\) imprime \(2Y_2C_2\) donde \(M_{12}\) dice \(2Y_2Z_2C_2\). Con \(Y_2 = Z_2 = 0\) no cambia nada.

Con el ensayo dinámico no se puede comparar número a número: el paper reporta errores contra su banco (0,63°, 1,06° y 1,27° de error angular medio), pero no publica las curvas medidas.

### Python

```powershell
python -m unittest discover -s trabajo-final/python -v
```

Necesita numpy, y matplotlib para las figuras (`python/requirements.txt`). `python/dinamica.py` es la misma forma cerrada, y la usan las fases de control e IA para generar datos. Las pruebas de `test_dinamica.py` comparan contra oráculos independientes de esa forma cerrada:

- los números del simbólico de `modelar_3gdl.m`;
- una cadena Denavit–Hartenberg con jacobianos por diferencias centrales;
- la punta que imprime el parcial en `trabajo-parcial-desarrollo/matlab/salida.md`;
- las propiedades físicas: \(D\) simétrica y definida positiva, \(\dot D - 2C\) antisimétrica, energía conservada sin amortiguamiento y decreciente con él;
- el par inverso del movimiento del paper, integrado con Runge–Kutta 4, que vuelve a la referencia;
- la \(M\) y la \(G\) transcritas del paper, que coinciden con la forma cerrada cuando se usa el centro de masa del paper.

## Fase 2: control dinámico e IA

### Tarea

Pick and place con un obstáculo en el medio: home → sobre A → A (agarra 0,04 kg) → sobre A → sobre B → B (suelta) → sobre B → home. A = (0,32; 0,18; 0,06) m y B = (0,32; −0,18; 0,06) m. El traslado va a z = 0,22 m, por encima de la caja del obstáculo (x de 0,20 a 0,45 m, |y| < 0,05 m, z < 0,15 m). Cada tramo es una quíntica articular entre las inversas geométricas de los puntos (codo abajo), con velocidad y aceleración nulas en los extremos. Dura 8,5 s. La carga se modela como una masa puntual en la punta, fusionada al eslabón 3 con Steiner.

El lazo es digital: el par se calcula cada 1 ms, se satura a ±5 N·m y queda constante durante el paso (retenedor de orden cero), mientras Runge–Kutta 4 integra la planta. La sección «Fase 4: lazo discreto y retenedor» lo analiza en el plano z.

### Controladores

**PD + gravedad.** \(\tau = K_p e + K_d \dot e + G(q) + k\,q\), con \(e = q_d - q\). Con \(V = \tfrac12 \dot q^T D \dot q + \tfrac12 e^T K_p e\) y la antisimetría de \(\dot D - 2C\) se obtiene \(\dot V = -\dot q^T (K_d + c)\,\dot q \le 0\) para una referencia fija. Por LaSalle, el error converge a cero. Sólo garantiza regulación: en seguimiento no compensa la inercia ni Coriolis.

**Par calculado.** \(\tau = D(q)\,(\ddot q_d + K_d \dot e + K_p e) + C\dot q + G + k\,q + c\,\dot q\). Con el modelo exacto, el error cumple \(\ddot e + K_d \dot e + K_p e = 0\): es lineal y desacoplado.

**Ganancias.** \(K_p = \omega_n^2\) y \(K_d = 2\zeta\omega_n\), con \(\zeta = 1\) para amortiguamiento crítico, sin sobrepico. En PD + G se multiplican por \(\operatorname{diag} D(q_\text{home})\). El valor \(\omega_n = 40\) rad/s sale de un barrido de 15 a 80 rad/s sobre la tarea con carga: es el menor con el que el par calculado nominal, que no conoce la carga, deja la punta a menos de 5 mm de la referencia.

| \(\omega_n\) (rad/s) | 15 | 25 | 40 | 60 | 80 |
| --- | --- | --- | --- | --- | --- |
| Par calculado, error máx. de la punta (mm) | 30,3 | 11,2 | 4,4 | 2,0 | 1,1 |
| PD + G, error máx. de la punta (mm) | 210,7 | 130,0 | 64,4 | 30,9 | 17,7 |

El par máximo casi no cambia, porque lo domina la prealimentación, y nunca satura. El muestreo de 1 kHz es 157 veces \(\omega_n/2\pi\).

Resultados sobre la planta nominal con carga (`python/fase2_control.py` y `matlab/simular_fase2_control.m` imprimen la misma tabla):

| Métrica | PD + G | Par calculado |
| --- | --- | --- |
| RMSE del error articular (°) | 2,45 | 0,32 |
| Máx. error articular (°) | 10,03 | 0,99 |
| RMSE del error de la punta (mm) | 23,99 | 2,59 |
| Máx. error de la punta (mm) | 64,43 | 4,41 |
| Error de la punta al soltar en B (mm) | 7,23 | 3,32 |
| Máx. \|τ\| (N·m) | 1,65 / 3,38 / 2,75 | 1,82 / 3,39 / 2,94 |
| Tiempo saturado | 0 % | 0 % |
| Energía ∫\|τ·q̇\| dt (J) | 5,64 | 5,48 |

### IA A: cinemática inversa con una red

`python/ik_red.py` entrena una MLP 3-64-64-3, escrita en numpy (`python/mlp.py`), con 20 000 puntos de la rama codo abajo. Sobre 4000 puntos de prueba:

| Métrica | Valor |
| --- | --- |
| Error de la punta: media / p95 / máx. (mm) | 3,96 / 7,39 / 17,05 |
| Error articular medio (°) | 0,52 |
| Tiempo por consulta: red / geométrica (µs) | 18,2 / 14,0 |
| Iteraciones de DLS desde q_home / desde la red | 28,5 / 10,2 |
| Fallas de DLS desde q_home / desde la red | 232 / 38 |

La red sola no alcanza para agarrar: su error es de milímetros, y la inversa geométrica es más rápida. Su valor está en sembrar los mínimos cuadrados amortiguados (DLS): con la red como punto de partida, DLS converge en un tercio de las iteraciones y falla seis veces menos. En los cuatro puntos de la tarea, la red queda a 2,8–4,5 mm y el híbrido a menos de 1e-9 mm. Las 38 fallas del híbrido tienen todas el codo casi extendido (|q3| < 1,1°, en el borde del espacio de trabajo): ahí el jacobiano es casi singular (número de condición mediano ≈ 400, contra ≈ 4 en el resto) y DLS se detiene con un residuo de unos 0,15 µm, por encima de la tolerancia de 1 nm que cuenta como falla. Es lo que se espera de DLS cerca de una singularidad.

### IA B: identificación del residuo de la dinámica

La planta "real" difiere del modelo: \(k \times 0{,}7\), \(c \times 1{,}4\) y fricción de Coulomb \(0{,}05 \tanh(\dot q / 0{,}01)\) N·m, además de la carga. Con esta planta, el par calculado nominal pierde casi toda su ventaja (57 mm de error máximo).

`python/identificacion.py` genera 60 trayectorias multiseno de 10 s a 50 Hz dentro de la región de operación (q1 ∈ [−90°, 90°], q2 ∈ [−30°, 90°], q3 ∈ [−120°, 30°]), la mitad con la carga. Una MLP 10-64-64-3 aprende el residuo \(\Delta\tau = \tau_\text{real} - \tau_\text{nominal}\) a partir de \((q, \dot q, \ddot q, \text{pinza})\), con ruido de medición de 0,01 N·m. En trayectorias nuevas, su RMSE es de 0,005–0,008 N·m, frente a una dispersión del residuo de 0,38–0,57 N·m. Después se suma como prealimentación en el par calculado, con \(\ddot q_d\) en lugar de \(\ddot q\) y la pinza activa entre el agarre y la suelta.

Error de la punta sobre la planta real, en mm (`python/fase2_identificacion.py`):

| Escenario | PD + G (máx.) | Par calculado (máx.) | Par calculado + MLP (máx.) | Par calculado + MLP (RMSE) |
| --- | --- | --- | --- | --- |
| Tarea, carga 0,04 kg (la del entrenamiento) | 100,1 | 56,6 | 0,95 | 0,38 |
| Tarea, carga 0,06 kg | 101,3 | 58,2 | 2,23 | 1,23 |
| Tarea, carga 0,02 kg | 98,9 | 55,0 | 2,82 | 1,49 |
| Movimiento del paper, sin carga | 139,5 | 25,5 | 11,93 | 3,09 |

La red generaliza a masas que no vio y a un movimiento que no es de la tarea. En el movimiento del paper el pico de 12 mm ocurre en t = 0,55 s, con q2 ≈ 78°, cerca del borde superior de la región de entrenamiento (q2 = 90°), donde el multiseno casi no muestrea. El error supera 3 mm sólo entre t = 0,31 s y t = 0,68 s; en el resto queda por debajo. Es la limitación esperable de un modelo aprendido: interpola bien y extrapola mal.

### Correr la fase 2

```powershell
python trabajo-final/python/fase2_control.py
```

```powershell
python trabajo-final/python/fase2_ik_red.py
```

```powershell
python trabajo-final/python/fase2_identificacion.py
```

Las dos últimas entrenan las redes con semilla fija (1–4 min cada una) y regeneran `python/modelos/`, `python/resultados/` y `python/figuras/`. El control también corre en MATLAB: ver `MANUAL-MATLAB.md`.

## Fase 3: evaluación de robustez y demo

### Planteamiento

La IA B mejora el par calculado sobre **un** robot: el que se identificó. Un robot real nunca es exactamente ese, porque tiene tolerancias de fabricación, la fricción cambia con el uso, la carga varía y los sensores miden con ruido. La fase 3 mide qué controlador sigue cumpliendo la tarea en esas condiciones.

`python/robustez.py` sortea 100 robots alrededor de la planta real de la IA B:

| Variable | Variación |
| --- | --- |
| Masa e inercia de cada eslabón | ±10 % (un factor por eslabón) |
| Rigidez \(k\) y amortiguamiento \(c\) de cada articulación | ±20 % |
| Fricción de Coulomb | 0,02 a 0,08 N·m |
| Carga | 0 a 0,08 kg |
| Encoder | 12 bits: ruido de σ = 0,025° (0,088°/√12) |
| Velocidad | Diferencias de la posición medida, con un pasa bajos de 20 Hz |
| Retardo | 1 ms entre la medición y el par |

Un agarre es **exitoso** si la punta suelta la pieza a menos de 5 mm de B, nunca entra al obstáculo y el par no satura más del 5 % del tiempo. La red se usa tal como salió de la fase 2, sin reentrenar.

### Dos controladores nuevos

Una prueba previa con 5 robots mostró dos debilidades del par calculado con la red de la fase 2:

- **La red no tolera que cambie la rigidez.** Un ±20 % en \(k\) son unos 0,3 N·m que nadie compensa. La realimentación del par calculado actúa en aceleración, así que su rigidez efectiva en la articulación 3 es apenas \(K_p D_{33} \approx 4{,}8\) N·m/rad: el error sube de 0,2 mm a 13 mm. Es un problema serio porque el robot del paper es, justamente, de rigidez variable.
- **La red amplifica el ruido**, porque recibe la velocidad medida: su término de fricción, \(\tanh(\dot q / 0{,}01)\), cambia de signo con el ruido.

Por eso se evaluaron dos controladores más:

**Par calculado PID.** Agrega acción integral (el PID no lineal de la semana 10): \(a = \ddot q_d + K_d \dot e + K_p e + K_i \int e\,dt\). Con el modelo exacto, el error cumple \(\dddot e + K_d \ddot e + K_p \dot e + K_i e = 0\). Con \(K_d = 3\omega_n\), \(K_p = 3\omega_n^2\) y \(K_i = \omega_n^3\), los tres polos quedan en \(-\omega_n\) (de \((s + \omega_n)^3\)), sin sobrepico. La integral anula el error permanente de un desajuste lento. Para que no se acumule mientras el motor satura (windup), deja de integrar en esos pasos (`control.ley_par_calculado_pid`).

**Par calculado PID + red deseada.** La red recibe la referencia \((q_d, \dot q_d, \ddot q_d)\) en lugar de la medición (`identificacion.compensacion_deseada`). Así el ruido del sensor no entra en la prealimentación.

### Resultados

Monte Carlo de 100 robots (`python/fase3_robustez.py`):

| Controlador | Éxito | Error al soltar: mediana / p95 (mm) | Error máximo de la punta: mediana / p95 (mm) | Saturación máxima |
| --- | --- | --- | --- | --- |
| PD + G | 0 % | 25,2 / 46,0 | 99,8 / 111,7 | 0 % |
| Par calculado | 0 % | 41,6 / 62,9 | 57,3 / 76,6 | 0 % |
| Par calculado + red (fase 2) | 24 % | 10,6 / 24,1 | 17,5 / 60,6 | 25 % |
| Par calculado PID | **100 %** | 0,74 / 1,30 | 8,9 / 14,2 | 0 % |
| **Par calculado PID + red deseada** | **100 %** | **0,27 / 0,50** | **1,7 / 3,8** | 0 % |

Sensibilidad al encoder, sobre la planta real (error al soltar en mm / variación media del par por paso en N·m):

| Controlador | σ = 0° | 0,01° | 0,025° (12 bits) | 0,05° |
| --- | --- | --- | --- | --- |
| PD + G | 24,59 / 0,002 | 24,58 / 0,050 | 24,57 / 0,125 | 24,54 / 0,249 |
| Par calculado | 41,53 / 0,002 | 41,53 / 0,026 | 41,53 / 0,066 | 41,53 / 0,132 |
| Par calculado + red | 0,61 / 0,002 | 0,54 / 0,055 | 0,44 / 0,120 | 0,25 / 0,225 |
| Par calculado PID | 0,74 / 0,002 | 0,75 / 0,059 | 0,77 / 0,148 | 0,80 / 0,296 |
| Par calculado PID + red deseada | 0,06 / 0,002 | 0,05 / 0,059 | 0,05 / 0,148 | 0,05 / 0,297 |

Sensibilidad a \(\omega_n\), sobre la planta real con el encoder de 12 bits (mismas unidades):

| Controlador | 25 rad/s | 40 rad/s | 60 rad/s |
| --- | --- | --- | --- |
| PD + G | 90,96 / 0,074 | 24,57 / 0,125 | 12,43 / 0,200 |
| Par calculado | 113,17 / 0,072 | 41,53 / 0,066 | 18,57 / 0,125 |
| Par calculado + red | 2,20 / 0,125 | 0,44 / 0,120 | 0,11 / 0,112 |
| Par calculado PID | 4,58 / 0,068 | 0,77 / 0,148 | 0,17 / 0,301 |
| Par calculado PID + red deseada | 0,05 / 0,068 | 0,05 / 0,148 | 0,07 / 0,301 |

La red sobre **otro** robot (la planta nominal, sin ruido), error al soltar / error máximo en mm:

| Par calculado | Par calculado + red | Par calculado PID | Par calculado PID + red deseada |
| --- | --- | --- | --- |
| 3,32 / 4,41 | 41,70 / **159,84** | 0,07 / 0,98 | 0,97 / 11,84 |

### Conclusiones

1. **Lo que limita la precisión es el modelo, no el sensor.** El ruido del encoder casi no mueve el error al soltar: la planta filtra. Lo que sí hace es sacudir el par que llega al motor, y esa sacudida crece con \(\omega_n\) y con \(K_d\).
2. **La acción integral es la que da robustez.** Sin integral, ningún controlador pasa del 24 % de éxito; con integral, los dos llegan al 100 %. La red suma precisión (mediana de 0,74 a 0,27 mm al soltar, y de 8,9 a 1,7 mm de error máximo), pero sola no alcanza.
3. **Una red identificada es de ese robot.** Aplicada a otro, el par calculado + red empeora mucho: 160 mm, contra 4,4 mm sin red. La integral limita el daño (12 mm), pero la red hay que volver a identificarla si el robot cambia (por ejemplo, al cambiar la rigidez). La fase 4 probó reentrenarla con robots sorteados: no resolvió el problema.
4. **\(\omega_n = 40\) rad/s se sostiene.** Con la red y la integral, \(\omega_n = 25\) da la misma precisión (0,05 mm) con la mitad de sacudida en el par (0,068 contra 0,148 N·m por paso). Esto se midió sólo sobre la planta real, no en el Monte Carlo; queda como ajuste posible si el motor lo pide.
5. **Al alimentar la red con la referencia, el ruido deja de entrar por la prealimentación.** Sobre la planta real, eso baja la sacudida del par de 0,118 a 0,067 N·m por paso. Con integral, la sacudida la domina \(K_d = 3\omega_n\).

Figuras: `python/figuras/f3_robustez_montecarlo.png` (diagrama de cajas y tasa de éxito) y `python/figuras/f3_robustez_sensor.png` (precisión y sacudida del par frente al ruido).

### Demo

`python/demo.py` anima dos brazos lado a lado sobre la planta real, con la carga y el encoder de 12 bits: PD + G contra el par calculado PID + red deseada. La pieza reposa en A, viaja con la pinza y queda donde la pinza la soltó. En el video se ve que con PD + G la pieza cae a 21,9 mm de B (la punta suelta con 24,6 mm de error) y con el PID + red cae sobre B (0,06 mm). Salidas: `demo/pick_and_place.mp4` y `demo/pick_and_place.gif`.

`matlab/demo_pick_and_place.m` es la versión para mostrar en vivo en MATLAB Online, con PD + G contra el par calculado de la fase 2. La red sólo está en Python; el PID también está en MATLAB, en `simular_fase4_tres_puntos.m`. Ver `MANUAL-MATLAB.md`, secciones 9 y 10.

### Correr la fase 3

```powershell
python trabajo-final/python/fase3_robustez.py
```

```powershell
python trabajo-final/python/demo.py
```

El primero corre 535 simulaciones en paralelo: en una máquina de escritorio tarda de 5 a 35 minutos, según los núcleos que tenga libres. El segundo renderiza el video y el GIF en unos minutos. Ambos necesitan `python/modelos/residuo.npz`, que genera `fase2_identificacion.py`.

## Fase 4: lazo discreto y retenedor

El controlador calcula el par cada \(T = 1\) ms y el retenedor de orden cero (ZOH) lo mantiene constante entre muestras. Su función de transferencia es \(G_h(s) = (1 - e^{-sT})/s\), que equivale a un retardo de \(T/2\): con \(\omega_n = 40\) rad/s atrasa 1,15° a 1 ms.

`python/discreto.py` sigue el procedimiento de `Softsensor1.m` de la Clase 11 (`[Ak,Bk] = c2d(A,B,dt)` y `x = Ak*x + Bk*u`):

1. Linealiza el brazo en reposo en \(q_0\): \(D_0\,\delta\ddot q + c\,\delta\dot q + (K + \partial G/\partial q)\,\delta q = \delta\tau\).
2. Lo discretiza con ZOH, que es exacto: \(A_k = e^{AT}\), \(B_k = \int_0^T e^{As}\,ds\,B\). Lo calcula con la matriz aumentada de Van Loan, igual que `c2d`.
3. Arma el lazo cerrado de cada controlador linealizado. Opcionalmente agrega un paso de retardo del sensor, que en el PID se suma a su integral. Es estable si todos los polos cumplen \(|z| < 1\).

| Controlador | max \(\lvert z\rvert\) a 1 ms | \(T\) límite (ms) | \(T\) límite con retardo (ms) |
| --- | --- | --- | --- |
| PD + G | 0,9968 | 27,6 | 18,2 |
| Par calculado | 0,9683 | 78,1 | 36,8 |
| Par calculado PID | 0,9749 | 16,1 | 6,7 |

El límite es el menor entre home y A, con y sin la carga. En PD + G y en el par calculado sale del círculo un polo real por \(z = -1\): el modo rápido del amortiguamiento. En el PID sale un par complejo.

Para comprobarlo sobre el robot completo, `control.simular_lazo` acepta un `periodo` de control múltiplo de `dt`. La ley se evalúa cada `periodo` y Runge–Kutta sigue avanzando cada 1 ms. Error máximo de la punta en la tarea con carga (mm):

| T (ms) | 1 | 5 | 10 | 15 | 20 | 30 | 60 | 80 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| PD + G | 64,4 | 64,7 | 64,9 | 65,2 | 65,4 | 65,9 | 73,9 | 100,4 |
| Par calculado | 4,4 | 4,4 | 4,5 | 5,1 | 5,7 | 6,8 | 8,7 | 28,8 |
| Par calculado PID | 1,0 | 1,0 | 1,1 | 1,2 | 27,1 | 58,3 | 105,5 | 178,7 |

La simulación confirma el modelo discreto. El PID se rompe entre 15 y 20 ms; PD + G satura desde 40 ms y el par calculado se degrada cerca de 80 ms. A 1 kHz, el controlador más exigente tiene 16 veces de margen, o 6,7 veces con el retardo del sensor.

```powershell
python trabajo-final/python/fase4_discreto.py
```

Tarda unos 2 minutos. Escribe `python/resultados/discreto.json` y `python/figuras/f4_discreto_*.png`. La versión de MATLAB es `matlab/simular_fase4_discreto.m`: ver `MANUAL-MATLAB.md`, sección 10.

## Fase 4: red robusta

La fase 3 dejó una limitación: la red de la IA B es del robot donde se entrenó. Aquí se reentrena con robots sorteados y se mide con el mismo Monte Carlo, para ver si sirve a robots que no vio.

### Planteamiento

- Mismo formato que la IA B: MLP 10-64-64-3, entradas \((q, \dot q, \ddot q, \text{pinza})\), salida \(\Delta\tau = \tau_\text{planta} - \tau_\text{nominal}\).
- Datos: 40 robots sorteados con `robustez.planta_perturbada` (las mismas tolerancias de la fase 3: masas e inercias ±10 %, \(k\) y \(c\) ±20 %, Coulomb U[0,02; 0,08] N·m, carga U[0; 0,08] kg). Cada robot aporta 6 trayectorias multiseno de 10 s a 50 Hz, la mitad con su propia carga: 120 000 muestras, con ruido de 0,01 N·m.
- Semillas: el robot de entrenamiento \(i\) sale de \((1000, i)\) y el de validación de \((2000, i)\) (8 robots). El Monte Carlo usa \((0, i)\), así que sus 100 robots no se vieron.
- La red no sabe qué robot es: sus entradas no incluyen la rigidez ni la fricción. Sólo puede aprender la corrección media.
- Dos controladores nuevos, con las mismas leyes de la fase 3: par calculado + red robusta (con la medición) y par calculado PID + red robusta deseada (con la referencia).

### Resultados

Monte Carlo de 100 robots, mismas semillas y mismo sensor que la fase 3 (`python/fase4_red_robusta.py`; las filas sin "robusta" se leen de `resultados/robustez.json`):

| Controlador | Éxito | Error al soltar: mediana / p95 (mm) | Error máximo de la punta: mediana / p95 (mm) | Saturación máxima |
| --- | --- | --- | --- | --- |
| Par calculado + red (IA B) | 24 % | 10,6 / 24,1 | 17,5 / 60,6 | 25,1 % |
| Par calculado + red robusta | 27 % | 10,3 / 26,6 | 21,3 / 50,5 | 10,4 % |
| Par calculado PID + red deseada (IA B) | 100 % | 0,27 / 0,50 | 1,7 / 3,8 | 0 % |
| Par calculado PID + red robusta deseada | 100 % | 0,31 / 0,51 | 1,9 / 5,2 | 0 % |

Error al soltar / error máximo (mm) en casos fijos, sin ruido salvo donde se indica:

| Caso | Par calculado + red (IA B) | Par calculado + red robusta | PID + red deseada (IA B) | PID + red robusta deseada |
| --- | --- | --- | --- | --- |
| Planta real, sin ruido | 0,61 / 1,70 | 2,28 / 8,72 | 0,06 / 0,13 | 0,15 / 1,32 |
| Planta real, encoder de 12 bits | 0,44 / 2,14 | 0,83 / 8,98 | 0,05 / 0,21 | 0,20 / 1,48 |
| Planta nominal | 41,70 / 159,84 | 59,10 / 125,85 | 0,97 / 11,84 | 0,54 / 9,88 |

RMSE del residuo (N·m por articulación), sin ruido, en 10 robots de prueba:

| Datos | Sin red | Red IA B | Red robusta |
| --- | --- | --- | --- |
| Robots sorteados nuevos | 0,59 / 0,39 / 0,67 | 0,18 / 0,12 / 0,14 | 0,20 / 0,13 / 0,17 |
| Robot identificado | 0,57 / 0,43 / 0,60 | 0,008 / 0,005 / 0,007 | 0,058 / 0,080 / 0,084 |

### Lectura

1. **El resultado es neutro.** El éxito del Monte Carlo casi no cambia (27 % contra 24 % sin integral; 100 % contra 100 % con integral). Con integral, la red robusta es un poco peor que la de la IA B en mediana (0,31 contra 0,27 mm) y en p95 del error máximo (5,2 contra 3,8 mm).
2. **Pierde en el robot identificado y gana poco en otro.** En la planta real el error máximo sube de 0,13 a 1,32 mm con integral. En la planta nominal baja un poco el error máximo (de 159,84 a 125,85 mm sin integral y de 11,84 a 9,88 mm con ella), pero sin integral el error sigue siendo de decenas de milímetros. La saturación máxima baja de 25,1 % a 10,4 %.
3. **La red sólo aprende la media.** Con las entradas \((q, \dot q, \ddot q, \text{pinza})\) no hay forma de saber si el robot es más rígido o menos. Cada robot pide una corrección distinta para el mismo punto, y la red promedia. Para que fuera mejor, la entrada tendría que informar del robot (por ejemplo, la rigidez medida).
4. **La robustez la sigue dando la integral.** Con integral, los dos controladores llegan al 100 %.
5. **La validación sube desde la primera época.** Con sólo 40 robots, la red memoriza lo propio de cada uno: la pérdida de entrenamiento baja de 0,121 a 0,042 en 40 épocas y la de validación sube de 0,156 a 0,237 (MSE normalizado). El entrenamiento conserva los pesos de mejor validación, que son los de la época 0, así que el modelo guardado es una red apenas entrenada. Una prueba con más robots de entrenamiento queda abierta.

Figuras: `python/figuras/f4_red_robusta_montecarlo.png` (éxito y error al soltar; CT = par calculado, PID = par calculado PID, MLP = red de la IA B, "rob." = red robusta, "des." = alimentada con la referencia) y `python/figuras/f4_red_robusta_residuo.png` (curvas de entrenamiento y RMSE del residuo).

### Correr la red robusta

```powershell
python trabajo-final/python/fase4_red_robusta.py
```

Necesita `python/modelos/residuo.npz` y `python/resultados/robustez.json`. Genera el dataset (unos 40 s), entrena y corre 100 robots con dos controladores más los casos fijos: unos 20 minutos en una máquina con pocos núcleos. Escribe `python/modelos/residuo_robusto.npz`, `python/resultados/red_robusta.json` y las figuras `f4_*`.

## Fase 4: reconocimiento de caras

La cara de un integrante activa el recorrido de tres puntos. OpenCV (Haar) detecta la cara de frente, `caras.py` la lleva a 20 × 20 en blanco y negro con los pasos de `mario2.m`, y un MLP de una capa oculta la clasifica. Si hay dos recuadros para la misma cara, se usa el de mayor confianza.

Las fotos van en `fotos-caras/`, que no se sube: una carpeta por persona. Las que empiezan con `ajeno` (`ajeno`, `ajeno2`, ...) son de personas fuera del grupo, **una carpeta por persona**; entran al entrenamiento con todas las salidas en cero.

| Prueba, con fotos que la red no vio | Resultado |
| --- | --- |
| Elige al integrante correcto | 26 de 26 |
| Lo elige bien y supera el umbral (0,84) | 20 de 26 |
| Rechaza a un integrante que no estuvo en el entrenamiento | 25 de 26 |
| Rechaza a la persona ajena que no estuvo en el entrenamiento | 0 de 2 |

El umbral se eligió con esas mismas salidas, así que las tasas son algo optimistas. También ayuda que varias fotos de una misma persona sean de la misma sesión, con luz parecida. Solo hay fotos de una persona ajena: con sus fotos en el entrenamiento la red la rechaza, pero a otro desconocido lo puede aceptar.

```powershell
python trabajo-final/python/fase4_caras.py
python trabajo-final/python/activar_robot.py FOTO.jpg
```

El primero tarda unos 2 minutos. Guarda la red en `fotos-caras/modelo_caras.npz`, que también es privada, y las métricas en `python/resultados/caras.json`.

## Fase 4: recorrido de tres puntos

El temario pide que, al reconocer a un integrante del grupo, el robot haga un pick and place de tres puntos. Por indicación del docente, A es home, (0,24; 0; 0,33) m: el robot recibe ahí la pieza y no hay otro punto. La suelta en B, espera 0,5 s, la vuelve a agarrar, la deja en C = (0,12; −0,32; 0,06) m y regresa. Dura 10 s. B es el mismo de la fase 2. En las fases 1 a 3, A sigue siendo el punto (0,32; 0,18; 0,06) m sobre la mesa.

- `control.tarea_tres_puntos` define el recorrido. `cargas` lista los intervalos en los que la pinza lleva la pieza, y `errores_suelta` mide el error en cada suelta.
- `activar_robot.py FOTO` lo dispara: si la red reconoce la cara, el robot va de A a B y a C; si no, no se mueve.

Monte Carlo con los mismos 100 robots y el mismo ruido de la fase 3. El éxito exige soltar a menos de 5 mm en B y en C. Errores en mm, mediana / p95:

| Controlador | Éxito | Al soltar en B | Al soltar en C | Máx. de la punta |
| --- | --- | --- | --- | --- |
| PD + G | 0 % | 26,4 / 47,4 | 35,5 / 54,1 | 89,2 / 101,4 |
| Par calculado | 0 % | 41,6 / 62,9 | 44,4 / 67,7 | 57,8 / 78,6 |
| Par calculado + red (IA B) | 18 % | 11,2 / 31,5 | 12,1 / 28,5 | 17,3 / 60,3 |
| Par calculado PID | **100 %** | 0,76 / 1,31 | 0,75 / 1,32 | 8,8 / 14,1 |
| PID + red deseada | **100 %** | **0,26 / 0,51** | **0,26 / 0,51** | **1,8 / 3,7** |

La pinza cierra de forma ideal: toma la pieza aunque la punta no esté justo encima. Sobre la planta real con el encoder, con el PID la punta llega a menos de 1 mm de la pieza; con PD + G llega a 22,4 mm de A, y en un robot real no la agarraría.

```powershell
python trabajo-final/python/fase4_tres_puntos.py
```

Tarda unos 6 minutos con 20 procesos y necesita `python/modelos/residuo.npz`. Escribe `python/resultados/tres_puntos.json`, `python/figuras/f4_tres_puntos_*.png` y `demo/tres_puntos.mp4` y `.gif`. La versión de MATLAB es `matlab/simular_fase4_tres_puntos.m` (ver `MANUAL-MATLAB.md`, sección 11).

Los esquemas de los anexos del informe están en `informe/esquemas/`, dibujados con TikZ.

## Fase 4: control en Simulink

El docente recomendó hacer el control de posición en Simulink, con un PID no lineal por articulación y las ganancias a partir del modelo dinámico. `matlab/simular_fase4_simulink.m` arma el modelo `control_monoarticular.slx` por código y lo corre sobre el recorrido A (home) → B → C:

- **Trayectoria** (MATLAB Function): la quíntica por tramo y los intervalos en que la pinza lleva la pieza.
- **PID no lineal**: tres PID, uno por articulación, y el bloque de par calculado, \(\tau = D(q)(\ddot q_d + u) + C\dot q + G + kq + c\dot q\). Con el modelo exacto queda \((s + \omega_n)^3 = 0\) en cada articulación: \(K_p = 3\omega_n^2 = 4800\), \(K_d = 3\omega_n = 120\), \(K_i = \omega_n^3 = 64000\), con \(\omega_n = 40\) rad/s.
- **Robot**: retenedor de orden cero, dinámica directa y dos integradores (`ode4`, 1 ms).
- **Cinemática directa** (MATLAB Function): las tres matrices de Denavit-Hartenberg.
- **Visor 3D**: `dibujar_brazo.m` dibuja el brazo, la pieza y los puntos A, B y C mientras simula.

El bloque `Cara reconocida` recibe el resultado de `python/activar_robot.py`, que escribe `matlab/activacion.txt`: con 1 el robot hace el recorrido y con 0 se queda en home.

Se ejecutó en MATLAB R2026b el 29 de diciembre de 2026 ([salida](matlab/salida-fase4.md)). `python/test_simulink.py` repite el diagrama bloque por bloque y da el mismo lazo que `simular_lazo` (diferencias menores que \(10^{-12}\)), y MATLAB dio los números del PID del recorrido: 1,40 mm de error máximo y 0,07 mm al soltar en B y en C. Los pasos están en `MANUAL-MATLAB.md`, sección 13.

## Fase 4: estacionamiento del robot móvil con lógica difusa

El temario del final pide «ejecutar la tabla de inferencia para el correcto estacionamiento del robot móvil». La tabla es de 7 × 7: 7 particiones de la posición, 7 del ángulo y 7 de la salida, numeradas de 0 a 6. Se usa dos veces: en el ejercicio de clase, con sus mismas particiones y su modelo, y en un robot con medidas, choques y correcciones.

- `python/tabla_clase.py` y `python/fase4_tabla_clase.py`: ejercicio de clase, búsqueda de la tabla y evaluación.
- `python/difusa.py`: motor de inferencia de Mamdani en numpy, sin toolbox. Conjuntos triangulares, mínimo, máximo y centroide.
- `python/estacionamiento.py` y `python/fase4_estacionamiento.py`: modelo de Ackermann con choques, maniobra con correcciones, figuras y video.
- `matlab/simular_fase4_tabla_clase.m` y `matlab/simular_fase4_estacionamiento.m`: lo mismo en MATLAB base, un archivo cada uno (`MANUAL-MATLAB.md`, sección 12).

### La tabla

Salida δ: 0 = NB (−60°), 1 = NM (−15,5°), 2 = NS (−6,5°), 3 = ZE (volante recto), 4 = PS (6,5°), 5 = PM (15,5°), 6 = PB (60°). El resultado se multiplica por 1,5 y se satura.

| φ \ x | LE (10) | LEC (30) | LC (42) | CE (50) | RC (58) | RIC (70) | RI (90) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| **RB (−45°)** | 4 | 2 | 1 | 0 | 0 | 0 | 0 |
| **RU (22,5°)** | 4 | 2 | 1 | 0 | 0 | 0 | 0 |
| **RV (66,5°)** | 6 | 5 | 2 | 0 | 0 | 0 | 0 |
| **VE (90°)** | 6 | 6 | 5 | 3 | 1 | 0 | 0 |
| **LV (113,5°)** | 6 | 6 | 6 | 6 | 4 | 1 | 0 |
| **LU (157,5°)** | 6 | 6 | 6 | 6 | 5 | 4 | 2 |
| **LB (222,5°)** | 6 | 6 | 6 | 6 | 5 | 4 | 2 |

El objetivo es la celda central: x = 50 y φ = 90°, volante recto. La tabla es simétrica (izquierda y derecha son espejo) y monótona. Cerca del centro los giros son suaves; lejos, a fondo. La encontró una búsqueda por celdas que parte de la tabla clásica de franjas diagonales y minimiza el error final desde 250 posiciones.

### Ejercicio de clase

El código del curso (`fuzzycarz_modificado.m`) trae una base de reglas de partida. Cambiamos solo la tabla y probamos 1000 posiciones al azar en los rangos que pide el programa (x y meta de 20 a 80, y de 20 a 40, φ de −90° a 270°), distintas de las de la búsqueda. Bien estacionado: a menos de 1,5 unidades de la meta (el robot mide 6 de ancho) y de 5°.

| Tabla | Llega a y = 100 | Bien estacionado | Error de x: mediana / p95 | Error de φ: mediana / p95 |
| --- | --- | --- | --- | --- |
| La de partida | 75,8 % | 4,6 % | 5,08 / 16,75 | 21,3° / 53,0° |
| La diseñada | **100 %** | **99,9 %** | **0,29 / 1,05** | **2,0° / 2,0°** |

Los 2° que quedan son de las particiones: entre 88° y 92° solo actúa el conjunto VE y el volante va recto.

### Robot con medidas

Un robot tipo auto de 0,40 × 0,24 m entra en reversa en una cochera de 0,40 × 0,50 m. Tiene 8 cm libres a cada lado y un radio mínimo de giro de 0,43 m. Usa la misma tabla, con las particiones a escala de su distancia entre ejes. Una segunda tabla, de 4 reglas, baja la rapidez de 0,20 m/s a cero según la distancia que falta. Si llega a la boca corrido más de 5 cm o girado más de 10°, sale hacia adelante enderezándose y vuelve a intentar.

300 posiciones iniciales al azar (x de −1,5 a 1,5 m, y de 1 a 2,5 m, cualquier orientación). Éxito: a menos de 3 cm del eje y de 5°, sin tocar nada. Se compara con un control lineal saturado, el mejor de 30 combinaciones de ganancias, ajustado con otras posiciones.

| Control | Condición | Éxito | Choques | Correcciones (media) | Error lateral: mediana / p95 (mm) |
| --- | --- | --- | --- | --- | --- |
| Tabla difusa | Primer intento | 73 % | 81 | – | 3,3 / 18,3 |
| Tabla difusa | Con correcciones | **100 %** | 0 | 0,47 | 2,8 / 7,6 |
| Tabla difusa | Correcciones, ruido (1 cm, 1°) y volante descalibrado 2° | **100 %** | 0 | 0,55 | 3,3 / 9,3 |
| Lineal | Primer intento | 69 % | 93 | – | 1,4 / 8,2 |
| Lineal | Con correcciones | **100 %** | 0 | 0,57 | 0,9 / 2,2 |
| Lineal | Correcciones, ruido y descalibración | **100 %** | 0 | 0,72 | 11,6 / 14,3 |

1. **La tabla con correcciones estaciona desde las 300 posiciones**, también con ruido, y con dos correcciones como máximo.
2. **Al primer intento lo que falta es espacio**: 100 % desde y ≥ 2,25 m y 30 % desde y ≤ 1,25 m.
3. **Al primer intento empata con el lineal** (73 % y 69 % con 300 posiciones no es una diferencia clara). El lineal queda más centrado si todo es ideal.
4. **Con el volante descalibrado la tabla queda más centrada**: 3,3 mm contra 11,6 mm de mediana. Cerca del eje su ángulo cambia rápido y compensa el sesgo.
5. **Desde más lejos la tabla es mejor.** Con el doble de distancia (|x| ≤ 3 m, y ≤ 4 m), 100 % contra 72 %: muy corrido, el lineal gira en círculos.
6. **También aguanta el doble de error** (2 cm, 2° y 4° de descalibración): 100 %, con seis correcciones como máximo.
7. **Tolera pocas reglas faltantes**: sin 5 de las 49, 89 %; sin 10, 72 %; sin 20, 46 %.

Figuras: `python/figuras/f4_tabla_clase.png`, `f4_difusa_*.png` y `f4_estacionamiento_*.png`. Video: `demo/estacionamiento.mp4` (y `.gif`), con la maniobra y las reglas activas a la vez.

### Correr el estacionamiento

```powershell
python trabajo-final/python/fase4_tabla_clase.py
```

```powershell
python trabajo-final/python/fase4_estacionamiento.py
```

El primero tarda segundos (con `--buscar` repite la búsqueda, unos dos minutos). El segundo tarda entre uno y cuatro minutos.

## Fase 4: visión artificial

Una cámara virtual mira la mesa desde arriba, OpenCV encuentra la pieza roja y su posición en metros entra a la cinemática inversa y al control. Cierra el ciclo «ve, calcula, agarra». Código en `python/vision.py` y `python/fase4_vision.py`; salidas en `python/resultados/vision.json`, `python/figuras/f4_vision_*.png` y `demo/vision_pick.mp4` y `.gif`.

### Cámara y calibración

- Cámara pinhole sin distorsión, 640 × 480 px, \(f = 800\) px, a 1,0 m sobre la mesa y centrada en (0,32; 0) m. La pose real tiene 3° de guiñada y 1,5° de inclinación que el programa no conoce. Son supuestos, no medidas.
- Imagen sintética: mesa, obstáculo, seis marcadores verdes y la pieza (cubo de 0,04 m con la tapa a \(z = 0{,}06\) m, la altura del punto A). Ruido gaussiano de 4 niveles, desenfoque de 0,8 px y luz distinta en cada imagen (ganancia de 0,7 a 1,25 y gradiente de hasta 20 %). Semilla fija.
- Calibración: se detectan los marcadores y `cv2.findHomography` da la homografía píxel → metros. No usa la pose verdadera. Los marcadores están sobre una placa a la altura de la tapa, así que la homografía es la del plano que se mide. Si se calibra en la mesa (\(z = 0\)) y se aplica a la tapa, el error de paralaje es de 12 mm de media (17 mm como máximo): la altura de la pieza hay que tenerla en cuenta.
- Detección: umbral en HSV (el rojo cruza el tono 0, se usan dos rangos), apertura, contorno de mayor área y centroide por momentos. Si se ven las caras laterales, más oscuras, se queda con la tapa (clase brillante de Otsu).

### Resultados

100 posiciones al azar de la pieza en \(x \in [0{,}25;\ 0{,}40]\) m, \(y \in [0{,}10;\ 0{,}26]\) m (lado de A, a más de 0,05 m del obstáculo), semilla 0.

| Qué | Media | p95 | Máx |
|---|---|---|---|
| Error de detección (100 piezas) | 0,31 mm | 0,42 mm | 0,55 mm |
| Error de la punta al agarre, contra la pieza verdadera (50 tareas) | 0,33 mm | 0,46 mm | 0,57 mm |
| Error de la punta al soltar, contra B (50 tareas) | 0,06 mm | 0,09 mm | 0,10 mm |

Las 50 tareas completas se corren con la inversa híbrida (red + DLS) y el par calculado PID con la red deseada sobre la planta real con encoder de 12 bits (el mejor de la fase 3). Éxito (< 5 mm al agarre): 100 %. Ninguna toca el obstáculo ni satura el par. La punta llega a 0,05 mm del punto detectado; casi todo el error del agarre es el de la cámara. Se corren 50 y no 100 tareas porque cada una tarda unos 20 s y el equipo se compartía; las 100 posiciones sí se usan en la detección.

Límite: el resultado es de un render con ruido que nosotros definimos. Con una cámara real habría distorsión del lente, error de calibración y reflejos que aquí no están.

Figuras: `f4_vision_camara.png` (imagen con la detección), `f4_vision_error.png` (histograma del error y efecto de calibrar en la mesa) y `f4_vision_agarre.png` (error de la cámara contra error de la punta). Demo: `demo/vision_pick.mp4` y `.gif`, con la imagen de la cámara junto al brazo.

`control.tarea_pick_and_place(p, A=None, ik=None)` acepta ahora un punto de agarre y una inversa propios; sin argumentos devuelve la misma tarea de siempre.

### Correr la visión artificial

```powershell
python trabajo-final/python/fase4_vision.py
```

Tarda unos 8 minutos con 2 procesos. Necesita `python/modelos/ik_red.npz` y `python/modelos/residuo.npz`.

## Supuestos

- \(k\) en N·m/rad y \(c\) en N·m·s/rad. El paper no imprime las unidades. La rigidez la midieron ellos; el amortiguamiento lo suponen.
- \(g = 9{,}81\) m/s². La Tabla 2 no trae la gravedad.
- \(l_2 = 0{,}29\) m, el valor publicado. El parcial mostró que la columna teórica de la Tabla 3 sale con unos 0,295 m.
- Centro de masa del eslabón 1: \(Y_1\) es la altura y \(Z_1\) el desplazamiento al costado. El paper no nombra esos ejes.
- El reposo de los resortes es \(q = 0\), como en la ecuación (15).
- Duración del movimiento del paper: 2 s. El paper no la da.
- Modelo rígido con un resorte y un amortiguador concentrados por articulación. No es el modelo flexible completo del paper.
- Fase 2: par máximo de ±5 N·m por motor, 1,5 veces el máximo nominal de la tarea (3,39 N·m). El paper no da los motores.
- Fase 2: se miden \(q\) y \(\dot q\) sin ruido ni cuantización, y el controlador corre a 1 kHz. La fase 3 agrega el sensor (encoder de 12 bits, velocidad filtrada, 1 ms de retardo) y mide su efecto.
- Fase 3: las tolerancias del Monte Carlo (±10 % en masas e inercias, ±20 % en \(k\) y \(c\)) y el encoder de 12 bits son supuestos razonables para un brazo de este tamaño, no datos del paper.
- Fase 2: la carga es una masa puntual de 0,04 kg en la punta. El desajuste de la planta real (rigidez ×0,7, amortiguamiento ×1,4, fricción de 0,05 N·m) es un escenario elegido para la IA B, no una medición.
- Fase 4: el temario no da las coordenadas de los tres puntos. El docente indicó que A sea home y que en B se suelte la pieza y se la vuelva a agarrar. C es una elección nuestra. Suponemos que alguien, o un alimentador, entrega la pieza en home.
- Fase 4: las medidas del robot móvil y de la cochera son de un robot didáctico elegido por nosotros, porque el temario no las da. La posición se supone medida y no hay deslizamiento. Las particiones, el modelo y la ganancia de salida son los del código de clase; las 49 celdas de la tabla son diseño nuestro (`TABLA` en `python/tabla_clase.py`).
- Fase 4: la cámara (pinhole, 1,0 m de altura, \(f = 800\) px), su pose, el ruido de la imagen, el cubo de 0,04 m y los marcadores a la altura de la tapa son supuestos de un render, no datos medidos.

## Informe y presentación

El informe está en `informe/informe.pdf`, la presentación en `presentacion/presentacion.pdf` y el texto para exponerla en `presentacion/libreto.md`.
