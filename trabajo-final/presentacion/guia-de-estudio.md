# Guía de estudio para la exposición final

El docente puede preguntarle a cualquier integrante, no solo a quien expuso la lámina. Esta guía tiene dos partes:

1. **Lo que todos deben saber.** Cinco ideas y quince cifras. Si alguien del grupo no puede decirlas, el grupo pierde puntos aunque la exposición salga bien.
2. **Una sección por integrante**, con sus láminas del [libreto](libreto.md), lo que debe poder explicar con sus palabras, las preguntas probables con una respuesta corta y la trampa de su tema: la respuesta tentadora que está mal.

Las cifras salen de `trabajo-final/LEEME.md` y de `python/resultados/*.json`. Si alguien cambia el reparto del libreto, mover la sección con la lámina.

## Lo que todos deben saber

### Cinco ideas

1. **El problema.** Un brazo de 3 grados de libertad con un resorte y un amortiguador en cada articulación (Ramzy, Hammad y Maged, 2024) toma una pieza en A, pasa por encima de un obstáculo y la suelta en B. Al reconocer la cara de un integrante hace el recorrido de tres puntos: la vuelve a agarrar en B y la lleva a C. El objetivo es soltarla a menos de 5 mm del destino, y no solo con el robot modelado, sino también con robots un poco distintos.
2. **El modelo.** Lagrange en forma cerrada: τ = D(q)q̈ + C(q,q̇)q̇ + G(q) + kq + cq̇. Está en MATLAB y en Python, con los mismos números. Coincide con el álgebra del artículo, pero el artículo usa dos centros de masa distintos para un mismo eslabón; nosotros usamos uno solo.
3. **El control.** El par calculado sigue la trayectoria; el PD + gravedad no. Pero sin acción integral ninguno es robusto: con 100 robots distintos, solo los controladores con integral llegan al 100 % de éxito.
4. **Las redes.** La IA A acelera la cinemática inversa (siembra DLS). La IA B aprende lo que el modelo no sabe (el residuo de par). Una red identificada vale para su robot: en otro robot empeora el resultado.
5. **El sensor no es el límite.** El ruido del encoder casi no cambia el error al soltar, porque la planta lo filtra. Lo que hace es sacudir el par que llega al motor.

### Quince cifras

| Qué | Cifra |
|---|---|
| Tarea | 8,5 s; carga de 0,04 kg; traslado a 0,22 m sobre un obstáculo de 0,15 m |
| Lazo digital | 1 kHz, par saturado a ±5 N·m |
| Ganancia | ωn = 40 rad/s, ζ = 1 |
| Planta nominal, error máximo de la punta | par calculado 4,4 mm; PD + G 64,4 mm |
| IA A, iteraciones de DLS | 28,5 desde home → 10,2 desde la red; fallas 232 → 38 |
| IA B, planta real, error máximo de la punta | 56,6 mm → 0,95 mm con la red |
| Monte Carlo, éxito | PD + G 0 %, par calculado 0 %, con red 24 %, PID 100 %, PID + red 100 % |
| Monte Carlo, mediana al soltar del mejor | 0,27 mm (PID + red deseada) |
| Red en otro robot | 160 mm de error máximo, contra 4,4 mm sin red |
| Red robusta (40 robots sorteados) | éxito 27 % (sin integral) y 100 % (con integral); mediana al soltar 0,31 mm contra 0,27 mm de la IA B |
| Muestreo (T límite del PID) | 16 ms, o 6,7 ms con el retardo del sensor; el lazo corre a 1 ms |
| Tres puntos A (home) → B → C | 10 s; PID y PID + red, 100 % de éxito en B y en C |
| Cámara simulada | detección 0,31 mm de media; punta al agarre 0,33 mm |
| Tabla de 7 × 7 en el código de clase | de 4,6 % a 99,9 % bien estacionados, cambiando solo la tabla |
| Robot móvil con medidas, misma tabla | 73 % al primer intento (69 % el lineal); 100 % con correcciones |
| Demo en Python | pieza a 21,9 mm de B con PD + G; a 0,06 mm con PID + red |

Si preguntan por la demo de MATLAB: la pieza queda a 5,8 mm de B con PD + G y a 1,9 mm con par calculado. Es otra comparación (planta nominal, sin red ni PID), por eso los números no son los de Python.

## Koc Góngora, Luis Enrique

**Láminas:** 1 (portada), 7 (criterio de ganancias), 14 (hallazgos), 18 (robot móvil).

**Debe poder explicar:**

- Por qué todas las ganancias salen de un solo número, ωn: con el par calculado el error cumple ë + Kd ė + Kp e = 0, y con Kp = ωn², Kd = 2ζωn queda un sistema de segundo orden con frecuencia ωn y amortiguamiento ζ.
- Por qué ζ = 1: amortiguamiento crítico, la respuesta más rápida sin sobrepico. Un sobrepico al bajar a A o a B puede golpear la pieza.
- El barrido: error máximo de la punta del par calculado 30,3 mm con ωn = 15; 11,2 con 25; 4,4 con 40; 2,0 con 60; 1,1 con 80. Se eligió el menor que baja de 5 mm.
- Los tres hallazgos de la lámina 14.
- El robot móvil (lámina 18): mide la distancia x a la línea de aproximación y el ángulo φ. Cada variable tiene siete conjuntos, los del código de clase, y la tabla de 7 × 7 (49 reglas) da una de siete salidas, de 0 a 6; 3 es volante recto. Mamdani: mínimo para cada regla, máximo para unirlas y centroide para el ángulo.

**Preguntas probables:**

- *¿Por qué no usaron ωn = 80 si da menos error?* Porque más ganancia amplifica el ruido del sensor y sacude el par. Con 40 ya se cumple el objetivo y el par máximo no cambia ni satura.
- *¿El muestreo de 1 kHz alcanza?* Sí: ωn/2π ≈ 6,4 Hz, y 1000 Hz es 157 veces eso. Además, el análisis discreto (lámina 9) muestra que el lazo más exigente aguanta hasta 16 ms.
- *¿Qué pasa con ωn = 25?* Con el PID y la red deseada da la misma precisión con la mitad de sacudida en el par (0,068 contra 0,148 N·m por paso). Solo se midió sobre la planta real, no en el Monte Carlo; por eso no cambiamos el valor.
- *¿Por qué lógica difusa y no un control lineal?* Al primer intento empatan (73 % y 69 %). Desde el doble de distancia la tabla mantiene el 100 % y el lineal baja al 72 %, porque da vueltas. Con el volante descalibrado la tabla queda a 3,3 mm y el lineal a 11,6 mm.
- *¿De dónde salió la tabla?* Es de diseño propio, con el planteo clásico del vehículo en reversa (Kong y Kosko, 1992). El temario no trae una.

**Trampa:** decir que ωn = 40 "es el óptimo". No es un óptimo: es el menor valor del barrido que cumple el objetivo de 5 mm.

## Meléndez García, Herbert Antonio

**Láminas:** 2 (planteamiento), 8 (resultados con la planta nominal), 20 (demostración).

**Debe poder explicar:**

- La tarea completa: home → sobre A → A (agarra) → sobre A → sobre B → B (suelta) → sobre B → home.
- Qué es la "planta nominal": el modelo con los parámetros de la Tabla 2 más la carga. Los controladores no conocen la carga.
- La tabla de la lámina 8: error articular medio 0,32° (par calculado) contra 2,45° (PD + G); error de la punta al soltar 3,32 mm contra 7,23 mm; ninguno satura; el par máximo es 3,39 N·m.
- La demo: qué se ve en cada brazo y por qué los números de Python y de MATLAB son distintos.

**Preguntas probables:**

- *Si el PD suelta a 7,2 mm, ¿por qué dicen que no sirve?* Porque en el recorrido el error de la punta llega a 64 mm. En ese instante coincide que pasa cerca de B, pero no sigue la trayectoria.
- *¿Por qué el límite de 5 N·m?* Es un supuesto: 1,5 veces el par máximo de la tarea (3,39 N·m). El artículo no da los motores.
- *¿La demo es en tiempo real?* La simulación es a 1 kHz y el video se arma a 25 cuadros por segundo con los mismos datos.

**Trampa:** decir que en la demo de MATLAB está la red. La red solo está en Python; la demo de MATLAB compara PD + G contra el par calculado de la fase 2. El PID sí está en MATLAB, en `simular_fase4_tres_puntos`, y en Simulink.

## Mancilla Antay, Alex Felipe

**Láminas:** 3 (modelado dinámico), 10 (IA A), 21 (conclusiones).

**Debe poder explicar:**

- Cada término del modelo: D inercia, C Coriolis y centrífugas (sale de los símbolos de Christoffel), G gravedad, kq el resorte, cq̇ el amortiguador. k = 1,66 N·m/rad y c = 1,30 N·m·s/rad.
- Por qué forma cerrada: simula rápido y genera los datos de las redes sin el toolbox simbólico.
- Las tres pruebas del modelo: Ḋ − 2C antisimétrica (del orden de 10⁻¹⁶ o menos); conservación de la energía sin amortiguamiento ni par (deriva relativa 4,21·10⁻¹⁰); par inverso de una trayectoria integrado con ode45 devuelve la referencia.
- IA A: red 3-64-64-3 que recibe la posición de la punta y devuelve los ángulos. Error medio 3,96 mm; no alcanza sola. Sirve como punto de partida de DLS: Δq = Jᵀ(JJᵀ + λ²I)⁻¹e con λ = 0,01.

**Preguntas probables:**

- *¿Por qué la red y no la inversa geométrica?* La geométrica es exacta y más rápida (14 contra 18 µs por consulta). La red se justifica como semilla de DLS: reduce iteraciones de 28,5 a 10,2 y fallas de 232 a 38.
- *¿Por qué fallan esas 38?* Todas tienen el codo casi extendido (|q3| < 1,1°), cerca de una singularidad. El jacobiano está casi singular y DLS se detiene con un residuo de unos 0,15 µm, por encima de la tolerancia de 1 nm.
- *¿Qué significa que la energía se conserve?* Si el modelo tuviera un error en C o en G, aparecería energía de la nada. Una deriva de 10⁻¹⁰ es error numérico del integrador.

**Trampa:** decir que la red "reemplaza" a la cinemática inversa. No la reemplaza: la siembra.

## Paitan Cano, Dennis Jack

**Láminas:** 4 (verificación contra el artículo), 11 (IA B), 15 (red robusta).

**Debe poder explicar:**

- La red robusta (lámina 15): 40 robots sorteados, mismas tolerancias que el Monte Carlo, semillas distintas; resultado neutro y por qué.
- La inconsistencia del artículo: en la matriz de inercia (Apéndice A) el centro de masa del eslabón 2 está a 0,447 m (0,29 + 0,157) y el del eslabón 3 a 0,365 m (0,24 + 0,125), fuera de los eslabones. En la gravedad (ecuación 22) la masa está en la punta. Un cuerpo no puede tener dos centros de masa.
- La decisión: un solo centro de masa a X desde la articulación anterior (0,157 y 0,125 m), igual en D y en G.
- La prueba de que el método coincide: con el centro de masa del artículo, nuestra álgebra da su mismo resultado, con diferencia menor que 10⁻¹⁵.
- IA B: la planta "real" tiene rigidez × 0,7, amortiguamiento × 1,4 y fricción de Coulomb. Una red 10-64-64-3 aprende el residuo Δτ = τ_real − τ_nominal a partir de q, q̇, q̈ y si la pinza lleva la pieza, con 60 trayectorias multiseno. Se suma al par calculado.

**Preguntas probables:**

- *¿Entonces el artículo está mal?* El álgebra es correcta; lo inconsistente es dónde pone la masa. Además corregimos erratas del Apéndice A (por ejemplo, un término de M32 dimensionalmente incorrecto).
- *¿Por qué aprender el residuo y no toda la dinámica?* El modelo físico ya es correcto en lo que sabe. Lo que falta es pequeño: la red lo aprende con un error de 0,005 a 0,008 N·m y se conserva la estructura física.
- *¿Y si se reentrena con robots sorteados?* Se probó con 40 robots (lámina 15). El éxito casi no cambia: 27 % contra 24 % sin integral y 100 % en ambos con integral. En el robot identificado empeora (error máximo de 0,13 a 1,32 mm con PID + red). Sus entradas no dicen qué robot es, así que solo aprende la corrección media. La validación sube desde la primera época: con 40 robots memoriza.
- *¿La red generaliza?* A cargas que no vio sí (2,23 mm con 0,06 kg). Al movimiento del artículo, fuera de la región de entrenamiento, peor: 11,93 mm. Interpola bien y extrapola peor.

**Trampa:** decir que la red "aprende el robot". Aprende la diferencia entre un robot concreto y el modelo. En otro robot esa diferencia es otra.

## Gutierrez Vilca, Adrian Jesus

**Láminas:** 5 (tarea y planificación), 12 (estudio de robustez), 16 (tres puntos), 19 (visión artificial).

**Debe poder explicar:**

- Los puntos de paso: home (0°, 90°, −90°), A = (0,32; 0,18; 0,06) m, B = (0,32; −0,18; 0,06) m. Los ángulos de cada punto salen de la inversa geométrica.
- Por qué quínticas: un polinomio de grado 5 tiene seis coeficientes, justo para fijar posición, velocidad y aceleración en los dos extremos. Con aceleración continua no hay saltos de par. Una cúbica deja la aceleración discontinua.
- Por qué la quíntica es articular y no cartesiana: es más simple, y la altura de paso de 0,22 m da holgura sobre el obstáculo (la punta no baja de 0,213 m en el traslado).
- El Monte Carlo: 100 robots sorteados alrededor de la planta real (masas e inercias ±10 %, k y c ±20 %, fricción de 0,02 a 0,08 N·m, carga de 0 a 0,08 kg), con encoder de 12 bits, velocidad filtrada a 20 Hz y 1 ms de retardo. Éxito: pieza a menos de 5 mm de B, sin tocar el obstáculo y con saturación de 5 % del tiempo como máximo.
- Tres puntos: A es home, por pedido del profesor. Recibe la pieza en A, la suelta en B, espera 0,5 s, la vuelve a agarrar y la suelta en C = (0,12; −0,32; 0,06) m. Dura 10 s. En los 100 robots, el PID con la red deja medianas de 0,26 mm en B y en C.
- Reconocimiento de caras: detector Haar de OpenCV, imagen de 20 × 20 en blanco y negro y un MLP (400 entradas, 40 neuronas ocultas, una salida por integrante). En fotos que no vio elige bien 26 de 26 y activa el robot en 20. Las caras ajenas se entrenan con todas las salidas en cero, y un umbral de 0,84 decide si el robot se mueve.
- Visión artificial: cámara virtual cenital, seis marcadores, `cv2.findHomography` y umbral HSV. Error de detección 0,31 mm de media (máximo 0,55 mm, 100 piezas); error de la punta al agarre 0,33 mm (50 tareas, 100 % de éxito). Si se calibra en la mesa y no a la altura de la tapa, el paralaje da 12 mm de error.

**Preguntas probables:**

- *¿Por qué calibran a la altura de la tapa?* La homografía vale solo para el plano donde están los marcadores. La pieza se mide en su tapa (z = 0,06 m); calibrando en la mesa el paralaje da unos 12 mm de error.
- *¿Los 0,33 mm valen para una cámara real?* No. Es un render con ruido, pose e intrínsecos que supusimos. Mide la cadena imagen, homografía, inversa y control. Una cámara real sumaría distorsión y error de calibración.
- *¿Por qué alrededor de la planta real y no de la nominal?* Porque la red se identificó sobre la planta real. Centrar en la nominal haría que la red compense un desajuste que no existe.
- *¿De dónde sale el ruido del encoder?* 12 bits son 4096 posiciones por vuelta: 360°/4096 ≈ 0,088°. El error de cuantización uniforme tiene desviación 0,088°/√12 ≈ 0,025°.
- *¿Las tolerancias son del artículo?* No. Son supuestos razonables; el artículo no las da.

**Trampa:** decir que el Monte Carlo "prueba" que el controlador funciona en cualquier robot. Prueba que funciona en esos 100 robots, dentro de esas tolerancias.

## Dávila Anaya, Nicolás Sebastián

**Láminas:** 6 (dos controladores), 9 (lazo discreto y retenedor), 13 (resultados de robustez), 17 (Simulink).

**Debe poder explicar:**

- PD + gravedad: τ = Kp e + Kd ė + G(q) + kq. El argumento de Lyapunov: V = energía cinética + ½eᵀKp e. Con Ḋ − 2C antisimétrica, V̇ = −q̇ᵀ(Kd + c)q̇ ≤ 0, y por LaSalle el error converge para una referencia fija. No garantiza seguimiento de trayectorias.
- Par calculado: τ = D(q)(q̈d + Kd ė + Kp e) + Cq̇ + G + kq + cq̇. Cancela la dinámica y deja un error lineal y desacoplado.
- El PID de la fase 3: polos triples en −ωn, o sea (s + ωn)³ = s³ + 3ωn s² + 3ωn² s + ωn³, de donde Kd = 3ωn, Kp = 3ωn², Ki = ωn³. Anti-windup: deja de integrar cuando algún par satura.
- El modelo de Simulink (lámina 17): trayectoria, un PID por articulación, par calculado con D, C y G, límite de ±5 N·m, robot (retenedor, dinámica directa y dos integradores), cinemática directa con Denavit-Hartenberg y visor 3D. La señal de la cara entra en el bloque **Cara reconocida**: 1 hace el recorrido, 0 deja al robot en home. Es no lineal porque D(q) cambia con la postura: en home, Kp equivale a 25,8, 107,2 y 14,5 N·m/rad.
- El retenedor de orden cero (lámina 9): el par se calcula cada T = 1 ms y se mantiene constante hasta la muestra siguiente. Equivale a un retardo de T/2: 1,15° de atraso con ωn = 40 rad/s.
- La estabilidad discreta: se linealiza el brazo en reposo, se discretiza con retenedor, como `c2d` en la Clase 11, y el lazo es estable si todos los polos cumplen |z| < 1.
- La tabla de la lámina 13 y por qué la diferencia la hace la integral.

**Preguntas probables:**

- *Si el par calculado sigue la trayectoria, ¿por qué da 0 % en el Monte Carlo?* Porque cancela con el modelo nominal y cada robot sorteado es distinto. El desajuste lento (rigidez, fricción, carga) deja un error permanente que sin integral nadie corrige: mediana de 41,6 mm al soltar.
- *¿Hasta qué periodo aguanta cada controlador?* PD + G 27,6 ms, par calculado 78,1 ms y PID 16,1 ms. Con un paso de retardo del sensor: 18,2, 36,8 y 6,7 ms. La simulación no lineal lo confirma: el PID se rompe entre 15 y 20 ms.
- *¿Por qué el PID aguanta menos?* Tiene ganancias más altas (Kp 3 veces y Kd 1,5 veces las del par calculado) y la integral agrega atraso de fase.
- *¿Por qué la red alimentada con la referencia ("deseada")?* Si la red recibe la medición, el ruido del encoder entra por la red y sacude el par. Con la referencia no hay ruido. Bajó la sacudida de 0,118 a 0,067 N·m por paso en la prueba previa.
- *¿Para qué la red si el PID ya da 100 %?* Precisión: la mediana al soltar baja de 0,74 a 0,27 mm y el p95 del error máximo de 14,2 a 3,8 mm.

**Trampa:** decir que el PD + G con Lyapunov "es estable, entonces sigue la trayectoria". Lyapunov y LaSalle garantizan regulación a un punto fijo, no seguimiento.

## Si falta alguien

Cada par se cubre mutuamente, porque sus temas se tocan:

| Si falta | Cubre |
|---|---|
| Koc (ganancias, robot móvil) | Dávila (controladores) |
| Meléndez (resultados nominales, demo) | Koc |
| Mancilla (modelo, IA A) | Paitan (verificación, IA B) |
| Paitan | Mancilla |
| Gutierrez (planificación, robustez, tres puntos, visión) | Dávila |
| Dávila (controladores, lazo discreto) | Gutierrez |

## Ensayo sugerido

1. Una pasada completa con reloj, cada uno con su lámina. Objetivo: unos 21 minutos; el docente fijó un máximo de 30.
2. Una ronda de preguntas cruzadas: cada integrante le hace a otro dos preguntas de esta guía que no sean de su propia sección.
3. Probar el video y el respaldo de MATLAB en la computadora con la que se va a proyectar.
