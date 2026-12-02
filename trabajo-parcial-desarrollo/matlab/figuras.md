# Figuras de la simulación

Las genera `simular_parcial` y las guarda en `figuras/`. Los largos son los de la Tabla 2 de Ramzy et al. (2024): \(l_1 = 0{,}04\) m, \(l_2 = 0{,}29\) m, \(l_3 = 0{,}240\) m.

## 1. Cadena en la postura de prueba

![Cadena en q de prueba](figuras/01_cadena_en_la_postura_de_prueba.png)

Postura \(q = (0{,}4;\ 0{,}7;\ -0{,}8)\) rad. Los círculos son la base, la articulación 1 y la articulación 2. La estrella es la punta. En este punto la cadena de Denavit–Hartenberg y las ecuaciones (6)–(8) coinciden.

## 2. Espacio de trabajo

![Espacio de trabajo](figuras/02_espacio_de_trabajo.png)

A la izquierda, la nube de puntos que alcanza la directa dentro de los límites adoptados. A la derecha, el corte \(x = 0\), con forma de herradura, para compararlo con la Figura 5 del artículo. El alcance máximo es \(0{,}57\) m. Esos límites no están en el paper.

## 3. Singularidades

![Singularidades](figuras/03_singularidades.png)

A la izquierda, \(\det J\) en el plano \((q_2,\ q_3)\). El rojo es donde se anula: la raya horizontal es el codo estirado y la inclinada es la punta sobre el eje de \(q_1\). A la derecha, \(|\det J|\) durante la trayectoria quíntica de 3 s. Esa curva no pasa por cero.

## 4. Cinemática diferencial

![Velocidad de la punta](figuras/04_cinematica_diferencial.png)

Velocidad de la punta en la misma quíntica. En color, \(J(q)\,\dot q\). En negro discontinuo, la derivada numérica de la posición. Las dos curvas van juntas. La diferencia máxima es del orden de \(10^{-5}\) m/s.

## 5. Validación contra la Tabla 3

![Validación Tabla 3](figuras/05_validacion_tabla_3.png)

Veintiséis posturas del artículo. A la izquierda, el modelo con los largos de la Tabla 2 contra la medición de la cámara: los puntos caen sobre la recta. A la derecha, el error de cada postura contra la cámara y contra la columna teórica. El error medio contra la cámara queda entre 1 y 3,5 mm. La simulación no cambia \(l_2\).

## 6. Error de control

![Error de control](figuras/06_error_de_control.png)

Arriba, la norma del error del control de posición, en escala logarítmica. Baja hasta el orden de \(10^{-16}\) m. Abajo, el seguimiento durante 20 s. El error se mantiene bajo \(1{,}4\times 10^{-4}\) m.

## 7. Control de posición

![Control de posición](figuras/07_control_de_posicion.png)

La cadena negra es el inicio, \(q = (0{,}15;\ 0{,}55;\ -0{,}4)\) rad. La verde es el final. La estrella es el objetivo, \((0{,}406;\ 0{,}172;\ 0{,}272)\) m, y la curva azul es el camino de la punta. La ley es la de la clase 7: \(\dot q = J^{+} K \tanh(e)\), con \(K = 8I\).

## 8. Seguimiento

![Seguimiento cartesiano](figuras/08_seguimiento.png)

La línea punteada es la referencia y la azul es la punta. Se ven casi como una sola curva. La referencia gira alrededor de la punta de \(q = (0{,}5;\ 0{,}9;\ -0{,}8)\) rad, con amplitudes de 3, 3 y 2 cm. La ley es \(\dot q = J^{+}(\dot h_d + e)\).

## 9. Interpolador cúbico

![Polinomio cúbico](figuras/09_interpolador_cubico.png)

Arriba, \(q(t)\) del polinomio cúbico de la clase 6, en 3 s. Las tres articulaciones salen y llegan con velocidad nula: las curvas nacen y mueren horizontales. Abajo, esa misma \(q(t)\) pasada por la directa, que es el camino de la punta.
