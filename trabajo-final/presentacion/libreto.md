# Libreto de la exposición final

Sigue `presentacion.pdf`. Veintiún láminas. Tiempo hablado: 18 min 55 s (1135 s) más la demostración de unos 2 min (la lámina 20 incluye los videos), unos 21 minutos en total. El docente fijó un máximo de 30 minutos, así que quedan unos 9 para mostrar Simulink en vivo y para preguntas. Si pide 15 minutos, se pueden pasar sin exponer las láminas 7, 10, 12, 15 y 19 (300 s; queda en 15 min 55 s con la demostración) y responder sobre ellas si preguntan.

La voz de cada lámina es una propuesta. El docente puede preguntarle a cualquiera, así que las respuestas del final las tiene que poder decir todo el grupo. Para prepararlas, ver [guia-de-estudio.md](guia-de-estudio.md).

Tiempos por lámina: 1 (20 s), 2 (55 s), 3 (55 s), 4 (60 s), 5 (50 s), 6 (60 s), 7 (55 s), 8 (50 s), 9 (60 s), 10 (60 s), 11 (65 s), 12 (55 s), 13 (65 s), 14 (60 s), 15 (60 s), 16 (55 s), 17 (60 s), 18 (60 s), 19 (70 s), 20 (demostración, 120 s), 21 (60 s). Suma: 1135 s hablados más 120 s de demostración.

## 1. Portada

Voz: Koc. Unos 20 segundos.

Buenas noches. Somos el grupo del trabajo final de Robótica y sistemas autónomos. Seguimos con el mismo robot del parcial, el brazo de tres grados de libertad de Ramzy, Hammad y Maged, 2024. Esta vez le sumamos la dinámica, el control y redes neuronales, y lo evaluamos en una tarea de pick and place.

## 2. Planteamiento del problema

Voz: Meléndez. Unos 55 segundos.

La tarea es tomar una pieza en el punto A, pasar por encima de un obstáculo y soltarla en el punto B. El robot es un brazo de rigidez variable: cada articulación tiene un resorte y un amortiguador.

El docente pide tres cosas. Que el resultado coincida con el artículo, que el robot siga la trayectoria y que llegue al objetivo sin pasarse. Además, los datos del modelo dinámico alimentan redes neuronales.

El objetivo concreto es soltar la pieza a menos de 5 milímetros de B, sin tocar el obstáculo. Y no solo con el robot que modelamos, sino también con un robot un poco distinto, que es lo que pasa en la realidad.

## 3. Modelado dinámico en forma cerrada

Voz: Mancilla. Unos 55 segundos.

El modelo es el de Lagrange: inercia por aceleración, más Coriolis, más gravedad, más el resorte y el amortiguador de cada articulación. Lo simplificamos a forma cerrada. Así simula rápido y no necesitamos el toolbox simbólico para generar los datos de la red.

Lo comprobamos de varias maneras. La derivada de la inercia menos dos veces Coriolis es antisimétrica, con una diferencia del orden de 10 a la menos 16. Sin amortiguamiento y sin par, la energía se conserva. Y el modelo está en MATLAB y en Python, con los mismos números.

Los parámetros son los de la Tabla 2 del artículo.

## 4. Verificación contra el artículo

Voz: Paitan. Unos 60 segundos. Señalar la tabla y después el número 2.

El docente pidió verificar contra el artículo, y al hacerlo encontramos una inconsistencia. El artículo usa dos centros de masa distintos para el mismo eslabón. En la matriz de inercia, del Apéndice A, el centro de masa del eslabón 2 está a 0,447 metros. En la gravedad, ecuación 22, está a 0,29. Y con los valores de la Tabla 2, el primero cae fuera del eslabón, que mide 0,29.

Un cuerpo no puede tener dos centros de masa. Nuestro modelo usa uno solo, medido desde la articulación anterior: 0,157 y 0,125 metros.

Demostramos que el álgebra del artículo es exactamente la nuestra con su centro de masa: la diferencia es menor que 10 a la menos 15. Es decir, el método coincide y lo que cambia es dónde se pone la masa. También corregimos tres erratas del Apéndice A.

## 5. Tarea y planificación de la trayectoria

Voz: Gutierrez. Unos 50 segundos. Señalar el obstáculo gris y los puntos de paso.

Aquí está la trayectoria de la punta. Sale de home, sube sobre A, baja a A y agarra la pieza de 0,04 kilos, sube, cruza hasta B y la suelta.

Cada tramo es una quíntica articular entre las inversas geométricas de los puntos, con velocidad y aceleración nulas en los extremos. Así no hay saltos de par.

El traslado se hace a 0,22 metros de altura. El obstáculo llega a 0,15, así que pasa por encima con holgura. Todo dura 8,5 segundos.

## 6. Dos controladores sobre el mismo modelo

Voz: Dávila. Unos 60 segundos. Señalar las dos ecuaciones.

Probamos dos controladores. El primero es PD más gravedad. Con la energía como función de Lyapunov y la antisimetría, la derivada es menor o igual que cero, y por LaSalle el error converge. Pero esto solo garantiza regulación a un punto fijo. Cuando el robot sigue una trayectoria, no compensa la inercia ni Coriolis.

El segundo es el par calculado. Cancela la dinámica con el modelo y deja un error lineal y desacoplado, con el amortiguamiento crítico que elegimos. Por eso sí sigue trayectorias.

El lazo es digital a 1 kilohercio, con el par saturado a más o menos 5 newton metro.

## 7. Criterio de ganancias: wn igual a 40

Voz: Koc. Unos 55 segundos. Señalar la columna del 40.

Las ganancias salen de una sola frecuencia, wn. El Kp es wn al cuadrado y el Kd es dos zeta wn, con zeta igual a 1, sin sobrepico.

Para elegir wn barrimos de 15 a 80 radianes por segundo. Con 40, el par calculado deja la punta a 4,4 milímetros como máximo. Es el menor valor que baja de 5 milímetros. Con más ganancia mejora, pero no hace falta. El par máximo casi no cambia y nunca satura. Y el muestreo de 1 kilohercio es 157 veces wn sobre 2 pi, así que el lazo digital no limita.

El PD más gravedad, en cambio, sigue lejos con 64 milímetros.

## 8. Resultados con la planta nominal

Voz: Meléndez. Unos 50 segundos. Señalar las filas de la punta.

Sobre la planta nominal, con la carga, el par calculado sigue la trayectoria: error articular medio de 0,32 grados, contra 2,45 del PD. En la punta, el máximo es 4,41 milímetros, contra 64,43.

Al soltar en B el error es de 3,32 milímetros con el par calculado. Con el PD es de 7,23, pero en el recorrido el error de la punta llega a 64 milímetros. Ninguno satura. Las tablas de MATLAB y de Python coinciden.

## 9. Lazo discreto y retenedor de orden cero

Voz: Dávila. Unos 60 segundos. Señalar el bloque del retenedor, después la tabla y al final el 16.

El controlador es un programa: calcula el par una vez por milisegundo. Entre dos cálculos, el retenedor de orden cero mantiene el par constante. Eso equivale a un retardo de medio periodo: a 1 milisegundo atrasa apenas 1,15 grados la fase del lazo.

Para analizarlo hicimos lo mismo que el ejemplo de la Clase 11: linealizamos el brazo en reposo y lo discretizamos con c2d, que usa el retenedor. Queda x de k más 1 igual a A k por x de k más B k por u de k. El lazo cerrado es estable si todos sus polos están dentro del círculo unitario.

La tabla da el periodo al que cada controlador se vuelve inestable. El más exigente es el PID: 16 milisegundos, o 6,7 si sumamos el retardo del sensor. A 1 kilohercio tenemos 16 veces de margen. Lo confirmamos en la simulación no lineal: el PID se rompe entre 15 y 20 milisegundos, como predice el modelo.

## 10. IA A: una red que siembra la cinemática inversa

Voz: Mancilla. Unos 60 segundos. Señalar los tres números.

La primera aplicación es cinemática inversa con una red 3-64-64-3, entrenada con 20 000 puntos de la rama codo abajo. Sola, tiene un error medio de 3,96 milímetros en la punta. No alcanza para agarrar, y la inversa geométrica es más rápida.

Su valor está en sembrar el método de mínimos cuadrados amortiguados, DLS. Con la red como punto de partida, DLS converge en 10,2 iteraciones, contra 28,5 desde home. Y falla 38 veces, contra 232.

Esas 38 fallas tienen el codo casi extendido, cerca de una singularidad. Ahí el jacobiano es casi singular y DLS se detiene con un residuo de unos 0,15 micrómetros, por encima de la tolerancia de 1 nanómetro. Es lo esperable.

## 11. IA B: la red aprende lo que el modelo no sabe

Voz: Paitan. Unos 65 segundos. Señalar la curva verde del gráfico.

La planta real difiere del modelo: rigidez por 0,7, amortiguamiento por 1,4 y fricción de Coulomb, además de la carga. Con esa planta el par calculado nominal pierde casi toda su ventaja: 56,6 milímetros de error máximo.

Entrenamos una red 10-64-64-3 con 60 trayectorias generadas con el modelo dinámico. Aprende el residuo, la diferencia entre el par real y el nominal, y lo sumamos como prealimentación. Con la red, el error máximo baja de 56,6 a 0,95 milímetros. Es la curva verde.

La red generaliza a cargas que no vio: 2,23 milímetros con 0,06 kilos. En el movimiento del artículo, que no es de la tarea, el pico es de 11,93 milímetros, cerca del borde de la región de entrenamiento. Interpola bien y extrapola peor.

## 12. Estudio de robustez: 100 robots distintos

Voz: Gutierrez. Unos 55 segundos.

La red mejora un robot: el que identificamos. Pero un robot real tiene tolerancias, la fricción cambia y la carga varía. Por eso sorteamos 100 robots: masas e inercias más o menos 10 por ciento, rigidez y amortiguamiento más o menos 20, fricción de 0,02 a 0,08, carga hasta 0,08 kilos. Además, el encoder es de 12 bits, la velocidad se filtra y hay 1 milisegundo de retardo.

Un agarre es exitoso si la pieza cae a menos de 5 milímetros de B, no toca el obstáculo y el par no satura más del 5 por ciento del tiempo.

Agregamos dos controladores: el par calculado PID, con acción integral, y el PID con la red alimentada por la referencia, para que el ruido del sensor no entre por la red.

## 13. Resultados de robustez

Voz: Dávila. Unos 65 segundos. Señalar la línea roja de 5 milímetros y las barras verdes.

Este es el resultado. A la izquierda, el error al soltar, y la línea roja son los 5 milímetros. A la derecha, el porcentaje de éxito.

PD más gravedad: 0 por ciento. Par calculado: 0. Par calculado con la red de la fase 2: 24 por ciento. Par calculado PID: 100. Y PID con la red deseada: 100, con una mediana de 0,27 milímetros al soltar.

La diferencia está en la acción integral. Los controladores sin integral no pasan del 24 por ciento. Con integral llegan al 100, y la red añade precisión.

## 14. Hallazgos principales

Voz: Koc. Unos 60 segundos. Señalar las tres tarjetas, de izquierda a derecha.

Tres hallazgos. Uno: lo que limita la precisión es el modelo, no el sensor. El ruido del encoder casi no mueve el error al soltar, porque la planta filtra. Lo que hace es sacudir el par que llega al motor.

Dos: la acción integral da la robustez. Sin ella, 24 por ciento como máximo. Con ella, 100.

Tres: una red identificada pertenece a su robot. Aplicada a otro, el par calculado con red llega a 160 milímetros de error, contra 4,4 sin red. La integral limita el daño, pero la red hay que volver a identificarla si el robot cambia, por ejemplo al cambiar la rigidez.

Y una observación honesta: con wn igual a 25, el PID con red deseada da la misma precisión con la mitad de sacudida en el par. Lo medimos solo sobre la planta real, no en el Monte Carlo.

## 15. Red robusta: reentrenar con robots sorteados

Voz: Paitan. Unos 60 segundos. Señalar las barras verdes de la figura.

Quedaba una pregunta: ¿sirve la red si la reentrenamos con muchos robots distintos? Sorteamos 40 robots con las mismas tolerancias y entrenamos la misma red. Los 100 robots del Monte Carlo no los vio.

El resultado es neutro. Sin integral, el éxito pasa de 24 a 27 por ciento. Con integral, los dos llegan a 100, y la red robusta queda apenas peor: 0,31 milímetros de mediana contra 0,27. Sobre el robot identificado empeora: el error máximo sube de 0,13 a 1,32 milímetros. Sobre la planta nominal el error máximo baja un poco, de 11,8 a 9,9.

La razón es que sus entradas no dicen qué robot es. Solo puede aprender la corrección media, y cada robot pide una distinta. La robustez la sigue dando la integral. Para que la red ayudara más, tendría que recibir la rigidez medida.

## 16. Recorrido de tres puntos

Voz: Gutierrez. Unos 55 segundos. Señalar A, B y C en la vista desde arriba.

El recorrido completo lo activa una cara. Si el sistema reconoce a un integrante del grupo, el robot arranca. Si es otra persona, no se mueve.

El punto A es el home. El robot recibe ahí la pieza, la suelta en B, la vuelve a agarrar y la deja en C. Son dos pick and place seguidos, en 10 segundos.

A la derecha está el error de la punta. En las zonas grises lleva la pieza. El par calculado, en azul, queda en unos 4 milímetros, porque no conoce el peso de la pieza. El PID no lineal, en verde, lo corrige.

Lo repetimos con los 100 robots distintos. Con el PID, los 100 sueltan a menos de 5 milímetros en B y también en C.

## 17. Control en Simulink: un PID no lineal por articulación

Voz: Dávila. Unos 60 segundos. Seguir el diagrama de izquierda a derecha.

Este es el control en Simulink. La trayectoria entrega dónde tiene que estar cada articulación. Cada una tiene su propio PID, que mira solo su error.

Después viene el modelo dinámico. Multiplica por la matriz de inercia y suma Coriolis, gravedad, resorte y amortiguador. Eso lo vuelve un PID no lineal: la misma corrección pide más par en la postura en que el brazo pesa más.

Las ganancias salen de ese modelo. Como cancela la dinámica, cada articulación queda con una ecuación de tercer orden, y le pedimos tres polos iguales en menos 40.

Arriba, la cinemática directa con Denavit-Hartenberg calcula la punta, y el visor muestra cómo llega a B y a C.

## 18. Robot móvil: estacionar con una tabla de inferencia

Voz: Koc. Unos 60 segundos. Señalar la celda 3 del centro de la tabla y después el 100 por ciento.

El temario pide estacionar un robot móvil con una tabla de inferencia. La nuestra es de siete por siete, con las particiones del código de clase. Las filas dicen cuánto está girado el robot y las columnas, cuánto está corrido.

Cada celda es una de siete salidas, de cero a seis. El tres del centro es volante recto: el robot ya está centrado y derecho. El cero es giro a fondo a un lado y el seis, a fondo al otro. Cerca del centro los giros son suaves.

En el código de clase cambiamos solo la tabla. Con la de partida, el robot queda bien estacionado menos del 5 por ciento de las veces. Con la nuestra, el 99,9 por ciento de mil posiciones al azar.

Después la pusimos en un robot con medidas y una cochera con 8 centímetros libres a cada lado. Si llega torcido a la boca, sale, se endereza y vuelve a intentar. Así estacionó desde las 300 posiciones que probamos, también con ruido.

## 19. Visión artificial: la cámara encuentra la pieza

Voz: Gutierrez. Unos 70 segundos. Señalar la cruz verde sobre la pieza.

Hasta aquí la pieza estaba siempre en un lugar conocido. Ahora una cámara virtual mira la mesa desde arriba y la pieza aparece en un lugar al azar. Es un render con ruido de píxel y luz distinta en cada imagen.

Con seis marcadores de posición conocida calculamos la homografía con OpenCV, y así pasamos de píxeles a metros. Detectamos la pieza por su color rojo en HSV y tomamos el centroide. Ese punto entra a la cinemática inversa híbrida y el par calculado PID con la red hace el resto.

En 100 posiciones al azar, el error de detección es de 0,31 milímetros de media y 0,55 como máximo. En 50 tareas completas, la punta queda a 0,33 milímetros de la pieza verdadera y todas pasan el criterio de 5 milímetros. La cámara, la pose y el ruido son supuestos nuestros: con una cámara real habría más error.

## 20. Demostración en simulación

Voz: Meléndez. Unos 2 minutos, que incluyen el video.

Mostramos dos brazos lado a lado, sobre la planta real, con la carga y el encoder de 12 bits. A la izquierda, PD más gravedad. A la derecha, el par calculado PID con la red deseada.

Ahora cambiamos al video `trabajo-final/demo/pick_and_place.mp4` y lo reproducimos. Dura 8,5 segundos; lo pasamos dos veces. Que el cursor señale la pieza roja, el punto B y el error de la punta que muestra el cuadro. En el cuadro de t igual a 4 segundos, el PD lleva un error de 70,4 milímetros y el PID, 0,0.

Al final, con el PD la pieza cae a 21,9 milímetros de B. Con el PID más la red, cae a 0,06 milímetros de B.

Después reproducimos una vez `trabajo-final/demo/tres_puntos.mp4`, de 10 segundos: sale de home, que es A, va a B y sigue a C. Con el PD la punta suelta a 33,5 milímetros de C; con el PID más la red, a menos de 0,1.

Si alcanza el tiempo, mostrar también `trabajo-final/demo/estacionamiento.mp4`, de unos 9 segundos: a la izquierda la maniobra y a la derecha las reglas que se activan.

Respaldo, si el video no abre: ejecutar `demo_pick_and_place` en MATLAB Online (ver `MANUAL-MATLAB.md`, sección 9). Es la versión con PD más gravedad contra el par calculado de la fase 2. La salida esperada es la pieza a 5,8 milímetros de B con PD más gravedad y a 1,9 milímetros con el par calculado. La red solo está en Python; hay que decirlo. Para mostrar el PID en MATLAB están `simular_fase4_tres_puntos` (sección 11) y el modelo de Simulink (sección 13). Antes de llevarlos a la exposición hay que haberlos ejecutado.

## 21. Conclusiones

Voz: Mancilla. Unos 60 segundos.

Cinco ideas para cerrar. El modelo dinámico en forma cerrada coincide con el álgebra del artículo, que usa dos centros de masa para un mismo eslabón. El par calculado con wn de 40 sigue la trayectoria, con 4,4 milímetros de error máximo en la planta nominal. Las redes ayudan: la inversa reduce iteraciones y fallas de DLS, y la de residuo lleva el error de 56,6 a 0,95 milímetros. Con 100 robots distintos, solo los controladores con integral llegan al 100 por ciento. Y la tabla difusa estaciona el robot móvil desde todas las posiciones probadas, si la dejamos corregir.

El límite: una red identificada es de su robot y hay que reentrenarla si el robot cambia; reentrenarla con robots sorteados, sin darle la rigidez, no lo resolvió. Gracias. Quedamos atentos a las preguntas.

## Si preguntan

Cualquiera del grupo.

**¿Dónde está la red convolucional?** No usamos una; lo consultamos y el método de la clase es suficiente. Usamos el método de la clase de visión: la foto se lleva a 20 por 20 en blanco y negro y la clasifica un perceptrón multicapa. Promediar bloques de la imagen es una convolución con un filtro fijo; una red convolucional aprendería esos filtros. Con pocas fotos por persona preferimos fijarlos. Es la mejora natural, y así está dicho en el informe.

**¿Cuáles son las ganancias de A a B y de B a C?** Las mismas: Kp 4800, Kd 120 y Ki 64000. Lo que cambia es la ganancia que ve cada motor, porque se multiplica por la inercia. En newton metro por radián, Kp vale 25,8, 107,2 y 14,5 en A; 90,2, 104,8 y 14,5 en B; y 80,6, 98,1 y 14,5 en C.

**Si es control de posición, ¿por qué hay una trayectoria?** El robot se detiene en cada punto. Entre puntos movemos la referencia de a poco. Con el salto directo de A a B los motores saturan el 40 por ciento del tiempo y el hombro se pasa 31 grados: la punta golpea la mesa.

**¿Por qué después de B parece que vuelve a A?** No vuelve. Levanta la pieza 16 centímetros justo encima de B, la traslada por arriba y baja en C. Si fuera directo, la punta iría todo el camino a 6 centímetros de altura, casi rozando la mesa. A esa altura todavía está a 22,6 centímetros de A. Los puntos de trabajo son solo A, B y C, y el título del visor dice en qué tramo va.

**¿Cómo entra la cara a Simulink?** Python escribe un 1 si reconoce a un integrante y un 0 si no. El modelo lee ese valor en el bloque Cara reconocida. Con 0, el robot se queda en home.

**¿Qué da la tabla en los límites?** Con x en 50 y el ángulo en 90, cero: volante recto. Con x en 0 y 90 grados, 50 a un lado; con x en 100, 50 al otro. En menos 90 grados con x en 0 da 9,8, y en 270 con x en 100, menos 9,7. Más allá del último pico de x la pertenencia queda en 1, así que siempre hay una regla activa.

**¿Qué pasa si se para alguien que no es del grupo?** La red se entrena también con caras ajenas, con todas las salidas en cero, y si la salida mayor no llega a 0,84 el robot no se mueve. Con cada integrante haciendo de desconocido, rechaza 25 de 26 fotos. No es infalible: la única persona ajena que probamos pasó cuando la red no había visto sus fotos. Se mejora con más caras ajenas.

**¿Por qué rechaza a veces a un integrante?** Por el umbral. En fotos que no vio, la red elige bien las 26, pero solo 20 superan 0,84. Bajarlo aceptaría a más integrantes y también a más desconocidos. Ayuda tener fotos con la luz del lugar.

**¿La cámara es real?** No: es un render con ruido que definimos nosotros, y la cámara, su pose y el ruido son supuestos. Con una cámara real habría distorsión del lente y error de calibración. El resultado mide la cadena imagen, homografía, inversa y control, no una cámara física.

**¿Por qué ese centro de masa y no el del artículo?** Porque el artículo usa dos para el mismo eslabón: 0,447 metros en la inercia y 0,29 en la gravedad. Con los valores de la Tabla 2, el primero cae fuera del eslabón. Usamos uno medido desde la articulación anterior, el único que cae sobre el eslabón y es el mismo en la inercia y en la gravedad. Demostramos que el álgebra es la misma, con diferencia menor que 10 a la menos 15.

**¿Por qué wn igual a 40?** Salió de un barrido de 15 a 80 radianes por segundo sobre la tarea con carga. Es el menor con el que el par calculado nominal deja la punta a menos de 5 milímetros: 4,4. Con wn de 25, la observación es que el PID con red deseada da la misma precisión con menos sacudida, pero solo la medimos sobre la planta real.

**¿Por qué el residuo y no el modelo completo?** El modelo físico ya está y es correcto en lo que sabe. Lo que falta es pequeño y difícil de modelar: fricción, desajuste de resorte y amortiguador, y la carga. Una red pequeña aprende esa diferencia con muy poco error, de 0,005 a 0,008 newton metro en trayectorias nuevas, y conserva la estructura física.

**¿Qué pasa si cambia la rigidez?** La red no lo tolera. Un más o menos 20 por ciento en k son unos 0,3 newton metro que nadie compensa, y el error sube de 0,2 a 13 milímetros. Es serio porque el robot del artículo es de rigidez variable. La integral lo absorbe; la red hay que reidentificarla.

**¿Y si se reentrena la red con robots sorteados?** Lo probamos con 40 robots: el éxito casi no cambia (27 contra 24 por ciento sin integral, 100 con integral) y sobre el robot identificado empeora. Sus entradas no distinguen un robot de otro y solo aprende la corrección media. Con 40 robots, además, memoriza: la validación sube desde la primera época.

**¿Por qué la acción integral?** Anula el error permanente de un desajuste lento, como el de rigidez o fricción. Con los polos en menos wn no hay sobrepico, y deja de integrar cuando el motor satura, para evitar el windup. Es lo que lleva el éxito de 24 a 100 por ciento.

**¿Cuál es el argumento de Lyapunov?** Para el PD más gravedad, la función es la energía cinética más la energía del resorte virtual. Con la antisimetría de la derivada de D menos 2C, la derivada es menos qdot transpuesta por (Kd más c) por qdot, menor o igual que cero. Por LaSalle, el error converge para una referencia fija. No garantiza seguimiento.

**¿Y el ruido del sensor?** Casi no mueve el error al soltar, porque la planta lo filtra. Lo que hace es sacudir el par, y esa sacudida crece con wn y con Kd. Por eso alimentamos la red con la referencia y no con la medición.

**¿Qué son las fallas de DLS?** Son 38 de 4000 puntos desde la red, contra 232 desde home. Todas tienen el codo casi extendido, cerca de una singularidad: el jacobiano está casi singular y DLS se detiene con un residuo de unos 0,15 micrómetros, por encima de la tolerancia de 1 nanómetro.

**¿Por qué el retenedor equivale a un retardo de T/2?** Porque mantener una muestra constante durante T es, en promedio, entregarla medio periodo tarde. Su función de transferencia, 1 menos e a la menos sT, sobre s, tiene fase de menos omega por T sobre 2. Con wn igual a 40 y T de 1 milisegundo son 1,15 grados.

**¿Por qué el PID aguanta menos periodo que el par calculado?** Sus ganancias son más altas: Kp es 3 veces y Kd 1,5 veces las del par calculado. Además, la integral agrega atraso de fase. Las dos cosas lo hacen más sensible al retardo del retenedor. Al crecer T sale del círculo un par complejo, una oscilación lenta. En PD más gravedad y en el par calculado, en cambio, sale un polo real por z igual a menos 1: el modo rápido del amortiguamiento, que cambia de signo en cada muestra.

**¿Por qué Python para la IA?** Escribimos las redes en numpy, sin librerías de aprendizaje, y generamos los datos con la misma forma cerrada que usa MATLAB. El control sí corre en las dos, y PD más gravedad y par calculado dan la misma tabla. La red está solo en Python. El PID también está en MATLAB, en `simular_fase4_tres_puntos`, y en Simulink.

**¿Cómo se llega del Denavit-Hartenberg a las ganancias?** Con Denavit-Hartenberg se ubica cada eslabón. De ahí salen los jacobianos de los centros de masa, que dan las velocidades y la energía cinética. Con Lagrange, esa energía y la potencial dan D, C y G. El par calculado cancela esos términos y las ganancias se eligen por los polos: 3 wn al cuadrado, 3 wn y wn al cubo.

**¿Por qué es no lineal si cada articulación tiene un PID común?** Porque la salida del PID se multiplica por D(q) y se le suman C, G y el resorte, que dependen de la postura. Visto desde el motor, la ganancia cambia mientras el brazo se mueve.

**¿Qué pasa en B?** El robot suelta la pieza, espera medio segundo y la vuelve a agarrar. Así lo confirmó el profesor, que también pidió que A sea el home. Las coordenadas de C las elegimos nosotros. La pinza cierra de forma ideal en la simulación. Sobre la planta real, con el PID la punta llega a menos de 1 milímetro de la pieza; con PD más gravedad llega a 22,4 milímetros de A y en un robot real no la agarraría.

**¿Cómo se calcula el volante con la tabla?** Con Mamdani. Se mide cuánto pertenece x y cuánto pertenece el ángulo a cada conjunto. Cada regla vale el mínimo de los dos, las salidas recortadas se unen con el máximo y el centroide da el ángulo. El resultado se multiplica por 1,5, como en el código de clase. Por ejemplo, con x de 0,20 metros y menos 20 grados se activan cuatro reglas y el volante queda en 20 grados.

**¿Por qué lógica difusa y no un control lineal?** Al primer intento empatan: 73 contra 69 por ciento. La tabla gana en dos casos. Desde el doble de distancia estaciona el 100 por ciento y el lineal el 72, porque da vueltas en círculo. Y con el volante descalibrado queda a 3 milímetros del eje, contra 12 del lineal. Si todo es ideal, el lineal queda un poco más centrado. Además, cada regla se entiende y se corrige por separado.

**¿De dónde sale la tabla?** Las particiones y el modelo son los del código de clase. Las 49 celdas son nuestras: partimos de la tabla clásica de franjas diagonales y una búsqueda cambió de a una celda, con su simétrica, mientras bajara el error final. Buscamos con 250 posiciones y evaluamos con otras 1000.

**¿Qué supuestos hicieron?** El paper no da la gravedad, los motores, el reposo de los resortes ni las unidades de k y c. Las tolerancias del Monte Carlo y el encoder de 12 bits son supuestos razonables, no datos del artículo. La planta real de la IA B es un escenario elegido, no una medición.
