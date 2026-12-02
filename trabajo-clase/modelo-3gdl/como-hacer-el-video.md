# Video: modelar el manipulador de 3 GDL

Una persona graba y una persona sube. Duración: 10 a 15 minutos. El archivo que se explica es `modelar_3gdl.m`, en esta misma carpeta.

El robot es el de Ramzy, Hammad y Maged (2024), el mismo del parcial. El parcial hizo la cinemática. Este video hace el modelo dinámico por Lagrange, con las masas, los centros de masa y los momentos de la Tabla 2.

## Antes de grabar

1. Abre MATLAB Online.
2. Sube `modelar_3gdl.m`.
3. Corre el archivo una vez, completo. Hace falta Symbolic Math Toolbox, el mismo que ya usaron con el manipulador de 2 GDL. La primera pasada puede tardar un poco: está derivando la matriz de inercia.
4. La ventana de comandos tiene que cerrar con estos valores, en la postura `q = (0.4, 0.7, -0.8)` rad. Si el formato muestra más decimales, las primeras cifras son estas.

Error de la punta contra las ecuaciones (6)–(8): ceros, del orden de `1e-16` o exactamente 0.

`D`, en kg·m²:

```
0.0248    0        0
0         0.0298   0.0068
0         0.0068   0.0030
```

`G`, en N·m: `0`, `0.754`, `0.180`.

Par en reposo, en N·m: `0.664`, `1.916`, `-1.148`.

La línea `D simetrica` tiene que quedar en cero. Si `D` no sale simétrica, hay un error y no se graba todavía.

5. Agranda la letra del editor hasta que se lea en el video. En MATLAB Online es el zoom del navegador.

## Cómo grabar

Graba solo la ventana de MATLAB: el editor con el `.m` y la ventana de comandos. Deja fuera el chat, el correo y las carpetas de la clase.

En Mac: QuickTime, Archivo, Nueva grabación de pantalla. Antes de empezar, en el menú de la grabación elige el micrófono. Recorta el área a la ventana de MATLAB.

En Windows: Xbox Game Bar con Win+Alt+R, o la grabación de la herramienta Recortes, con el micrófono activado.

Córrelo antes, como dice la sección anterior. En el video no dejes el symbolic en silencio. Muestras el código por secciones y al final bajas a la ventana de comandos que ya imprimió. Si quieres que se vea el botón Run, lánzalo y corta la espera en la edición.

Habla una sola persona. Con las ecuaciones leídas en voz alta son unos trece minutos. Si te acercas a 15, en Christoffel di la idea y no recites los tres subíndices.

Al leer: «q punto» es la velocidad, «q doble punto» es la aceleración, «transpuesta» es el apóstrofe del código, «sub» es el subíndice.

## Qué decir

### 0:00 a 1:20. El robot

"Este video modela el manipulador de tres grados de libertad que el grupo ya eligió: el brazo de Ramzy, Hammad y Maged, 2024. Tiene tres articulaciones rotativas. La primera gira alrededor de un eje vertical y las dos siguientes alrededor de ejes horizontales paralelos. En el parcial se simuló la cinemática. Aquí se arma el modelo dinámico. El par que tiene que hacer el motor se lee así: tau igual a de por q doble punto, más ce por q punto, más ge, más k por q, más c por q punto. De es la inercia, ce es Coriolis, ge es la gravedad, k es el resorte y c es el amortiguador."

Señala el comentario de las primeras líneas. La ecuación completa está en la línea de `tau`; si todavía no se ve, la señalas otra vez a los 7 minutos.

### 1:20 a 3:00. La Tabla 2

"Los números salen de la Tabla 2 del paper. Largos: 0.04, 0.29 y 0.24 metros. l2 se queda en 0.29, que es el valor publicado. Masas: 0.772, 0.215 y 0.148 kilogramos. Los momentos principales están en estas tres matrices diagonales. El paper dice que los productos de inercia se toman como cero, que la dinámica del motor se desprecia y que el peso del motor ya va dentro de la masa del eslabón. k vale 1.66 en las tres articulaciones y c vale 1.3. La rigidez la midieron ellos. El amortiguamiento lo suponen. El PDF no escribe la unidad de k ni de c. g es 9.81, el de los scripts de la clase: la Tabla 2 no trae la gravedad."

Señala el bloque de parámetros, de la línea de `l1` hasta `g`.

### 3:00 a 5:00. Dónde está cada masa

"La cadena es la misma Denavit–Hartenberg del parcial. Cada fila se lee: erre sub zeta de theta, por la traslación a, cero, d, por erre sub x de alfa.

La punta se compara con las ecuaciones (6), (7) y (8). Se leen así. Equis de la punta: coseno de q uno, por ele dos coseno de q dos, más ele tres coseno de q dos más q tres. Ye de la punta: la misma cuenta, con seno de q uno. Zeta de la punta: ele uno, más ele dos seno de q dos, más ele tres seno de q dos más q tres. En la ventana de comandos ese error sale en cero.

El paper llama a X, Y, Z la distancia de la articulación al centro de masa. En el eslabón 2 esa distancia es 0.157 m y el eslabón mide 0.29 m. En el eslabón 3 es 0.125 m y el eslabón mide 0.24 m. Las dos masas quedan sobre el eslabón, medidas desde la articulación anterior. Por eso la traslación de la fila DH se corta en X2 y en X3, no en el largo completo.

El eslabón 1 trae el vector (0, 0.04, 0.0245). Y1 es igual a l1, así que esa coordenada se toma como la altura de la masa, y Z1 como un desplazamiento de 2.45 cm al costado. El paper no le pone nombre a esos tres ejes. El apéndice A escribe términos del tipo l2 más X2, pero esas líneas salen partidas en el PDF. Usar esa suma pondría el centro de masa del segundo eslabón en 0.447 m, fuera de los 0.29 m del eslabón. Por eso el script no la usa."

Señala `p1`, `T2c` y `T3c`.

### 5:00 a 7:00. D, C y G

"El jacobiano lineal es la derivada de la posición de cada centro de masa respecto de q. El angular lleva el eje de cada articulación que mueve a ese eslabón. El eje de q tres coincide con el de q dos, porque los dos giros son paralelos.

De se lee así: la suma, en cada eslabón, de eme por jota uve transpuesta por jota uve, más jota omega transpuesta, por erre, por el tensor de inercia, por erre transpuesta, por jota omega. Es la misma fórmula del script de dos grados de libertad de la clase. La energía cinética queda dentro de esa matriz. Se lee: un medio de q punto transpuesto, por de, por q punto. Es lo mismo que un medio de eme velocidad al cuadrado, más un medio de omega transpuesto por el tensor, por omega.

Ce sale del lazo de Christoffel. Ce sub k jota se lee: la suma en i de un medio, por la derivada de de sub k jota respecto de q sub i, más la derivada de de sub k i respecto de q sub jota, menos la derivada de de sub i jota respecto de q sub k, y eso multiplicado por q punto sub i.

La potencial se lee: menos la suma de cada masa por el vector de la gravedad, punto, la posición de su centro de masa. Ge es la derivada de esa potencial respecto de cada ángulo. La altura es zeta, porque el eje de la base apunta hacia arriba.

La primera componente de ge sale cero. La primera articulación es vertical: girarla no cambia la altura de ninguna masa, y la gravedad no hace par sobre ella."

Señala `Jv`, la línea de `D`, el lazo de `C` y la línea de `Ep`. Si el tiempo aprieta, de Christoffel di solo: «ce se arma derivando de respecto de los tres ángulos, y cada término va multiplicado por una velocidad».

### 7:00 a 9:30. El par, y la ecuación (19)

"La ecuación (19) del paper se lee: eme de q, por q doble punto, más ce de q y q punto, por q punto, más ge de q, igual a tau más tau sub efe. Tau sub efe es el par de los resortes.

El resorte, en la ecuación (15), es un medio de k por q al cuadrado, en cada articulación. Derivado respecto del ángulo queda k por q. El ángulo de reposo de esa cuenta es cero.

La disipación de Rayleigh, ecuación (17), se lee: un medio de c uno por q uno punto al cuadrado, más un medio de c dos por q dos punto al cuadrado, más un medio de c tres por q tres punto al cuadrado. En la ecuación (18) esa función entra derivada respecto de la velocidad, y eso es c por q punto. La ecuación (19) no la desarrolla.

En el script las dos pasan al lado del motor. La línea de tau se lee: de por q doble punto, más ce por q punto, más ge, más k por q, más c por q punto."

Señala la línea de `tau`.

### 9:30 a 12:00. Los números

"La postura de comprobación se lee: q uno, q dos, q tres igual a cero punto cuatro, cero punto siete, menos cero punto ocho radianes. En grados, cerca de veintitrés, cuarenta y menos cuarenta y seis. Es la postura con la que se comprobó el parcial. No es una postura del paper.

Con velocidad y aceleración en cero, el par es ge más k por q. Se lee: cero punto seiscientos sesenta y cuatro, uno punto novecientos dieciséis, menos uno punto ciento cuarenta y ocho newton metro.

De, en esa postura, se lee casilla por casilla. De uno uno, cero punto cero dos cuatro ocho. De dos dos, cero punto cero dos nueve ocho. De tres tres, cero punto cero cero tres. De dos tres y de tres dos, cero punto cero cero seis ocho. El resto de la matriz, cero. Tiene que salir simétrica.

Ge se lee: cero, cero punto setecientos cincuenta y cuatro, cero punto ciento ochenta newton metro.

La última línea usa una velocidad de ejemplo. Se lee: q punto igual a cero punto dos, menos cero punto uno, cero punto tres radianes por segundo. Sirve para que Coriolis y el amortiguador no queden en cero. Esa velocidad no es un dato del banco. El número que imprima MATLAB se lee tal cual, componente por componente."

Lee la ventana de comandos de arriba hacia abajo: el error de la punta, D, G, el par en reposo y el par con velocidad.

Cierre, en una frase: "Con esto el brazo de tres grados de libertad queda con el mismo modelo que la clase usa para pasar al control: D, C, G y el par. Los k y los c quedan con el valor de la Tabla 2 y sin unidad impresa."

## Si preguntan

La postura 0.4, 0.7, −0.8 rad sirve para comprobar. En el paper, el movimiento con el que validan la dinámica es otro: q2 de 90° a 16°, q3 de 0° a −45° y q1 de 0° a −43°.

El brazo del paper flexiona. Ellos concentran esa flexión en un resorte y un amortiguador por articulación. Este script hace esa versión, con la cadena rígida del curso. La rigidez medida es 1.66 y el amortiguamiento supuesto es 1.3. La unidad no está en el PDF.

I1xx es 2.47 por 10 a la menos 4. En la tabla, el 3 de la columna de al lado se pega a la cifra si uno lee rápido.

El modelo de dos grados de libertad de Maldonado es el ejemplo con el que la clase aprendió Lagrange. El manipulador de este video es el de tres grados de libertad del paper elegido.
