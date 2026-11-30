# Traspaso de competencia UVM · 30 de noviembre de 2026

## Punto de partida para el próximo chat

En competencia quedan la cámara frontal conectada a la Pi, MegaPi, encoders, dos sensores de color de piso, P7 y botón del pin 4. La PC y la cámara externa quedan fuera. La salida puede variar. El operador confirmó que ayudó en la entrega azul. La meta pendiente es una entrega desde el arranque en frío, sin asistencia, con inicio y parada por botón.

**Versión comprobada.** La última carpeta de control de la Pi fue `~/pista-uvm/control-20261130-033444-953502`. Sus archivos `ronda_uvm.py` y `pista_uvm.py` coincidieron por SHA-256 con los locales en `herramientas/` (HEAD `03d4889`). La bitácora también coincide. Está en `sesiones/pista-oficial/ronda-20261130-033444-953502/20261130-033458-453075/bitacora.jsonl`. El directorio padre contiene el video externo. La Pi mostró la cámara USB frontal en video0/video1 y el servicio wro-vision activo y habilitado. El servicio arranca visión. La ronda actual se inicia desde el lanzador de la PC.

**Qué consumió la ronda.** Salida en el segundo 25,0 de bitácora, carga azul en 30,4 y entrega registrada en 195,3. En esos 165 s de traslado hubo 75 entradas a `evade_border`. Cada una manda retroceder 340 ms y girar 620 ms. Solo esas esperas suman 72 s. El total de la ronda fue de 106 evasiones y 10 eventos «ronda borde». Son contadores distintos; para identificar qué activó cada evasión hay que registrar su origen. Después de la entrega hubo 55 rechazos por eco lejano. La ronda anterior registró carga roja y cero entregas. El rendimiento de la última captura azul incluye la preparación favorable descrita por el operador.

**Decisión propuesta.** Conservar el procesamiento rápido y la garra actuales. Del sketch `robot_WRO/prueba_wwl1_NACIONAL/prueba_wwl1_NACIONAL.ino`, recuperar la idea de tramos y giros que terminan por encoder, con corrección visual cercana. Ese sketch incluye una ruta de torres y otra mecánica. Implementar la misión para el chasis UVM actual.

1. **Encendido y botón.** Ejecutar la misión en la Pi al encender, incluso sin red. Un solo proceso controla el serial y un solo propietario abre la cámara. Reutilizar la calibración instalada. Esperar la primera pulsación y liberación. Una segunda pulsación durante cualquier fase debe parar tracción y accionamiento de garra en la MegaPi y enclavar la parada. Descartar consignas pendientes de la Pi hasta una nueva salida deliberada. Hoy el firmware expone el pin en el texto de estado y Python lo consulta al esperar el inicio. Comprobar el paro también durante un giro, cierre y pérdida del enlace serie. El margen numérico de PISTA/MAPA es de práctica manual y queda fuera del flujo de competencia.
2. **Orientación antes de recoger.** Desde una posición con espacio para el giro completo de la garra, hacer un barrido lento. Si la salida está pegada al marco, entrar primero por el blanco mirando hacia las piezas. Acumular ángulo real por diferencia de encoders y usar el gyro solo mientras concuerde. En cada vista detectar un tramo continuo de unión blanco/color, enmascarando piezas y mordazas. El detector actual promedia todos los píxeles del color y puede tomar la propia carga por destino. Guardar color, rumbo, pose de observación y calidad; estimar distancia solo dentro de la geometría de suelo calibrada. Terminar al reunir referencias suficientes o completar una vuelta. Si solo se ve blanco, avanzar hacia el interior despejado y tomar otra vista. Un giro en un punto permite medir direcciones. La posición se corrige al observar un vértice, una segunda referencia o al cruzar una unión conocida.
3. **Recogida y entrega.** Buscar sobre blanco. Tras cerrar, usar la pose actual y la entrada estimada del color para elegir el giro corto. Si solo hay una dirección antigua, usarla para acotar un barrido y readquirir la entrada. Avanzar con corrección visual hacia el tramo blanco/color y encoders entre observaciones. Confirmar suelo del color de la carga, entrar la distancia medida para toda su base, soltar y retirarse. Reutilizar las referencias en la siguiente recogida.
4. **Dos cambios concretos en decisiones.** Si aparece negro en imagen, determinar si el marco intercepta la trayectoria próxima. Una franja distante o lateral permite corregir el rumbo mientras se conserva el destino. Si un TCS pisa negro, responder al borde y observar de nuevo. Evitar repetir el mismo retroceso y giro sobre la misma vista. Para P7 lejano con pieza visualmente centrada, hacer una comprobación corta de entrada en mordazas. Si la imagen la confirma de forma estable, permitir el cierre y verificar sujeción. Si sigue ambigua, abandonar ese intento y cambiar de ángulo antes de volver.

**Orden de validación.** Encender solo con batería y frontal, iniciar y detener con el botón. Luego aislar el traslado con carga y destino fuera de vista. Por último, recoger y entregar sin ayuda desde dos orientaciones distintas, incluyendo una con gyro deshabilitado. Medir tiempo carga–suelta, evasiones con su causa y posición final de la pieza. La corrida del día 30 es la referencia de comparación. Estas mejoras quedan pendientes de implementación.

## Historial del 29 de noviembre de 2026

**Resultado físico de la ronda autónoma: cero entregas observadas en los cuatro colores (`amarillo: 0`, `verde: 0`, `rojo: 0`, `azul: 0`).** Se validaron cierre sobre pieza centrada, sujeción en movimiento y giro con carga, compensación de motores (`0,938`), respaldo por encoders y lectura continua del giroscopio pese a errores I2C. Queda pendiente lograr la primera entrega completa en pista.

## Qué se implementó

Abrir **RONDA.cmd** y esperar **LISTO PARA PULSAR**. El operador debe confirmar pista despejada y estar junto al interruptor antes de dar la salida. Mantener el botón físico del pin 4 presionado un segundo y soltarlo. El lanzador copia los módulos de control a la Pi y guarda la bitácora de la corrida. Con FFmpeg disponible en Windows, también graba desde **1080P Web Camera** por DirectShow. **PISTA.cmd** sigue disponible para los mandos manuales y la prueba recta `auto`.

El código principal está en [ronda_uvm.py](../herramientas/ronda_uvm.py). Incluye:
- Salida desde color hacia blanco y exploración relativa por celdas de 15 cm.
- Verificación de carga con **máscara interior erosionada (7×7)** de la pieza capturada (`ROI y=115..360`), resistente a piezas vecinas en la vista y al cambio de fondo blanco a triángulo de color.
- Protección del marco negro filtrando únicamente píxeles oscuros de baja saturación (`S < 85`) fuera de las máscaras de color (`map == 0`), evitando falsos disparos en triángulos sombreados.
- Signo físico corregido de giros (`a` = `(+, -)` antihorario, `d` = `(-, +)` horario), factor de recorte de motor izquierdo (`0,938` de `prueba_wwl8_opt`), pulsos de crucero (`240 ms` recto / `220 ms` giro) y pulsos finos escalados al alinear piezas (`100 ms` si `|error| <= 75 px`, `140 ms` si `|error| <= 165 px`, `PWM 75/80`).
- Uso del giroscopio aun con reintentos I2C menores (`<= 25` errores/pulso) si concuerda con los encoders (`<= 8°`), con respaldo automático por encoders (`(delta[1]-delta[0])*90/634`) cuando falta, discrepa o supera ese umbral de errores.
- Mapeo de zonas de color en el horizonte con carga, esquive de piezas vecinas en ruta y doble verificación de suelta con retirada hasta liberar las mordazas.

## Causas por las que aún no se completó una entrega (Corridas 1–4)

1. **Corrida 1 (`20261129-222513-339560`, [ronda-entrega-01.mp4](../sesiones/pista-oficial/ronda-entrega-01.mp4)) — Falso aborto de sujeción + signo/deriva:**
   - **Qué funcionó:** Cerró sobre la pieza azul (`P7 = 5,6–5,7 cm`), mantuvo sujeción real durante 25 pulsos (~38 cm) y 2 giros con carga, y el respaldo por encoders evitó el aborto pese a 118 errores I2C del giroscopio.
   - **Por qué falló:** Al acercarse a una pieza amarilla vecina (`125,4 s`), esta entró en el rectángulo sin máscara de `held()` y bajó `TM_CCOEFF_NORMED` a `0,711` (`< 0,76`), disparando un falso `Pieza perdida o sujeción sin confirmar` cuando la pieza azul seguía dentro de la garra (`ronda-ultima-vista.jpg`). Además se detectaron signos invertidos en `a`/`d` y deriva hacia la izquierda por desbalance de motores. **Corregido** (reproducción en `ronda-ultima-vista.jpg` sube a `0,878`).
2. **Corrida 2 (`20261129-225545-986177`, [ronda-entrega-02.mp4](../sesiones/pista-oficial/ronda-entrega-02.mp4)) — Falso `marco: True` sobre verde sombreado + giro prematuro:**
   - **Qué funcionó:** 17/18 pulsos usaron el giroscopio activamente pese a 114 errores I2C, el trim `0,938` mantuvo la recta y los giros de `+60°` y `−127°` coincidieron con el video externo.
   - **Por qué falló:** `survey()` marcaba la celda `lookahead` como `searched` antes de pisarla, desviando al robot hacia los bordes a los 13 cm; luego una franja de `84×2 px` de triángulo verde sombreado (`V=59 < 65`, `S=238,5`) disparó un falso `marco: True` (`113,7 s`). **Corregido** (`edge=False` al reproducir `ronda-ultima-vista.jpg`).
3. **Corrida 3 (`20261129-230525-411444`, [ronda-entrega-03.mp4](../sesiones/pista-oficial/ronda-entrega-03.mp4)) — Oscilación al alinear la pieza azul:**
   - **Qué funcionó:** Entró recto al rombo blanco (`35,7 cm`), sin falsos `marco`, con giroscopio activo y localizó la pieza azul al frente (`error ≈ +92..+105 px`).
   - **Por qué falló:** Para `|error| = 92..105 px` aplicó giro de crucero (`220 ms`, ~`17–18°`), sobrepasando el centro de un lado al otro en bucle sin entrar a `±20 px`. **Corregido** (giro fino de `100/140 ms` en `ronda_uvm.py`, pendiente de ensayo físico).
4. **Corrida 4 (`20261129-231654-299620`, [ronda-entrega-04.mp4](../sesiones/pista-oficial/ronda-entrega-04.mp4)) — Borde de unión en el vértice de salida:**
   - **Por qué falló:** El robot arrancó con el sensor izquierdo justo sobre la costura/borde entre la punta blanca del vértice y el triángulo verde (`IZQ C=2278`). En el primer pulso (`97,2 s`), `IZQ` cayó a `blanco confianza 1.6` (`<= 2.0`) y activó el freno preventivo inmediato. Se requiere centrar mejor la salida sobre blanco limpio y despejar la caja oscura visible en la esquina del triángulo amarillo.

## Evidencia y despliegue

- **Pruebas unitarias (`herramientas`):** **29/29 OK** en PC y Pi (`python -m unittest discover -s herramientas -v`), probadas en la Pi en `~/pista-uvm/ronda-align-20261129-231216/`.
- **Calibración activa protegida:** `/home/pi/WRO-RM-2026/vision/config.json` en la Pi conserva intacto su SHA-256 `00aaebaac7b2fa3abc9c7ff59b8fa774e66eda8733b22c672c27cf00efad81e2`. El `vision/config.json` local difiere en `camara`, `colores` y `colores_destino`: no usar `sync_pi.py push` ni reflashear la MegaPi sin autorización explícita.

## Siguiente ensayo

1. Leer `AGENTS.md` y confirmar en `1080P Web Camera` (DirectShow) que la pista está despejada (sin caja sobre el amarillo) y el robot bien centrado en blanco limpio dentro de la salida.
2. Con el operador junto al interruptor, abrir **RONDA.cmd** y dar la salida con el botón físico tras **LISTO PARA PULSAR**.
3. Verificar primero la alineación fina sin oscilación sobre la pieza azul, luego cierre (`P7 <= 6 cm`), sujeción con máscara durante el giro con carga y finalmente la primera entrega real (pieza de pie y completamente dentro del triángulo azul). Contrastar el contador con el video externo.

---

## Diagnóstico de la Corrida 5 (`ronda-20261130-020905-039335` · 30 nov 2026, 02:09)

**Resultado:** Completó los **5 minutos completos (352,5 s) sin ningún aborto por fallo de sensores**, pero **0 entregas** (`{'amarillo': 0, 'verde': 0, 'rojo': 0, 'azul': 0}`). Logró agarrar 6 piezas (3 rojas, 3 verdes), pero soltó todas a los 4–17 s antes de llegar al triángulo destino.

### Problemas detectados en la bitácora y causas raíz

1. **Abría la garra (`ga`) repetidamente sin haberla cerrado nunca:**
   - Hubo **19 capturas fallidas antes de `gc`** (`"La pieza cambió antes del cierre"` ×13, `"Pieza en las mordazas pero eco lejano"` ×5, `"Cierre sin coincidencia"` ×1).
   - El bloque `except ValueError` en `ronda_uvm.py` enviaba `ga` (1555 ms a PWM 255) **incondicionalmente**, incluso cuando nunca se ejecutó `gc`.
   - **Mejora:** Llevar estado `jaw_closed` (`True` solo tras `gc`, `False` tras `ga`) y solo abrir si realmente está cerrada.

2. **Captura demasiado lenta (~2,5 s antes de cerrar) y exigente:**
   - Antes de cerrar, `final_approach` + `capture` hacían hasta **9 lecturas de `u`** + `floor()` bloqueante (`p` + `t` 520 ms + `p`) + relectura de cámara. En esos 2,5 s la caja de detección cambiaba >12 px y abortaba el cierre.
   - Si la cámara veía `bottom >= 265` pero P7 medía >8 cm, fallaba con `"eco lejano"` en vez de avanzar suavemente unos centímetros más.
   - **Mejora:** Reducir el cierre a <0,3 s (1 sola lectura opcional de P7, sin `floor()` bloqueante), y si `6 < P7 <= 16 cm`, acercar suavemente hasta entrar en rango.

3. **Falsa pérdida de pieza en traslado (soltó las 6 piezas agarradas):**
   - En `139,73 s`, la pieza roja seguía claramente en las mordazas (`objetos: [['rojo', 233, 242, 158, 118]]`), pero `view.held(self.templates)` (`cv2.matchTemplate` con máscara y umbral 0,72) falló 3 frames seguidos por cambio de sombra/rotación y ordenó `ga`, tirando la pieza sobre el blanco.
   - **Mejora:** Reemplazar `cv2.matchTemplate` en traslado por verificación rápida de **fracción de píxeles del color capturado dentro de la ROI entre mordazas** (`map[190:355, 220:420] == color`) + P7 opcional (`<= 7 cm` si sano). Mucho más robusto a luz/rotación y ~400× más rápido.

4. **Lazo muy lento (~3 FPS sin carga, ~1,4 FPS con carga) — cuello de botella en el código del robot:**
   - Medido en `bitacora.jsonl`: `dt` mediano = **0,334 s** (`p90 = 1,500 s`, `max = 6,085 s`). Con carga subía a **~0,72 s por fotograma**.
   - Causas en la Raspberry Pi 3B:
     - `cv2.matchTemplate` en 3 escalas con máscara consume **~350–400 ms por frame** en CPU ARM.
     - `View` + `labels()` + `findContours` + `cv2.imencode('.jpg')` para el monitor a resolución completa `640×360` consumen ~250 ms/frame.
     - `Session.log()` llama a `os.fsync()` en **cada línea** (2778 `fsync` a la tarjeta SD durante la corrida).
     - `urlopen("http://127.0.0.1:8080/raw")` abre y cierra un socket TCP nuevo cada frame.
   - **Mejora para el próximo chat:**
     - Quitar `matchTemplate` del lazo continuo.
     - Procesar `labels()` y `View` en `320×180` mediante `cv2.resize` interno sobre el fotograma completo de `640×360` (sin reducir la resolución de captura de cámara ni recortar el campo de visión/FOV) y actualizar el JPEG del monitor a ~3–4 Hz en hilo aparte.
     - Eliminar `os.fsync()` por evento en `bitacora.jsonl` (solo `flush` periódico).
     - Reutilizar conexión HTTP (`http.client.HTTPConnection` keep-alive) o leer frames en memoria compartida/hilo lector.

5. **Falsos avisos de `"TCS sin flujo"` y 28 evasiones de marco:**
   - Las pausas de `ga` (1,55 s) y `evade_border` (1,0 s) disparaban el timeout de 2,5 s de `tcs_seen_at`, generando ~150 logs falsos de `sin flujo` / `recuperado`.
   - **Mejora:** Reiniciar `tcs_seen_at` al salir de cualquier maniobra bloqueante (`ga`/`gc`/`evade_border`) y subir el umbral de degradación para no disparar `rt` por una lectura puntual con confianza 1,5–2,0 sobre reflejos.

### Plan para el próximo chat
1. Optimizar el lazo de visión en `ronda_uvm.py` y `pista_uvm.py` para pasar de ~1,4–3 FPS a **≥ 10–15 FPS reales** en la Pi 3B.
2. Corregir `jaw_closed`, cierre rápido sin 9 lecturas de P7, y detección de carga por color en mordazas (en lugar de `matchTemplate`).
3. Probar en pista y medir FPS reales y primera entrega completa.
