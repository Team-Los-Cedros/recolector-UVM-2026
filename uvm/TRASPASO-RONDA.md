# Traspaso de la ronda UVM · 29 de noviembre de 2026

**Resultado físico de la ronda autónoma: cero entregas observadas en los cuatro colores (`amarillo: 0`, `verde: 0`, `rojo: 0`, `azul: 0`).** Se validaron cierre sobre pieza centrada, sujeción en movimiento y giro con carga, compensación de motores (`0,938`), respaldo por encoders y lectura continua del giroscopio pese a errores I2C. Queda pendiente lograr la primera entrega completa en pista.

## Qué se implementó

Desde PowerShell, en la raíz del repositorio, abrir `.\PISTA.cmd` y escribir `ronda boton`. Esperar **LISTO PARA PULSAR**, avisar al operador **«Pulsa ahora el botón físico de arranque, mantenlo un segundo y suéltalo»** y esperar la pulsación y liberación del pin 4. El operador debe confirmar pista despejada y estar junto al interruptor antes de habilitar cada corrida. `auto` conserva la prueba recta. El lanzador copia los módulos de control a la Pi. La ronda usa los sensores a bordo. La cámara externa de Windows registra evidencia mediante DirectShow, dispositivo **1080P Web Camera**.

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
2. Con confirmación del operador junto al interruptor, grabar video externo y lanzar `.\PISTA.cmd` → `ronda boton` (avisar solo tras **LISTO PARA PULSAR**).
3. Verificar primero la alineación fina sin oscilación sobre la pieza azul, luego cierre (`P7 <= 6 cm`), sujeción con máscara durante el giro con carga y finalmente la primera entrega real (pieza de pie y completamente dentro del triángulo azul). Contrastar el contador con el video externo.
