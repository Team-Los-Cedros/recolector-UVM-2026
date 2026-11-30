# Traspaso de la ronda UVM · 29 de noviembre de 2026

**Resultado físico de la ronda autónoma: cero entregas observadas en los cuatro colores.** La aproximación a una pieza azul y la parada están filmadas. La siguiente prueba empieza con la pieza azul a distancia de cierre.

## Qué se implementó

Desde PowerShell, en la raíz del repositorio, abrir ` .\PISTA.cmd ` y escribir `ronda boton`. Esperar **LISTO PARA PULSAR**, avisar al operador **«pulsa ahora»** y esperar la pulsación y liberación del pin 4. El operador debe confirmar pista despejada y estar junto al interruptor antes de habilitar cada corrida. `auto` conserva la prueba recta. El lanzador copia los módulos de control a la Pi. La ronda usa los sensores a bordo. La cámara externa de Windows registra evidencia mediante DirectShow, dispositivo **1080P Web Camera**.

El código principal está en [ronda_uvm.py](../herramientas/ronda_uvm.py). Incluye salida desde color hacia blanco, exploración relativa, aproximación y cierre con visión y P7, seguimiento de la carga, verificación de piso y retirada tras soltar. El conteo por color exige dos comprobaciones de suelta. Los límites de negro, los ecos de cierre entre 3 y 6 cm y la parada por encoder incoherente siguen activos. La [hoja de pista](PISTA.md) explica el uso.

El último cambio integra el rumbo por pulso. Cuando falta el giroscopio, aumenta su contador de errores o su giro contradice los encoders, usa la diferencia de ambas ruedas. El factor provisional es 90 grados de chasis por 634 grados de diferencia entre ruedas, derivado del [giro registrado con este robot](megapi/prueba_componentes/README.md). El retorno al giroscopio usa incrementos para evitar saltos de rumbo. Buscar **ronda fuente rumbo** en la bitácora. La prueba reproduce los tres errores del pulso real, la ausencia de lectura en giro y la recuperación del sensor. Un fallo de los dos encoders, de la comunicación o de la evidencia necesaria para evitar el borde o confirmar la carga todavía puede terminar la ronda.

## Evidencia y despliegue

- [Última corrida con movimiento](../sesiones/pista-oficial/20261129-213648-505639/bitacora.jsonl) y [video externo](../sesiones/pista-oficial/ronda-aproximacion-01.mp4). Un pulso de 150 ms a PWM 80. Las ruedas avanzaron 23,5° y 19,6°. El contador del giroscopio pasó de 0 a 3. El controlador anterior abortó antes del cierre. P7 pasó de 6,7 cm a 5,7 cm en la comprobación posterior.
- [Foto de la pieza a 5,7 cm](../sesiones/pista-oficial/20261129-213811-019697/213833-098285.jpg). La garra ocultaba el blanco junto a la base. El detector corregido reconoció la azul al reproducir la imagen.
- [Verificación después de reconectar el giroscopio](../sesiones/pista-oficial/20261129-214837-643321/bitacora.jsonl). Robot quieto, giroscopio OK con cero errores en ambos estados, encoders a cero, botón suelto, 11 ecos de 5,7 cm. El ajuste de rumbo queda pendiente de ensayo con movimiento.
- Paquete probado en la Pi: `/home/pi/pista-uvm/ronda-encoders-20261129-214811/herramientas/`. Pasaron las 25 pruebas de `python -m unittest discover -s herramientas -q` en PC y Pi. La suite separada `python -m unittest discover -s vision -p test_detector.py -q` mantiene 4 fallos de 13 con el perfil local: selección centrada, alineación con vecinos, fila de artefactos y verde inferior.
- El archivo de calibración activo en la Pi tiene SHA-256 `00aaebaac7b2fa3abc9c7ff59b8fa774e66eda8733b22c672c27cf00efad81e2`. El archivo local de visión es diferente. El despliegue realizado copió código a un directorio nuevo. El push genérico de `sync_pi.py` incluye las calibraciones; revisar el conjunto antes de usarlo. Se requiere aviso previo al operador para sobrescribir calibraciones o reflashear. La Pi registró bajo voltaje anteriormente; el operador tiene pendiente revisar el cableado.

## Siguiente ensayo

1. Leer AGENTS.md. Verificar estado, piso, eco y vista de a bordo. Confirmar en la cámara externa que la pieza azul sigue centrada y las zonas están despejadas. El robot puede haber cambiado de posición.
2. Con confirmación del operador junto al interruptor, iniciar grabación y una corrida con `ronda boton`. Verificar primero cierre, sujeción y primer giro bajo carga. Contrastar giro de chasis con ambos encoders y la fuente de rumbo registrada.
3. Seguir la primera entrega hasta comprobar en la vista externa que la pieza queda de pie y enteramente dentro. Contrastar con el contador. Después validar búsqueda desde distintas salidas, colores repetidos, regreso al blanco y final de cobertura. Falta cronometrar una ronda completa. Repetir la calibración odométrica en ambos sentidos y con carga si el mapa deriva.
