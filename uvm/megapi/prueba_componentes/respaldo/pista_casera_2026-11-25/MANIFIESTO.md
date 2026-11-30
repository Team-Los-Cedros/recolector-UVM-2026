# Respaldo antes de calibrar la pista casera

- Captura: 2026-11-25T00:04:54.007-04:00 (hora registrada por la Raspberry Pi).
- Origen: sesión `20261125-000441-690451`, archivo `eeprom-antes.hex`.
- La lectura `calibracion-antes.txt` se registró al comienzo de la sesión, antes de las calibraciones de color posteriores.
- La bitácora de esa sesión registra después dos respuestas `# Guardado en EEPROM`; por eso este volcado preserva el estado anterior a esos guardados.
- Volcado Intel HEX: 9740 bytes; registros y checksums Intel HEX verificados; incluye registro EOF.
- SHA-256: `50ffc9c6d4617f25cc9608477bffc28abcebe7c239a0fd1af2a5bbe8eb921b6d`.

El volcado es de toda la EEPROM, no solo de los sensores de piso. Guardarlo aparte permite recuperar el estado previo completo de la MegaPi. No volver a escribirlo hasta confirmar que corresponde a la placa y firmware que se desea restaurar.
