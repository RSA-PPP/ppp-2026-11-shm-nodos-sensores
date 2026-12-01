# Guía de Solución de Problemas (Troubleshooting) — Acelerógrafo V1.4

Bitácora técnica de incidencias de hardware, firmware y adquisición encontradas durante la validación de los Nodos Sensores (dsPIC33EP256MC202 + ADXL355) y el Concentrador en topología Daisy Chain.

---

### 1. Fallo intermitente al montar o detectar la tarjeta MicroSD
* **Síntoma:** El nodo no inicializa la tarjeta MicroSD o se bloquea tras extraer y reinsertar la memoria en caliente.
* **Causa raíz:** Los zócalos soldados originalmente en la placa V1.4 carecían de contacto mecánico *Card Detect* (CD), dependiendo únicamente de comandos SPI por software.
* **Solución:** Retrabajo físico en PCB instalando zócalos metálicos con lámina mecánica conectada al **pin 12 (`RA4`)** y condicionando el arranque de la máquina de estados SPI a la lectura física de presencia.
* **Verificación:** Al insertar la tarjeta MicroSD, el LED verde de estado (`D3` en `RA2`) enciende de forma inmediata y estable antes de iniciar el bus SPI1.

---

### 2. Corrupción de tramas de tiempo en el enlace RS485 a 2 Mbps
* **Síntoma:** Pérdida de sincronismo o recepción de bytes corruptos en la interrupción `urx_1` al transmitir marcas de tiempo desde el Concentrador.
* **Causa raíz:** El oscilador interno del `dsPIC33EP256MC202` operaba sin multiplicador PLL, generando un error porcentual excesivo en el generador de baudios de `UART1` a 2 Mbps.
* **Solución:** Configurar los *Configuration Bits* y registros del oscilador en modo **`FRCPLL` a 80 MHz (40 MIPS)**.
* **Verificación:** Recepción ininterrumpida de 3600 tramas consecutivas a 1 Hz durante 60 minutos con `errores UART = 0`.

---

### 3. Bloqueo en comandos iniciales e incompatibilidad entre tarjetas Kingston y SanDisk
* **Síntoma:** Algunas memorias (especialmente al alternar entre lotes Kingston y SanDisk SDHC) fallan al responder `CMD0`/`ACMD41` o se cuelgan tras operaciones de lectura/escritura de bloque (`CMD17`/`CMD24`).
* **Causa raíz:**
  1. Envío de comandos de negociación a alta frecuencia SPI antes de completar la inicialización de voltaje.
  2. Diferencias en el tiempo de liberación de la línea `MISO` y entrega de respuesta `R1` según el controlador interno de cada fabricante.
* **Solución:**
  1. Implementar conmutación dinámica de velocidad: arrancar con `SPISD_Init(SLOW)` (100–400 kHz) y conmutar a `SPISD_Init(FAST)` tras recibir el estado listo.
  2. Insertar ciclos de reloj SPI adicionales (*dummy bytes* `0xFF`) antes y después de cada transferencia de bloque de 512 bytes.
* **Verificación:** Escritura y lectura idéntica byte a byte en los sectores 2500 y 2501 verificada en HxD tanto en Kingston como en SanDisk.

---

### 4. Pérdida de muestras durante picos de escritura en Flash NAND (> 100 ms)
* **Síntoma:** Saltos en los contadores de *timestamp* y desbordamiento de búfer cuando el controlador interno de la MicroSD ejecuta ciclos de *Garbage Collection* o *Wear Leveling* (picos medidos de hasta `115,97 ms`).
* **Causa raíz:** Ejecutar `SD_Write_Block()` de forma bloqueante dentro del lazo de adquisición impide atender a tiempo las interrupciones externas `INT1`.
* **Solución:** Implementar una arquitectura de **Doble Búfer (Ping-Pong)** en RAM (`Buffer_A[512]` y `Buffer_B[512]`) combinada con el empaquetamiento de **54 ternas triaxiales por sector** a $f_s = 125\text{ Hz}$, lo que amplía el período de llenado a $T_{\text{sector}} = 432,0\text{ ms}$ ($t_{\text{máx}} \ll 2T_{\text{sector}}$).
* **Verificación:** Auditoría en `Verificar_fase5.py` mostrando `overflow_de_bufer = 0` y ocupación máxima de 1 de 2 búferes en ensayos continuos de 15 minutos.

---

### 5. Riesgo de conflicto eléctrico durante la programación ICSP
* **Síntoma:** Caídas de tensión o riesgo de daño lógico al conectar el programador PICkit 3.5 sobre el cabezal `P1` con la red conectada.
* **Causa raíz:** Conflicto entre la alimentación externa de 12,0 V (regulada a 3,3 V en placa) y la entrega de voltaje auxiliar del programador.
* **Solución:** Deshabilitar la opción de suministro de energía desde el programador en MPLAB X IDE y energizar siempre los nodos desde el Concentrador.
* **Verificación:** Detección limpia del dispositivo `dsPIC33EP256MC202` sin advertencias de sobrecorriente en VDD.