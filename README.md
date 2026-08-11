# RIG Print Server ESP32 V21.4

Edición pública beta de un servidor autónomo para impresoras 3D con Marlin. El ESP32 guarda los G-code en su propia microSD y los envía a la placa de la impresora por UART. No necesita Raspberry Pi ni pantalla física.

## Estado del proyecto

La versión V21.4 funciona de forma estable en la máquina de desarrollo, pero todavía necesita pruebas en otras combinaciones de ESP32, placas y versiones de Marlin. No debe considerarse un sistema de seguridad ni dejarse trabajando sin supervisión durante las primeras pruebas.

## Entorno probado

- ESP32 clásico con UART2.
- BTT SKR v1.4.
- Marlin 2.0.6.1.
- UART a 115200 baudios.
- Módulo microSD externo conectado al SPI del ESP32.
- Navegador web en la misma red local.

No se garantiza todavía la compatibilidad con otras placas o configuraciones de Marlin.

## Funciones principales

- Panel web adaptable a escritorio y móvil.
- Estado del ESP32, Wi-Fi, impresora, temperaturas y posición.
- Home y movimientos manuales.
- Ajustes de hotend, cama, ventilador, velocidad y flujo.
- Terminal G-code con chuleta de comandos M.
- Subida, listado, selección y borrado de archivos en la microSD del ESP32.
- Impresión por streaming: microSD del ESP32 -> UART -> Marlin.
- Pantalla exclusiva durante la impresión con temperaturas, opciones y cancelación.
- Barra de progreso uniforme basada en `;TIME:` cuando el laminador incluye esa estimación.
- Fallback de progreso por bytes si no existe `;TIME:`.
- Pausa, reanudación y cancelación con apagado de calentadores.
- Espera ampliada para `M400`.
- Black Box de eventos y comandos para localizar bloqueos.
- Watchdog e IDLE guard para recuperar el ESP32 ante bloqueos.
- Actualización OTA y carga de firmware `.bin` desde la web.

## Cableado probado

### UART entre la SKR y el ESP32

| BTT SKR v1.4 | ESP32 |
|---|---|
| TX0 | GPIO16 / RX2 |
| RX0 | GPIO17 / TX2 |
| GND | GND |
| RST | No conectar |
| NPWR | No conectar |

TX y RX van cruzados. Es imprescindible compartir GND.

### MicroSD externa del ESP32

| Señal microSD | GPIO ESP32 |
|---|---:|
| CS | 5 |
| SCK | 18 |
| MISO | 19 |
| MOSI | 23 |

Una tarjeta microSD desnuda trabaja a 3,3 V. Solo se puede alimentar a 5 V un módulo que incluya regulador y adaptación de niveles y cuyo fabricante lo indique expresamente.

### Alimentación

- Nunca conectar los 12 V de la impresora directamente al ESP32 ni a una microSD.
- Usar un convertidor reductor estable desde 12 V a aproximadamente 5 V, con margen de corriente suficiente.
- Los 5 V se conectan a `VIN/5V` únicamente si la placa ESP32 admite esa entrada.
- Mantener una masa común entre fuente, ESP32, módulo microSD y SKR.
- Evitar alimentar simultáneamente por USB y `VIN` salvo que la placa tenga aislamiento adecuado.

## Preparación del firmware

1. Abrir `RIG_Print_Server_ESP32_V21_4_PUBLIC.ino` en Arduino IDE.
2. Instalar el soporte correspondiente a la placa ESP32.
3. Sustituir estas dos líneas por los datos de la red local:

   ```cpp
   const char* ssid = "TU_WIFI";
   const char* password = "TU_CLAVE_WIFI";
   ```

4. Seleccionar la placa ESP32 correcta y compilar.
5. Cargar el firmware por USB.
6. Reservar en el router una IP para la MAC del ESP32, si se desea que la dirección no cambie.
7. Abrir en el navegador `http://IP_DEL_ESP32`.

El firmware utiliza las bibliotecas incluidas en el núcleo de Arduino para ESP32: `WiFi`, `WebServer`, `ArduinoOTA`, `Update`, `SPI`, `SD`, `esp_task_wdt` y `esp_system`.

## Primera prueba recomendada

El archivo `XYTIME70.GCO` está preparado para probar el sistema a temperatura ambiente:

- no calienta hotend ni cama;
- no extruye;
- ejecuta home y movimientos X/Y;
- incluye `;TIME:70` para probar la barra temporal.

Antes de usarlo, comprobar manualmente que los recorridos son seguros para la impresora y estar listo para cortar alimentación si algún eje se mueve en sentido incorrecto.

Procedimiento:

1. Subir `XYTIME70.GCO` a la microSD del ESP32 desde la web.
2. Actualizar la lista y seleccionar el archivo.
3. Iniciar la impresión.
4. Confirmar que la pantalla cambia al panel de impresión.
5. Verificar que el progreso empieza en 0 %, avanza de forma uniforme y termina en 100 %.
6. Confirmar que vuelve al panel general y que la microSD permite borrar y volver a subir el archivo.
7. Guardar el registro Black Box si aparece cualquier error.

## Cómo se calcula el progreso

Si el G-code contiene un comentario como `;TIME:3600`, la interfaz reparte el progreso durante esos 3600 segundos. Mientras la impresión sigue activa queda limitado al 99 %; al recibir el final correcto pasa al 100 %.

La duración es una estimación del laminador, no una medición exacta del tiempo mecánico. Si no existe `;TIME:`, se usa la posición de lectura dentro del archivo.

## Limitaciones y ayuda solicitada

Se agradecen pruebas y revisión de:

- compatibilidad con versiones recientes de Marlin;
- otras placas controladoras y modelos de ESP32;
- comportamiento de `M400`, `M109`, `M190` y mensajes `busy: processing`;
- estabilidad de la microSD después de muchas subidas y borrados;
- cancelación durante una orden larga;
- precisión del progreso con Cura y otros laminadores;
- seguridad del panel web y posibles condiciones de carrera entre web, SD y UART.

Un informe útil debería incluir placa, versión de Marlin, modelo de ESP32, velocidad UART, pasos para reproducir el problema y registro Black Box completo.

## Seguridad de red

Esta beta no debe exponerse a Internet. Los puertos web y terminal están pensados para una LAN de confianza. No configurar redirección de puertos en el router. Si se necesita acceso remoto, hacerlo mediante una VPN administrada fuera del ESP32.

## Archivos del paquete

- `RIG_Print_Server_ESP32_V21_4_PUBLIC.ino`: firmware sin credenciales privadas.
- `LICENSE`: licencia GNU GPL v3.0 completa.
- `XYTIME70.GCO`: prueba de movimiento sin calor ni extrusión.
- `captura_panel_impresion.png`: panel exclusivo durante la impresión.
- `captura_panel_general.png`: panel general.
- `MENSAJE_FORO_SPAINLABS.txt`: borrador en BBCode para solicitar ayuda.

## Licencia

Copyright (C) 2026 RIG.

Este proyecto se distribuye bajo la licencia **GNU General Public License v3.0 únicamente** (`GPL-3.0-only`). Se permite usar, estudiar, modificar y redistribuir el código respetando las condiciones de la licencia y manteniendo disponible el código fuente de las versiones distribuidas.

Consulta el archivo `LICENSE` incluido en el paquete para ver el texto legal completo.
