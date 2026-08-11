/*
  RIG PRINT SERVER ESP32 V21.4 - EDICION PUBLICA BETA
  Probado con BTT SKR v1.4 + Marlin 2.0.6.1

  Copyright (C) 2026 RIG
  SPDX-License-Identifier: GPL-3.0-only

  Este programa se distribuye con la esperanza de que sea util, pero SIN
  NINGUNA GARANTIA. Consulta el archivo LICENSE incluido en el paquete.

  Servidor autónomo para enviar G-code desde la microSD del ESP32 a Marlin
  mediante UART, sin Raspberry Pi ni pantalla física.

  CONEXIONES UART SKR -> ESP32
  ---------------------------
  SKR TX0  -> ESP32 GPIO16 (RX2)
  SKR RX0  <- ESP32 GPIO17 (TX2)
  SKR GND  -> ESP32 GND
  RST      -> NO CONECTAR
  NPWR     -> NO CONECTAR

  MICROSD SPI DEL ESP32
  ---------------------
  CS=5, SCK=18, MISO=19, MOSI=23

  FUNCIONES PRINCIPALES
  ---------------------
  - Web en puerto 80 y terminal TCP en puerto 23
  - Actualización OTA y actualización web con archivo .bin
  - UART2 con Marlin a 115200 baudios
  - Estado, temperaturas, posición y controles de movimiento
  - Terminal G-code con chuleta de comandos M
  - Subida, listado, borrado e impresión desde la microSD del ESP32
  - Pantalla exclusiva durante la impresión
  - Progreso temporal a partir del comentario ;TIME: del G-code
  - Pausa, reanudación, cancelación y apagado de calentadores
  - Black Box, watchdog e IDLE guard
  - Espera larga especial para M400

  SEGURIDAD
  ---------
  - Configura TU_WIFI y TU_CLAVE_WIFI antes de compilar.
  - Utiliza este servidor solo en una red local de confianza.
  - No expongas los puertos 80 o 23 a Internet.
  - Comprueba cableado, límites y sentido de los ejes antes de imprimir.
  - El software es experimental: supervisa siempre las primeras pruebas.
*/

#include <WiFi.h>
#include <WebServer.h>
#include <ArduinoOTA.h>
#include <Update.h>
#include <SPI.h>
#include <SD.h>
#include "esp_task_wdt.h"
#include "esp_system.h"

// =====================================================
// WIFI
// =====================================================

const char* ssid = "TU_WIFI";
const char* password = "TU_CLAVE_WIFI";

// =====================================================
// SERVIDORES
// =====================================================

WebServer server(80);
WiFiServer terminalServer(23);
WiFiClient terminalClient;

// =====================================================
// UART MARLIN
// =====================================================

HardwareSerial Marlin(2);

static const int MARLIN_RX_PIN = 16; // ESP32 RX2 <- SKR TX0
static const int MARLIN_TX_PIN = 17; // ESP32 TX2 -> SKR RX0
static const uint32_t MARLIN_BAUD = 115200;

static const char* ESP32_FW_VERSION = "V21.4-TIME-PROGRESS";

// =====================================================
// ESTADO
// =====================================================

bool impresoraConectada = false;
bool uartOcupado = false;
bool subiendoArchivo = false;

float hotendActual = 0;
float hotendObjetivo = 0;
float camaActual = 0;
float camaObjetivo = 0;
float posX = 0;
float posY = 0;
float posZ = 0;

unsigned long ultimoTemp = 0;
unsigned long ultimaPos = 0;
unsigned long ultimoContactoMarlin = 0;

String ultimaRespuestaMarlin = "";
String nombreSDActual = "";
String listaSDCache = "";

static const int SD32_CS=5, SD32_SCK=18, SD32_MISO=19, SD32_MOSI=23;
bool sd32OK=false;

// V20.3 - estado robusto de carga SD32
bool uploadSD32Activo=false;
bool uploadSD32Error=false;
String uploadSD32ErrorTexto="";


// =====================================================
// V20.4 - WATCHDOG DEL LOOP PRINCIPAL
// =====================================================
// Vigila la tarea que ejecuta setup()/loop(). Si web, SD o cualquier
// rutina bloquea esa tarea durante 20 s, el ESP32 se reinicia.
static const uint32_t RIG_WDT_TIMEOUT_MS = 20000UL;
bool rigWatchdogOK = false;
esp_reset_reason_t rigResetReason = ESP_RST_UNKNOWN;
uint32_t rigWdtFeeds = 0;
unsigned long rigUltimoFeedMs = 0;

// V20.5: segundo supervisor, independiente de la tarea setup()/loop().
// El Task WDT de V20.4 no recupero el bloqueo observado tras POSTPRINT.
// Este latido permite que el otro nucleo reinicie el ESP32 si loop() deja
// de avanzar, incluso si queda atrapado dentro de una operacion de SD.
volatile uint32_t rigLoopHeartbeatMs = 0;
TaskHandle_t rigSupervisorHandle = nullptr;
static const uint32_t RIG_IDLE_GUARD_MS = 30000UL;

void rigSupervisorTask(void *parametro){
  (void)parametro;
  for(;;){
    uint32_t ahora = millis();
    uint32_t latido = rigLoopHeartbeatMs;
    if(latido && (uint32_t)(ahora - latido) > RIG_IDLE_GUARD_MS){
      Serial.println("IDLE GUARD: loop bloqueado >30 s. REINICIO.");
      Serial.flush();
      delay(50);
      ESP.restart();
    }
    vTaskDelay(pdMS_TO_TICKS(2000));
  }
}

void iniciarRigSupervisor(){
  rigLoopHeartbeatMs = millis();
  BaseType_t ok = xTaskCreatePinnedToCore(
    rigSupervisorTask, "rigIdleGuard", 3072, nullptr, 1,
    &rigSupervisorHandle, 0
  );
  Serial.println(ok == pdPASS ?
    "IDLE GUARD: ACTIVO 30 s" : "IDLE GUARD: ERROR AL INICIAR");
}

const char* rigResetReasonText(esp_reset_reason_t r){
  switch(r){
    case ESP_RST_POWERON:   return "POWERON";
    case ESP_RST_EXT:       return "EXTERNAL";
    case ESP_RST_SW:        return "SOFTWARE";
    case ESP_RST_PANIC:     return "PANIC";
    case ESP_RST_INT_WDT:   return "INT_WDT";
    case ESP_RST_TASK_WDT:  return "TASK_WDT";
    case ESP_RST_WDT:       return "WDT";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
    case ESP_RST_BROWNOUT:  return "BROWNOUT";
    case ESP_RST_SDIO:      return "SDIO";
    default:                return "UNKNOWN";
  }
}

void iniciarRigWatchdog(){
  rigResetReason = esp_reset_reason();

  esp_task_wdt_config_t cfg = {};
  cfg.timeout_ms = RIG_WDT_TIMEOUT_MS;
  cfg.idle_core_mask = 0;
  cfg.trigger_panic = true;

  esp_err_t st = esp_task_wdt_status(NULL);

  if(st == ESP_ERR_INVALID_STATE){
    esp_err_t r = esp_task_wdt_init(&cfg);
    if(r != ESP_OK){
      Serial.print("WATCHDOG init error: ");
      Serial.println((int)r);
      return;
    }
  }else{
    esp_err_t r = esp_task_wdt_reconfigure(&cfg);
    if(r != ESP_OK){
      Serial.print("WATCHDOG reconfigure error: ");
      Serial.println((int)r);
      return;
    }
  }

  st = esp_task_wdt_status(NULL);
  if(st == ESP_ERR_NOT_FOUND){
    esp_err_t r = esp_task_wdt_add(NULL);
    if(r != ESP_OK){
      Serial.print("WATCHDOG add error: ");
      Serial.println((int)r);
      return;
    }
  }else if(st != ESP_OK){
    Serial.print("WATCHDOG status error: ");
    Serial.println((int)st);
    return;
  }

  rigWatchdogOK = true;
  esp_task_wdt_reset();
  rigUltimoFeedMs = millis();
  rigWdtFeeds = 1;

  Serial.print("WATCHDOG: ACTIVO ");
  Serial.print(RIG_WDT_TIMEOUT_MS / 1000UL);
  Serial.println(" s");
  Serial.print("RESET ANTERIOR: ");
  Serial.println(rigResetReasonText(rigResetReason));
}

inline void alimentarRigWatchdog(){
  if(!rigWatchdogOK) return;
  esp_task_wdt_reset();
  rigUltimoFeedMs = millis();
  rigWdtFeeds++;
}

File uploadSD32;
String uploadSD32Nombre="";
uint32_t uploadSD32Bytes=0;

File print32File;
bool print32Activa=false;
bool print32Pausada=false;
bool print32EsperandoOK=false;
bool print32AutoTemp=false;

String print32Nombre="";
String print32LineaActual="";
String print32RxLinea="";
String print32UltimoError="";

uint32_t print32TotalBytes=0;
uint32_t print32BytesLeidos=0;
uint32_t print32NumeroLinea=0;
uint32_t print32ComandosEnviados=0;
uint32_t print32DuracionEstimadaSeg=0;
uint32_t print32TiempoFinalSeg=0;

unsigned long print32Deadline=0;
unsigned long print32InicioMs=0;

bool print32CancelarSolicitado=false;
bool print32ManualPendiente=false;
bool print32EsperandoManualOK=false;
String print32ManualCmd="";
String print32ManualRespuesta="";




bool impresionSDActiva = false;
bool comandoLargoActivo = false;
unsigned long comandoLargoHasta = 0;
unsigned long ultimoM27 = 0;
String ultimoEstadoSD = "";
String lineaPasivaMarlin = "";
bool autoTempActiva = false;
unsigned long ultimaTelemetriaPasiva = 0;
bool pendienteSalirModoImpresion = false;
unsigned long momentoFinImpresion = 0;

// V20.1: salida diferida del streamer V17.2.
// Nunca hacemos comandos UART bloqueantes dentro del callback que procesa
// el último "ok" de una impresión.
bool postPrint32Pendiente = false;
unsigned long postPrint32Desde = 0;

// =====================================================
// V20.2 - BLACK BOX
// =====================================================
// No escribimos en la microSD mientras se está leyendo un G-code.
// Los eventos se guardan en RAM y se vuelcan a /RIG_LOGS/BLACKBOX.LOG
// únicamente cuando PRINT32 ya está parado.
static const uint8_t BB_MAX = 80;
static const uint16_t BB_LEN = 180;
char bbLineas[BB_MAX][BB_LEN];
uint8_t bbInicio = 0;
uint8_t bbCantidad = 0;
bool blackboxFlushPendiente = false;
uint32_t blackboxSesion = 0;

void blackboxLimpiarRAM() {
  bbInicio = 0;
  bbCantidad = 0;
  for(uint8_t i=0;i<BB_MAX;i++) bbLineas[i][0]=0;
}

void blackboxEvento(const String &evento) {
  char tmp[BB_LEN];
  String s = "[" + String(millis()) + " ms] " + evento;
  s.toCharArray(tmp, BB_LEN);

  uint8_t pos;
  if(bbCantidad < BB_MAX) {
    pos = (bbInicio + bbCantidad) % BB_MAX;
    bbCantidad++;
  } else {
    pos = bbInicio;
    bbInicio = (bbInicio + 1) % BB_MAX;
  }

  strncpy(bbLineas[pos], tmp, BB_LEN - 1);
  bbLineas[pos][BB_LEN - 1] = 0;
}

String blackboxRAMTexto() {
  String s;
  s.reserve((size_t)bbCantidad * 90 + 256);
  s += "RIG PRINT SERVER BLACK BOX\n";
  s += "Firmware: ";
  s += ESP32_FW_VERSION;
  s += "\nSesion: ";
  s += String(blackboxSesion);
  s += "\n\n";

  for(uint8_t i=0;i<bbCantidad;i++){
    uint8_t pos=(bbInicio+i)%BB_MAX;
    s += bbLineas[pos];
    s += '\n';
  }
  return s;
}

bool blackboxGuardarSD() {
  // Regla de oro: jamás escribir log mientras PRINT32 lee la SD.
  if(print32Activa || !sd32OK) return false;

  if(!SD.exists("/RIG_LOGS")) SD.mkdir("/RIG_LOGS");

  File f=SD.open("/RIG_LOGS/BLACKBOX.LOG", FILE_APPEND);
  if(!f) return false;

  f.println();
  f.println("========================================");
  f.print("SESION ");
  f.print(blackboxSesion);
  f.print(" | FW ");
  f.println(ESP32_FW_VERSION);

  for(uint8_t i=0;i<bbCantidad;i++){
    uint8_t pos=(bbInicio+i)%BB_MAX;
    f.println(bbLineas[pos]);
    // Mantener vivos ambos planificadores durante el volcado largo.
    if((i & 7U) == 7U){
      alimentarRigWatchdog();
      rigLoopHeartbeatMs = millis();
      yield();
    }
  }

  f.println("========================================");
  // close() ya fuerza el vaciado. Evitamos un flush() redundante que era
  // el primer sospechoso del bloqueo inmediatamente posterior a PRINT32.
  f.close();

  blackboxFlushPendiente=false;
  return true;
}

void blackboxNuevaSesion(const String &archivo) {
  // Si quedó una sesión anterior pendiente y estamos en reposo, guardarla.
  if(blackboxFlushPendiente && !print32Activa) blackboxGuardarSD();

  blackboxSesion++;
  blackboxLimpiarRAM();
  blackboxEvento("SESSION START | archivo=" + archivo);
}

void blackboxVerWeb() {
  server.sendHeader("Cache-Control","no-store");
  server.send(200,"text/plain; charset=utf-8",blackboxRAMTexto());
}

void blackboxArchivoWeb() {
  if(!sd32OK){
    server.send(503,"text/plain","microSD ESP32 no disponible");
    return;
  }

  if(!SD.exists("/RIG_LOGS/BLACKBOX.LOG")){
    server.send(404,"text/plain","Todavia no hay BLACKBOX.LOG guardado");
    return;
  }

  File f=SD.open("/RIG_LOGS/BLACKBOX.LOG",FILE_READ);
  if(!f){
    server.send(500,"text/plain","No se pudo abrir BLACKBOX.LOG");
    return;
  }

  server.sendHeader("Cache-Control","no-store");
  server.streamFile(f,"text/plain");
  f.close();
}

void blackboxBorrarWeb() {
  if(print32Activa){
    server.send(423,"text/plain","No se borra el log durante una impresion");
    return;
  }

  blackboxLimpiarRAM();
  blackboxFlushPendiente=false;

  bool ok=true;
  if(sd32OK && SD.exists("/RIG_LOGS/BLACKBOX.LOG"))
    ok=SD.remove("/RIG_LOGS/BLACKBOX.LOG");

  server.send(ok?200:500,"text/plain",ok ? "BLACK BOX BORRADA" : "ERROR BORRANDO BLACK BOX");
}





// Buffer de una linea durante upload
String uploadLinea = "";
bool uploadError = false;
String uploadMensaje = "";
size_t uploadBytesRecibidos = 0;
size_t uploadLineasEnviadas = 0;
size_t uploadLineasOmitidas = 0;
uint32_t uploadNumeroLinea = 1;

// =====================================================
// UTILIDADES MARLIN
// =====================================================

void vaciarRXMarlin() {
  while (Marlin.available()) Marlin.read();
}

String leerRespuestaMarlin(uint32_t timeoutMs = 1800, uint32_t silencioMs = 120) {
  String r = "";
  unsigned long inicio = millis();
  unsigned long ultimoByte = inicio;

  while (millis() - inicio < timeoutMs) {
    while (Marlin.available()) {
      char c = (char)Marlin.read();
      r += c;
      ultimoByte = millis();
    }

    if (r.length() > 0 && millis() - ultimoByte > silencioMs) break;

    delay(1);
    yield();
  }

  r.trim();

  if (r.length()) {
    impresoraConectada = true;
    ultimoContactoMarlin = millis();
    ultimaRespuestaMarlin = r;
  }

  return r;
}

String enviarAMarlin(const String &cmd, uint32_t timeoutMs = 1800) {
  if (uartOcupado) return "UART OCUPADO";

  uartOcupado = true;
  vaciarRXMarlin();

  Serial.print("ESP32 -> MARLIN: ");
  Serial.println(cmd);

  Marlin.print(cmd);
  Marlin.print('\n');

  String r = leerRespuestaMarlin(timeoutMs);

  if (!r.length()) {
    impresoraConectada = false;
    r = "SIN RESPUESTA DE MARLIN";
  }

  Serial.println("MARLIN -> ESP32:");
  Serial.println(r);

  uartOcupado = false;
  return r;
}

// V20.6: espera el "ok" final; echo:busy no termina prematuramente G28.
String enviarAMarlinHastaOK(const String &cmd, uint32_t timeoutMs) {
  if (uartOcupado) return "UART OCUPADO";
  uartOcupado = true;
  vaciarRXMarlin();
  Serial.print("ESP32 -> MARLIN (HASTA OK): "); Serial.println(cmd);
  Marlin.print(cmd); Marlin.print('\n');

  String respuesta = "", linea = "";
  bool recibidoOK = false;
  unsigned long inicio = millis(), ultimoFeed = inicio;
  while ((uint32_t)(millis() - inicio) < timeoutMs) {
    while (Marlin.available()) {
      char c = (char)Marlin.read();
      if (respuesta.length() < 12000) respuesta += c;
      if (c == '\r') continue;
      if (c == '\n') {
        linea.trim();
        if (linea == "ok" || linea.startsWith("ok ")) recibidoOK = true;
        linea = "";
        if (recibidoOK) break;
      } else if (linea.length() < 500) linea += c;
    }
    if (recibidoOK) break;
    if ((uint32_t)(millis() - ultimoFeed) >= 500UL) {
      alimentarRigWatchdog();
      rigLoopHeartbeatMs = millis();
      ultimoFeed = millis();
    }
    delay(1); yield();
  }

  respuesta.trim();
  if (recibidoOK) {
    impresoraConectada = true;
    ultimoContactoMarlin = millis();
    ultimaRespuestaMarlin = respuesta;
  } else {
    if (respuesta.length()) respuesta += "\n";
    respuesta += "TIMEOUT: Marlin no envio el ok final";
  }
  uartOcupado = false;
  return respuesta;
}

void drenarRespuestaMarlin(uint32_t ventanaMs = 25) {
  unsigned long t0 = millis();
  while (millis() - t0 < ventanaMs) {
    while (Marlin.available()) {
      char c = (char)Marlin.read();
      Serial.write(c);
    }
    delay(1);
    yield();
  }
}

String prepararLineaParaSD(String linea) {
  linea.replace("\r", "");

  // Quitar comentarios Cura antes de numerar y calcular checksum.
  // Ej.: "G28 ;Home" -> "G28"
  int comentario = linea.indexOf(';');
  if (comentario >= 0) {
    linea = linea.substring(0, comentario);
  }

  linea.trim();

  // Si era una línea vacía o solo un comentario, no se transmite.
  if (!linea.length()) return "";

  return linea;
}

uint8_t checksumMarlin(const String &s) {
  uint8_t cs = 0;
  for (size_t i = 0; i < s.length(); i++) cs ^= (uint8_t)s[i];
  return cs;
}

String empaquetarLineaMarlin(uint32_t numero, const String &gcode) {
  String cuerpo = "N" + String(numero) + " " + gcode;
  uint8_t cs = checksumMarlin(cuerpo);
  return cuerpo + "*" + String(cs);
}

enum AckSD {
  SD_ACK_OK,
  SD_ACK_RESEND,
  SD_ACK_ERROR,
  SD_ACK_TIMEOUT
};

AckSD esperarAckSD(String &respuesta, uint32_t &resendNumero, uint32_t timeoutMs = 3000) {
  respuesta = "";
  resendNumero = 0;
  unsigned long inicio = millis();
  unsigned long ultimoByte = inicio;

  while (millis() - inicio < timeoutMs) {
    while (Marlin.available()) {
      char c = (char)Marlin.read();
      respuesta += c;
      ultimoByte = millis();
    }

    String r = respuesta;
    r.trim();

    // Marlin puede responder "Resend: 12"
    int pr = r.indexOf("Resend:");
    if (pr >= 0) {
      pr += 7;
      while (pr < (int)r.length() && r[pr] == ' ') pr++;
      int fin = pr;
      while (fin < (int)r.length() && isDigit(r[fin])) fin++;
      if (fin > pr) resendNumero = r.substring(pr, fin).toInt();
      return SD_ACK_RESEND;
    }

    if (r.indexOf("Error:") >= 0 || r.indexOf("error:") >= 0)
      return SD_ACK_ERROR;

    // Para protocolo con N/checksum buscamos un ok completo.
    if (r == "ok" ||
        r.endsWith("\nok") ||
        r.indexOf("\nok ") >= 0 ||
        r.startsWith("ok "))
      return SD_ACK_OK;

    if (respuesta.length() > 0 && millis() - ultimoByte > 250) {
      // Si llegó texto sin ok/resend dejamos seguir un poco hasta timeout.
    }

    delay(1);
    yield();
  }

  respuesta.trim();
  return SD_ACK_TIMEOUT;
}

bool enviarLineaNumeradaSD(uint32_t numero, const String &gcodeOriginal, uint32_t timeoutMs = 3500) {
  String gcode = prepararLineaParaSD(gcodeOriginal);

  if (!gcode.length()) {
    uploadLineasOmitidas++;
    return true;
  }

  String paquete = empaquetarLineaMarlin(numero, gcode);

  // Máximo 4 intentos si Marlin pide Resend.
  for (int intento = 0; intento < 4; intento++) {
    vaciarRXMarlin();

    Serial.print("SD TX: ");
    Serial.println(paquete);

    Marlin.print(paquete);
    Marlin.print('\n');

    String respuesta;
    uint32_t resendN = 0;
    AckSD ack = esperarAckSD(respuesta, resendN, timeoutMs);

    if (ack == SD_ACK_OK) {
      uploadLineasEnviadas++;
      return true;
    }

    if (ack == SD_ACK_RESEND) {
      Serial.print("Marlin pide Resend: ");
      Serial.println(resendN);

      // Si pide esta misma línea, reenviamos.
      if (resendN == numero || resendN == 0) {
        delay(10);
        continue;
      }

      Serial.print("Resend inesperado. Esperaba ");
      Serial.print(numero);
      Serial.print(" y pidio ");
      Serial.println(resendN);
      return false;
    }

    Serial.print("Fallo ACK linea ");
    Serial.print(numero);
    Serial.print(": ");
    Serial.println(respuesta);
    return false;
  }

  return false;
}

// =====================================================
// PARSEO DE RESPUESTAS
// =====================================================

bool extraerFloatDespues(const String &s, const String &clave, float &valor) {
  int p = s.indexOf(clave);
  if (p < 0) return false;

  p += clave.length();
  int fin = p;

  while (fin < (int)s.length()) {
    char c = s[fin];
    if (!(isDigit(c) || c == '-' || c == '+' || c == '.')) break;
    fin++;
  }

  if (fin <= p) return false;
  valor = s.substring(p, fin).toFloat();
  return true;
}

void parsearM105(const String &r) {
  // Ejemplo: ok T:33.13 /0.00 B:33.23 /0.00 @:0 B@:0
  int t = r.indexOf("T:");
  if (t >= 0) {
    int slash = r.indexOf('/', t);
    if (slash > t) {
      hotendActual = r.substring(t + 2, slash).toFloat();
      int e = slash + 1;
      while (e < (int)r.length() && r[e] == ' ') e++;
      int f = e;
      while (f < (int)r.length() && (isDigit(r[f]) || r[f] == '.' || r[f] == '-')) f++;
      hotendObjetivo = r.substring(e, f).toFloat();
    }
  }

  int b = r.indexOf("B:");
  if (b >= 0) {
    int slash = r.indexOf('/', b);
    if (slash > b) {
      camaActual = r.substring(b + 2, slash).toFloat();
      int e = slash + 1;
      while (e < (int)r.length() && r[e] == ' ') e++;
      int f = e;
      while (f < (int)r.length() && (isDigit(r[f]) || r[f] == '.' || r[f] == '-')) f++;
      camaObjetivo = r.substring(e, f).toFloat();
    }
  }
}

void parsearM114(const String &r) {
  // Primer bloque típico: X:0.00 Y:0.00 Z:0.00 E:...
  extraerFloatDespues(r, "X:", posX);
  extraerFloatDespues(r, "Y:", posY);
  extraerFloatDespues(r, "Z:", posZ);
}

// =====================================================
// NOMBRE 8.3 SEGURO PARA MARLIN 2.0 / LONG_FILENAME:0
// =====================================================

String nombreSD83(String nombre) {
  nombre.toUpperCase();

  // Bloqueo explícito firmware
  if (nombre.indexOf("FIRMWARE.BIN") >= 0 || nombre.indexOf("FIRMWARE.CUR") >= 0)
    return "";

  int punto = nombre.lastIndexOf('.');
  String base = punto >= 0 ? nombre.substring(0, punto) : nombre;

  String limpio = "";
  for (size_t i = 0; i < base.length(); i++) {
    char c = base[i];
    if ((c >= 'A' && c <= 'Z') || isDigit(c) || c == '_') limpio += c;
  }

  if (!limpio.length()) limpio = "PRINT";
  if (limpio.length() > 8) limpio = limpio.substring(0, 8);

  return limpio + ".GCO";
}

// =====================================================
// PAGINA WEB
// =====================================================

const char pagina[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="es">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Servidor Impresora 3D</title>
<style>
*{box-sizing:border-box}
body{margin:0;background:#141414;color:#eee;font-family:Arial,sans-serif}
header{background:#222;padding:18px;text-align:center;border-bottom:1px solid #444}
header h1{margin:0}
.wrap{max-width:1050px;margin:auto;padding:18px}
.estado{display:grid;grid-template-columns:repeat(auto-fit,minmax(150px,1fr));gap:10px;background:#0c0c0c;padding:14px;border-radius:12px;margin-bottom:18px}
.card{background:#1c1c1c;padding:12px;border-radius:8px}
.valor{font-size:20px;font-weight:bold;margin-top:5px}
.ok{color:#36e85e}.bad{color:#ff5252}
.menu{display:grid;grid-template-columns:repeat(auto-fit,minmax(170px,1fr));gap:12px;margin-bottom:20px}
button{border:0;border-radius:8px;padding:13px;font-size:15px;cursor:pointer;color:white;background:#444}
button:hover{opacity:.85}
.azul{background:#268bd2}.verde{background:#27ae60}.naranja{background:#e67e22}.rojo{background:#c0392b}.gris{background:#555}
.panel{display:none;background:#252525;border-radius:12px;padding:18px;margin-bottom:18px}.panel.activo{display:block}
.control{background:#181818;padding:14px;border-radius:9px;margin-bottom:12px}
.fila{display:flex;gap:8px;flex-wrap:wrap;align-items:center}
input,select{padding:11px;border-radius:6px;border:0;font-size:15px}
input[type=number]{width:100px}
input[type=text]{flex:1;min-width:180px}
.console{background:#000;color:#00ff41;height:300px;overflow:auto;font-family:monospace;padding:12px;border-radius:7px;white-space:pre-wrap}
.grid3{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;max-width:520px}
.volver{margin-bottom:14px}
pre{background:#0c0c0c;padding:12px;border-radius:7px;overflow:auto}
.progress{height:22px;background:#111;border-radius:11px;overflow:hidden}
.progress>div{height:100%;width:0;background:#27ae60}
.printGlobal{background:#202020;border:1px solid #3d3d3d;border-radius:12px;padding:14px;margin:-6px 0 18px}
.printGlobal[hidden]{display:none}
.printCabecera{display:flex;justify-content:space-between;gap:12px;align-items:center;margin-bottom:9px;font-weight:bold}
.printPista{position:relative;height:30px;background:#090909;border:1px solid #444;border-radius:15px;overflow:hidden}
.printRelleno{height:100%;width:0;background:linear-gradient(90deg,#148f3f,#36e85e);transition:width .9s linear}
.printPct{position:absolute;inset:0;display:flex;align-items:center;justify-content:center;font-weight:bold;color:#fff;text-shadow:0 1px 3px #000}
.printDatos{display:flex;justify-content:space-between;gap:10px;flex-wrap:wrap;margin-top:8px;color:#bbb;font-size:14px}
.printPista.pausa .printRelleno{background:linear-gradient(90deg,#b66b00,#f0a43c)}
.printPista.error .printRelleno{background:linear-gradient(90deg,#8d2018,#e74c3c)}
.printPista.okfin .printRelleno{background:linear-gradient(90deg,#168d48,#48f58b)}
.printLive{display:none;background:#171717;border:1px solid #3d3d3d;border-radius:14px;padding:18px;margin:0 0 18px}
.printLive.activo{display:block}
body.imprimiendo #estadoGeneral,body.imprimiendo #printGlobal,body.imprimiendo #mainUI{display:none!important}
body.imprimiendo #printLive{display:block!important}
.liveTemps{display:grid;grid-template-columns:repeat(2,minmax(145px,1fr));gap:10px;margin:14px 0}
.liveTemp{background:#0c0c0c;border-radius:9px;padding:12px}.liveTemp b{display:block;color:#bbb;font-size:14px}.liveTemp span{font-size:25px;font-weight:bold;line-height:1.35}
.liveCancel{width:100%;font-weight:bold;font-size:17px;margin-top:15px}
.opcionesGrid{display:grid;grid-template-columns:repeat(auto-fit,minmax(220px,1fr));gap:12px}
.opcion{background:#151515;border:1px solid #3b3b3b;border-radius:9px;padding:13px}.opcion b{display:block;margin-bottom:8px}.opcion small{display:block;margin-top:8px}
small{color:#aaa}
.mchuleta{margin-top:14px;border:1px solid #3b3b3b;border-radius:9px;background:#151515;padding:12px}
.mchuleta summary{cursor:pointer;color:#74c7ff;font-weight:bold;font-size:17px;padding:5px}
.mbuscador{width:100%;margin:12px 0;background:#eee;color:#111}
.mgrupo{margin:14px 0}.mgrupo h3{color:#f0a43c;border-bottom:1px solid #444;padding-bottom:6px}
.mitem{display:grid;grid-template-columns:150px 1fr;gap:9px;align-items:center;padding:6px;border-bottom:1px solid #292929}
.mitem button{font-family:monospace;text-align:left;padding:8px;background:#2b6488}
.mitem.peligro button{background:#9b2f27}.mitem span{color:#ddd;font-size:14px}
.mnota{color:#aaa;font-size:13px;line-height:1.4}
@media(max-width:600px){.mitem{grid-template-columns:115px 1fr}.mitem button{font-size:12px}}

.archivoSD{display:flex;justify-content:space-between;align-items:center;gap:12px;background:#101010;border:1px solid #333;padding:10px 12px;border-radius:7px;margin:6px 0;cursor:pointer}
.archivoSD:hover{background:#1d1d1d}
.archivoSD.sel{outline:2px solid #268bd2}
.archivoNombre{font-family:monospace;font-weight:bold}
.archivoTam{color:#aaa;font-size:13px;white-space:nowrap}
button:disabled{opacity:.4;cursor:not-allowed}
</style>
</head>
<body>
<header><h1>Servidor Impresora 3D</h1></header>
<div class="wrap">

<div id="estadoGeneral" class="estado">
  <div class="card">ESP32<div class="valor ok">ONLINE</div></div>
  <div class="card">IP<div class="valor" id="ip">---</div></div>
  <div class="card">WiFi<div class="valor"><span id="rssi">---</span> dBm</div></div>
  <div class="card">Impresora<div class="valor bad" id="printer">SIN CONECTAR</div></div>
  <div class="card">Hotend<div class="valor"><span id="ta">--</span> / <span id="tt">--</span> °C</div></div>
  <div class="card">Cama<div class="valor"><span id="ba">--</span> / <span id="bt">--</span> °C</div></div>
  <div class="card">Posición<div class="valor" id="pos">X-- Y-- Z--</div></div>
</div>

<div id="printGlobal" class="printGlobal" hidden>
  <div class="printCabecera">
    <span id="printGlobalNombre">Sin impresión</span>
    <span id="printGlobalEstado">PREPARADO</span>
  </div>
  <div id="printGlobalPista" class="printPista">
    <div id="printGlobalBar" class="printRelleno"></div>
    <div id="printGlobalPct" class="printPct">0.0 %</div>
  </div>
  <div class="printDatos">
    <span id="printGlobalBytes">0 / 0 bytes</span>
    <span id="printGlobalLinea">Línea 0 · 0 comandos</span>
  </div>
</div>

<div id="printLive" class="printLive">
  <div class="printCabecera"><span id="printLiveNombre">Preparando impresión</span><span id="printLiveEstado">IMPRIMIENDO</span></div>
  <div class="liveTemps">
    <div class="liveTemp"><b>HOTEND</b><span><span id="liveHot">--</span> / <span id="liveHotTarget">--</span> °C</span></div>
    <div class="liveTemp"><b>CAMA</b><span><span id="liveBed">--</span> / <span id="liveBedTarget">--</span> °C</span></div>
  </div>
  <div id="printLivePista" class="printPista"><div id="printLiveBar" class="printRelleno"></div><div id="printLivePct" class="printPct">0.0 %</div></div>
  <div class="printDatos"><span id="printLiveBytes">0 / 0 bytes</span><span id="printLiveLinea">Línea 0 · 0 comandos</span></div>
  <details class="mchuleta">
    <summary>⚙ OPCIONES DURANTE LA IMPRESIÓN</summary>
    <div class="opcionesGrid">
      <div class="opcion"><b>Hotend</b><div class="fila"><input id="liveOpHot" type="number" value="200" min="0" max="260"> °C <button class="naranja" onclick="setTempSegura('hotend',liveOpHot.value)">Aplicar</button></div></div>
      <div class="opcion"><b>Cama</b><div class="fila"><input id="liveOpBed" type="number" value="55" min="0" max="100"> °C <button class="naranja" onclick="setTempSegura('bed',liveOpBed.value)">Aplicar</button></div></div>
      <div class="opcion"><b>Velocidad</b><div class="fila"><input id="liveOpSpeed" type="number" value="100" min="40" max="200"> % <button class="azul" onclick="ajustePrint('speed',liveOpSpeed.value)">Aplicar</button></div></div>
      <div class="opcion"><b>Flujo</b><div class="fila"><input id="liveOpFlow" type="number" value="100" min="50" max="150"> % <button class="azul" onclick="ajustePrint('flow',liveOpFlow.value)">Aplicar</button></div></div>
      <div class="opcion"><b>Ventilador de capa</b><div class="fila"><input id="liveOpFan" type="number" value="0" min="0" max="100"> % <button class="azul" onclick="ajustePrint('fan',liveOpFan.value)">Aplicar</button></div></div>
    </div>
    <div id="liveOptionMsg" style="margin-top:10px;color:#9fd3ff">Ajustes preparados</div>
  </details>
  <button id="printLiveCancelar" class="rojo liveCancel" onclick="cancelarSD32()">■ CANCELAR IMPRESIÓN Y APAGAR CALENTADORES</button>
</div>

<div id="mainUI">
<div class="menu">
  <button class="azul" onclick="abrir('control')">⚙ CONTROL</button>
  <button class="azul" onclick="abrir('opciones')">⚙ OPCIONES</button>
  <button class="naranja" onclick="abrir('sd');estadoSD32();listarSD32()">💾 MICROSD ESP32</button>
  <button class="verde" onclick="abrir('print')">▶ IMPRESIÓN</button>
  <button class="gris" onclick="abrir('terminal')">⌨ TERMINAL</button>
  <button class="gris" onclick="abrir('esp32cfg');cargarInfoESP32()">🛠 ESP32</button>
</div>

<div id="opciones" class="panel">
<button class="volver" onclick="cerrar()">← VOLVER</button>
<h2>Opciones de impresión</h2>
<p><small>Ajustes operativos. Durante una impresión se aplican de forma segura entre dos líneas de G-code.</small></p>
<div class="opcionesGrid">
  <div class="opcion"><b>Temperatura hotend</b><div class="fila"><input id="opHot" type="number" value="200" min="0" max="260"> °C <button class="naranja" onclick="setTempSegura('hotend',opHot.value)">Aplicar</button></div><small>0 °C apaga el objetivo.</small></div>
  <div class="opcion"><b>Temperatura cama</b><div class="fila"><input id="opBed" type="number" value="55" min="0" max="100"> °C <button class="naranja" onclick="setTempSegura('bed',opBed.value)">Aplicar</button></div><small>0 °C apaga el objetivo.</small></div>
  <div class="opcion"><b>Velocidad de impresión</b><div class="fila"><input id="opSpeed" type="number" value="100" min="40" max="200"> % <button class="azul" onclick="ajustePrint('speed',opSpeed.value)">Aplicar</button></div><small>M220. 100 % es la velocidad normal del G-code.</small></div>
  <div class="opcion"><b>Flujo de extrusión</b><div class="fila"><input id="opFlow" type="number" value="100" min="50" max="150"> % <button class="azul" onclick="ajustePrint('flow',opFlow.value)">Aplicar</button></div><small>M221. Tócalo solo si el material lo pide.</small></div>
  <div class="opcion"><b>Ventilador de capa</b><div class="fila"><input id="opFan" type="number" value="0" min="0" max="100"> % <button class="azul" onclick="ajustePrint('fan',opFan.value)">Aplicar</button></div><small>M106. No modifica el ventilador del hotend.</small></div>
</div>
</div>

<div id="control" class="panel">
<button class="volver" onclick="cerrar()">← VOLVER</button>
<h2>Control de impresora</h2>

<div class="control">
<b>Temperaturas</b><br><br>
<div class="fila">
Hotend <input id="hot" type="number" value="200" min="0" max="280">
<button class="naranja" onclick="setTempSegura('hotend',hot.value)">Aplicar</button>
<button onclick="setTempSegura('hotend',0)">Apagar</button>
Cama <input id="bed" type="number" value="55" min="0" max="120">
<button class="naranja" onclick="setTempSegura('bed',bed.value)">Aplicar</button>
<button onclick="setTempSegura('bed',0)">Apagar</button>
</div>
</div>

<div class="control">
<b>Precalentar</b><br><br>
<div class="fila">
<button onclick="precalentarSeguro(200,55)">PLA</button>
<button onclick="precalentarSeguro(235,75)">PETG</button>
<button onclick="precalentarSeguro(245,65)">ABS</button>
<button class="rojo" onclick="apagarTodoSeguro()">APAGAR TODO</button>
</div>
</div>

<div class="control">
<b>Ventilador</b><br><br>
<div class="fila">
<input id="fan" type="range" min="0" max="100" value="0" oninput="fanv.innerText=this.value">
<span id="fanv">0</span>%
<button class="azul" onclick="fanSet()">Aplicar</button>
<button onclick="cmd('M107')">Apagar</button>
</div>
</div>

<div class="control">
<b>Home / nivelación</b><br><br>
<div class="fila">
<button class="azul" onclick="homeSeguro('ALL')">HOME TODO</button>
<button onclick="homeSeguro('X')">HOME X</button>
<button onclick="homeSeguro('Y')">HOME Y</button>
<button onclick="homeSeguro('Z')">HOME Z</button>
<button class="azul" onclick="homeSeguro('LEVEL')">G29 NIVELAR</button>
<button onclick="cmd('M420 S1')">Malla ON</button>
<button onclick="cmd('M420 S0')">Malla OFF</button>
</div>
<div id="controlmsg" style="margin-top:12px;color:#9fd3ff">Sistema preparado</div>
</div>

<div class="control">
<b>Mover ejes</b><br><br>
<div class="fila">
<select id="paso"><option>0.1</option><option>1</option><option selected>10</option><option>50</option></select> mm
</div><br>
<div class="grid3">
<button onclick="movSeguro('X',-1)">X −</button>
<button onclick="movSeguro('Y',1)">Y +</button>
<button onclick="movSeguro('X',1)">X +</button>
<button onclick="movSeguro('Y',-1)">Y −</button>
<button onclick="movSeguro('Z',1)">Z +</button>
<button onclick="movSeguro('Z',-1)">Z −</button>
</div>
</div>

<div class="control">
<b>Extrusor</b><br><br>
<button onclick="multi(['M83','G1 E10 F300'])">Extruir 10 mm</button>
<button onclick="multi(['M83','G1 E-10 F300'])">Retraer 10 mm</button>
</div>

<div class="control">
<b>EEPROM</b><br><br>
<button class="verde" onclick="guardarConfiguracion()">GUARDAR CONFIGURACIÓN</button>
<button onclick="cmd('M501')">Cargar M501</button>
<button onclick="cmd('M503')">Ver parámetros M503</button>
<div style="margin-top:10px"><small>Guarda los ajustes actuales de Marlin en la EEPROM mediante M500.</small></div>
</div>
</div>

<div id="sd" class="panel">
<button class="volver" onclick="cerrar()">← VOLVER</button>
<h2>MicroSD del ESP32</h2>

<div class="control">
<b>Estado de la tarjeta</b><br><br>
<span id="sd32estado">Comprobando...</span>
</div>

<div class="control">
<b>Subir G-code directamente a la SD del ESP32</b>
<p><small>El navegador envía el archivo por Wi-Fi y el ESP32 lo escribe directamente en su propia microSD. No usa M28/M29 ni la SD de Marlin.</small></p>
<div class="fila">
<input id="sd32file" type="file" accept=".gcode,.gco,.gc">
<button class="azul" onclick="subirSD32()">SUBIR A SD ESP32</button>
</div>
<pre id="sd32log" style="margin-top:10px">Sin transferencia</pre>
</div>

<div class="control">
<div class="fila">
<button class="azul" onclick="listarSD32()">ACTUALIZAR LISTA</button>
<span id="sd32contador">Sin consultar</span>
</div>
<br>
<div id="sd32archivos"></div>
<select id="sd32lista" size="10" style="width:100%;min-height:220px;display:none"
        onchange="seleccionarSD32()"></select>
</div>

<div class="control">
<b>Archivo seleccionado</b><br><br>
<div class="fila">
<input id="sd32seleccionado" type="text" placeholder="Pulsa un archivo de la lista" readonly>
<button class="verde" id="sd32imprimir" onclick="imprimirSD32()" disabled>IMPRIMIR</button>
<button class="rojo" id="sd32borrar" onclick="borrarSD32()" disabled>BORRAR</button>
</div>
<div id="sd32detalle" style="margin-top:10px;color:#aaa">Ninguno seleccionado</div>
<div style="margin-top:14px">
  <button class="azul" id="sd32pausa" onclick="pausarSD32()" disabled>PAUSA</button>
  <button class="azul" id="sd32reanudar" onclick="reanudarSD32()" disabled>REANUDAR</button>
  <button class="rojo" id="sd32cancelar" onclick="cancelarSD32()" disabled>CANCELAR</button>
</div>
<div style="margin-top:12px;background:#111;border-radius:8px;overflow:hidden">
  <div id="sd32printbar" style="height:18px;width:0%;background:#25ae60"></div>
</div>
<div id="sd32printestado" style="margin-top:8px;color:#aaa">Sin impresión desde ESP32</div>
<pre id="sd32linea" style="margin-top:8px;max-height:90px;overflow:auto"></pre>

</div>
</div>

<div id="print" class="panel">
<button class="volver" onclick="cerrar()">← VOLVER</button>
<h2>Impresión desde microSD del ESP32</h2>
<div class="control">
  <div class="printCabecera">
    <span id="printMainNombre">Sin impresión</span>
    <span id="printMainEstado">PREPARADO</span>
  </div>
  <div id="printMainPista" class="printPista">
    <div id="printMainBar" class="printRelleno"></div>
    <div id="printMainPct" class="printPct">0.0 %</div>
  </div>
  <div class="printDatos">
    <span id="printMainBytes">0 / 0 bytes</span>
    <span id="printMainLinea">Línea 0 · 0 comandos</span>
  </div>
  <pre id="printMainComando" style="margin-top:12px;min-height:48px">Sin comando activo</pre>
</div>
<div class="control">
<div class="fila">
<button class="naranja" id="printMainPausa" onclick="pausarSD32()" disabled>⏸ PAUSA</button>
<button class="verde" id="printMainReanudar" onclick="reanudarSD32()" disabled>▶ REANUDAR</button>
<button class="rojo" id="printMainCancelar" onclick="cancelarSD32()" disabled>■ CANCELAR</button>
<button onclick="estadoPrintSD32()">ACTUALIZAR ESTADO</button>
</div>
</div>
</div>


<div id="esp32cfg" class="panel">
<button class="volver" onclick="cerrar()">← VOLVER</button>
<h2>Configuración ESP32</h2>

<div class="control">
<b>Estado del ESP32</b><br><br>
<pre id="espinfo">Cargando...</pre>
<div class="fila">
<button class="azul" onclick="cargarInfoESP32()">ACTUALIZAR</button>
<button class="rojo" onclick="reiniciarESP32()">REINICIAR ESP32</button>
</div>
</div>

<div class="control">
<b>Actualizar firmware del ESP32 (.bin)</b>
<p><small>
Compila el proyecto en Arduino IDE y selecciona el archivo .bin del firmware.
La actualización se escribe en el ESP32 y, si termina correctamente, el ESP32 se reinicia.
La SKR/Marlin no se flashea con esta función.
</small></p>

<input id="espbin" type="file" accept=".bin,application/octet-stream">
<button class="verde" onclick="subirBinESP32()">SUBIR BIN AL ESP32</button>

<div class="progress" style="margin-top:12px">
  <div id="espbar"></div>
</div>
<div id="esptexto">Sin archivo seleccionado</div>
</div>

<div class="control">
<b>Precaución</b>
<p><small>
No cortes alimentación durante la escritura. Si el .bin no corresponde al ESP32 o está corrupto,
la actualización puede fallar. El sistema conserva el firmware actual si Update no finaliza correctamente.
</small></p>
</div>
</div>

<div id="terminal" class="panel">
<button class="volver" onclick="cerrar()">← VOLVER</button>
<h2>Terminal G-code</h2>
<div class="fila">
<input id="manual" type="text" placeholder="M115">
<button class="verde" onclick="manualEnviar()">ENVIAR</button>
</div><br>
<div class="console" id="console">ESP32 LISTO...</div>
<details class="mchuleta" ontoggle="if(this.open)renderMCheat()">
<summary>📘 CHULETA DE CÓDIGOS M — MARLIN</summary>
<p class="mnota">Pulsa un código para copiarlo al campo de la terminal. No se envía automáticamente. ⚠ indica una orden delicada. Algunos comandos solo funcionan si esa función está activada en Marlin.</p>
<input id="mbuscar" class="mbuscador" type="text" placeholder="Buscar: temperatura, EEPROM, M500..." oninput="renderMCheat()">
<div id="mcheat"></div>
</details>
</div>

</div>
</div>

<script>
function abrir(id){document.querySelectorAll('.panel').forEach(x=>x.classList.remove('activo'));document.getElementById(id).classList.add('activo')}
function cerrar(){document.querySelectorAll('.panel').forEach(x=>x.classList.remove('activo'))}
function log(s){let c=document.getElementById('console');c.textContent+='\n> '+s;c.scrollTop=c.scrollHeight}

async function cmd(c){
  log(c);
  try{
    let r=await fetch('/comando?cmd='+encodeURIComponent(c));
    let t=await r.text();
    log(t);
    return t;
  }catch(e){log('ERROR: '+e);return ''}
}

async function multi(arr){for(const c of arr){await cmd(c)}}
let controlOcupado=false;
async function operacionControl(url,descripcion){
  if(controlOcupado){log('IGNORADO: control ocupado');return ''}
  controlOcupado=true;
  const zona=document.getElementById('controlmsg');
  if(zona) zona.textContent=descripcion+'...';
  document.querySelectorAll('#control button').forEach(b=>b.disabled=true);
  log(descripcion);
  try{
    const r=await fetch(url,{method:'POST'});
    const t=await r.text();
    log(t);
    if(zona) zona.textContent=r.ok ? 'OK · '+descripcion : 'ERROR · '+t;
    if(!r.ok) alert(t);
    setTimeout(estado,300);
    return t;
  }catch(e){
    const t='ERROR DE RED: '+e;
    log(t); if(zona) zona.textContent=t; return '';
  }finally{
    controlOcupado=false;
    document.querySelectorAll('#control button').forEach(b=>b.disabled=false);
  }
}
function homeSeguro(eje){
  return operacionControl('/control/home?axis='+encodeURIComponent(eje),
    eje==='ALL'?'Home completo':(eje==='LEVEL'?'Nivelación G29':'Home '+eje));
}
function movSeguro(eje,direccion){
  const valor=parseFloat(document.getElementById('paso').value)*direccion;
  return operacionControl('/control/move?axis='+encodeURIComponent(eje)+
    '&delta='+encodeURIComponent(valor),'Mover '+eje+' '+valor+' mm');
}
async function guardarConfiguracion(){
  if(!confirm('¿Guardar los ajustes actuales de Marlin en la EEPROM?')) return;
  const t=await operacionControl('/control/save','Guardar configuración M500');
  if(/CONFIGURACION GUARDADA|Settings Stored/i.test(t))
    alert('Configuración guardada correctamente');
}
function fanSet(){let p=parseInt(fan.value);let pwm=Math.round(p*255/100);cmd('M106 S'+pwm)}

// V20.7 - Chuleta general de comandos M documentados por Marlin.
// El tercer campo es una plantilla segura para copiar; nunca se autoenvia.
const mCodigos=[
["Parada y motores","M0","Pausa y espera al usuario","M0"],
["Parada y motores","M1","Alias antiguo de M0","M1"],
["Parada y motores","M16","Comprueba la impresora esperada","M16"],
["Parada y motores","M17","Activa los motores paso a paso","M17"],
["Parada y motores","M18 / M84","Desactiva motores; S fija el tiempo","M84"],
["Parada y motores","M80","Enciende la fuente ATX","M80"],
["Parada y motores","M81","Apaga la fuente ATX","M81"],
["Parada y motores","M85","Apagado por inactividad en segundos","M85 S600"],
["Parada y motores","M86","Configura timeout de hotend inactivo","M86"],
["Parada y motores","M87","Desactiva timeout de hotend","M87"],
["Parada y motores","M108","Interrumpe espera M109/M190 o continúa M0","M108"],
["Parada y motores","M112","⚠ Parada de emergencia inmediata","M112"],
["Parada y motores","M125","Aparca el cabezal","M125"],
["Parada y motores","M400","Espera a terminar todos los movimientos","M400"],
["Parada y motores","M410","⚠ Detiene rápidamente el movimiento pendiente","M410"],
["Parada y motores","M999","⚠ Reinicia Marlin tras estado STOP","M999"],

["Información y diagnóstico","M42","⚠ Cambia el estado de un pin","M42 P0 S0"],
["Información y diagnóstico","M43","⚠ Diagnóstico y prueba de pines","M43"],
["Información y diagnóstico","M48","Prueba repetibilidad de la sonda","M48"],
["Información y diagnóstico","M100","Informe de memoria libre","M100"],
["Información y diagnóstico","M110","Establece o consulta número de línea","M110 N0"],
["Información y diagnóstico","M111","Nivel de depuración","M111 S0"],
["Información y diagnóstico","M113","Intervalo keepalive del host","M113 S2"],
["Información y diagnóstico","M114","Muestra posición actual","M114"],
["Información y diagnóstico","M115","Información del firmware","M115"],
["Información y diagnóstico","M117","Texto en la pantalla LCD","M117 HOLA RIG"],
["Información y diagnóstico","M118","Envía texto al puerto serie","M118 HOLA RIG"],
["Información y diagnóstico","M119","Estado de finales de carrera","M119"],
["Información y diagnóstico","M120","Activa comprobación de endstops","M120"],
["Información y diagnóstico","M121","Desactiva comprobación de endstops","M121"],
["Información y diagnóstico","M122","Diagnóstico de drivers TMC","M122"],
["Información y diagnóstico","M123","Informe de tacómetros de ventilador","M123"],
["Información y diagnóstico","M154","Autorreporte de posición","M154 S2"],
["Información y diagnóstico","M155","Autorreporte de temperatura","M155 S2"],
["Información y diagnóstico","M300","Emite un tono","M300 S440 P200"],
["Información y diagnóstico","M430","Informe del monitor de potencia","M430"],
["Información y diagnóstico","M550","Define o consulta nombre de máquina","M550"],
["Información y diagnóstico","M575","Configura velocidad del puerto serie","M575"],

["MicroSD e impresión","M20","Lista archivos de la SD","M20"],
["MicroSD e impresión","M21","Inicializa la tarjeta SD","M21"],
["MicroSD e impresión","M22","Libera o desmonta la SD","M22"],
["MicroSD e impresión","M23","Selecciona un archivo SD","M23 ARCHIVO.GCO"],
["MicroSD e impresión","M24","Inicia o reanuda impresión SD","M24"],
["MicroSD e impresión","M25","Pausa impresión SD","M25"],
["MicroSD e impresión","M26","Fija posición de lectura del archivo","M26 S0"],
["MicroSD e impresión","M27","Estado y progreso de impresión SD","M27"],
["MicroSD e impresión","M28","⚠ Comienza escritura de archivo en SD","M28 ARCHIVO.GCO"],
["MicroSD e impresión","M29","Termina escritura de archivo en SD","M29"],
["MicroSD e impresión","M30","⚠ Borra un archivo de la SD","M30 ARCHIVO.GCO"],
["MicroSD e impresión","M31","Muestra tiempo de impresión","M31"],
["MicroSD e impresión","M32","Selecciona e inicia subprograma SD","M32 !ARCHIVO.GCO"],
["MicroSD e impresión","M33","Obtiene ruta larga del archivo","M33 ARCHIVO.GCO"],
["MicroSD e impresión","M34","Configura ordenación de SD","M34"],
["MicroSD e impresión","M73","Establece progreso de impresión","M73 P50"],
["MicroSD e impresión","M75","Inicia contador de trabajo","M75"],
["MicroSD e impresión","M76","Pausa contador de trabajo","M76"],
["MicroSD e impresión","M77","Detiene contador de trabajo","M77"],
["MicroSD e impresión","M78","Estadísticas de impresión","M78"],
["MicroSD e impresión","M486","Cancela objetos individuales","M486"],
["MicroSD e impresión","M524","⚠ Aborta impresión desde SD","M524"],
["MicroSD e impresión","M540","Endstops pueden abortar impresión SD","M540 S1"],
["MicroSD e impresión","M808","Marcador para repetir bloques","M808"],
["MicroSD e impresión","M928","Comienza registro en SD","M928 REGISTRO.TXT"],
["MicroSD e impresión","M993","Copia ajustes flash a SD","M993"],
["MicroSD e impresión","M994","Restaura ajustes flash desde SD","M994"],
["MicroSD e impresión","M997","⚠ Ejecuta actualización de firmware","M997"],

["Temperatura y ventilación","M102","Configura sensor de distancia de cama","M102"],
["Temperatura y ventilación","M104","Fija temperatura del hotend sin esperar","M104 S200"],
["Temperatura y ventilación","M105","Muestra temperaturas","M105"],
["Temperatura y ventilación","M106","Ventilador PWM 0-255","M106 S128"],
["Temperatura y ventilación","M107","Apaga ventilador de capa","M107"],
["Temperatura y ventilación","M109","Fija hotend y espera","M109 S200"],
["Temperatura y ventilación","M140","Fija temperatura de cama sin esperar","M140 S60"],
["Temperatura y ventilación","M141","Fija temperatura de cámara","M141 S40"],
["Temperatura y ventilación","M143","Fija temperatura del refrigerador láser","M143 S20"],
["Temperatura y ventilación","M145","Configura preajuste de material","M145"],
["Temperatura y ventilación","M149","Selecciona unidad de temperatura","M149 C"],
["Temperatura y ventilación","M190","Fija cama y espera","M190 S60"],
["Temperatura y ventilación","M191","Espera temperatura de cámara","M191 S40"],
["Temperatura y ventilación","M192","Espera temperatura de sonda","M192 S30"],
["Temperatura y ventilación","M193","Espera refrigerador láser","M193 S20"],
["Temperatura y ventilación","M301","Configura PID del hotend","M301"],
["Temperatura y ventilación","M302","Permite o limita extrusión en frío","M302"],
["Temperatura y ventilación","M303","Autotune PID","M303 E0 S200 C8"],
["Temperatura y ventilación","M304","Configura PID de cama","M304"],
["Temperatura y ventilación","M305","Configura termistor personalizado","M305"],
["Temperatura y ventilación","M306","Configura control térmico MPC","M306"],
["Temperatura y ventilación","M309","Configura PID de cámara","M309"],
["Temperatura y ventilación","M355","Control de luz de carcasa","M355 S1"],
["Temperatura y ventilación","M710","Ajustes del ventilador del controlador","M710"],
["Temperatura y ventilación","M871","Compensación térmica de la sonda","M871"],

["Movimiento y extrusión","M82","Extrusor en coordenadas absolutas","M82"],
["Movimiento y extrusión","M83","Extrusor en coordenadas relativas","M83"],
["Movimiento y extrusión","M92","Pasos por milímetro de los ejes","M92"],
["Movimiento y extrusión","M163","Define proporción de mezcla","M163"],
["Movimiento y extrusión","M164","Guarda mezcla virtual","M164"],
["Movimiento y extrusión","M165","Selecciona mezcla","M165"],
["Movimiento y extrusión","M166","Configura gradiente de mezcla","M166"],
["Movimiento y extrusión","M200","Extrusión volumétrica y diámetro","M200"],
["Movimiento y extrusión","M201","Aceleraciones máximas","M201"],
["Movimiento y extrusión","M203","Velocidades máximas","M203"],
["Movimiento y extrusión","M204","Aceleración de impresión y viaje","M204"],
["Movimiento y extrusión","M205","Ajustes avanzados de movimiento","M205"],
["Movimiento y extrusión","M206","Offsets de Home","M206"],
["Movimiento y extrusión","M207","Retracción por firmware","M207"],
["Movimiento y extrusión","M208","Recuperación tras retracción","M208"],
["Movimiento y extrusión","M209","Retracción automática","M209 S1"],
["Movimiento y extrusión","M210","Velocidad de homing","M210"],
["Movimiento y extrusión","M211","Límites virtuales software","M211 S1"],
["Movimiento y extrusión","M217","Parámetros de cambio de filamento","M217"],
["Movimiento y extrusión","M218","Offset entre hotends","M218"],
["Movimiento y extrusión","M220","Porcentaje global de velocidad","M220 S100"],
["Movimiento y extrusión","M221","Porcentaje global de flujo","M221 S100"],
["Movimiento y extrusión","M226","Espera a un estado de pin","M226"],
["Movimiento y extrusión","M240","Dispara cámara","M240"],
["Movimiento y extrusión","M280","Mueve un servo","M280 P0 S90"],
["Movimiento y extrusión","M281","Edita ángulos del servo","M281"],
["Movimiento y extrusión","M282","Desconecta servo","M282 P0"],
["Movimiento y extrusión","M290","Babystepping temporal","M290 Z0.01"],
["Movimiento y extrusión","M350","Configura micropasos","M350"],
["Movimiento y extrusión","M351","Configura pines de micropasos","M351"],
["Movimiento y extrusión","M360-M364","Calibración SCARA","M360"],
["Movimiento y extrusión","M380","Activa solenoide","M380"],
["Movimiento y extrusión","M381","Desactiva solenoides","M381"],
["Movimiento y extrusión","M401","Despliega la sonda","M401"],
["Movimiento y extrusión","M402","Recoge la sonda","M402"],
["Movimiento y extrusión","M403","Tipo de filamento MMU2","M403"],
["Movimiento y extrusión","M404","Diámetro nominal del filamento","M404"],
["Movimiento y extrusión","M405","Activa sensor de ancho de filamento","M405"],
["Movimiento y extrusión","M406","Desactiva sensor de ancho","M406"],
["Movimiento y extrusión","M407","Lee ancho de filamento","M407"],
["Movimiento y extrusión","M420","Estado de nivelación de cama","M420"],
["Movimiento y extrusión","M421","Edita un punto de la malla","M421"],
["Movimiento y extrusión","M422","Posición XY de motores Z","M422"],
["Movimiento y extrusión","M423","Compensación de torsión X","M423"],
["Movimiento y extrusión","M425","Compensación de holgura","M425"],
["Movimiento y extrusión","M428","Usa posición actual como offset Home","M428"],
["Movimiento y extrusión","M493","Movimiento a tiempo fijo","M493"],
["Movimiento y extrusión","M494","Suavizado de trayectoria FT","M494"],
["Movimiento y extrusión","M592","Extrusión no lineal","M592"],
["Movimiento y extrusión","M593","Input Shaping ZV","M593"],
["Movimiento y extrusión","M600","Cambio de filamento","M600"],
["Movimiento y extrusión","M603","Configura cambio de filamento","M603"],
["Movimiento y extrusión","M605","Modo multiboquilla","M605"],
["Movimiento y extrusión","M665","Configuración Delta o SCARA","M665"],
["Movimiento y extrusión","M666","Offsets de endstop dual o Delta","M666"],
["Movimiento y extrusión","M672","Sensibilidad Smart Effector","M672"],
["Movimiento y extrusión","M701","Carga filamento","M701"],
["Movimiento y extrusión","M702","Descarga filamento","M702"],
["Movimiento y extrusión","M851","Offset XYZ de la sonda","M851"],
["Movimiento y extrusión","M852","Compensación de descuadre de cama","M852"],
["Movimiento y extrusión","M860-M869","Encoders de posición I2C","M860"],
["Movimiento y extrusión","M900","Factor Linear Advance","M900"],

["EEPROM y configuración","M500","Guarda ajustes en EEPROM","M500"],
["EEPROM y configuración","M501","Carga ajustes de EEPROM","M501"],
["EEPROM y configuración","M502","⚠ Restaura valores de fábrica en RAM","M502"],
["EEPROM y configuración","M503","Muestra todos los ajustes activos","M503"],
["EEPROM y configuración","M504","Valida contenido de EEPROM","M504"],
["EEPROM y configuración","M510","Bloquea la máquina con contraseña","M510"],
["EEPROM y configuración","M511","Desbloquea la máquina","M511"],
["EEPROM y configuración","M512","⚠ Cambia la contraseña","M512"],
["EEPROM y configuración","M810-M819","Define o ejecuta macros G-code","M810"],
["EEPROM y configuración","M820","Lista macros G-code","M820"],
["EEPROM y configuración","M876","Responde a una pregunta de Marlin","M876 S0"],
["EEPROM y configuración","M995","Calibración de pantalla táctil","M995"],

["Drivers TMC y hardware","M3","Activa spindle o láser horario","M3 S0"],
["Drivers TMC y hardware","M4","Activa spindle o láser antihorario","M4 S0"],
["Drivers TMC y hardware","M5","Apaga spindle o láser","M5"],
["Drivers TMC y hardware","M7-M9","Control de refrigerante o aire","M9"],
["Drivers TMC y hardware","M10-M11","Control de vacío o soplador","M10"],
["Drivers TMC y hardware","M126-M129","Válvulas Baricuda","M126"],
["Drivers TMC y hardware","M150","Color de iluminación RGB(W)","M150 R255 U255 B255"],
["Drivers TMC y hardware","M250","Contraste LCD","M250"],
["Drivers TMC y hardware","M255","Tiempo de apagado de pantalla","M255"],
["Drivers TMC y hardware","M256","Brillo LCD","M256"],
["Drivers TMC y hardware","M260","Envía datos I2C","M260"],
["Drivers TMC y hardware","M261","Solicita datos I2C","M261"],
["Drivers TMC y hardware","M265","Escanea bus I2C","M265"],
["Drivers TMC y hardware","M413","Recuperación tras pérdida eléctrica","M413"],
["Drivers TMC y hardware","M414","Idioma de la pantalla LCD","M414"],
["Drivers TMC y hardware","M552-M554","Ajustes de red Ethernet","M552"],
["Drivers TMC y hardware","M569","Modo StealthChop de TMC","M569"],
["Drivers TMC y hardware","M906","Corriente RMS de motores TMC","M906"],
["Drivers TMC y hardware","M907-M910","Corriente por trimpot o DAC","M907"],
["Drivers TMC y hardware","M911","Informe de prealerta térmica TMC","M911"],
["Drivers TMC y hardware","M912","Borra prealerta térmica TMC","M912"],
["Drivers TMC y hardware","M913","Umbral híbrido TMC","M913"],
["Drivers TMC y hardware","M914","Sensibilidad StallGuard/homing","M914"],
["Drivers TMC y hardware","M915","Calibración del eje Z TMC","M915"],
["Drivers TMC y hardware","M916-M918","Pruebas de aviso L6474","M916"],
["Drivers TMC y hardware","M919","Temporización chopper TMC","M919"],
["Drivers TMC y hardware","M920","Corriente de homing TMC","M920"],
["Drivers TMC y hardware","M951","Extrusor de aparcado magnético","M951"],
["Drivers TMC y hardware","M7219","Control de matriz MAX7219","M7219"]
];

function usarM(plantilla){
  const inp=document.getElementById('manual');
  inp.value=plantilla; inp.focus(); inp.setSelectionRange(inp.value.length,inp.value.length);
  document.getElementById('terminal').scrollIntoView({behavior:'smooth',block:'start'});
}

function renderMCheat(){
  const cont=document.getElementById('mcheat');
  if(!cont) return;
  const q=(document.getElementById('mbuscar')?.value||'').trim().toLowerCase();
  const filtrados=mCodigos.filter(x=>!q || (x[0]+' '+x[1]+' '+x[2]).toLowerCase().includes(q));
  cont.innerHTML='';
  let categoria=''; let grupo=null;
  filtrados.forEach(x=>{
    if(x[0]!==categoria){
      categoria=x[0]; grupo=document.createElement('div'); grupo.className='mgrupo';
      const h=document.createElement('h3'); h.textContent=categoria; grupo.appendChild(h); cont.appendChild(grupo);
    }
    const fila=document.createElement('div');
    fila.className='mitem'+(x[2].includes('⚠')?' peligro':'');
    const b=document.createElement('button'); b.type='button'; b.textContent=x[1]; b.onclick=()=>usarM(x[3]);
    const d=document.createElement('span'); d.textContent=x[2];
    fila.appendChild(b); fila.appendChild(d); grupo.appendChild(fila);
  });
  if(!filtrados.length) cont.textContent='No hay coincidencias.';
}

function manualEnviar(){let c=manual.value.trim();if(!c)return;cmd(c);manual.value=''}
manual.addEventListener('keydown',e=>{if(e.key==='Enter')manualEnviar()})

async function estado(){
 try{
  let r=await fetch('/estado');let d=await r.json();
  ip.innerText=d.ip;rssi.innerText=d.rssi;
  if(d.printing){
    printer.innerText='IMPRIMIENDO';
    printer.className='valor ok';
  }else if(d.recovering){
    printer.innerText='RECUPERANDO';
    printer.className='valor ok';
  }else{
    printer.innerText=d.printer?'CONECTADA':'SIN CONECTAR';
    printer.className='valor '+(d.printer?'ok':'bad');
  }
  ta.innerText=d.hotend.toFixed(1);tt.innerText=d.hotendTarget.toFixed(0);
  ba.innerText=d.bed.toFixed(1);bt.innerText=d.bedTarget.toFixed(0);
  pos.innerText='X'+d.x.toFixed(1)+' Y'+d.y.toFixed(1)+' Z'+d.z.toFixed(1);
  document.getElementById('liveHot').textContent=d.hotend.toFixed(1);
  document.getElementById('liveHotTarget').textContent=d.hotendTarget.toFixed(0);
  document.getElementById('liveBed').textContent=d.bed.toFixed(1);
  document.getElementById('liveBedTarget').textContent=d.bedTarget.toFixed(0);
  // El estado general puede activar la pantalla de impresión, pero solo el
  // estado detallado la cierra después de pintar el porcentaje definitivo.
  if(d.printing) activarModoImpresion(true);
 }catch(e){
  console.log('ERROR /estado:',e);
}
}
setInterval(estado,2000);estado();

let sdSeleccionado='';

function seleccionarSD(nombre,tamano,el){
  sdSeleccionado=nombre;
  sdname.value=nombre;
  sdinfo.innerText=tamano>0 ? (nombre+' — '+formatearBytes(tamano)) : (nombre+' — ARCHIVO VACÍO');
  document.querySelectorAll('.archivoSD').forEach(x=>x.classList.remove('sel'));
  if(el) el.classList.add('sel');
  btnPrint.disabled = (tamano<=0);
  btnDelete.disabled = false;
}

function formatearBytes(n){
  if(n<1024)return n+' B';
  if(n<1024*1024)return (n/1024).toFixed(1)+' KB';
  return (n/1024/1024).toFixed(2)+' MB';
}

function parsearM20(txt){
  let out=[];
  txt.split(/\r?\n/).forEach(line=>{
    line=line.trim();
    if(!line || line==='Begin file list' || line==='End file list' || line==='ok') return;
    let m=line.match(/^(.+?)\s+(\d+)$/);
    if(!m) return;
    let nombre=m[1].trim();
    let tam=parseInt(m[2],10);
    if(/\.(GCO|GCODE)$/i.test(nombre)) out.push({nombre,tamano:tam});
  });
  return out;
}

async function listarSD(){
  let r=await fetch('/sd/list');
  let txt=await r.text();
  sdlista.textContent=txt;
  let archivos=parsearM20(txt);
  sdarchivos.innerHTML='';

  if(!archivos.length){
    sdresumen.innerText='SD vacía';
    sdarchivos.innerHTML='<div style="color:#aaa">No hay G-code en la tarjeta.</div>';
    sdSeleccionado='';
    sdname.value='';
    btnPrint.disabled=true;
    btnDelete.disabled=true;
    return;
  }

  sdresumen.innerText=archivos.length+' archivo(s)';
  archivos.forEach(a=>{
    let d=document.createElement('div');
    d.className='archivoSD';
    d.innerHTML='<span class="archivoNombre"></span><span class="archivoTam"></span>';
    d.querySelector('.archivoNombre').innerText=a.nombre;
    d.querySelector('.archivoTam').innerText=formatearBytes(a.tamano);
    d.onclick=()=>seleccionarSD(a.nombre,a.tamano,d);
    sdarchivos.appendChild(d);
  });
}

async function imprimirSD(){
  let n=sdSeleccionado || sdname.value.trim();
  if(!n)return alert('Selecciona primero un archivo de la lista');
  let r=await fetch('/sd/print?name='+encodeURIComponent(n));
  let txt=await r.text();
  log(txt);
  if(!r.ok || /failed|error|open failed|SIN RESPUESTA/i.test(txt)){
    alert('Marlin no pudo seleccionar el archivo. Mira la terminal.');
  } else {
    abrir('print');
  }
}

async function borrarSD(){
  let n=sdSeleccionado || sdname.value.trim();
  if(!n)return alert('Selecciona primero un archivo');
  if(!confirm('¿Borrar '+n+' de la SD?'))return;
  let r=await fetch('/sd/delete?name='+encodeURIComponent(n));
  log(await r.text());
  sdSeleccionado='';
  sdname.value='';
  btnPrint.disabled=true;
  btnDelete.disabled=true;
  listarSD();
}

// Compatibilidad con el cargador antiguo de la SD de Marlin.
// Ese control ya no existe en la interfaz actual. No debe detener el resto
// del JavaScript ni impedir que se registre el temporizador de progreso.
const legacyFileInput=document.getElementById('file');
if(legacyFileInput){
  legacyFileInput.addEventListener('change',()=>{
    const f=legacyFileInput.files[0];
    const texto=document.getElementById('ptexto');
    if(f && texto) texto.innerText='Seleccionado: '+f.name+' — '+formatearBytes(f.size);
  });
}

function subir(){
 let f=file.files[0];
 if(!f)return alert('Selecciona un .gcode');
 if(f.name.toLowerCase()==='firmware.bin'||f.name.toLowerCase()==='firmware.cur')return alert('Nombre bloqueado por seguridad');

 let x=new XMLHttpRequest();
 x.open('POST','/upload',true);

 x.upload.onprogress=e=>{
  if(e.lengthComputable){
   let p=Math.round(e.loaded*100/e.total);
   pbar.style.width=p+'%';ptexto.innerText=p+'%';
  }
 };

 x.onload=()=>{
  log('UPLOAD: '+x.responseText);

  if(x.status===200){
    ptexto.innerText=x.responseText;
    setTimeout(listarSD,700);
  }else{
    ptexto.innerText='ERROR: '+x.responseText;
  }
 };

 x.onerror=()=>log('ERROR DE SUBIDA');

 let fd=new FormData();
 fd.append('file',f,f.name);
 x.send(fd);
}

async function cargarInfoESP32(){
  try{
    let r=await fetch('/esp32/info');
    espinfo.textContent=await r.text();
  }catch(e){
    espinfo.textContent='ERROR leyendo ESP32';
  }
}

async function reiniciarESP32(){
  if(!confirm('¿Reiniciar el ESP32?')) return;
  try{
    let r=await fetch('/esp32/restart',{method:'POST'});
    alert(await r.text());
  }catch(e){}
}

espbin.addEventListener('change',()=>{
  let f=espbin.files[0];
  if(f) esptexto.innerText='Seleccionado: '+f.name+' — '+formatearBytes(f.size);
});

function subirBinESP32(){
  let f=espbin.files[0];
  if(!f) return alert('Selecciona primero un archivo .bin');
  if(!f.name.toLowerCase().endsWith('.bin')) return alert('El archivo debe ser .bin');

  if(!confirm('Se actualizará el firmware del ESP32 y se reiniciará. ¿Continuar?')) return;

  let x=new XMLHttpRequest();
  x.open('POST','/esp32/update',true);

  x.upload.onprogress=e=>{
    if(e.lengthComputable){
      let p=Math.round(e.loaded*100/e.total);
      espbar.style.width=p+'%';
      esptexto.innerText='Subiendo: '+p+'%';
    }
  };

  x.onload=()=>{
    esptexto.innerText=x.responseText;
    if(x.status===200){
      alert('Firmware cargado. El ESP32 se reiniciará.');
    }else{
      alert('Error de actualización: '+x.responseText);
    }
  };

  x.onerror=()=>{
    esptexto.innerText='ERROR DE CONEXIÓN';
  };

  let fd=new FormData();
  fd.append('firmware',f,f.name);
  x.send(fd);
}


async function setTempSegura(tipo,valor){
  valor=parseFloat(valor);
  if(isNaN(valor)) return alert('Temperatura no válida');
  let r=await fetch('/seguridad/temperatura?tipo='+encodeURIComponent(tipo)+'&valor='+encodeURIComponent(valor));
  let txt=await r.text();
  log(txt);
  const msg=document.getElementById('liveOptionMsg');
  if(msg) msg.textContent=(r.ok?'OK · ':'ERROR · ')+txt;
  if(!r.ok) alert('ERROR DE SEGURIDAD: '+txt);
  setTimeout(estado,400);
}

async function ajustePrint(tipo,valor){
  valor=parseInt(valor,10);
  if(isNaN(valor)) return alert('Valor no válido');
  try{
    const r=await fetch('/print/ajuste?tipo='+encodeURIComponent(tipo)+'&valor='+encodeURIComponent(valor),{method:'POST'});
    const t=await r.text();
    log(t);
    const msg=document.getElementById('liveOptionMsg');
    if(msg) msg.textContent=(r.ok?'OK · ':'ERROR · ')+t;
    if(!r.ok) alert('No se pudo aplicar el ajuste: '+t);
  }catch(e){ alert('Error de red: '+e.message); }
}

async function precalentarSeguro(h,b){
  let r=await fetch('/seguridad/precalentar?hotend='+h+'&bed='+b);
  let txt=await r.text();
  log(txt);
  if(!r.ok) alert('ERROR DE SEGURIDAD: '+txt);
  setTimeout(estado,500);
}

async function apagarTodoSeguro(){
  let r=await fetch('/seguridad/apagar',{method:'POST'});
  let txt=await r.text();
  log(txt);
  if(!r.ok) alert('No se pudo confirmar apagado: '+txt);
  else alert('Calentadores apagados y verificados');
  setTimeout(estado,400);
}

async function cancelarSeguro(){
  if(!confirm('Se pausará la impresión y se apagarán hotend, cama y ventilador. ¿Continuar?')) return;
  let r=await fetch('/seguridad/cancelar',{method:'POST'});
  let txt=await r.text();
  log(txt);
  if(!r.ok) alert('Cancelación segura incompleta: '+txt);
  else alert('Impresión pausada y calentadores apagados');
  setTimeout(estado,500);
}


let bloqueoUI=false;

function bloquearUI(ms){
  if(bloqueoUI) return false;
  bloqueoUI=true;
  document.querySelectorAll('button').forEach(b=>{
    if(!b.classList.contains('volver')) b.disabled=true;
  });
  setTimeout(()=>{
    bloqueoUI=false;
    document.querySelectorAll('button').forEach(b=>b.disabled=false);
  },ms);
  return true;
}

async function cmdLargo(c,ms){
  if(!bloquearUI(ms)){
    log('IGNORADO: ya hay una orden en curso');
    return '';
  }
  return await cmd(c);
}


async function subirSD32(){
  const inp=document.getElementById('sd32file');
  const log=document.getElementById('sd32log');
  const f=inp.files && inp.files[0];

  if(!f){
    alert('Selecciona un archivo G-code');
    return;
  }

  const ext=f.name.toLowerCase();
  if(!(ext.endsWith('.gcode') || ext.endsWith('.gco') || ext.endsWith('.gc'))){
    alert('Selecciona un archivo .gcode, .gco o .gc');
    return;
  }

  const fd=new FormData();
  fd.append('file',f,f.name);

  log.textContent='SUBIENDO: '+f.name+' · '+f.size+' bytes...';

  // Bloqueo visual mientras se transfiere.
  const btns=['sd32imprimir','sd32borrar'];
  btns.forEach(id=>{const b=document.getElementById(id); if(b)b.disabled=true;});

  try{
    const r=await fetch('/sd32/upload',{
      method:'POST',
      body:fd,
      cache:'no-store'
    });

    const tx=await r.text();
    log.textContent=tx;

    if(!r.ok){
      alert(tx);
      return;
    }

    inp.value='';
    await listarSD32();
    await estadoSD32();

  }catch(e){
    log.textContent='ERROR RED: '+e.message;
    alert('Error subiendo archivo: '+e.message);
  }
}


async function borrarSD32(){
  const n=document.getElementById('sd32seleccionado').value.trim();
  const log=document.getElementById('sd32log');

  if(!n){
    alert('Selecciona un archivo');
    return;
  }

  if(!confirm('¿Borrar '+n+' de la microSD del ESP32?')) return;

  try{
    const r=await fetch('/sd32/delete?name='+encodeURIComponent(n),{
      method:'POST',
      cache:'no-store'
    });

    const tx=await r.text();
    log.textContent=tx;

    if(!r.ok){
      alert(tx);
      return;
    }

    document.getElementById('sd32seleccionado').value='';
    document.getElementById('sd32detalle').innerText='Ninguno seleccionado';
    document.getElementById('sd32imprimir').disabled=true;
    document.getElementById('sd32borrar').disabled=true;

    await listarSD32();
    await estadoSD32();

  }catch(e){
    log.textContent='ERROR RED: '+e.message;
    alert('Error borrando archivo: '+e.message);
  }
}


async function estadoSD32(){
  const el=document.getElementById('sd32estado');

  try{
    let r=await fetch('/sd32/status',{cache:'no-store'});
    let tx=await r.text();

    if(!r.ok){
      el.innerText='ERROR HTTP '+r.status;
      return;
    }

    let d=JSON.parse(tx);

    if(d.ok){
      el.innerText='OK · '+d.used+' MB usados / '+d.total+' MB';
    }else{
      el.innerText='NO DISPONIBLE';
    }
  }catch(e){
    el.innerText='ERROR: '+e.message;
  }
}

async function listarSD32(){
  let r=await fetch('/sd32/list',{cache:'no-store'});
  let tx=await r.text();

  if(!r.ok){
    document.getElementById('sd32log').textContent=tx;
    return;
  }

  const lista=document.getElementById('sd32lista');
  const cont=document.getElementById('sd32archivos');
  const contador=document.getElementById('sd32contador');

  lista.innerHTML='';
  cont.innerHTML='';

  let c=0;

  tx.split('\n').forEach(l=>{
    l=l.trim();
    if(!l) return;

    let nombre='';
    let tam='0';

    // Formato esperado del servidor: nombre<TAB>bytes
    let tab=l.lastIndexOf('\t');

    if(tab>0){
      nombre=l.substring(0,tab).trim();
      tam=l.substring(tab+1).trim();
    }else{
      // Respaldo por si el navegador/HTML transforma el tab:
      // tomar el último bloque numérico como tamaño.
      let m=l.match(/^(.*\S)\s+(\d+)$/);
      if(m){
        nombre=m[1].trim();
        tam=m[2];
      }else{
        nombre=l;
      }
    }

    let o=document.createElement('option');
    o.value=nombre;
    o.dataset.size=tam;
    o.textContent=nombre+' · '+tam+' bytes';
    lista.appendChild(o);

    let d=document.createElement('div');
    d.className='archivoSD';
    d.dataset.name=nombre;
    d.dataset.size=tam;
    d.innerHTML='<span class="archivoNombre"></span><span class="archivoTam"></span>';
    d.querySelector('.archivoNombre').textContent=nombre;
    d.querySelector('.archivoTam').textContent=tam+' bytes';
    d.onclick=()=>seleccionarSD32Nombre(nombre,tam,d);
    cont.appendChild(d);

    c++;
  });

  contador.innerText=c ? c+' archivo(s)' : 'SD sin G-code';

  if(!c){
    document.getElementById('sd32seleccionado').value='';
    document.getElementById('sd32detalle').innerText='Ninguno seleccionado';
    document.getElementById('sd32borrar').disabled=true;
    document.getElementById('sd32imprimir').disabled=true;
  }
}

function seleccionarSD32Nombre(nombre,tam,elemento){
  document.querySelectorAll('#sd32archivos .archivoSD').forEach(x=>x.classList.remove('sel'));
  if(elemento) elemento.classList.add('sel');

  document.getElementById('sd32seleccionado').value=nombre;
  document.getElementById('sd32detalle').innerText=nombre+' — '+tam+' bytes';

  document.getElementById('sd32borrar').disabled=false;
  document.getElementById('sd32imprimir').disabled=false;
}

function seleccionarSD32(){
  let o=document.getElementById('sd32lista').options[document.getElementById('sd32lista').selectedIndex];
  if(!o) return;
  seleccionarSD32Nombre(o.value,o.dataset.size||'0',null);
}


async function imprimirSD32(){
  const n=document.getElementById('sd32seleccionado').value.trim();
  if(!n) return alert('Selecciona un archivo');

  if(!confirm('Imprimir '+n+' desde la microSD del ESP32?')) return;

  const r=await fetch('/sd32/print?name='+encodeURIComponent(n),{method:'POST'});
  const tx=await r.text();
  document.getElementById('sd32log').textContent=tx;

  if(!r.ok){
    alert(tx);
    return;
  }

  document.getElementById('sd32imprimir').disabled=true;
  document.getElementById('sd32borrar').disabled=true;
  document.getElementById('sd32pausa').disabled=false;
  document.getElementById('sd32reanudar').disabled=true;
  document.getElementById('sd32cancelar').disabled=false;
  reiniciarVistaProgreso();
  activarModoImpresion(true);
  estadoPrintSD32();
}

async function pausarSD32(){
  const r=await fetch('/sd32/pause',{method:'POST'});
  document.getElementById('sd32log').textContent=await r.text();
}

async function reanudarSD32(){
  const r=await fetch('/sd32/resume',{method:'POST'});
  document.getElementById('sd32log').textContent=await r.text();
}

async function cancelarSD32(){
  if(!confirm('Cancelar impresión y apagar calentadores?')) return;
  const r=await fetch('/sd32/cancel',{method:'POST'});
  document.getElementById('sd32log').textContent=await r.text();
}

let salidaPrintTimer=null;

function formatearTiempo(segundos){
  segundos=Math.max(0,Math.floor(Number(segundos)||0));
  const h=Math.floor(segundos/3600);
  const m=Math.floor((segundos%3600)/60);
  const s=segundos%60;
  return (h?String(h).padStart(2,'0')+':':'')+
         String(m).padStart(2,'0')+':'+String(s).padStart(2,'0');
}

function reiniciarVistaProgreso(){
  ['printGlobal','printMain','printLive'].forEach(prefijo=>{
    const bar=document.getElementById(prefijo+'Bar');
    const pct=document.getElementById(prefijo+'Pct');
    if(bar) bar.style.width='0%';
    if(pct) pct.textContent='0.0 %';
  });
}

async function estadoPrintSD32(){
  try{
    const r=await fetch('/sd32/printstatus?_='+Date.now(),{cache:'no-store'});
    const d=await r.json();
    const pct=Math.max(0,Math.min(100,Number(d.percent)||0));
    let estado='EN REPOSO',clase='';
    if(d.active){
      if(d.cancelling){estado='CANCELANDO';clase='error'}
      else if(d.paused){estado='PAUSADA';clase='pausa'}
      else if(d.waiting){estado='ESPERANDO OK'}
      else estado='IMPRIMIENDO';
    }else if(d.error){estado='ERROR';clase='error'}
    else if(d.total && pct>=99.9){estado='TERMINADA';clase='okfin'}

    function pintar(prefijo){
      const bar=document.getElementById(prefijo+'Bar');
      const pista=document.getElementById(prefijo+'Pista');
      const por=document.getElementById(prefijo+'Pct');
      const nom=document.getElementById(prefijo+'Nombre');
      const est=document.getElementById(prefijo+'Estado');
      const byt=document.getElementById(prefijo+'Bytes');
      const lin=document.getElementById(prefijo+'Linea');
      if(bar) bar.style.width=pct.toFixed(1)+'%';
      if(pista) pista.className='printPista'+(clase?' '+clase:'');
      if(por) por.textContent=pct.toFixed(1)+' %';
      if(nom) nom.textContent=d.name||'Sin impresión';
      if(est) est.textContent=estado;
      if(d.progressMode==='time'){
        if(byt) byt.textContent='Tiempo '+formatearTiempo(d.elapsed)+' / '+formatearTiempo(d.estimated);
        if(lin) lin.textContent='Restante aprox. '+formatearTiempo(d.remaining)+' · Línea '+(d.line||0);
      }else{
        if(byt) byt.textContent=(d.bytes||0)+' / '+(d.total||0)+' bytes';
        if(lin) lin.textContent='Línea '+(d.line||0)+' · '+(d.commands||0)+' comandos';
      }
    }
    pintar('printGlobal');
    pintar('printMain');
    pintar('printLive');

    const global=document.getElementById('printGlobal');
    global.hidden=!!d.active || !(d.error || (d.total && pct>=99.9));
    document.getElementById('printMainComando').textContent=d.current||'Sin comando activo';

    // Mantener también la barra compacta del gestor de archivos.
    document.getElementById('sd32printbar').style.width=pct.toFixed(1)+'%';
    document.getElementById('sd32printestado').textContent=
      estado+' · '+pct.toFixed(1)+' % · '+
      (d.progressMode==='time'
        ? 'tiempo '+formatearTiempo(d.elapsed)+'/'+formatearTiempo(d.estimated)+
          ' · restante aprox. '+formatearTiempo(d.remaining)
        : (d.bytes||0)+'/'+(d.total||0)+' bytes')+
      ' · línea '+(d.line||0)+(d.waiting?' · esperando OK':'');
    document.getElementById('sd32linea').textContent=d.current||'';

    const activa=!!d.active;
    if(activa){
      if(salidaPrintTimer){clearTimeout(salidaPrintTimer);salidaPrintTimer=null;}
      activarModoImpresion(true);
    }else if(document.body.classList.contains('imprimiendo') && !salidaPrintTimer){
      // Dejar visible el resultado final antes de volver a la pantalla general.
      salidaPrintTimer=setTimeout(()=>{
        activarModoImpresion(false);
        salidaPrintTimer=null;
      },1200);
    }
    document.getElementById('printLiveCancelar').disabled=!activa||d.cancelling;
    document.getElementById('sd32pausa').disabled=!activa||d.paused||d.cancelling;
    document.getElementById('sd32reanudar').disabled=!activa||!d.paused||d.cancelling;
    document.getElementById('sd32cancelar').disabled=!activa||d.cancelling;
    document.getElementById('printMainPausa').disabled=!activa||d.paused||d.cancelling;
    document.getElementById('printMainReanudar').disabled=!activa||!d.paused||d.cancelling;
    document.getElementById('printMainCancelar').disabled=!activa||d.cancelling;

    if(activa){
      document.getElementById('sd32imprimir').disabled=true;
      document.getElementById('sd32borrar').disabled=true;
    }else{
      const seleccionado=document.getElementById('sd32seleccionado').value.trim();
      document.getElementById('sd32imprimir').disabled=!seleccionado;
      document.getElementById('sd32borrar').disabled=!seleccionado;
    }
  }catch(e){console.log('ERROR /sd32/printstatus:',e)}
}

function activarModoImpresion(activo){
  activo=!!activo;
  document.body.classList.toggle('imprimiendo',activo);
  document.getElementById('printLive').classList.toggle('activo',activo);
  document.getElementById('estadoGeneral').hidden=activo;
  document.getElementById('printGlobal').hidden=activo;
  document.getElementById('mainUI').hidden=activo;
  if(activo) window.scrollTo({top:0,behavior:'smooth'});
}

setInterval(estadoPrintSD32,1000);

</script>
</body>
</html>
)rawliteral";


// =====================================================
// MICROSD PROPIA DEL ESP32
// =====================================================
String limpiarNombreSD32(String n){
  n.replace("\\","_"); n.replace("/","_"); n.replace("..","_"); n.trim();
  if(!n.length()) n="ARCHIVO.GCO";
  return n;
}
void iniciarSD32(){
  SPI.begin(SD32_SCK,SD32_MISO,SD32_MOSI,SD32_CS);
  sd32OK=SD.begin(SD32_CS);
  Serial.println(sd32OK ? "microSD ESP32: OK" : "microSD ESP32: ERROR");
}
void estadoSD32Web(){
  server.sendHeader("Cache-Control","no-store");
  String j="{\"ok\":"+String(sd32OK?"true":"false");
  if(sd32OK){
    j+=",\"total\":"+String((uint32_t)(SD.cardSize()/(1024ULL*1024ULL)));
    j+=",\"used\":"+String((uint32_t)(SD.usedBytes()/(1024ULL*1024ULL)));
  }
  j+="}";
  server.send(200,"application/json",j);
}
void listarSD32Web(){
  server.sendHeader("Cache-Control","no-store");
  if(!sd32OK){server.send(503,"text/plain","SD ESP32 NO DISPONIBLE");return;}
  File root=SD.open("/");
  if(!root){server.send(500,"text/plain","ERROR ABRIENDO SD");return;}
  String s="";
  for(File x=root.openNextFile();x;x=root.openNextFile()){
    if(!x.isDirectory()){
      String n=x.name(),u=n; u.toUpperCase();
      if(u.endsWith(".GCO")||u.endsWith(".GCODE")||u.endsWith(".GC"))
        s+=n+"\t"+String((uint32_t)x.size())+"\n";
    }
    x.close();
  }
  root.close(); server.send(200,"text/plain",s);
}
void borrarSD32Web(){
  server.sendHeader("Cache-Control","no-store");

  if(print32Activa || postPrint32Pendiente){
    server.send(423,"text/plain","BLOQUEADO: no se borra durante impresion/recuperacion");
    return;
  }

  if(uploadSD32Activo){
    server.send(409,"text/plain","BLOQUEADO: hay una carga en curso");
    return;
  }

  if(!sd32OK){
    server.send(503,"text/plain","SD ESP32 NO DISPONIBLE");
    return;
  }

  if(!server.hasArg("name")){
    server.send(400,"text/plain","Falta parametro name");
    return;
  }

  String n=limpiarNombreSD32(server.arg("name"));
  if(!n.length()){
    server.send(400,"text/plain","Nombre vacio");
    return;
  }

  String ruta="/"+n;

  if(!SD.exists(ruta)){
    server.send(404,"text/plain","NO EXISTE: "+n);
    return;
  }

  bool ok=SD.remove(ruta);

  if(ok){
    blackboxEvento("SD DELETE | "+n);
    server.send(200,"text/plain","BORRADO: "+n);
  }else{
    server.send(500,"text/plain","ERROR BORRANDO: "+n);
  }
}


void uploadSD32Handler(){
  HTTPUpload &up=server.upload();

  if(up.status==UPLOAD_FILE_START){
    uploadSD32Activo=true;
    uploadSD32Error=false;
    uploadSD32ErrorTexto="";
    uploadSD32Bytes=0;
    uploadSD32Nombre=limpiarNombreSD32(up.filename);

    if(print32Activa || postPrint32Pendiente){
      uploadSD32Error=true;
      uploadSD32ErrorTexto="Impresora ocupada: no se carga durante impresion/recuperacion";
      return;
    }

    if(!sd32OK){
      uploadSD32Error=true;
      uploadSD32ErrorTexto="microSD ESP32 no disponible";
      return;
    }

    if(!uploadSD32Nombre.length()){
      uploadSD32Error=true;
      uploadSD32ErrorTexto="Nombre de archivo vacio";
      return;
    }

    String ruta="/"+uploadSD32Nombre;

    // Cerrar cualquier handle residual de una carga anterior.
    if(uploadSD32) uploadSD32.close();

    // Sustitución limpia.
    if(SD.exists(ruta) && !SD.remove(ruta)){
      uploadSD32Error=true;
      uploadSD32ErrorTexto="No se pudo reemplazar archivo existente";
      return;
    }

    uploadSD32=SD.open(ruta,FILE_WRITE);
    if(!uploadSD32){
      uploadSD32Error=true;
      uploadSD32ErrorTexto="No se pudo abrir archivo para escritura";
      return;
    }

    blackboxEvento("SD UPLOAD START | "+uploadSD32Nombre);
  }
  else if(up.status==UPLOAD_FILE_WRITE){
    if(uploadSD32Error) return;

    if(!uploadSD32){
      uploadSD32Error=true;
      uploadSD32ErrorTexto="Handle de archivo no disponible";
      return;
    }

    size_t w=uploadSD32.write(up.buf,up.currentSize);
    uploadSD32Bytes+=(uint32_t)w;

    if(w!=up.currentSize){
      uploadSD32Error=true;
      uploadSD32ErrorTexto="Escritura incompleta en microSD";
    }

    // Ceder CPU a Wi-Fi sin meter delays largos.
    yield();
  }
  else if(up.status==UPLOAD_FILE_END){
    if(uploadSD32){
      uploadSD32.flush();
      uploadSD32.close();
    }
    uploadSD32Activo=false;
  }
  else if(up.status==UPLOAD_FILE_ABORTED){
    if(uploadSD32) uploadSD32.close();
    uploadSD32Activo=false;
    uploadSD32Error=true;
    uploadSD32ErrorTexto="Carga abortada por navegador";
  }
}


void uploadSD32Fin(){
  server.sendHeader("Cache-Control","no-store");

  uploadSD32Activo=false;

  if(uploadSD32) uploadSD32.close();

  if(uploadSD32Error){
    // Borrar archivo parcial para no dejar basura seleccionable.
    if(sd32OK && uploadSD32Nombre.length()){
      String p="/"+uploadSD32Nombre;
      if(SD.exists(p)) SD.remove(p);
    }

    server.send(500,"text/plain","ERROR: "+uploadSD32ErrorTexto);
    return;
  }

  if(!sd32OK){
    server.send(503,"text/plain","ERROR: microSD ESP32 no disponible");
    return;
  }

  String ruta="/"+uploadSD32Nombre;

  if(!uploadSD32Nombre.length() || !SD.exists(ruta)){
    server.send(500,"text/plain","ERROR: archivo no creado");
    return;
  }

  File x=SD.open(ruta,FILE_READ);
  uint32_t real=x ? (uint32_t)x.size() : 0;
  if(x) x.close();

  if(!real || real!=uploadSD32Bytes){
    if(SD.exists(ruta)) SD.remove(ruta);
    server.send(500,"text/plain",
                "ERROR VERIFICACION: escrito="+String(real)+
                " recibido="+String(uploadSD32Bytes));
    return;
  }

  blackboxEvento("SD UPLOAD OK | "+uploadSD32Nombre+" | "+String(real)+" bytes");

  server.send(200,"text/plain",
              "OK SD ESP32: "+uploadSD32Nombre+
              " | "+String(real)+" bytes");
}



bool encolarManualPrint32(const String &cmd, String &motivo){
  if(!print32Activa){
    motivo="PRINT32 no activa";
    return false;
  }

  if(print32CancelarSolicitado){
    motivo="Cancelacion en curso";
    return false;
  }

  if(print32ManualPendiente || print32EsperandoManualOK){
    motivo="Ya hay un comando manual pendiente";
    return false;
  }

  print32ManualCmd=cmd;
  print32ManualPendiente=true;
  motivo="ENCOLADO: "+cmd;
  return true;
}

void enviarManualPrint32SiToca(){
  if(!print32Activa) return;
  if(print32EsperandoOK) return;
  if(print32EsperandoManualOK) return;
  if(!print32ManualPendiente) return;

  print32ManualPendiente=false;
  print32EsperandoManualOK=true;
  print32ManualRespuesta="";

  blackboxEvento("MANUAL TX | " + print32ManualCmd);
  Serial.print("PRINT32 MANUAL TX: ");
  Serial.println(print32ManualCmd);

  Marlin.print(print32ManualCmd);
  Marlin.print('\n');
  print32Deadline=millis()+20000UL;
}

void ejecutarCancelacionPrint32(){
  blackboxEvento("CANCEL EXECUTE | linea=" + String(print32NumeroLinea) +
                 " cmd=" + print32LineaActual);
  blackboxFlushPendiente = true;

  // Se llama solo cuando ya no queda un ACK de G-code pendiente.
  print32TiempoFinalSeg=(uint32_t)((millis()-print32InicioMs)/1000UL);
  if(print32File) print32File.close();

  print32Activa=false;
  print32Pausada=false;
  print32EsperandoOK=false;
  print32ManualPendiente=false;
  print32EsperandoManualOK=false;
  uartOcupado=false;
  impresionSDActiva=false;

  // Ahora el UART vuelve a estar disponible para comandos de parada.
  if(print32AutoTemp){
    enviarAMarlin("M155 S0",1200);
    print32AutoTemp=false;
  }

  // M410 vacía movimientos pendientes del planner.
  enviarAMarlin("M410",1200);
  enviarAMarlin("M104 S0",1200);
  enviarAMarlin("M140 S0",1200);
  enviarAMarlin("M107",1200);

  print32UltimoError="Cancelada por usuario";
  ultimoEstadoSD="PRINT32 CANCELADA";
  print32CancelarSolicitado=false;
}

// =====================================================
// MOTOR DE IMPRESION: microSD ESP32 -> UART -> MARLIN
// =====================================================

uint32_t detectarTiempoEstimadoPrint32(File &f){
  if(!f) return 0;

  f.seek(0);
  uint32_t limite=(uint32_t)f.size();
  if(limite>131072UL) limite=131072UL;
  uint32_t duracion=0;
  uint16_t lineas=0;

  while(f.available() && (uint32_t)f.position()<limite && lineas<600){
    String linea=f.readStringUntil('\n');
    linea.trim();
    lineas++;

    // Cura expresa la duración estimada en segundos cerca del encabezado.
    if(linea.startsWith(";TIME:")){
      String valor=linea.substring(6);
      valor.trim();
      long segundos=valor.toInt();
      if(segundos>0){duracion=(uint32_t)segundos;break;}
    }

    if((lineas & 31U)==0U){
      alimentarRigWatchdog();
      rigLoopHeartbeatMs=millis();
      yield();
    }
  }

  // El streamer debe empezar siempre desde el primer byte del archivo.
  f.seek(0);
  return duracion;
}

String prepararLineaPrint32(String linea) {
  linea.replace("\r", "");

  // Cura / Marlin: todo lo situado tras ';' es comentario.
  int p = linea.indexOf(';');
  if (p >= 0) linea = linea.substring(0, p);

  linea.trim();
  return linea;
}

uint32_t timeoutLineaPrint32(const String &cmd) {
  if (cmd.startsWith("M109") || cmd.startsWith("M190")) return 900000UL; // 15 min
  if (cmd.startsWith("G29")) return 300000UL;                          // 5 min
  if (cmd.startsWith("G28")) return 180000UL;                          // 3 min
  if (cmd.startsWith("M400")) return 180000UL;                         // 3 min
  return 20000UL;                                                       // 20 s
}

void cerrarPrint32(bool apagarAutoTemp = true) {
  if (print32File) print32File.close();

  print32Activa = false;
  print32Pausada = false;
  print32EsperandoOK = false;
  print32CancelarSolicitado = false;
  print32ManualPendiente = false;
  print32EsperandoManualOK = false;
  print32ManualCmd = "";

  // Primero liberar el propietario del UART.
  uartOcupado = false;

  // V20.1: al finalizar correctamente NO se envía M155 S0 aquí.
  // Este código puede ejecutarse desde atenderUARTPrint32() mientras estamos
  // procesando el último ACK. Un enviarAMarlin() bloqueante en este punto
  // podía dejar al ESP32 atrapado al terminar.
  if (apagarAutoTemp && print32AutoTemp) {
    String r = enviarAMarlin("M155 S0", 1500);
    (void)r;
    print32AutoTemp = false;
  }
}

void finalizarPrint32OK() {
  blackboxEvento("EOF | linea=" + String(print32NumeroLinea) +
                 " comandos=" + String(print32ComandosEnviados) +
                 " bytes=" + String(print32BytesLeidos));
  Serial.println("PRINT32: archivo terminado");
  print32TiempoFinalSeg=(uint32_t)((millis()-print32InicioMs)/1000UL);

  // V20.1: cierre atómico y NO bloqueante.
  // Conservamos intacto el streamer V17.2; solo cambiamos su salida.
  print32UltimoError = "";

  // false = no mandar M155 S0 desde el contexto del último ACK.
  cerrarPrint32(false);

  impresionSDActiva = false;
  ultimoEstadoSD = "IMPRESION ESP32 TERMINADA - RECUPERANDO";

  // Diferir limpieza y telemetría al loop principal.
  postPrint32Pendiente = true;
  postPrint32Desde = millis();

  // Reutilizamos la señal global de transición para impedir que el polling
  // normal empiece antes de completar la recuperación.
  pendienteSalirModoImpresion = true;
  momentoFinImpresion = millis();
  blackboxFlushPendiente = true;
}

void abortarPrint32(const String &motivo, bool apagarCalentadores = false) {
  blackboxEvento("ABORT | " + motivo +
                 " | linea=" + String(print32NumeroLinea) +
                 " | cmd=" + print32LineaActual);
  blackboxFlushPendiente = true;

  Serial.print("PRINT32 ERROR: ");
  Serial.println(motivo);

  print32UltimoError = motivo;
  print32TiempoFinalSeg=(uint32_t)((millis()-print32InicioMs)/1000UL);

  if (print32File) print32File.close();
  print32Activa = false;
  print32Pausada = false;
  print32EsperandoOK = false;
  uartOcupado = false;
  impresionSDActiva = false;

  // Detener autorreporte.
  if (print32AutoTemp) {
    enviarAMarlin("M155 S0", 1200);
    print32AutoTemp = false;
  }

  if (apagarCalentadores) {
    // Parada controlada: vaciar movimiento pendiente y quitar calor.
    enviarAMarlin("M410", 1200);
    enviarAMarlin("M104 S0", 1200);
    enviarAMarlin("M140 S0", 1200);
    enviarAMarlin("M107", 1200);
  }

  ultimoEstadoSD = "ERROR PRINT32: " + motivo;
}

void enviarSiguienteLineaPrint32() {
  if (!print32Activa || print32Pausada || print32EsperandoOK ||
      print32EsperandoManualOK || print32CancelarSolicitado) return;

  // Los comandos manuales tienen prioridad entre dos líneas G-code.
  if(print32ManualPendiente){
    enviarManualPrint32SiToca();
    return;
  }

  while (print32File && print32File.available()) {
    String raw = print32File.readStringUntil('\n');
    print32BytesLeidos = (uint32_t)print32File.position();
    print32NumeroLinea++;

    String cmd = prepararLineaPrint32(raw);
    if (!cmd.length()) {
      yield();
      continue;
    }

    print32LineaActual = cmd;

    bool bbClave = cmd.startsWith("M104") || cmd.startsWith("M109") ||
                   cmd.startsWith("M140") || cmd.startsWith("M190") ||
                   cmd.startsWith("G28")  || cmd.startsWith("G29")  ||
                   cmd.startsWith("M400");
    if(bbClave || (print32ComandosEnviados % 100UL)==0){
      blackboxEvento("TX L" + String(print32NumeroLinea) +
                     " C" + String(print32ComandosEnviados + 1) +
                     " | " + cmd);
    }

    Serial.print("PRINT32 TX [");
    Serial.print(print32NumeroLinea);
    Serial.print("]: ");
    Serial.println(cmd);

    Marlin.print(cmd);
    Marlin.print('\n');

    print32ComandosEnviados++;
    print32EsperandoOK = true;
    print32Deadline = millis() + timeoutLineaPrint32(cmd);
    return;
  }

  if (!print32EsperandoOK && !print32EsperandoManualOK) {
    finalizarPrint32OK();
  }
}

void procesarLineaUARTPrint32(String linea) {
  linea.trim();
  if (!linea.length()) return;

  impresoraConectada = true;
  ultimoContactoMarlin = millis();

  if (linea.indexOf("T:") >= 0 && linea.indexOf("B:") >= 0) {
    parsearM105(linea);
  }

  Serial.print("PRINT32 RX: ");
  Serial.println(linea);

  String low = linea;
  low.toLowerCase();

  if(low.indexOf("busy:") >= 0)
    blackboxEvento("RX BUSY | " + linea);

  if (low.indexOf("resend:") >= 0) {
    blackboxEvento("RX RESEND | " + linea);
    abortarPrint32("Marlin solicito RESEND. Stream sin numeracion detenido.", true);
    return;
  }

  if (low.indexOf("printer halted") >= 0 ||
      low.indexOf("thermal runaway") >= 0 ||
      low.indexOf("heating failed") >= 0 ||
      low.indexOf("kill()") >= 0) {
    blackboxEvento("RX CRITICAL | " + linea);
    abortarPrint32("Marlin reporto un error critico: " + linea, true);
    return;
  }

  bool esOK = (linea == "ok" || linea.startsWith("ok "));

  if(print32EsperandoManualOK){
    print32ManualRespuesta += linea + "\n";

    if(esOK){
      print32EsperandoManualOK=false;
      print32ManualCmd="";

      if(print32CancelarSolicitado){
        ejecutarCancelacionPrint32();
        return;
      }

      enviarSiguienteLineaPrint32();
    }
    return;
  }

  if (esOK && print32EsperandoOK) {
    print32EsperandoOK = false;

    if(print32CancelarSolicitado){
      ejecutarCancelacionPrint32();
      return;
    }

    if(print32ManualPendiente){
      enviarManualPrint32SiToca();
      return;
    }

    if (print32File && !print32File.available()) {
      finalizarPrint32OK();
      return;
    }

    enviarSiguienteLineaPrint32();
  }
}

void atenderUARTPrint32() {
  while (Marlin.available()) {
    char c = (char)Marlin.read();

    if (c == '\r') continue;

    if (c == '\n') {
      procesarLineaUARTPrint32(print32RxLinea);
      print32RxLinea = "";

      if (!print32Activa) return;
    }
    else {
      if (print32RxLinea.length() < 500) {
        print32RxLinea += c;
      } else {
        print32RxLinea = "";
      }
    }
  }

  if(print32Activa && print32CancelarSolicitado &&
     !print32EsperandoOK && !print32EsperandoManualOK){
    ejecutarCancelacionPrint32();
    return;
  }

  if (print32Activa && (print32EsperandoOK || print32EsperandoManualOK)) {
    if ((long)(millis() - print32Deadline) >= 0) {
      if(print32CancelarSolicitado){
        // Marlin puede estar bloqueado dentro de M109/M190.
        // Sin EMERGENCY_PARSER no podemos interrumpir ese comando por UART.
        print32UltimoError="Cancelacion esperando que Marlin termine comando bloqueante";
        ultimoEstadoSD="CANCELACION PENDIENTE";
        // Renovar timeout para no abortar repetidamente.
        print32Deadline=millis()+20000UL;
      }else{
        blackboxEvento("TIMEOUT | linea=" + String(print32NumeroLinea) +
                       " cmd=" + print32LineaActual +
                       " bytes=" + String(print32BytesLeidos) +
                       " comandos=" + String(print32ComandosEnviados));
        abortarPrint32("Timeout esperando OK en linea " + String(print32NumeroLinea), true);
      }
      return;
    }
  }

  if (print32Activa && !print32Pausada &&
      !print32EsperandoOK && !print32EsperandoManualOK) {
    if(print32ManualPendiente) enviarManualPrint32SiToca();
    else enviarSiguienteLineaPrint32();
  }
}

void iniciarPrint32Web() {
  if (!sd32OK) {
    server.send(503, "text/plain", "microSD ESP32 no disponible");
    return;
  }

  if (print32Activa || uartOcupado || subiendoArchivo) {
    server.send(409, "text/plain", "Servidor ocupado");
    return;
  }

  if (!server.hasArg("name")) {
    server.send(400, "text/plain", "Falta name");
    return;
  }

  String nombre = limpiarNombreSD32(server.arg("name"));
  String ruta = "/" + nombre;

  if (!SD.exists(ruta)) {
    server.send(404, "text/plain", "No existe: " + nombre);
    return;
  }

  File f = SD.open(ruta, FILE_READ);
  if (!f) {
    server.send(500, "text/plain", "No se pudo abrir: " + nombre);
    return;
  }

  uint32_t tam = (uint32_t)f.size();
  if (!tam) {
    f.close();
    server.send(400, "text/plain", "Archivo vacio");
    return;
  }

  uint32_t duracionEstimada=detectarTiempoEstimadoPrint32(f);

  // Activar telemetría antes de reservar el UART para el stream.
  String rt = enviarAMarlin("M155 S2", 1800);
  print32AutoTemp = (rt.indexOf("SIN RESPUESTA") < 0 &&
                     rt.indexOf("Error:") < 0);

  blackboxNuevaSesion(nombre);
  blackboxEvento("M155 S2 -> " + rt);
  if(duracionEstimada)
    blackboxEvento("TIME ESTIMATE | " + String(duracionEstimada) + " s | source=GCODE ;TIME");
  else
    blackboxEvento("TIME ESTIMATE | no disponible | fallback=bytes");

  print32File = f;
  print32Nombre = nombre;
  print32TotalBytes = tam;
  print32BytesLeidos = 0;
  print32NumeroLinea = 0;
  print32ComandosEnviados = 0;
  print32DuracionEstimadaSeg = duracionEstimada;
  print32TiempoFinalSeg = 0;
  print32LineaActual = "";
  print32RxLinea = "";
  print32UltimoError = "";
  print32Pausada = false;
  print32EsperandoOK = false;
  print32Activa = true;
  print32InicioMs = millis();

  // Bloquea el resto de emisores UART durante toda la impresión.
  uartOcupado = true;

  impresionSDActiva = true;
  ultimoEstadoSD = "IMPRIMIENDO DESDE SD ESP32";

  blackboxEvento("STREAM ACTIVE | bytes=" + String(tam));
  enviarSiguienteLineaPrint32();

  String respuestaInicio="PRINT32 INICIADA: "+nombre+
                         " | "+String(tam)+" bytes";
  if(duracionEstimada)
    respuestaInicio+=" | tiempo estimado "+String(duracionEstimada)+" s";
  else
    respuestaInicio+=" | sin tiempo estimado; progreso por bytes";
  server.send(200, "text/plain", respuestaInicio);
}

void pausaPrint32Web() {
  if (!print32Activa) {
    server.send(409, "text/plain", "No hay impresion ESP32 activa");
    return;
  }

  print32Pausada = true;
  blackboxEvento("PAUSE REQUEST");
  ultimoEstadoSD = "PRINT32 PAUSADA";
  server.send(200, "text/plain",
              "PAUSA solicitada. Se detendra al vaciar el planner de Marlin.");
}

void reanudarPrint32Web() {
  if (!print32Activa) {
    server.send(409, "text/plain", "No hay impresion ESP32 activa");
    return;
  }

  print32Pausada = false;
  blackboxEvento("RESUME");
  ultimoEstadoSD = "IMPRIMIENDO DESDE SD ESP32";
  enviarSiguienteLineaPrint32();
  server.send(200, "text/plain", "PRINT32 REANUDADA");
}

void cancelarPrint32Web() {
  if (!print32Activa) {
    server.send(409, "text/plain", "No hay impresion ESP32 activa");
    return;
  }

  print32CancelarSolicitado=true;
  print32Pausada=true;
  blackboxEvento("CANCEL REQUEST");
  ultimoEstadoSD="CANCELACION SOLICITADA";

  // Si estamos entre comandos se ejecuta inmediatamente.
  if(!print32EsperandoOK && !print32EsperandoManualOK){
    ejecutarCancelacionPrint32();
    server.send(200,"text/plain","PRINT32 CANCELADA");
    return;
  }

  // Si Marlin está ejecutando una línea, dejamos de enviar nuevas líneas
  // y cancelamos en cuanto llegue su ACK.
  server.send(202,"text/plain",
              "CANCELACION SOLICITADA: no se enviaran mas lineas; "
              "se detendra al recibir el OK pendiente");
}

void estadoPrint32Web() {
  server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
  server.sendHeader("Pragma", "no-cache");
  server.sendHeader("Expires", "0");

  float pctArchivo = 0.0f;
  if (print32TotalBytes)
    pctArchivo = 100.0f * ((float)print32BytesLeidos / (float)print32TotalBytes);

  uint32_t transcurrido=print32Activa
    ? (uint32_t)((millis()-print32InicioMs)/1000UL)
    : print32TiempoFinalSeg;
  uint32_t restante=0;
  float pct=pctArchivo;
  bool modoTiempo=print32DuracionEstimadaSeg>0;

  if(modoTiempo){
    pct=100.0f*((float)transcurrido/(float)print32DuracionEstimadaSeg);
    if(print32Activa && pct>99.0f) pct=99.0f;
    if(!print32Activa && print32TotalBytes &&
       print32BytesLeidos>=print32TotalBytes && !print32UltimoError.length())
      pct=100.0f;
    if(pct<0.0f) pct=0.0f;
    if(pct>100.0f) pct=100.0f;
    if(transcurrido<print32DuracionEstimadaSeg)
      restante=print32DuracionEstimadaSeg-transcurrido;
  }

  String j = "{";
  j += "\"active\":" + String(print32Activa ? "true" : "false") + ",";
  j += "\"paused\":" + String(print32Pausada ? "true" : "false") + ",";
  j += "\"cancelling\":" + String(print32CancelarSolicitado ? "true" : "false") + ",";
  j += "\"waiting\":" + String(print32EsperandoOK ? "true" : "false") + ",";
  j += "\"name\":\"" + escaparJSON(print32Nombre) + "\",";
  j += "\"bytes\":" + String(print32BytesLeidos) + ",";
  j += "\"total\":" + String(print32TotalBytes) + ",";
  j += "\"percent\":" + String(pct, 1) + ",";
  j += "\"filePercent\":" + String(pctArchivo, 1) + ",";
  j += "\"progressMode\":\"" + String(modoTiempo ? "time" : "bytes") + "\",";
  j += "\"elapsed\":" + String(transcurrido) + ",";
  j += "\"estimated\":" + String(print32DuracionEstimadaSeg) + ",";
  j += "\"remaining\":" + String(restante) + ",";
  j += "\"line\":" + String(print32NumeroLinea) + ",";
  j += "\"commands\":" + String(print32ComandosEnviados) + ",";
  j += "\"current\":\"" + escaparJSON(print32LineaActual) + "\",";
  j += "\"error\":\"" + escaparJSON(print32UltimoError) + "\"";
  j += "}";

  server.send(200, "application/json", j);
}


// =====================================================
// WEB: PAGINA Y ESTADO
// =====================================================

void paginaPrincipal() {
  server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
  server.sendHeader("Pragma", "no-cache");
  server.sendHeader("Expires", "0");
  server.send_P(200, "text/html", pagina);
}


String escaparJSON(String s) {
  s.replace("\\", "\\\\");
  s.replace("\"", "\\\"");
  s.replace("\r", "\\r");
  s.replace("\n", "\\n");
  s.replace("\t", "\\t");
  return s;
}


void watchdogWeb(){
  String j="{";
  j+="\"active\":"+String(rigWatchdogOK ? "true":"false")+",";
  j+="\"timeoutMs\":"+String(RIG_WDT_TIMEOUT_MS)+",";
  j+="\"feeds\":"+String(rigWdtFeeds)+",";
  j+="\"lastFeedMs\":"+String(rigUltimoFeedMs)+",";
  j+="\"resetReason\":\""+String(rigResetReasonText(rigResetReason))+"\"";
  j+="}";
  server.sendHeader("Cache-Control","no-store");
  server.send(200,"application/json",j);
}

void estadoWeb() {
  String json = "{";
  json += "\"ip\":\"" + WiFi.localIP().toString() + "\",";
  json += "\"rssi\":" + String(WiFi.RSSI()) + ",";
  json += "\"printer\":" + String((impresoraConectada || impresionSDActiva || print32Activa || pendienteSalirModoImpresion) ? "true" : "false") + ",";
  json += "\"printing\":" + String((impresionSDActiva || print32Activa) ? "true" : "false") + ",";
  json += "\"recovering\":" + String((pendienteSalirModoImpresion || postPrint32Pendiente) ? "true" : "false") + ",";
  json += "\"postPrint32\":" + String(postPrint32Pendiente ? "true" : "false") + ",";
  json += "\"status\":\"" + escaparJSON(ultimoEstadoSD) + "\",";
  json += "\"hotend\":" + String(hotendActual, 2) + ",";
  json += "\"hotendTarget\":" + String(hotendObjetivo, 2) + ",";
  json += "\"bed\":" + String(camaActual, 2) + ",";
  json += "\"bedTarget\":" + String(camaObjetivo, 2) + ",";
  json += "\"x\":" + String(posX, 2) + ",";
  json += "\"y\":" + String(posY, 2) + ",";
  json += "\"z\":" + String(posZ, 2) + ",";
  json += "\"blackboxEvents\":" + String(bbCantidad) + ",";
  json += "\"blackboxPending\":" + String(blackboxFlushPendiente ? "true" : "false") + ",";
  json += "\"uploadSD32\":" + String(uploadSD32Activo ? "true" : "false") + ",";
  json += "\"watchdog\":" + String(rigWatchdogOK ? "true" : "false") + ",";
  json += "\"watchdogTimeoutMs\":" + String(RIG_WDT_TIMEOUT_MS) + ",";
  json += "\"watchdogFeeds\":" + String(rigWdtFeeds) + ",";
  json += "\"watchdogLastFeedMs\":" + String(rigUltimoFeedMs) + ",";
  json += "\"resetReason\":\"" + String(rigResetReasonText(rigResetReason)) + "\"";
  json += "}";

  server.send(200, "application/json", json);
}


bool esComandoLargo(const String &cmd) {
  return cmd.startsWith("G28") ||
         cmd.startsWith("G29") ||
         cmd.startsWith("M23") ||
         cmd.startsWith("M24") ||
         cmd.startsWith("M25") ||
         cmd.startsWith("M524");
}

bool reservarComandoLargo(const String &cmd) {
  if (comandoLargoActivo && millis() < comandoLargoHasta) return false;
  comandoLargoActivo = true;
  if (cmd.startsWith("G29")) comandoLargoHasta = millis() + 45000UL;
  else if (cmd.startsWith("G28")) comandoLargoHasta = millis() + 15000UL;
  else comandoLargoHasta = millis() + 5000UL;
  return true;
}

void recibirComando() {
  if (!server.hasArg("cmd")) {
    server.send(400, "text/plain", "Falta comando");
    return;
  }

  String cmd = server.arg("cmd");
  cmd.trim();

  if (esComandoLargo(cmd) && !reservarComandoLargo(cmd)) {
    server.send(429, "text/plain", "IGNORADO: ya hay un comando largo en curso");
    return;
  }

  if (!cmd.length()) {
    server.send(400, "text/plain", "Comando vacio");
    return;
  }

  String r = enviarAMarlin(cmd, 3000);

  if (r.length() && r.indexOf("SIN RESPUESTA") < 0) {
    impresoraConectada = true;
    ultimoContactoMarlin = millis();
  }

  if (cmd.startsWith("M25") || cmd.startsWith("M524")) {
    impresionSDActiva = false;
    ultimoEstadoSD = "PAUSADA/CANCELADA";
  }
  else if (cmd.startsWith("M24")) {
    impresionSDActiva = true;
    ultimoEstadoSD = autoTempActiva
      ? "IMPRIMIENDO - TELEMETRIA PASIVA V15"
      : "IMPRIMIENDO - MODO PASIVO V15";
  }
  else if (cmd.startsWith("M155 S0")) {
    autoTempActiva = false;
  }
  else if (cmd.startsWith("M155 S")) {
    autoTempActiva = true;
  }

  if (cmd == "M105") parsearM105(r);
  if (cmd == "M114") parsearM114(r);

  server.send(200, "text/plain", r);
}

// =====================================================
// V20.6 - HOME, MOVIMIENTO Y EEPROM ATOMICOS
// =====================================================
bool controlWebDisponible() {
  return !print32Activa && !impresionSDActiva && !postPrint32Pendiente &&
         !pendienteSalirModoImpresion && !subiendoArchivo &&
         !uploadSD32Activo && !uartOcupado;
}

void homeWebSeguro() {
  server.sendHeader("Cache-Control", "no-store");
  if (!controlWebDisponible()) {
    server.send(409, "text/plain", "CONTROL BLOQUEADO: impresora o UART ocupada"); return;
  }
  String eje = server.hasArg("axis") ? server.arg("axis") : "ALL";
  eje.trim(); eje.toUpperCase();
  String comando;
  if (eje == "ALL") comando = "G28";
  else if (eje == "LEVEL") comando = "G29";
  else if (eje == "X" || eje == "Y" || eje == "Z") comando = "G28 " + eje;
  else { server.send(400, "text/plain", "Eje HOME no valido"); return; }

  String r = enviarAMarlinHastaOK(comando,
    comando == "G29" ? 300000UL : 180000UL);
  if (r.indexOf("TIMEOUT:") >= 0 || r == "UART OCUPADO") {
    server.send(504, "text/plain", r); return;
  }
  String pos = enviarAMarlin("M114", 1800);
  if (pos.indexOf("X:") >= 0) parsearM114(pos);
  server.send(200, "text/plain", comando + " TERMINADO\n" + r + "\n" + pos);
}

void moverWebSeguro() {
  server.sendHeader("Cache-Control", "no-store");
  if (!controlWebDisponible()) {
    server.send(409, "text/plain", "CONTROL BLOQUEADO: impresora o UART ocupada"); return;
  }
  if (!server.hasArg("axis") || !server.hasArg("delta")) {
    server.send(400, "text/plain", "Faltan axis/delta"); return;
  }
  String eje = server.arg("axis"); eje.trim(); eje.toUpperCase();
  float delta = server.arg("delta").toFloat();
  if (!(eje == "X" || eje == "Y" || eje == "Z") ||
      delta == 0.0f || delta < -50.0f || delta > 50.0f) {
    server.send(400, "text/plain", "Movimiento no valido (maximo 50 mm)"); return;
  }

  uint16_t feed = (eje == "Z") ? 300 : 1800;
  String movimiento = "G0 " + eje + String(delta, 2) + " F" + String(feed);
  String r1 = enviarAMarlinHastaOK("G91", 3000UL);
  if (r1.indexOf("TIMEOUT:") >= 0 || r1 == "UART OCUPADO") {
    enviarAMarlinHastaOK("G90", 3000UL);
    server.send(504, "text/plain", "No se activo movimiento relativo\n" + r1); return;
  }
  String r2 = enviarAMarlinHastaOK(movimiento, 30000UL);
  String r3 = enviarAMarlinHastaOK("G90", 3000UL); // siempre volver a absoluto
  if (r2.indexOf("TIMEOUT:") >= 0 || r3.indexOf("TIMEOUT:") >= 0) {
    server.send(504, "text/plain", movimiento + "\n" + r2 + "\nG90\n" + r3); return;
  }
  String pos = enviarAMarlin("M114", 1800);
  if (pos.indexOf("X:") >= 0) parsearM114(pos);
  server.send(200, "text/plain", movimiento + " TERMINADO\n" + pos);
}

void guardarConfiguracionWeb() {
  server.sendHeader("Cache-Control", "no-store");
  if (!controlWebDisponible()) {
    server.send(409, "text/plain", "NO GUARDADO: impresora o UART ocupada"); return;
  }
  String r = enviarAMarlinHastaOK("M500", 6000UL);
  if (r.indexOf("TIMEOUT:") >= 0 || r == "UART OCUPADO") {
    server.send(504, "text/plain", "NO GUARDADO\n" + r); return;
  }
  server.send(200, "text/plain", "CONFIGURACION GUARDADA EN EEPROM\n" + r);
}

// =====================================================
// SD: LISTAR / IMPRIMIR / BORRAR
// =====================================================

void listarSD() {
  String r = enviarAMarlin("M20", 3500);
  listaSDCache = r;
  server.send(200, "text/plain", r);
}

void imprimirSD() {
  if (!server.hasArg("name")) {
    server.send(400, "text/plain", "Falta name");
    return;
  }

  String n = server.arg("name");
  n.trim();

  int ultimoEspacio = n.lastIndexOf(' ');
  if (ultimoEspacio > 0) {
    String cola = n.substring(ultimoEspacio + 1);
    bool soloDigitos = cola.length() > 0;
    for (size_t i = 0; i < cola.length(); i++) {
      if (!isDigit(cola[i])) { soloDigitos = false; break; }
    }
    if (soloDigitos) n = n.substring(0, ultimoEspacio);
  }

  n.trim();
  n.toUpperCase();

  if (n.indexOf("FIRMWARE") >= 0) {
    server.send(400, "text/plain", "Nombre bloqueado");
    return;
  }

  String r1 = enviarAMarlin("M23 " + n, 3500);

  if (r1.indexOf("open failed") >= 0 ||
      r1.indexOf("Open failed") >= 0 ||
      r1.indexOf("Error:") >= 0 ||
      r1.indexOf("SIN RESPUESTA") >= 0) {
    server.send(500, "text/plain", "M23 fallo:\n" + r1);
    return;
  }

  // Activar autorreporte de temperatura UNA sola vez.
  // A partir de aquí el ESP32 escucha, no pregunta.
  String rt = enviarAMarlin("M155 S2", 1800);
  autoTempActiva = (rt.indexOf("Error:") < 0 && rt.indexOf("SIN RESPUESTA") < 0);

  String r2 = enviarAMarlin("M24", 2500);

  if (r2.indexOf("Error:") < 0 && r2.indexOf("SIN RESPUESTA") < 0) {
    impresionSDActiva = true;
    ultimoEstadoSD = autoTempActiva
      ? "IMPRIMIENDO - TELEMETRIA PASIVA V15"
      : "IMPRIMIENDO - MODO PASIVO V15";
  }

  server.send(200, "text/plain", r1 + "\n" + rt + "\n" + r2);
}

void borrarSD() {
  if (!server.hasArg("name")) {
    server.send(400, "text/plain", "Falta name");
    return;
  }

  String n = server.arg("name");
  n.trim();
  n.toUpperCase();

  if (n.indexOf("FIRMWARE") >= 0) {
    server.send(400, "text/plain", "Nombre bloqueado");
    return;
  }

  String r = enviarAMarlin("M30 " + n, 3000);
  server.send(200, "text/plain", r);
}

// =====================================================
// SD: UPLOAD DIRECTO POR M28 / M29
// =====================================================

void procesarUpload() {
  HTTPUpload &up = server.upload();

  if (up.status == UPLOAD_FILE_START) {

    if (subiendoArchivo || uartOcupado) {
      uploadError = true;
      uploadMensaje = "UART ocupado";
      return;
    }

    uploadError = false;
    uploadMensaje = "";
    uploadLinea = "";
    uploadBytesRecibidos = 0;
    uploadLineasEnviadas = 0;
    uploadLineasOmitidas = 0;
    uploadNumeroLinea = 1;

    String n = nombreSD83(up.filename);

    if (!n.length()) {
      uploadError = true;
      uploadMensaje = "Nombre no permitido";
      return;
    }

    nombreSDActual = n;
    subiendoArchivo = true;
    uartOcupado = true;

    Serial.println();
    Serial.println("======================================");
    Serial.print("UPLOAD N+CHECKSUM -> SKR SD: ");
    Serial.println(nombreSDActual);
    Serial.println("======================================");

    // 1) Sincronizar contador de línea de Marlin.
    // Intentamos primero M110 N0 normal.
    vaciarRXMarlin();
    Marlin.print("M110 N0\n");

    String r110 = leerRespuestaMarlin(2000, 120);

    Serial.print("M110 inicial: ");
    Serial.println(r110);

    // Si Marlin ya estaba dentro del protocolo numerado puede contestar:
    //   Resend: 8
    // En ese caso enviamos una trama válida con ESE número:
    //   N8 M110 N0*checksum
    int posResend = r110.indexOf("Resend:");

    if (posResend >= 0) {
      posResend += 7;
      while (posResend < (int)r110.length() && r110[posResend] == ' ')
        posResend++;

      int finResend = posResend;
      while (finResend < (int)r110.length() && isDigit(r110[finResend]))
        finResend++;

      uint32_t esperado = 0;

      if (finResend > posResend)
        esperado = r110.substring(posResend, finResend).toInt();

      if (esperado == 0) {
        uploadError = true;
        uploadMensaje = "No pude interpretar Resend de Marlin: " + r110;
        return;
      }

      String resetNumerado = empaquetarLineaMarlin(esperado, "M110 N0");

      Serial.print("RESYNC -> ");
      Serial.println(resetNumerado);

      vaciarRXMarlin();
      Marlin.print(resetNumerado);
      Marlin.print('\n');

      String rr;
      uint32_t nuevoResend = 0;
      AckSD ackReset = esperarAckSD(rr, nuevoResend, 3000);

      Serial.print("RESYNC respuesta: ");
      Serial.println(rr);

      if (ackReset != SD_ACK_OK) {
        uploadError = true;
        uploadMensaje = "Fallo resincronizando Marlin: " + rr;
        return;
      }

      // Tras M110 N0 Marlin vuelve a esperar N1.
      uploadNumeroLinea = 1;
    }
    else if (r110.indexOf("Error:") >= 0 ||
             r110.indexOf("error:") >= 0 ||
             r110.indexOf("SIN RESPUESTA") >= 0) {
      uploadError = true;
      uploadMensaje = "M110 fallo: " + r110;
      return;
    }
    else {
      // M110 normal aceptado.
      uploadNumeroLinea = 1;
    }

    // 2) Abrir archivo en la SD activa de Marlin.
    vaciarRXMarlin();
    Marlin.print("M28 ");
    Marlin.print(nombreSDActual);
    Marlin.print('\n');

    String r28 = leerRespuestaMarlin(2500, 150);

    Serial.print("M28 respuesta: ");
    Serial.println(r28);

    if (r28.indexOf("Writing to file") < 0 &&
        r28.indexOf("Writing to File") < 0) {
      uploadError = true;
      uploadMensaje = "M28 no entro en escritura: " + r28;
    }
  }

  else if (up.status == UPLOAD_FILE_WRITE) {

    if (uploadError || !subiendoArchivo) return;

    uploadBytesRecibidos += up.currentSize;

    for (size_t i = 0; i < up.currentSize; i++) {
      char c = (char)up.buf[i];

      if (c == '\r') continue;

      if (c == '\n') {
        String preparada = prepararLineaParaSD(uploadLinea);

        if (preparada.length()) {
          if (!enviarLineaNumeradaSD(uploadNumeroLinea, preparada, 3500)) {
            uploadError = true;
            uploadMensaje = "Fallo protocolo en N" + String(uploadNumeroLinea);
            break;
          }
          uploadNumeroLinea++;
        } else {
          uploadLineasOmitidas++;
        }

        uploadLinea = "";
      }
      else {
        if (uploadLinea.length() < 700) {
          uploadLinea += c;
        }
        else {
          uploadError = true;
          uploadMensaje = "Linea G-code demasiado larga";
          break;
        }
      }
    }

    yield();
  }

  else if (up.status == UPLOAD_FILE_END) {

    if (!subiendoArchivo) return;

    if (!uploadError && uploadLinea.length()) {
      String preparada = prepararLineaParaSD(uploadLinea);

      if (preparada.length()) {
        if (!enviarLineaNumeradaSD(uploadNumeroLinea, preparada, 3500)) {
          uploadError = true;
          uploadMensaje = "Fallo protocolo en ultima N" + String(uploadNumeroLinea);
        } else {
          uploadNumeroLinea++;
        }
      }
    }

    uploadLinea = "";

    // IMPORTANTE: mientras M28 está activo Marlin sigue exigiendo
    // numeración y checksum, así que M29 también va numerado.
    if (!uploadError) {
      String cierre = empaquetarLineaMarlin(uploadNumeroLinea, "M29");

      vaciarRXMarlin();
      Serial.print("SD TX CIERRE: ");
      Serial.println(cierre);

      Marlin.print(cierre);
      Marlin.print('\n');

      String r29;
      uint32_t resendN = 0;
      AckSD ack29 = esperarAckSD(r29, resendN, 5000);

      Serial.print("M29 respuesta: ");
      Serial.println(r29);

      if (ack29 != SD_ACK_OK) {
        uploadError = true;
        uploadMensaje = "M29 fallo. Respuesta: " + r29;
      }
    }
    else {
      // Intento de cierre defensivo. Si el protocolo ya falló,
      // mandamos el M29 numerado con el número que Marlin esperaba.
      String cierre = empaquetarLineaMarlin(uploadNumeroLinea, "M29");
      Marlin.print(cierre);
      Marlin.print('\n');
      delay(300);
      drenarRespuestaMarlin(100);
    }

    subiendoArchivo = false;
    uartOcupado = false;

    if (!uploadError) {
      uploadMensaje =
        "OK SD: " + nombreSDActual +
        " | navegador " + String(uploadBytesRecibidos) + " bytes" +
        " | escritas " + String(uploadLineasEnviadas) + " lineas" +
        " | omitidas " + String(uploadLineasOmitidas) +
        " | ultima N" + String(uploadNumeroLinea);
    }

    Serial.println(uploadMensaje);
  }

  else if (up.status == UPLOAD_FILE_ABORTED) {

    if (subiendoArchivo) {
      String cierre = empaquetarLineaMarlin(uploadNumeroLinea, "M29");
      Marlin.print(cierre);
      Marlin.print('\n');
      delay(250);
      drenarRespuestaMarlin(100);
    }

    subiendoArchivo = false;
    uartOcupado = false;
    uploadError = true;
    uploadMensaje = "Subida abortada";
  }
}


void finalizarUpload() {
  if (uploadError) server.send(500, "text/plain", uploadMensaje);
  else server.send(200, "text/plain", uploadMensaje);
}


void actualizarEstadoSD() {
  if (uartOcupado || subiendoArchivo) return;

  String r = enviarAMarlin("M27", 1200);
  ultimoEstadoSD = r;

  if (r.indexOf("SD printing byte") >= 0) {
    impresionSDActiva = true;
  }
  else if (r.indexOf("Not SD printing") >= 0 ||
           r.indexOf("SD print finished") >= 0) {
    impresionSDActiva = false;
  }
}


// =====================================================
// ESCUCHA PASIVA DE MARLIN DURANTE IMPRESION
// =====================================================

void procesarLineaPasivaMarlin(String linea) {
  linea.trim();
  if (!linea.length()) return;

  // Cualquier línea espontánea demuestra que UART/Marlin siguen vivos.
  impresoraConectada = true;
  ultimoContactoMarlin = millis();

  // Temperatura espontánea de M155.
  if (linea.indexOf("T:") >= 0 && linea.indexOf("B:") >= 0) {
    parsearM105(linea);
    ultimaTelemetriaPasiva = millis();
  }

  // Detectar FIN de impresión SIN preguntar a Marlin.
  // Incluimos varias frases usadas por distintas versiones/configuraciones.
  String l = linea;
  l.toLowerCase();

  bool finDetectado =
      l.indexOf("done printing file") >= 0 ||
      l.indexOf("file printed") >= 0 ||
      l.indexOf("sd print finished") >= 0 ||
      l.indexOf("print finished") >= 0 ||
      l.indexOf("printing complete") >= 0 ||
      l.indexOf("done printing") >= 0;

  if (finDetectado) {
    impresionSDActiva = false;
    pendienteSalirModoImpresion = true;
    momentoFinImpresion = millis();
    ultimoEstadoSD = "IMPRESION TERMINADA - RECUPERANDO TELEMETRIA";
  }

  // Detectar pausas/cancelaciones espontáneas si Marlin las anuncia.
  if (l.indexOf("print paused") >= 0 ||
      l.indexOf("sd print paused") >= 0) {
    impresionSDActiva = false;
    ultimoEstadoSD = "PAUSADA";
  }

  Serial.print("MARLIN PASIVO -> ");
  Serial.println(linea);
}

void escucharMarlinPasivo() {
  // IMPORTANTE:
  // Esta función NO transmite nada. Solo consume lo que Marlin envía.
  while (Marlin.available()) {
    char c = (char)Marlin.read();

    if (c == '\r') continue;

    if (c == '\n') {
      procesarLineaPasivaMarlin(lineaPasivaMarlin);
      lineaPasivaMarlin = "";
    }
    else {
      if (lineaPasivaMarlin.length() < 400) {
        lineaPasivaMarlin += c;
      }
      else {
        // Evitar que una línea corrupta crezca sin límite.
        lineaPasivaMarlin = "";
      }
    }
  }
}

// =====================================================
// POLLING
// =====================================================

void actualizarTemperaturas() {
  if (uartOcupado || subiendoArchivo) return;

  String r = enviarAMarlin("M105", 900);
  if (r.indexOf("T:") >= 0) parsearM105(r);
}

void actualizarPosicion() {
  if (uartOcupado || subiendoArchivo) return;

  String r = enviarAMarlin("M114", 1200);
  if (r.indexOf("X:") >= 0) parsearM114(r);
}

// =====================================================
// TERMINAL TCP
// =====================================================

void atenderTerminalTCP() {
  if (!terminalClient || !terminalClient.connected()) {
    WiFiClient nuevo = terminalServer.available();
    if (nuevo) {
      terminalClient.stop();
      terminalClient = nuevo;
      terminalClient.setTimeout(50);
      terminalClient.println("ESP32 - Terminal Marlin");
      terminalClient.println("Ejemplo: M115");
      terminalClient.print("> ");
    }
  }

  if (terminalClient && terminalClient.connected() && terminalClient.available() && !subiendoArchivo) {
    String cmd = terminalClient.readStringUntil('\n');
    cmd.trim();

    if (cmd.length()) {
      String r = enviarAMarlin(cmd, 3000);
      terminalClient.println(r);
      terminalClient.print("> ");
    }
  }
}



// =====================================================
// SEGURIDAD TERMICA / CANCELACION
// =====================================================

bool leerTemperaturasConfirmadas(float &ha, float &ho, float &ba, float &bo, String &respuesta) {
  respuesta = enviarAMarlin("M105", 1800);
  if (respuesta.indexOf("T:") < 0 || respuesta.indexOf("B:") < 0) return false;
  parsearM105(respuesta);
  ha = hotendActual; ho = hotendObjetivo;
  ba = camaActual;   bo = camaObjetivo;
  return true;
}


bool temperaturaPrint32Web(const String &tipo, float valor, String &respuesta){
  String cmd;

  if(tipo=="hotend"){
    if(valor<0 || valor>260){
      respuesta="Hotend fuera de limite 0..260 C";
      return false;
    }
    cmd="M104 S"+String(valor,0);
  }
  else if(tipo=="bed"){
    if(valor<0 || valor>100){
      respuesta="Cama fuera de limite 0..100 C";
      return false;
    }
    cmd="M140 S"+String(valor,0);
  }
  else{
    respuesta="Tipo desconocido";
    return false;
  }

  return encolarManualPrint32(cmd,respuesta);
}

void ajustePrint32Web(){
  if(!server.hasArg("tipo") || !server.hasArg("valor")){
    server.send(400,"text/plain","Faltan parametros tipo/valor");
    return;
  }

  String tipo=server.arg("tipo");
  int valor=server.arg("valor").toInt();
  String comando;

  if(tipo=="speed"){
    if(valor<40 || valor>200){
      server.send(400,"text/plain","Velocidad fuera de limite 40..200 %");
      return;
    }
    comando="M220 S"+String(valor);
  }
  else if(tipo=="flow"){
    if(valor<50 || valor>150){
      server.send(400,"text/plain","Flujo fuera de limite 50..150 %");
      return;
    }
    comando="M221 S"+String(valor);
  }
  else if(tipo=="fan"){
    if(valor<0 || valor>100){
      server.send(400,"text/plain","Ventilador fuera de limite 0..100 %");
      return;
    }
    int pwm=(valor*255+50)/100;
    comando=valor==0 ? "M107" : "M106 S"+String(pwm);
  }
  else{
    server.send(400,"text/plain","Tipo de ajuste desconocido");
    return;
  }

  if(print32Activa){
    String motivo;
    bool ok=encolarManualPrint32(comando,motivo);
    if(ok) blackboxEvento("OPTION QUEUED | "+comando);
    server.send(ok ? 202 : 409,"text/plain",motivo);
    return;
  }

  if(uartOcupado || subiendoArchivo || uploadSD32Activo){
    server.send(409,"text/plain","UART o servidor ocupado");
    return;
  }

  String respuesta=enviarAMarlin(comando,1800);
  bool ok=respuesta.length() && respuesta.indexOf("SIN RESPUESTA")<0 &&
          respuesta.indexOf("Error:")<0 && respuesta!="UART OCUPADO";
  String cuerpo=ok ? "APLICADO: " : "FALLO: ";
  cuerpo+=comando;
  cuerpo+="\n";
  cuerpo+=respuesta;
  server.send(ok ? 200 : 500,"text/plain",cuerpo);
}

void seguridadTemperaturaWeb() {
  if (!server.hasArg("tipo") || !server.hasArg("valor")) {
    server.send(400, "text/plain", "Faltan parametros");
    return;
  }

  String tipo = server.arg("tipo");
  float valor = server.arg("valor").toFloat();

  if(print32Activa){
    String resp;
    bool ok=temperaturaPrint32Web(tipo,valor,resp);
    server.send(ok ? 202 : 409, "text/plain", resp);
    return;
  }

  if (tipo == "hotend") {
    if (valor < 0 || valor > 260) {
      server.send(400, "text/plain", "Hotend fuera de limite 0..260 C");
      return;
    }
    enviarAMarlin("M104 S" + String(valor,0), 1500);
    delay(150);

    float ha,ho,ba,bo; String check;
    if (!leerTemperaturasConfirmadas(ha,ho,ba,bo,check) || fabs(ho-valor) > 0.6f) {
      enviarAMarlin("M104 S0", 1200);
      server.send(500, "text/plain", "FALLO: objetivo hotend no confirmado. Se ordeno M104 S0. " + check);
      return;
    }

    server.send(200, "text/plain", "OK hotend confirmado: " + String(ho,1) + " C");
    return;
  }

  if (tipo == "bed") {
    if (valor < 0 || valor > 100) {
      server.send(400, "text/plain", "Cama fuera de limite 0..100 C");
      return;
    }
    enviarAMarlin("M140 S" + String(valor,0), 1500);
    delay(150);

    float ha,ho,ba,bo; String check;
    if (!leerTemperaturasConfirmadas(ha,ho,ba,bo,check) || fabs(bo-valor) > 0.6f) {
      enviarAMarlin("M140 S0", 1200);
      server.send(500, "text/plain", "FALLO: objetivo cama no confirmado. Se ordeno M140 S0. " + check);
      return;
    }

    server.send(200, "text/plain", "OK cama confirmada: " + String(bo,1) + " C");
    return;
  }

  server.send(400, "text/plain", "Tipo desconocido");
}

void seguridadPrecalentarWeb() {
  if (!server.hasArg("hotend") || !server.hasArg("bed")) {
    server.send(400, "text/plain", "Faltan temperaturas");
    return;
  }

  float h = server.arg("hotend").toFloat();
  float b = server.arg("bed").toFloat();

  if (h < 0 || h > 260 || b < 0 || b > 100) {
    server.send(400, "text/plain", "Temperaturas fuera de limites");
    return;
  }

  enviarAMarlin("M104 S" + String(h,0), 1200);
  enviarAMarlin("M140 S" + String(b,0), 1200);
  delay(180);

  float ha,ho,ba,bo; String check;
  bool ok = leerTemperaturasConfirmadas(ha,ho,ba,bo,check)
            && fabs(ho-h) <= 0.6f
            && fabs(bo-b) <= 0.6f;

  if (!ok) {
    enviarAMarlin("M104 S0", 1200);
    enviarAMarlin("M140 S0", 1200);
    enviarAMarlin("M107", 1200);
    server.send(500, "text/plain", "FALLO precalentamiento. APAGADO ordenado. " + check);
    return;
  }

  server.send(200, "text/plain", "OK precalentamiento confirmado. " + check);
}

void seguridadApagarWeb() {
  if(print32Activa){
    print32CancelarSolicitado=true;
    print32Pausada=true;
    ultimoEstadoSD="APAGADO/CANCELACION SOLICITADA";
    server.send(202,"text/plain",
                "APAGADO solicitado: se detendra el stream y se pondran calentadores a 0 "
                "al recibir el ACK pendiente");
    return;
  }

  enviarAMarlin("M104 S0", 1200);
  enviarAMarlin("M140 S0", 1200);
  enviarAMarlin("M107", 1200);
  delay(180);

  float ha,ho,ba,bo; String check;
  bool ok = leerTemperaturasConfirmadas(ha,ho,ba,bo,check)
            && fabs(ho) <= 0.6f
            && fabs(bo) <= 0.6f;

  if (!ok) {
    server.send(500, "text/plain", "APAGADO NO CONFIRMADO. " + check);
    return;
  }

  server.send(200, "text/plain", "APAGADO CONFIRMADO. " + check);
}

void seguridadCancelarWeb() {
  // M524 no quedó validado en esta máquina.
  // Acción segura: pausar impresión SD y quitar todos los objetivos térmicos.
  String rp = enviarAMarlin("M25", 1800);

  enviarAMarlin("M104 S0", 1200);
  enviarAMarlin("M140 S0", 1200);
  enviarAMarlin("M107", 1200);
  enviarAMarlin("M155 S0", 1200);
  autoTempActiva = false;
  delay(180);

  float ha,ho,ba,bo; String check;
  bool ok = leerTemperaturasConfirmadas(ha,ho,ba,bo,check)
            && fabs(ho) <= 0.6f
            && fabs(bo) <= 0.6f;

  if (!ok) {
    server.send(500, "text/plain", "M25 enviado, pero apagado NO confirmado. " + check);
    return;
  }

  server.send(200, "text/plain", "CANCELACION SEGURA: M25 + objetivos termicos a 0. " + check);
}

// =====================================================
// ESP32: INFO / RESTART / ACTUALIZACION .BIN
// =====================================================

void infoESP32() {
  String s;
  s += "Firmware ESP32: ";
  s += ESP32_FW_VERSION;
  s += "\nCompilado: ";
  s += __DATE__;
  s += " ";
  s += __TIME__;
  s += "\nIP: ";
  s += WiFi.localIP().toString();
  s += "\nWiFi RSSI: ";
  s += String(WiFi.RSSI());
  s += " dBm";
  s += "\nUptime: ";
  s += String(millis() / 1000);
  s += " s";
  s += "\nHeap libre: ";
  s += String(ESP.getFreeHeap());
  s += " bytes";
  s += "\nFlash: ";
  s += String(ESP.getFlashChipSize());
  s += " bytes";
  s += "\nMarlin: ";
  s += impresoraConectada ? "CONECTADA" : "SIN CONECTAR";

  server.send(200, "text/plain", s);
}

void reiniciarESP32Web() {
  server.send(200, "text/plain", "Reiniciando ESP32...");
  delay(250);
  ESP.restart();
}

void recibirFirmwareESP32() {
  HTTPUpload &upload = server.upload();

  if (upload.status == UPLOAD_FILE_START) {
    Serial.printf("ESP32 UPDATE: %s\n", upload.filename.c_str());

    if (!upload.filename.endsWith(".bin") && !upload.filename.endsWith(".BIN")) {
      Update.abort();
      return;
    }

    if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
      Update.printError(Serial);
    }
  }

  else if (upload.status == UPLOAD_FILE_WRITE) {
    if (Update.isRunning()) {
      size_t escritos = Update.write(upload.buf, upload.currentSize);
      if (escritos != upload.currentSize) {
        Update.printError(Serial);
      }
    }
  }

  else if (upload.status == UPLOAD_FILE_END) {
    if (Update.isRunning()) {
      if (Update.end(true)) {
        Serial.printf("UPDATE OK: %u bytes\n", upload.totalSize);
      } else {
        Update.printError(Serial);
      }
    }
  }

  else if (upload.status == UPLOAD_FILE_ABORTED) {
    Update.abort();
    Serial.println("UPDATE ABORTADO");
  }
}

void finalizarFirmwareESP32() {
  if (Update.hasError()) {
    server.send(500, "text/plain", "ERROR: firmware no actualizado");
    return;
  }

  server.send(200, "text/plain", "OK: firmware actualizado. Reiniciando...");
  delay(350);
  ESP.restart();
}

// =====================================================
// SETUP
// =====================================================

void setup() {
  Serial.begin(115200);
  delay(200);

  iniciarRigWatchdog();
  iniciarSD32();

  blackboxEvento("BOOT | reset=" + String(rigResetReasonText(rigResetReason)) +
                 " | watchdog=" + String(rigWatchdogOK ? "ON" : "OFF"));

  Marlin.begin(
    MARLIN_BAUD,
    SERIAL_8N1,
    MARLIN_RX_PIN,
    MARLIN_TX_PIN
  );

  delay(700);

  Serial.println();
  Serial.println("======================================");
  Serial.println(" ESP32 SERVIDOR IMPRESORA 3D V3");
  Serial.println(" SKR v1.4 / MARLIN / SD REMOTA");
  Serial.println("======================================");

  WiFi.mode(WIFI_STA);
  // Servidor fijo: evitamos que el ahorro Wi-Fi introduzca falsos bloqueos
  // durante periodos largos de reposo.
  WiFi.setSleep(false);
  WiFi.setHostname("ESP32-Impresora3D");
  WiFi.begin(ssid, password);

  Serial.print("Conectando WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(400);
    Serial.print(".");
  }

  Serial.println();
  Serial.print("IP: ");
  Serial.println(WiFi.localIP());

  ArduinoOTA.setHostname("ESP32-Impresora3D");
  ArduinoOTA.begin();

  server.on("/", HTTP_GET, paginaPrincipal);
  server.on("/estado", HTTP_GET, estadoWeb);
  server.on("/watchdog", HTTP_GET, watchdogWeb);
  server.on("/blackbox/view", HTTP_GET, blackboxVerWeb);
  server.on("/blackbox/file", HTTP_GET, blackboxArchivoWeb);
  server.on("/blackbox/clear", HTTP_POST, blackboxBorrarWeb);
  server.on("/comando", HTTP_GET, recibirComando);
  server.on("/control/home", HTTP_POST, homeWebSeguro);
  server.on("/control/move", HTTP_POST, moverWebSeguro);
  server.on("/control/save", HTTP_POST, guardarConfiguracionWeb);

  server.on("/sd/list", HTTP_GET, listarSD);
  server.on("/sd/print", HTTP_GET, imprimirSD);
  server.on("/sd/delete", HTTP_GET, borrarSD);

  server.on(
    "/upload",
    HTTP_POST,
    finalizarUpload,
    procesarUpload
  );

  server.on("/seguridad/temperatura", HTTP_GET, seguridadTemperaturaWeb);
  server.on("/print/ajuste", HTTP_POST, ajustePrint32Web);
  server.on("/seguridad/precalentar", HTTP_GET, seguridadPrecalentarWeb);
  server.on("/seguridad/apagar", HTTP_POST, seguridadApagarWeb);
  server.on("/seguridad/cancelar", HTTP_POST, seguridadCancelarWeb);

  server.on("/esp32/info", HTTP_GET, infoESP32);
  server.on("/esp32/restart", HTTP_POST, reiniciarESP32Web);

  server.on(
    "/esp32/update",
    HTTP_POST,
    finalizarFirmwareESP32,
    recibirFirmwareESP32
  );

  
  server.on("/sd32/status",HTTP_GET,estadoSD32Web);
  server.on("/sd32/list",HTTP_GET,listarSD32Web);
  server.on("/sd32/delete",HTTP_ANY,borrarSD32Web);
  server.on("/sd32/upload",HTTP_POST,uploadSD32Fin,uploadSD32Handler);
  server.on("/sd32/print",HTTP_POST,iniciarPrint32Web);
  server.on("/sd32/pause",HTTP_POST,pausaPrint32Web);
  server.on("/sd32/resume",HTTP_POST,reanudarPrint32Web);
  server.on("/sd32/cancel",HTTP_POST,cancelarPrint32Web);
  server.on("/sd32/printstatus",HTTP_GET,estadoPrint32Web);

  server.begin();

  terminalServer.begin();
  terminalServer.setNoDelay(true);

  Serial.println("WEB puerto 80 OK");
  Serial.println("TCP puerto 23 OK");
  Serial.println("OTA OK");

  delay(500);

  String r = enviarAMarlin("M115", 2500);
  impresoraConectada = r.indexOf("FIRMWARE_NAME:") >= 0;

  Serial.println("Prueba M115:");
  Serial.println(r);

  actualizarTemperaturas();
  actualizarPosicion();

  // Se inicia al final de setup para que solo supervise el servicio normal.
  iniciarRigSupervisor();
}

// =====================================================
// LOOP
// =====================================================

void loop() {
  rigLoopHeartbeatMs = millis();
  alimentarRigWatchdog();

  ArduinoOTA.handle();
  server.handleClient();

  // Durante PRINT32 el UART pertenece exclusivamente al motor de streaming.
  if (print32Activa) {
    atenderUARTPrint32();
    yield();
    return;
  }

  // V20.1: recuperación post-print antes de reactivar terminal/polling.
  // Esperamos 750 ms para dejar que Marlin vacíe su última respuesta.
  if (postPrint32Pendiente) {
    if (millis() - postPrint32Desde < 750UL) {
      escucharMarlinPasivo();
      yield();
      return;
    }

    // Desactivar autorreport una sola vez, ya fuera del callback del streamer.
    if (print32AutoTemp) {
      String r = enviarAMarlin("M155 S0", 1800);
      blackboxEvento("POSTPRINT M155 S0 -> " + r);
      Serial.print("POSTPRINT M155 S0: ");
      Serial.println(r);
      print32AutoTemp = false;
    }

    // IMPORTANTE: no pedir M105/M114 en la misma iteración.
    // Primero dejamos el sistema completamente libre.
    postPrint32Pendiente = false;
    pendienteSalirModoImpresion = false;
    uartOcupado = false;
    impresionSDActiva = false;
    impresoraConectada = true;
    ultimoContactoMarlin = millis();
    ultimoEstadoSD = "LISTA";

    // Retrasar el siguiente polling normal.
    ultimoTemp = millis();
    ultimaPos = millis();
    ultimoM27 = millis();

    blackboxEvento("POSTPRINT READY | UART LIBRE");
    Serial.println("POSTPRINT: UART LIBRE - SISTEMA LISTO");
    yield();
    return;
  }

  // Guardar caja negra únicamente con el streamer ya detenido.
  // V20.5: no reabrir la misma SD inmediatamente despues de cerrar el G-code.
  // Damos cinco segundos al stack SD/SPI y dejamos web/OTA operativos mientras.
  if(blackboxFlushPendiente &&
     (!postPrint32Desde || (uint32_t)(millis() - postPrint32Desde) >= 5000UL)){
    Serial.println("BLACKBOX: iniciando volcado diferido");
    bool bbOK=blackboxGuardarSD();
    Serial.println(bbOK ? "BLACKBOX: guardada; loop operativo" :
                          "BLACKBOX: pendiente/error");
  }

  atenderTerminalTCP();

  // Siempre escuchar mensajes espontáneos cuando NO hay stream host.
  escucharMarlinPasivo();

  if (impresionSDActiva) {
    // Impresión tradicional desde SD de Marlin:
    // cero polling automático.
  }
  else if (!subiendoArchivo) {

    if (pendienteSalirModoImpresion &&
        millis() - momentoFinImpresion >= 500UL) {

      enviarAMarlin("M155 S0", 1500);
      autoTempActiva = false;
      pendienteSalirModoImpresion = false;

      actualizarTemperaturas();
      actualizarPosicion();

      impresoraConectada = true;
      ultimoEstadoSD = "LISTA";
      ultimoContactoMarlin = millis();

      ultimoTemp = millis();
      ultimaPos = millis();
      ultimoM27 = millis();
    }

    if (!pendienteSalirModoImpresion) {
      if (millis() - ultimoTemp >= 3000UL) {
        ultimoTemp = millis();
        actualizarTemperaturas();
      }

      if (millis() - ultimaPos >= 10000UL) {
        ultimaPos = millis();
        actualizarPosicion();
      }

      if (millis() - ultimoM27 >= 6000UL) {
        ultimoM27 = millis();
        actualizarEstadoSD();

        if (impresionSDActiva) {
          ultimoEstadoSD = "IMPRIMIENDO DESDE DISPLAY - MODO PASIVO";
        }
      }
    }
  }

  if (!impresionSDActiva &&
      !pendienteSalirModoImpresion &&
      ultimoContactoMarlin &&
      millis() - ultimoContactoMarlin > 15000UL) {
    impresoraConectada = false;
  }

  if (comandoLargoActivo && millis() >= comandoLargoHasta) {
    comandoLargoActivo = false;
  }
}
