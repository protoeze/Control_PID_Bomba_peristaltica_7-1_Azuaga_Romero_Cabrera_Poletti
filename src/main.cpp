// =====================================================================
//  Control PID de caudal - bomba peristáltica
//  Arduino Nano (ATmega328P)
//    D9      : PWM al MOSFET (analogWrite, ~490 Hz)
//    A4 / A5 : I2C a 100 kHz -> AS5600 (0x36) y LCD 16x2 con PCF8574 (0x27 o 0x3F)
//    D4 / D5 : encoder A / B   |   D6 : pulsador del encoder (pull-ups internos)
//    Serie   : 250000 baudios, buffer de salida de 256 bytes (ver platformio.ini)
//
//  Todo es no bloqueante: el loop() lee el AS5600 cada 2 ms en horario fijo.
//  Entre lecturas hace tareas cortas, y cada una arranca solo si alcanza el
//  tiempo que falta hasta la próxima lectura.
//
//  Comandos por el monitor serie (mayúscula o minúscula):
//    S<valor>+Enter : setpoint en ml/min (1050-1350)      B : inicia/detiene el PID
//    V : vista rápida (10 ms) / lenta (1 s)               E : entra/sale del modo ensayo
//    C : estado del AS5600, del bus I2C y contadores      ? : lista de comandos
//    En modo ensayo: 5/6/7/8 = PWM 50/65/70/80 %, U = iniciar/terminar el ensayo. 
//
// =====================================================================

#include <Arduino.h>
#include <Wire.h>
#include <avr/pgmspace.h>

// ============================ Configuración ===========================
// --- PID (método lambda) ---
#define KP 0.241f    // %/RPM
#define KI 1.02f     // %/(RPM*s)
#define KD 0.0018f   // %*s/RPM
#define TS 0.01f     // s (ventana de 10 ms)

// --- Caudal y setpoint ---
#define ML_POR_VUELTA 8.1f   // Q [ml/min] = RPM * 8,1
#define SP_MIN        1050   // ml/min
#define SP_MAX        1350
#define SP_INICIAL    1200
#define SP_PASO       10     // ml/min por clic del encoder

// --- Encoder ---
#define PASOS_POR_CLICK 4    // transiciones por clic (si un clic mueve 20 o 5 ml/min, ajustar)
#define ENC_SENTIDO     1    // poner -1 si girar a la derecha baja el setpoint

// --- Protecciones ---
#define INVALIDAS_MAX    5      // ventanas inválidas seguidas -> apagar
#define TRABADO_PWM      95.0f  // %
#define TRABADO_RPM      20.0f  // RPM
#define TRABADO_VENTANAS 100    // 1 s

// --- Ensayo (lazo abierto) ---
#define ESPERA_VENTANAS  500    // 5 s desde la U hasta empezar a medir
#define FRENADO_VENTANAS 100    // 1 s midiendo mientras frena

// --- Pines ---
const uint8_t PIN_PWM    = 9;   // D9 -> R2 -> gate del MOSFET
const uint8_t PIN_ENC_A  = 4;   // PD4 (PCINT20)
const uint8_t PIN_ENC_B  = 5;   // PD5 (PCINT21)
const uint8_t PIN_ENC_SW = 6;   // PD6

// --- Medición ---
const int8_t   SENTIDO       = 1;      // poner -1 si las RPM salen negativas
const uint32_t T_LECTURA_US  = 2000;   // lectura del AS5600 cada 2 ms
const uint8_t  N_LECTURAS    = 5;      // 5 lecturas = ventana de 10 ms
const int32_t  ATRASO_MAX_US = 200;    // lectura atrasada si arranca más tarde que esto
const uint8_t  VENTANAS_LCD  = 25;     // LCD cada 250 ms

// --- Duración máxima de cada tarea de fondo [us] ---
// Una tarea arranca solo si falta más que esto para la próxima lectura.
// Entre paréntesis, el máximo medido en simulación con el I2C a 100 kHz.
const int32_t T_CORTA_US    = 250;  // teclado, pulsador y encoder          (176)
const int32_t T_CAMPO_US    = 200;  // formatear un campo de la línea        (128)
const int32_t T_MSG_US      = 900;  // armar una línea de mensaje, con I2C   (624)
const int32_t T_LCD_US      = 800;  // un carácter o comando del LCD         (676)
const int32_t T_COMPONER_US = 600;  // armar el texto de las dos líneas      (376)
const int32_t T_BYTE_US     = 10;   // escribir un byte en el buffer serie   (~7)
const int32_t T_ESCRIBIR_US = 60;   // costo fijo de una escritura serie

// --- AS5600 ---
const uint8_t AS5600_DIR       = 0x36;
const uint8_t AS5600_STATUS    = 0x0B;
const uint8_t AS5600_RAW_ANGLE = 0x0C;
const uint8_t AS5600_AGC       = 0x1A;
const uint8_t AS5600_MAGNITUD  = 0x1B;
const float   K_RPM = 60.0e6 / 4096.0;  // (cuentas / us) -> RPM

// ================================ Estado ==============================
// --- Medición ---
uint32_t tProx;           // hora de la próxima lectura [us]
uint8_t  nLect;           // lecturas hechas en la ventana actual
bool     esReferencia;    // la próxima lectura solo fija el ángulo inicial
uint16_t angAnt;          // último ángulo válido
uint32_t tAnt;            // hora del último ángulo válido [us]
int32_t  vCuentas;        // giro en la ventana [cuentas]
uint32_t vTiempo;         // duración medida de la ventana [us]
float    vMin, vMax;      // velocidades instantáneas extremas de la ventana [RPM]
bool     vAtrasada;       // alguna lectura de la ventana arrancó tarde
uint32_t nVentana;        // ventanas desde el último reinicio (PID o U)

// --- Contadores (comando C) ---
uint32_t ventanasAtrasadas, lineasDescartadas, erroresI2C;

// --- PID ---
bool     pidActivo;
uint16_t setpoint = SP_INICIAL;   // ml/min
float    integral;                // I [RPM*s]
float    vAntPID;                 // última velocidad válida [RPM]
bool     primeraVentana;
uint8_t  ventanasDesdeValida = 1;
uint8_t  invalidasSeguidas;
uint8_t  trabadoCont;
float    pwmActual;               // % aplicado al motor
enum { SIN_ALARMA, ALARMA_TRABADO, ALARMA_SENSOR };
uint8_t  alarma;

// --- Vistas del monitor ---
bool vistaRapida = false;         // arranca en la vista lenta
bool esperaEncabezado;            // no se arman líneas de datos hasta que salga el encabezado
struct {
  float sV, sE, sPWM, sP, sI, sD, vMin, vMax;
  uint8_t n;
} lenta;                          // acumulados de la vista lenta (1 s)

// --- Modo ensayo ---
bool    modoEnsayo;
enum { ENS_PARADO, ENS_ESPERA, ENS_MIDIENDO, ENS_FRENANDO };
uint8_t  ensEstado;
uint8_t  pwmElegido, pwmEnsayo;   // %
bool     ensPedidoFin;            // U durante la medición: se aplica al cerrar la ventana
uint8_t  ensFrenado;              // ventanas de frenado hechas
int32_t  ensCuentas;              // giro medido [cuentas]
uint64_t ensTiempo;               // tiempo medido [us]
uint32_t ensErroresIni;
float    resDuracion, resRPM, resVueltas;   // resumen del último ensayo
uint32_t resErrores;
uint8_t  resPWM;

// --- Línea de datos (vista rápida, lenta o fila del ensayo) ---
enum { LINEA_LIBRE, LINEA_ARMANDO, LINEA_LISTA };
enum { TIPO_RAPIDA, TIPO_LENTA, TIPO_ENSAYO };
struct {
  uint32_t t;
  uint16_t sp;
  float ref, vMin, v, vMax, e, pwm, p, i, d;
  bool valida;
} fila;                           // copia de los valores de la ventana a imprimir
uint8_t lineaEstado, lineaTipo, lineaCampo, lineaLen;
char    lineaBuf[120];

// --- Mensajes (no se descartan: esperan lugar en el buffer) ---
enum {
  MSG_AYUDA, MSG_ESTADO, MSG_MODO_PID, MSG_MODO_ENSAYO, MSG_SP_OK, MSG_SP_MAL,
  MSG_PID_ON, MSG_PID_OFF, MSG_TRABADO, MSG_SENSOR, MSG_VISTA, MSG_ENCABEZADO,
  MSG_PWM_ELEGIDO, MSG_ENSAYO_INICIO, MSG_ENSAYO_CANCELADO, MSG_ENSAYO_CORTADO, MSG_RESUMEN
};
const uint8_t COLA_MAX = 8;
uint8_t colaId[COLA_MAX];
int16_t colaArg[COLA_MAX];
uint8_t colaIni, colaN;
char    msgBuf[100];
uint8_t msgLen, msgLinea;
int32_t spRechazado;              // valor de S fuera de rango (-1 = sin número, -2 = sin Enter)

// --- Teclado serie ---
bool    leyendoS;
int32_t valorS;
uint8_t digitosS;

// --- Encoder y pulsador ---
volatile int8_t encPasos;         // transiciones acumuladas por la interrupción
uint8_t encEstado;                // último estado A/B (lo usa la interrupción)
int8_t  encResto;                 // transiciones que todavía no forman un clic

// --- LCD ---
uint8_t lcdDir;                   // 0x27, 0x3F o 0 si no responde
const uint8_t LCD_RS = 0x01, LCD_E = 0x04, LCD_LUZ = 0x08;
char    lcdTexto[2][16];
uint8_t lcdPaso = 0xFF;           // 0xFF = sin envío en curso, 0..33 = paso del envío
bool    lcdPedido;
float   lcdSumV[4], lcdSumPWM[4];
uint8_t lcdNV[4], lcdTramo, lcdVentanas;
float   lcdRPM, lcdPWM;
bool    lcdRPMok;

// ========================= Armado de texto ============================
// Sin printf ni dtostrf: son lentos y no entran entre dos lecturas.
const uint32_t POT10[10] PROGMEM = {1000000000UL, 100000000UL, 10000000UL, 1000000UL,
                                    100000UL, 10000UL, 1000UL, 100UL, 10UL, 1UL};

// Escribe v / 10^dec con 'dec' decimales, alineado a la derecha en 'ancho'.
char* agregarNum(char* p, int32_t v, uint8_t dec, uint8_t ancho) {
  char tmp[13];
  uint8_t n = 0;
  uint32_t u = (uint32_t)v;
  if (v < 0) { tmp[n++] = '-'; u = 0UL - (uint32_t)v; }
  bool empezo = false;
  for (uint8_t i = 0; i < 10; i++) {
    uint32_t pot = pgm_read_dword(&POT10[i]);
    char d = '0';
    while (u >= pot) { u -= pot; d++; }
    if (d != '0' || i >= 9 - dec) empezo = true;
    if (empezo) tmp[n++] = d;
    if (dec && i == 9 - dec) tmp[n++] = '.';
  }
  if (ancho && n >= ancho) *p++ = ' ';            // siempre un espacio entre columnas
  for (uint8_t k = n; k < ancho; k++) *p++ = ' ';
  for (uint8_t k = 0; k < n; k++) *p++ = tmp[k];
  return p;
}

char* agregarFloat(char* p, float x, uint8_t dec, uint8_t ancho) {
  static const float ESCALA[4] = {1.0f, 10.0f, 100.0f, 1000.0f};
  x *= ESCALA[dec];
  if (x > 2.0e9f) x = 2.0e9f;
  if (x < -2.0e9f) x = -2.0e9f;
  return agregarNum(p, (int32_t)(x + (x >= 0 ? 0.5f : -0.5f)), dec, ancho);
}

char* agregarP(char* p, PGM_P s) {
  char c;
  while ((c = pgm_read_byte(s++))) *p++ = c;
  return p;
}

char* agregarDer(char* p, PGM_P s, uint8_t ancho) {  // texto alineado a la derecha
  for (uint8_t k = strlen_P(s); k < ancho; k++) *p++ = ' ';
  return agregarP(p, s);
}

char* finLinea(char* p) {
  *p++ = '\r';
  *p++ = '\n';
  return p;
}

// ============================== Hardware ==============================
// PWM del PID: u [%] -> 0..255 redondeado.
void aplicarPWM(float porcentaje) {
  analogWrite(PIN_PWM, (uint8_t)(porcentaje * 2.55f + 0.5f));
}

// PWM del ensayo: misma cuenta que el main.cpp anterior (50 % -> 127, 65 % -> 165).
void aplicarPWMEnsayo(uint8_t porcentaje) {
  analogWrite(PIN_PWM, (uint16_t)porcentaje * 255 / 100);
}

bool responde(uint8_t dir) {
  Wire.beginTransmission(dir);
  return Wire.endTransmission() == 0;
}

bool leerRegistros(uint8_t reg, uint8_t* datos, uint8_t n) {
  Wire.beginTransmission(AS5600_DIR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(AS5600_DIR, n) != n) return false;
  for (uint8_t k = 0; k < n; k++) datos[k] = Wire.read();
  return true;
}

bool leerAngulo(uint16_t& angulo) {
  uint8_t d[2];
  if (!leerRegistros(AS5600_RAW_ANGLE, d, 2)) return false;
  angulo = ((uint16_t)d[0] << 8 | d[1]) & 0x0FFF;
  return true;
}

// Encoder: interrupción por cambio de pin en D4/D5, con tabla de cuadratura.
uint8_t estadoAB() {
  uint8_t pd = PIND;
  return ((pd >> 3) & 0x02) | ((pd >> 5) & 0x01);  // bit1 = A (PD4), bit0 = B (PD5)
}

ISR(PCINT2_vect) {
  static const int8_t TABLA[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};
  uint8_t ab = estadoAB();
  encPasos += TABLA[(encEstado << 2) | ab];
  encEstado = ab;
}

// ================================ LCD =================================
// Driver mínimo para el PCF8574: cada byte del LCD es una sola transacción I2C.
// Mapeo estándar del módulo: P0 = RS, P1 = RW, P2 = E, P3 = luz, P4-P7 = D4-D7.
void lcdEnviar(uint8_t valor, uint8_t rs) {
  uint8_t alto = (valor & 0xF0) | rs | LCD_LUZ;
  uint8_t bajo = (uint8_t)(valor << 4) | rs | LCD_LUZ;
  Wire.beginTransmission(lcdDir);
  Wire.write(alto);           // RS y datos antes de subir E
  Wire.write(alto | LCD_E);
  Wire.write(alto);           // E baja: el LCD toma el nibble alto
  Wire.write(bajo | LCD_E);
  Wire.write(bajo);           // E baja: el LCD toma el nibble bajo
  Wire.endTransmission();
}

void lcdNibbleInicial(uint8_t nibble) {
  uint8_t b = nibble | LCD_LUZ;
  Wire.beginTransmission(lcdDir);
  Wire.write(b);
  Wire.write(b | LCD_E);
  Wire.write(b);
  Wire.endTransmission();
}

// Arma el texto de las dos líneas (sin borrar la pantalla: se rellena con espacios).
void lcdComponer() {
  char t[2][24];
  memset(t, ' ', sizeof(t));
  char* p = t[0];
  if (!modoEnsayo) {
    p = agregarP(p, PSTR("SP:"));
    p = agregarNum(p, setpoint, 0, 0);
    p = agregarP(p, PSTR(" Q:"));
    p = lcdRPMok ? agregarFloat(p, lcdRPM * ML_POR_VUELTA, 0, 0) : agregarP(p, PSTR("---"));
    p = t[1];
    if (alarma == ALARMA_TRABADO)     p = agregarP(p, PSTR("TRABADO"));
    else if (alarma == ALARMA_SENSOR) p = agregarP(p, PSTR("ERROR SENSOR"));
    else {
      p = agregarP(p, PSTR("RPM:"));
      p = lcdRPMok ? agregarFloat(p, lcdRPM, 0, 0) : agregarP(p, PSTR("---"));
      p = agregarP(p, PSTR(" PWM:"));
      p = agregarFloat(p, lcdPWM, 0, 0);
      *p++ = '%';
    }
  } else {
    p = agregarP(p, PSTR("ENSAYO PWM:"));
    p = agregarNum(p, ensEstado == ENS_PARADO ? pwmElegido : pwmEnsayo, 0, 0);
    *p++ = '%';
    p = t[1];
    if (ensEstado == ENS_PARADO) p = agregarP(p, PSTR("LISTO"));
    else {
      p = agregarP(p, PSTR("RPM:"));
      p = lcdRPMok ? agregarFloat(p, lcdRPM, 0, 0) : agregarP(p, PSTR("---"));
      p = agregarP(p, PSTR(" t:"));
      p = agregarNum(p, nVentana / 100, 0, 0);
      *p++ = 's';
    }
  }
  memcpy(lcdTexto[0], t[0], 16);
  memcpy(lcdTexto[1], t[1], 16);
}

// Un paso del envío: 0 = cursor línea 1, 1-16 = caracteres, 17 = cursor línea 2, 18-33 = caracteres.
void lcdPasoEnvio() {
  if (lcdPaso == 0)       lcdEnviar(0x80, 0);
  else if (lcdPaso <= 16) lcdEnviar(lcdTexto[0][lcdPaso - 1], LCD_RS);
  else if (lcdPaso == 17) lcdEnviar(0xC0, 0);
  else                    lcdEnviar(lcdTexto[1][lcdPaso - 18], LCD_RS);
  lcdPaso = (lcdPaso >= 33) ? 0xFF : lcdPaso + 1;
}

// Solo en setup(): detecta la dirección e inicializa el LCD (acá sí se puede esperar).
void lcdIniciar() {
  if (responde(0x27))      lcdDir = 0x27;
  else if (responde(0x3F)) lcdDir = 0x3F;
  else return;
  delay(50);
  lcdNibbleInicial(0x30); delay(5);
  lcdNibbleInicial(0x30); delay(1);
  lcdNibbleInicial(0x30); delay(1);
  lcdNibbleInicial(0x20); delay(1);   // modo de 4 bits
  lcdEnviar(0x28, 0);                 // 2 líneas, 5x8
  lcdEnviar(0x0C, 0);                 // display encendido, sin cursor
  lcdEnviar(0x06, 0);                 // el cursor avanza solo
  lcdComponer();                      // primera pantalla completa (sin el comando de borrar)
  for (lcdPaso = 0; lcdPaso != 0xFF;) lcdPasoEnvio();
}

// Promedios del último segundo para el LCD: 4 tramos de 250 ms.
void acumularLCD(bool valida, float v) {
  if (valida) { lcdSumV[lcdTramo] += v; lcdNV[lcdTramo]++; }
  lcdSumPWM[lcdTramo] += pwmActual;
  if (++lcdVentanas < VENTANAS_LCD) return;
  lcdVentanas = 0;
  float sV = 0, sPWM = 0;
  uint8_t nV = 0;
  for (uint8_t k = 0; k < 4; k++) { sV += lcdSumV[k]; sPWM += lcdSumPWM[k]; nV += lcdNV[k]; }
  lcdRPMok = nV > 0;
  if (lcdRPMok) lcdRPM = sV / nV;
  lcdPWM = sPWM / (4 * VENTANAS_LCD);
  lcdTramo = (lcdTramo + 1) & 3;
  lcdSumV[lcdTramo] = 0; lcdSumPWM[lcdTramo] = 0; lcdNV[lcdTramo] = 0;
  lcdPedido = true;
}

// ============================== Mensajes ==============================
void encolarMsg(uint8_t id, int16_t arg = 0) {
  if (colaN >= COLA_MAX) { lineasDescartadas++; return; }
  uint8_t k = (colaIni + colaN) % COLA_MAX;
  colaId[k] = id;
  colaArg[k] = arg;
  colaN++;
}

char* encabezadoVista(char* p, bool rapida) {
  p = agregarDer(p, rapida ? PSTR("t[ms]") : PSTR("t[s]"), 8);
  p = agregarDer(p, PSTR("SP"), 6);
  p = agregarDer(p, PSTR("RPMref"), 8);
  p = agregarDer(p, PSTR("min"), 7);
  p = agregarDer(p, PSTR("avg"), 7);
  p = agregarDer(p, PSTR("max"), 7);
  p = agregarDer(p, PSTR("Q"), 8);
  p = agregarDer(p, PSTR("err"), 7);
  p = agregarDer(p, PSTR("PWM"), 7);
  p = agregarDer(p, PSTR("P"), 7);
  p = agregarDer(p, PSTR("I"), 7);
  return agregarDer(p, PSTR("D"), 7);
}

// Arma la línea n del mensaje en b. Devuelve el largo, o 0 si el mensaje terminó.
uint8_t armarMsg(uint8_t id, int16_t arg, uint8_t n, char* b) {
  char* p = b;
  uint8_t d[2];
  switch (id) {
    case MSG_AYUDA:    // lista de comandos: al encender y con '?'
      switch (n) {
        case 0:  p = agregarP(p, PSTR("=== Comandos del monitor serie (mayuscula o minuscula) ===")); break;
        case 1:  p = agregarP(p, PSTR("  ?               esta lista de comandos")); break;
        case 2:  p = agregarP(p, PSTR("  C               estado del AS5600, del bus I2C y contadores")); break;
        case 3:  p = agregarP(p, PSTR("  E               entra o sale del modo ensayo (al entrar se apaga el PID)")); break;
        case 4:  p = agregarP(p, PSTR("-- Modo PID --")); break;
        case 5:                       // el rango sale de SP_MIN y SP_MAX
          p = agregarP(p, PSTR("  S<valor>+Enter  setpoint en ml/min, de "));
          p = agregarNum(p, SP_MIN, 0, 0);
          p = agregarP(p, PSTR(" a "));
          p = agregarNum(p, SP_MAX, 0, 0);
          p = agregarP(p, PSTR(" (ej.: S1200)"));
          break;
        case 6:  p = agregarP(p, PSTR("  B               inicia o detiene el PID (igual que el pulsador del encoder)")); break;
        case 7:  p = agregarP(p, PSTR("  V               cambia la vista: rapida (cada 10 ms) o lenta (cada 1 s)")); break;
        case 8:  p = agregarP(p, PSTR("  Encoder         setpoint +/-10 ml/min por clic")); break;
        case 9:  p = agregarP(p, PSTR("-- Modo ensayo (lazo abierto) --")); break;
        case 10: p = agregarP(p, PSTR("  5 / 6 / 7 / 8   PWM de 50 / 65 / 70 / 80 % (con el ensayo detenido)")); break;
        case 11: p = agregarP(p, PSTR("  U               inicia el ensayo; en la espera de 5 s lo cancela; despues lo termina")); break;
        case 12:                      // cómo está ahora
          if (!modoEnsayo) {
            p = agregarP(p, pidActivo ? PSTR("Ahora: modo PID, PID andando, setpoint ")
                                      : PSTR("Ahora: modo PID, PID detenido, setpoint "));
            p = agregarNum(p, setpoint, 0, 0);
            p = agregarP(p, vistaRapida ? PSTR(" ml/min, vista rapida.") : PSTR(" ml/min, vista lenta."));
          } else {
            p = agregarP(p, PSTR("Ahora: modo ensayo, "));
            p = agregarP(p, ensEstado == ENS_PARADO   ? PSTR("ensayo detenido") :
                            ensEstado == ENS_ESPERA   ? PSTR("en la espera de 5 s") :
                            ensEstado == ENS_MIDIENDO ? PSTR("midiendo") : PSTR("frenando"));
            p = agregarP(p, PSTR(", PWM "));
            p = agregarNum(p, ensEstado == ENS_PARADO ? pwmElegido : pwmEnsayo, 0, 0);
            p = agregarP(p, PSTR(" %."));
          }
          break;
        default: return 0;
      }
      break;

    case MSG_ESTADO:   // cada línea usa como mucho una consulta corta al bus I2C
      switch (n) {
        case 0: p = agregarP(p, PSTR("--- Estado ---")); break;
        case 1:
          p = agregarP(p, PSTR("AS5600 (0x36): "));
          p = agregarP(p, responde(AS5600_DIR) ? PSTR("responde") : PSTR("NO responde"));
          break;
        case 2:
          p = agregarP(p, PSTR("Iman: "));
          if (!leerRegistros(AS5600_STATUS, d, 1)) p = agregarP(p, PSTR("sin lectura"));
          else if (!(d[0] & 0x20)) p = agregarP(p, PSTR("NO detectado"));
          else if (d[0] & 0x10)    p = agregarP(p, PSTR("detectado, muy debil (acercarlo)"));
          else if (d[0] & 0x08)    p = agregarP(p, PSTR("detectado, muy fuerte (alejarlo)"));
          else                     p = agregarP(p, PSTR("detectado, OK"));
          break;
        case 3:
          p = agregarP(p, PSTR("AGC: "));
          if (leerRegistros(AS5600_AGC, d, 1)) p = agregarNum(p, d[0], 0, 0);
          else p = agregarP(p, PSTR("sin lectura"));
          break;
        case 4:
          p = agregarP(p, PSTR("Magnitud: "));
          if (leerRegistros(AS5600_MAGNITUD, d, 2)) p = agregarNum(p, ((uint16_t)d[0] << 8 | d[1]) & 0x0FFF, 0, 0);
          else p = agregarP(p, PSTR("sin lectura"));
          break;
        case 5:
          p = agregarP(p, PSTR("LCD: "));
          if (responde(0x27))      p = agregarP(p, PSTR("responde en 0x27"));
          else if (responde(0x3F)) p = agregarP(p, PSTR("responde en 0x3F"));
          else                     p = agregarP(p, PSTR("NO responde (ni 0x27 ni 0x3F)"));
          break;
        case 6: p = agregarP(p, PSTR("Lineas descartadas: "));    p = agregarNum(p, lineasDescartadas, 0, 0); break;
        case 7: p = agregarP(p, PSTR("Ventanas atrasadas: "));    p = agregarNum(p, ventanasAtrasadas, 0, 0); break;
        case 8: p = agregarP(p, PSTR("Errores de lectura I2C: ")); p = agregarNum(p, erroresI2C, 0, 0); break;
        default: return 0;
      }
      break;

    case MSG_MODO_PID:
      if (n > 0) return 0;
      p = agregarP(p, PSTR("Modo PID. Setpoint: "));
      p = agregarNum(p, setpoint, 0, 0);
      p = agregarP(p, PSTR(" ml/min. PID detenido (B o pulsador para iniciar)."));
      break;

    case MSG_MODO_ENSAYO:
      if (n == 0)      p = agregarP(p, PSTR("Modo ensayo (lazo abierto). PID detenido."));
      else if (n == 1) p = agregarP(p, PSTR("5/6/7/8: PWM 50/65/70/80 % | U: iniciar/terminar | E: salir. PWM elegido: 0 %"));
      else return 0;
      break;

    case MSG_SP_OK:
      if (n > 0) return 0;
      p = agregarP(p, PSTR("Setpoint: "));
      p = agregarNum(p, arg, 0, 0);
      p = agregarP(p, PSTR(" ml/min (ref "));
      p = agregarFloat(p, arg / ML_POR_VUELTA, 1, 0);
      p = agregarP(p, PSTR(" RPM)"));
      break;

    case MSG_SP_MAL:
      if (n > 0) return 0;
      if (spRechazado == -1)      p = agregarP(p, PSTR("Falta el valor del setpoint. Ejemplo: S1200 + Enter"));
      else if (spRechazado == -2) p = agregarP(p, PSTR("Comando S incompleto (falta el Enter). Ejemplo: S1200 + Enter"));
      else {
        p = agregarP(p, PSTR("Setpoint fuera de rango ("));
        p = agregarNum(p, SP_MIN, 0, 0);
        *p++ = '-';
        p = agregarNum(p, SP_MAX, 0, 0);
        p = agregarP(p, PSTR(" ml/min): "));
        p = agregarNum(p, spRechazado, 0, 0);
        p = agregarP(p, PSTR(". No se cambia."));
      }
      break;

    case MSG_PID_ON:
      if (n > 0) return 0;
      p = agregarP(p, PSTR("PID iniciado. Setpoint: "));
      p = agregarNum(p, setpoint, 0, 0);
      p = agregarP(p, PSTR(" ml/min, u0 = "));
      p = agregarNum(p, arg, 1, 0);
      p = agregarP(p, PSTR(" %"));
      break;

    case MSG_PID_OFF:
      if (n > 0) return 0;
      p = agregarP(p, PSTR("PID detenido. PWM 0 %."));
      break;

    case MSG_TRABADO:
      if (n > 0) return 0;
      p = agregarP(p, PSTR("AVISO: motor trabado (PWM >= 95 % y < 20 RPM durante 1 s). PID detenido."));
      break;

    case MSG_SENSOR:
      if (n > 0) return 0;
      p = agregarP(p, PSTR("AVISO: 5 ventanas seguidas sin lectura del AS5600. PID detenido."));
      break;

    case MSG_VISTA:
      if (n > 0) return 0;
      p = agregarP(p, vistaRapida ? PSTR("Vista rapida (una linea cada 10 ms).")
                                  : PSTR("Vista lenta (una linea por segundo, promedios del ultimo segundo)."));
      break;

    case MSG_ENCABEZADO:
      if (n > 0) return 0;
      p = encabezadoVista(p, vistaRapida);
      break;

    case MSG_PWM_ELEGIDO:
      if (n > 0) return 0;
      p = agregarP(p, PSTR("PWM elegido: "));
      p = agregarNum(p, arg, 0, 0);
      p = agregarP(p, PSTR(" %"));
      break;

    case MSG_ENSAYO_INICIO:
      if (n == 0) {
        p = agregarP(p, PSTR("Motor encendido al "));
        p = agregarNum(p, arg, 0, 0);
        p = agregarP(p, PSTR(" %. Las mediciones empiezan a los 5 s (U: cancelar / terminar)."));
      }
      else if (n == 1) p = agregarP(p, PSTR("Tiempo transcurrido    Velocidad en RPM        Escalon de PWM"));
      else if (n == 2) p = agregarP(p, PSTR("       [ms]         min      avg      max            [%]"));
      else return 0;
      break;

    case MSG_ENSAYO_CANCELADO:
      if (n > 0) return 0;
      p = agregarP(p, PSTR("Ensayo cancelado durante la espera. PWM 0 %."));
      break;

    case MSG_ENSAYO_CORTADO:
      if (n > 0) return 0;
      p = agregarP(p, PSTR("Ensayo cortado al salir del modo ensayo (sin resumen). PWM 0 %."));
      break;

    case MSG_RESUMEN:
      switch (n) {
        case 0: p = agregarP(p, PSTR("------------------ Resumen ------------------")); break;
        case 1: p = agregarP(p, PSTR("PWM del ensayo:          ")); p = agregarNum(p, resPWM, 0, 0); p = agregarP(p, PSTR(" %")); break;
        case 2: p = agregarP(p, PSTR("Duracion medida:         ")); p = agregarFloat(p, resDuracion, 3, 0);
                p = agregarP(p, PSTR(" s (sin la espera inicial)")); break;
        case 3: p = agregarP(p, PSTR("Velocidad promedio:      ")); p = agregarFloat(p, resRPM, 2, 0); p = agregarP(p, PSTR(" RPM")); break;
        case 4: p = agregarP(p, PSTR("Vueltas totales:         ")); p = agregarFloat(p, resVueltas, 3, 0); break;
        case 5: p = agregarP(p, PSTR("Errores de lectura I2C:  ")); p = agregarNum(p, resErrores, 0, 0); break;
        case 6: p = agregarP(p, PSTR("---------------------------------------------")); break;
        default: return 0;
      }
      break;

    default:
      return 0;
  }
  p = finLinea(p);
  return p - b;
}

// ============================ Línea de datos ==========================
// Reserva la línea para la ventana actual. Si la anterior no terminó de salir, se descarta.
bool pedirLinea(uint8_t tipo) {
  if (esperaEncabezado && tipo != TIPO_ENSAYO) return false;
  if (lineaEstado != LINEA_LIBRE) { lineasDescartadas++; return false; }
  lineaTipo = tipo;
  lineaCampo = 0;
  lineaLen = 0;
  lineaEstado = LINEA_ARMANDO;
  return true;
}

char* campoMedido(char* p, float x, uint8_t dec, uint8_t ancho) {  // "---" si la ventana es inválida
  return fila.valida ? agregarFloat(p, x, dec, ancho) : agregarDer(p, PSTR("---"), ancho);
}

// Formatea un campo por vez, para poder repartir la línea entre lecturas.
void formatearCampo() {
  char* p = lineaBuf + lineaLen;
  uint8_t ultimo;
  if (lineaTipo == TIPO_ENSAYO) {   // mismo formato que el main.cpp anterior
    ultimo = 4;
    switch (lineaCampo) {
      case 0: p = agregarNum(p, fila.t, 0, 11); break;
      case 1: p = campoMedido(p, fila.vMin, 1, 12); break;
      case 2: p = campoMedido(p, fila.v, 1, 9); break;
      case 3: p = campoMedido(p, fila.vMax, 1, 9); break;
      case 4: p = agregarNum(p, (int32_t)fila.pwm, 0, 15); break;
    }
  } else {                          // vista rápida o lenta
    ultimo = 11;
    switch (lineaCampo) {
      case 0:  p = agregarNum(p, fila.t, 0, 8); break;
      case 1:  p = agregarNum(p, fila.sp, 0, 6); break;
      case 2:  p = agregarFloat(p, fila.ref, 1, 8); break;
      case 3:  p = campoMedido(p, fila.vMin, 1, 7); break;
      case 4:  p = campoMedido(p, fila.v, 1, 7); break;
      case 5:  p = campoMedido(p, fila.vMax, 1, 7); break;
      case 6:  p = campoMedido(p, fila.v * ML_POR_VUELTA, 1, 8); break;
      case 7:  p = campoMedido(p, fila.e, 1, 7); break;
      case 8:  p = agregarFloat(p, fila.pwm, 1, 7); break;
      case 9:  p = campoMedido(p, fila.p, 2, 7); break;
      case 10: p = agregarFloat(p, fila.i, 2, 7); break;
      case 11: p = campoMedido(p, fila.d, 2, 7); break;
    }
  }
  if (lineaCampo == ultimo) { p = finLinea(p); lineaEstado = LINEA_LISTA; }
  lineaCampo++;
  lineaLen = p - lineaBuf;
}

// ================================ PID =================================
void reiniciarLenta() {
  memset(&lenta, 0, sizeof(lenta));
  lenta.vMin = 1e9;
  lenta.vMax = -1e9;
}

void detenerPID() {
  pidActivo = false;
  integral = 0;
  pwmActual = 0;
  aplicarPWM(0);
  trabadoCont = 0;
  invalidasSeguidas = 0;
}

void reiniciarVentana();

void iniciarPID() {
  float ref = setpoint / ML_POR_VUELTA;
  float u0 = 50.0f + (ref - 130.4f) / 3.33f;
  integral = (u0 - KP*ref) / KI;
  primeraVentana = true;
  ventanasDesdeValida = 1;
  invalidasSeguidas = 0;
  trabadoCont = 0;
  alarma = SIN_ALARMA;
  reiniciarLenta();
  pidActivo = true;
  reiniciarVentana();
  encolarMsg(MSG_PID_ON, (int16_t)(u0 * 10 + 0.5f));
  encolarMsg(MSG_ENCABEZADO);
  esperaEncabezado = true;
}

void alternarPID() {
  if (pidActivo) { detenerPID(); encolarMsg(MSG_PID_OFF); }
  else iniciarPID();
}

// Datos de la ventana para el monitor (solo con el PID andando).
void datosPID(bool valida, float v, float ref, float e, float tP, float tI, float tD) {
  if (vistaRapida) {
    if (!pedirLinea(TIPO_RAPIDA)) return;
    fila.t = nVentana * 10;
    fila.sp = setpoint; fila.ref = ref; fila.valida = valida;
    fila.vMin = vMin; fila.v = v; fila.vMax = vMax; fila.e = e;
    fila.pwm = pwmActual; fila.p = tP; fila.i = tI; fila.d = tD;
    return;
  }
  if (valida) {                     // vista lenta: acumula y promedia cada 100 ventanas
    lenta.sV += v; lenta.sE += e; lenta.sPWM += pwmActual;
    lenta.sP += tP; lenta.sI += tI; lenta.sD += tD;
    if (vMin < lenta.vMin) lenta.vMin = vMin;
    if (vMax > lenta.vMax) lenta.vMax = vMax;
    lenta.n++;
  }
  if (nVentana % 100 != 0) return;
  if (pedirLinea(TIPO_LENTA)) {
    float n = lenta.n;
    fila.t = nVentana / 100;
    fila.sp = setpoint; fila.ref = ref; fila.valida = lenta.n > 0;
    fila.vMin = lenta.vMin; fila.vMax = lenta.vMax;
    fila.v = lenta.sV / n; fila.e = lenta.sE / n;
    fila.pwm = lenta.n ? lenta.sPWM / n : pwmActual;
    fila.p = lenta.sP / n; fila.i = lenta.n ? lenta.sI / n : tI; fila.d = lenta.sD / n;
  }
  reiniciarLenta();
}

void pasoPID(bool valida, float v) {
  if (!pidActivo) return;
  float ref = setpoint / ML_POR_VUELTA;
  float tI = KI * integral;

  if (!valida) {                    // mantiene el PWM y no integra
    ventanasDesdeValida++;
    datosPID(false, 0, ref, 0, 0, tI, 0);
    if (++invalidasSeguidas >= INVALIDAS_MAX) {
      detenerPID();
      alarma = ALARMA_SENSOR;
      encolarMsg(MSG_SENSOR);
    }
    return;
  }

  invalidasSeguidas = 0;
  if (primeraVentana) { vAntPID = v; primeraVentana = false; }
  float e  = ref - v;
  float tP = KP * e;
  float tD = -KD * (v - vAntPID) / (TS * ventanasDesdeValida);  // derivada sobre la medición
  float u  = tP + tI + tD;
  bool satArriba = u > 100.0f, satAbajo = u < 0.0f;
  pwmActual = satArriba ? 100.0f : (satAbajo ? 0.0f : u);
  aplicarPWM(pwmActual);            // antes de imprimir
  if (!((satArriba && e > 0) || (satAbajo && e < 0))) integral += e * TS;   // anti-windup
  vAntPID = v;
  ventanasDesdeValida = 1;

  datosPID(true, v, ref, e, tP, tI, tD);

  if (pwmActual >= TRABADO_PWM && v < TRABADO_RPM) {
    if (++trabadoCont >= TRABADO_VENTANAS) {
      detenerPID();
      alarma = ALARMA_TRABADO;
      encolarMsg(MSG_TRABADO);
    }
  } else trabadoCont = 0;
}

// ============================ Modo ensayo =============================
void pararEnsayo() {
  aplicarPWMEnsayo(0);
  pwmActual = 0;
  ensEstado = ENS_PARADO;
  pwmElegido = 0;
}

void teclaU() {
  switch (ensEstado) {
    case ENS_PARADO:                // arranca: motor encendido, 5 s de espera
      pwmEnsayo = pwmElegido;
      aplicarPWMEnsayo(pwmEnsayo);
      pwmActual = pwmEnsayo;
      ensPedidoFin = false;
      ensEstado = ENS_ESPERA;
      reiniciarVentana();           // t = 0 en la U
      encolarMsg(MSG_ENSAYO_INICIO, pwmEnsayo);
      break;
    case ENS_ESPERA:                // durante la espera: cancela
      pararEnsayo();
      encolarMsg(MSG_ENSAYO_CANCELADO);
      break;
    case ENS_MIDIENDO:              // termina: se aplica al cerrar la ventana
      ensPedidoFin = true;
      break;
  }
}

void pasoEnsayo(bool valida, float v) {
  if (ensEstado == ENS_PARADO) return;
  if (ensEstado == ENS_ESPERA) {
    if (nVentana >= ESPERA_VENTANAS) {
      ensEstado = ENS_MIDIENDO;
      ensCuentas = 0;
      ensTiempo = 0;
      ensErroresIni = erroresI2C;
    }
    return;
  }

  ensCuentas += vCuentas;
  ensTiempo  += vTiempo;
  uint8_t pwmFila = (ensEstado == ENS_MIDIENDO) ? pwmEnsayo : 0;

  if (ensEstado == ENS_MIDIENDO && ensPedidoFin) {      // U: se apaga al final de esta ventana
    aplicarPWMEnsayo(0);
    pwmActual = 0;
    ensEstado = ENS_FRENANDO;
    ensFrenado = 0;
  } else if (ensEstado == ENS_FRENANDO && ++ensFrenado >= FRENADO_VENTANAS) {
    // Vueltas = velocidad promedio x duración (es lo mismo que ensCuentas / 4096)
    resPWM      = pwmEnsayo;
    resDuracion = ensTiempo / 1.0e6f;
    resRPM      = ensTiempo ? SENTIDO * ensCuentas * K_RPM / ensTiempo : 0;
    resVueltas  = resRPM * resDuracion / 60.0f;
    resErrores  = erroresI2C - ensErroresIni;
    pararEnsayo();
    encolarMsg(MSG_RESUMEN);
  }

  if (pedirLinea(TIPO_ENSAYO)) {
    fila.t = nVentana * 10;
    fila.valida = valida;
    fila.vMin = vMin; fila.v = v; fila.vMax = vMax;
    fila.pwm = pwmFila;
  }
}

void alternarModoEnsayo() {
  if (!modoEnsayo) {
    detenerPID();
    modoEnsayo = true;
    pwmElegido = 0;
    ensEstado = ENS_PARADO;
    encolarMsg(MSG_MODO_ENSAYO);
  } else {
    if (ensEstado != ENS_PARADO) { pararEnsayo(); encolarMsg(MSG_ENSAYO_CORTADO); }
    pwmElegido = 0;
    modoEnsayo = false;
    encolarMsg(MSG_MODO_PID);
  }
}

// ============================== Medición ==============================
// La próxima lectura (ya mismo) fija el ángulo inicial y arranca una ventana nueva.
void reiniciarVentana() {
  nLect = 0;
  nVentana = 0;
  vCuentas = 0; vTiempo = 0; vMin = 1e9; vMax = -1e9; vAtrasada = false;
  esReferencia = true;
  tProx = micros();
}

void cerrarVentana() {
  nLect = 0;
  nVentana++;
  if (vAtrasada) ventanasAtrasadas++;
  bool  valida = vTiempo > 0;       // inválida si fallaron las 5 lecturas
  float v = valida ? SENTIDO * vCuentas * K_RPM / vTiempo : 0;

  if (modoEnsayo) pasoEnsayo(valida, v);
  else            pasoPID(valida, v);
  acumularLCD(valida, v);

  vCuentas = 0; vTiempo = 0; vMin = 1e9; vMax = -1e9; vAtrasada = false;
}

void lecturaSensor() {
  uint32_t t = micros();
  if ((int32_t)(t - tProx) > ATRASO_MAX_US) vAtrasada = true;
  tProx += T_LECTURA_US;

  uint16_t ang;
  bool ok = leerAngulo(ang);
  if (!ok) erroresI2C++;

  if (esReferencia) {               // primera lectura después de un reinicio
    if (ok) { angAnt = ang; tAnt = t; esReferencia = false; }
    return;
  }
  if (ok) {
    int16_t d = (int16_t)ang - (int16_t)angAnt;   // giro desde la lectura anterior
    if (d >  2048) d -= 4096;                      // corrige el paso 4095 <-> 0
    if (d < -2048) d += 4096;
    uint32_t dt = t - tAnt;
    float rpm = SENTIDO * d * K_RPM / dt;          // velocidad instantánea (2 ms)
    if (rpm < vMin) vMin = rpm;
    if (rpm > vMax) vMax = rpm;
    vCuentas += d;
    vTiempo  += dt;
    angAnt = ang;
    tAnt   = t;
  }
  if (++nLect >= N_LECTURAS) cerrarVentana();
}

// ======================= Teclado, encoder, pulsador ===================
void terminarS() {
  if (digitosS == 0) { spRechazado = -1; encolarMsg(MSG_SP_MAL); return; }
  if (valorS < SP_MIN || valorS > SP_MAX) { spRechazado = valorS; encolarMsg(MSG_SP_MAL); return; }
  setpoint = valorS;
  encolarMsg(MSG_SP_OK, setpoint);
}

void leerTeclado() {
  if (!Serial.available()) return;
  char c = Serial.read();

  if (leyendoS) {                   // escribiendo el valor de S
    if (c >= '0' && c <= '9') {
      if (digitosS < 6) valorS = valorS * 10 + (c - '0');
      digitosS++;
      return;
    }
    leyendoS = false;
    if (c == '\r' || c == '\n') { terminarS(); return; }
    spRechazado = -2;               // otra tecla antes del Enter: S incompleto
    encolarMsg(MSG_SP_MAL);
  }

  switch (c) {
    case 'S': case 's': if (!modoEnsayo) { leyendoS = true; valorS = 0; digitosS = 0; } break;
    case 'B': case 'b': if (!modoEnsayo) alternarPID(); break;
    case 'V': case 'v':
      if (!modoEnsayo) {
        vistaRapida = !vistaRapida;
        reiniciarLenta();
        encolarMsg(MSG_VISTA);
        if (pidActivo) { encolarMsg(MSG_ENCABEZADO); esperaEncabezado = true; }
      }
      break;
    case 'E': case 'e': alternarModoEnsayo(); break;
    case 'U': case 'u': if (modoEnsayo) teclaU(); break;
    case 'C': case 'c': encolarMsg(MSG_ESTADO); break;
    case '?': encolarMsg(MSG_AYUDA); break;
    case '5': case '6': case '7': case '8':
      if (modoEnsayo && ensEstado == ENS_PARADO) {
        pwmElegido = (c == '5') ? 50 : (c == '6') ? 65 : (c == '7') ? 70 : 80;
        encolarMsg(MSG_PWM_ELEGIDO, pwmElegido);
      }
      break;
  }
}

void aplicarEncoder() {
  uint8_t sreg = SREG;
  cli();
  int8_t pasos = encPasos;
  encPasos = 0;
  SREG = sreg;
  if (modoEnsayo) { encResto = 0; return; }   // en modo ensayo el encoder no hace nada
  encResto += pasos * ENC_SENTIDO;
  int8_t clics = encResto / PASOS_POR_CLICK;
  if (clics == 0) return;
  encResto -= clics * PASOS_POR_CLICK;
  int16_t sp = (int16_t)setpoint + clics * SP_PASO;
  setpoint = constrain(sp, SP_MIN, SP_MAX);
}

void leerPulsador() {
  static bool lecturaAnt = HIGH, estable = HIGH;
  static uint32_t tCambio;
  bool lectura = digitalRead(PIN_ENC_SW);
  uint32_t ahora = millis();
  if (lectura != lecturaAnt) { lecturaAnt = lectura; tCambio = ahora; }
  else if (lectura != estable && ahora - tCambio >= 30) {   // antirrebote de 30 ms
    estable = lectura;
    if (estable == LOW && !modoEnsayo) alternarPID();        // una acción por pulsación
  }
}

// ========================== Tareas de fondo ===========================
// ¿Termina una tarea de 'us' microsegundos antes de la próxima lectura?
bool hayTiempo(int32_t us) {
  return (int32_t)(tProx - micros()) > us;
}

bool tareaLinea() {
  if (lineaEstado == LINEA_LIBRE) return false;
  if (lineaEstado == LINEA_ARMANDO) {
    if (!hayTiempo(T_CAMPO_US)) return false;
    while (lineaEstado == LINEA_ARMANDO && hayTiempo(T_CAMPO_US)) formatearCampo();
    return true;
  }
  if (Serial.availableForWrite() < lineaLen) {   // no entra: se descarta y se cuenta
    lineasDescartadas++;
    lineaEstado = LINEA_LIBRE;
    return true;
  }
  if (!hayTiempo(T_ESCRIBIR_US + lineaLen * T_BYTE_US)) return false;
  Serial.write(lineaBuf, lineaLen);
  lineaEstado = LINEA_LIBRE;
  return true;
}

bool tareaMensaje() {
  if (lineaEstado != LINEA_LIBRE) return false;  // primero las líneas de datos (mantiene el orden)
  if (msgLen == 0) {
    if (colaN == 0 || !hayTiempo(T_MSG_US)) return false;
    msgLen = armarMsg(colaId[colaIni], colaArg[colaIni], msgLinea, msgBuf);
    if (msgLen == 0) {              // terminó el mensaje: pasa al siguiente
      if (colaId[colaIni] == MSG_ENCABEZADO) esperaEncabezado = false;
      colaIni = (colaIni + 1) % COLA_MAX;
      colaN--;
      msgLinea = 0;
    }
    return true;
  }
  if (Serial.availableForWrite() < msgLen) return false;   // espera lugar (no se descarta)
  if (!hayTiempo(T_ESCRIBIR_US + msgLen * T_BYTE_US)) return false;
  Serial.write(msgBuf, msgLen);
  msgLen = 0;
  msgLinea++;
  return true;
}

bool tareaLCD() {
  if (lcdDir == 0) return false;
  if (lcdPaso == 0xFF) {
    if (!lcdPedido || !hayTiempo(T_COMPONER_US)) return false;
    lcdComponer();
    lcdPedido = false;
    lcdPaso = 0;
    return true;
  }
  if (!hayTiempo(T_LCD_US)) return false;
  lcdPasoEnvio();
  return true;
}

// ============================== Programa ==============================
void setup() {
  pinMode(PIN_PWM, OUTPUT);
  aplicarPWM(0);
  pinMode(PIN_ENC_A, INPUT_PULLUP);
  pinMode(PIN_ENC_B, INPUT_PULLUP);
  pinMode(PIN_ENC_SW, INPUT_PULLUP);

  Serial.begin(250000);
  Wire.begin();
  Wire.setClock(100000);            // el PCF8574 del LCD no admite más de 100 kHz
  Wire.setWireTimeout(3000, true);  // evita que el I2C se cuelgue por ruido del motor

  lcdIniciar();

  encEstado = estadoAB();
  PCICR  |= _BV(PCIE2);                       // interrupción por cambio en el puerto D
  PCMSK2 |= _BV(PCINT20) | _BV(PCINT21);      // solo D4 y D5

  reiniciarLenta();
  encolarMsg(MSG_AYUDA);
  encolarMsg(MSG_ESTADO);
  reiniciarVentana();
}

void loop() {
  if ((int32_t)(micros() - tProx) >= 0) {     // lo único crítico: la lectura del sensor
    lecturaSensor();
    return;
  }
  if (!hayTiempo(T_CORTA_US)) return;
  leerTeclado();
  leerPulsador();
  aplicarEncoder();
  if (tareaLinea()) return;                   // como mucho una tarea larga por pasada
  if (tareaMensaje()) return;
  tareaLCD();
}
