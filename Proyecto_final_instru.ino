#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Keypad.h>
#include <EEPROM.h>

LiquidCrystal_I2C pantalla(0x27, 16, 2);

// ── Teclado ──────────────────────────────────────────────
const byte FILAS = 4;
const byte COLUMNAS = 4;

char teclas[FILAS][COLUMNAS] = {
  {'1','2','3','A'},
  {'4','5','6','B'},
  {'7','8','9','C'},
  {'*','0','#','D'}
};

byte pinesFilas[FILAS]       = {9, 8, 7, 6};
byte pinesColumnas[COLUMNAS] = {5, 4, 3, 2};

Keypad teclado = Keypad(makeKeymap(teclas), pinesFilas, pinesColumnas, FILAS, COLUMNAS);

// ── Pines ─────────────────────────────────────────────────
const int PIN_SSR1 = 10;
const int PIN_SSR2 = 11;
const int PIN_TRIG = 12;
const int PIN_ECHO = 13;

// ── Parámetros de control ─────────────────────────────────
float Ts              = 33.0;   // °C — umbral velocidad alta
float Ti              = 28.0;   // °C — umbral velocidad baja
unsigned long retardoVelocidad = 30000;
unsigned long retardoApagadoSnooze = 15000; // Variable modificable (por defecto 15s)

const int dirTs             = 0;
const int dirTi             = 4;
const int dirRetardo        = 8;
const int dirSnooze         = 12; // Nueva dirección en la EEPROM

// ── Histéresis y filtro ───────────────────────────────────
const float HIST  = 2.5;    // °C zona muerta alrededor de Ti (+-2.5)

// ── Estado del sistema ────────────────────────────────────
enum EstadoSistema { ESPERA_PERSONA, LISTO_PARA_FUNCIONAR, ACTIVO, RETARDO_APAGADO };
EstadoSistema estadoSistema = ESPERA_PERSONA;

// ── Sensor ultrasónico ────────────────────────────────────
const float DIST_DETECCION_CM     = 80.0;
const unsigned long TIEMPO_PRESENCIA_MS = 3000; // 3 segundos
unsigned long tiempoInicioPresencia = 0;
bool personaDetectada = false;

// ── Temporizador de Apagado Suave (Snooze) ────────────────
unsigned long tiempoInicioRetardoApagado = 0;

// ── Temperatura ───────────────────────────────────────────
float temperaturaActual   = 0.0;
float temperaturaFiltrada = 0.0;
bool  filtroInicializado  = false;

// ── Control ventilador ────────────────────────────────────
int  velocidadActual = 0;
unsigned long tiempoEnVel1   = 0;
bool  enVel1         = false;
const unsigned long TIMEOUT_V1_MS = 10000;

// ── Teclado / ajustes ─────────────────────────────────────
String entradaTeclado = "";
bool ajustandoTs      = false;
bool ajustandoTi      = false;
bool ajustandoRetardo = false;
bool ajustandoSnooze  = false; // Nueva bandera de ajuste
unsigned long ultimaTecla = 0;
bool mostrarAjustes       = false;

// ── Prototipos ────────────────────────────────────────────
float medirDistanciaCm();
void  gestionarPresencia();
void  manejarTeclado(char tecla);
void  iniciarAjuste(bool *ajustando, const char *parametro);
void  mostrarEntrada();
void  finalizarAjuste();
void  cancelarAjuste();
void  reiniciarAjustes();
void  mostrarMensaje(String mensaje);
bool  esDigito(char tecla);
float leerTemperatura();
void  controlarVentilador();
void  actualizarPantalla();
void  setVelocidad(int nivel);

// ═════════════════════════════════════════════════════════
void setup() {
  pinMode(PIN_SSR1, OUTPUT);
  pinMode(PIN_SSR2, OUTPUT);
  digitalWrite(PIN_SSR1, LOW);
  digitalWrite(PIN_SSR2, LOW);

  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);

  Serial.begin(9600);
  analogReference(INTERNAL); 

  pantalla.init();
  pantalla.backlight();

  EEPROM.get(dirTs,             Ts);
  EEPROM.get(dirTi,             Ti);
  EEPROM.get(dirRetardo,        retardoVelocidad);
  EEPROM.get(dirSnooze,         retardoApagadoSnooze); // Leer de la EEPROM

  if (isnan(Ts) || Ts < 20.0 || Ts > 50.0)                  Ts = 33.0;
  if (isnan(Ti) || Ti <  0.0 || Ti > 40.0)                  Ti = 28.0;
  if (retardoVelocidad < 1000 || retardoVelocidad > 120000) retardoVelocidad = 30000;
  if (retardoApagadoSnooze < 1000 || retardoApagadoSnooze > 300000) retardoApagadoSnooze = 15000; // Límites entre 1s y 5min

  // Llenado inicial del ADC para lecturas estables
  for (int i = 0; i < 15; i++) { analogRead(A0); delay(10); }

  temperaturaFiltrada = leerTemperatura();
  filtroInicializado  = true;
  temperaturaActual   = temperaturaFiltrada;

  pantalla.clear();
  pantalla.print("Esperando...");
}

// ═════════════════════════════════════════════════════════
void loop() {
  char tecla = teclado.getKey();

  if (tecla) {
    ultimaTecla    = millis();
    mostrarAjustes = true;

    if (estadoSistema == LISTO_PARA_FUNCIONAR && tecla == '*') {
      estadoSistema  = ACTIVO;
      mostrarAjustes = false;
      mostrarMensaje("Sistema ACTIVO");
      return;
    }

    if (estadoSistema == ACTIVO || estadoSistema == RETARDO_APAGADO) {
      manejarTeclado(tecla);
    }
  }

  if (millis() - ultimaTecla > 5000) mostrarAjustes = false;

  static unsigned long ultimaActualizacion = 0;
  if (millis() - ultimaActualizacion >= 1000) {
    ultimaActualizacion = millis();

    temperaturaActual = leerTemperatura();

    if (estadoSistema == ACTIVO || estadoSistema == RETARDO_APAGADO) {
      controlarVentilador();
    } else {
      setVelocidad(0);
      velocidadActual = 0;
    }

    gestionarPresencia();
    actualizarPantalla();
  }

  delay(50);
}

// ══════════════ SENSOR ULTRASÓNICO ═══════════════════════

float medirDistanciaCm() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);

  long duracion = pulseIn(PIN_ECHO, HIGH, 30000);
  if (duracion == 0) return 999.0;
  return duracion * 0.0343 / 2.0;
}

void gestionarPresencia() {
  float dist     = medirDistanciaCm();
  bool  hayPersona = (dist <= DIST_DETECCION_CM);

  if (estadoSistema == ACTIVO) {
    if (!hayPersona) {
      estadoSistema = RETARDO_APAGADO;
      tiempoInicioRetardoApagado = millis();
      Serial.println("-> Persona ausente. Iniciando retardo...");
    }
    return;
  }

  if (estadoSistema == RETARDO_APAGADO) {
    if (hayPersona) {
      estadoSistema = ACTIVO;
      Serial.println("-> Persona regresó. Retardo cancelado.");
    } else {
      // Compara con la variable dinámica en lugar de la constante fija
      if (millis() - tiempoInicioRetardoApagado >= retardoApagadoSnooze) {
        estadoSistema = ESPERA_PERSONA;
        personaDetectada = false;
        tiempoInicioPresencia = 0;
        Serial.println("-> Tiempo agotado. Volviendo a ESPERA_PERSONA.");
      }
    }
    return;
  }

  if (hayPersona) {
    if (!personaDetectada) {
      personaDetectada      = true;
      tiempoInicioPresencia = millis();
    } else {
      if (estadoSistema == ESPERA_PERSONA &&
          millis() - tiempoInicioPresencia >= TIEMPO_PRESENCIA_MS) {
        estadoSistema = LISTO_PARA_FUNCIONAR;
      }
    }
  } else {
    personaDetectada      = false;
    tiempoInicioPresencia = 0;
    if (estadoSistema == LISTO_PARA_FUNCIONAR) {
      estadoSistema = ESPERA_PERSONA;
    }
  }
}

// ══════════════ TEMPERATURA OPTIMIZADA ═══════════════════

float leerTemperatura() {
  analogRead(A0); 
  delayMicroseconds(100); 

  float suma = 0;
  for (int i = 0; i < 50; i++) {
    suma += analogRead(A0);
    delayMicroseconds(300); 
  }
  float tempCruda = (suma / 50.0) * (1.1 / 1023.0) * 100.0;

  const float ALPHA_FILTRO = 0.05; 

  if (!filtroInicializado) {
    temperaturaFiltrada = tempCruda;
    filtroInicializado  = true;
  } else {
    temperaturaFiltrada = (1.0 - ALPHA_FILTRO) * temperaturaFiltrada + ALPHA_FILTRO * tempCruda;
  }

  Serial.print("Cruda: ");  Serial.print(tempCruda, 2);
  Serial.print("C  Fil: "); Serial.print(temperaturaFiltrada, 2);
  Serial.print("C  V:");
  Serial.println(velocidadActual == 0 ? "OFF" : velocidadActual == 1 ? "BAJA" : "ALTA");

  return temperaturaFiltrada;
}

// ══════════════ CONTROL DE VENTILADOR ════════════════════

void controlarVentilador() {
  int nuevaVelocidad = velocidadActual;

  if (temperaturaActual <= 25.0) {
    nuevaVelocidad = 0;
    enVel1 = false;
  }
  else if (temperaturaActual >= Ts) {
    nuevaVelocidad = 2;
    enVel1 = false;
  }
  else if (temperaturaActual >= (Ti + HIST)) {
    if (velocidadActual != 1 && velocidadActual != 2) {
      nuevaVelocidad = 1;
      tiempoEnVel1   = millis();
      enVel1         = true;
    } else if (velocidadActual == 1) {
      if (enVel1 && millis() - tiempoEnVel1 >= TIMEOUT_V1_MS) {
        nuevaVelocidad = 2;
        enVel1 = false;
        Serial.println(">>> Timeout V1: escalando a V2");
      }
    }
  }
  else if (temperaturaActual >= (Ti - HIST)) {
    if (velocidadActual == 2) {
      nuevaVelocidad = 1;
      tiempoEnVel1   = millis();
      enVel1         = true;
    }
  }
  else {
    nuevaVelocidad = 0;
    enVel1 = false;
  }

  if (nuevaVelocidad != velocidadActual) {
    velocidadActual = nuevaVelocidad;
    setVelocidad(velocidadActual);
  }
}

// ══════════════ HARDWARE SSR ══════════════════════════════

void setVelocidad(int nivel) {
  digitalWrite(PIN_SSR1, LOW);
  digitalWrite(PIN_SSR2, LOW);
  delay(50); 

  switch (nivel) {
    case 1: digitalWrite(PIN_SSR1, HIGH); break;
    case 2: digitalWrite(PIN_SSR2, HIGH); break;
    default: break;
  }
}

// ══════════════ PANTALLA ══════════════════════════════════

void actualizarPantalla() {
  pantalla.clear();

  if (estadoSistema == ESPERA_PERSONA) {
    pantalla.setCursor(0, 0);
    pantalla.print("Esperando...");
    if (personaDetectada) {
      unsigned long elapsed = (millis() - tiempoInicioPresencia) / 1000;
      pantalla.setCursor(0, 1);
      pantalla.print("Detec: ");
      pantalla.print(elapsed);
      pantalla.print("s / 3s");
    }
    return;
  }

  if (estadoSistema == LISTO_PARA_FUNCIONAR) {
    pantalla.setCursor(0, 0);
    pantalla.print("LISTO PARA");
    pantalla.setCursor(0, 1);
    pantalla.print("FUNCIONAR [*]");
    return;
  }

  if (mostrarAjustes) {
    pantalla.setCursor(0, 0);
    pantalla.print("Ajustando ");
    pantalla.print(ajustandoTs ? "TS" : ajustandoTi ? "TI" : ajustandoRetardo ? "RET" : "SNZ");
    pantalla.setCursor(0, 1);
    pantalla.print("Valor: " + entradaTeclado);
  } else {
    pantalla.setCursor(0, 0);
    if (estadoSistema == RETARDO_APAGADO) {
      unsigned long tiempoRestante = (retardoApagadoSnooze - (millis() - tiempoInicioRetardoApagado)) / 1000;
      pantalla.print("Snooze:");
      pantalla.print(tiempoRestante);
      pantalla.print("s ");
    } else {
      pantalla.print("T:");
      pantalla.print(temperaturaActual, 1);
      pantalla.print("C ");
    }
    
    if      (velocidadActual == 0) pantalla.print("V:OFF");
    else if (velocidadActual == 1) pantalla.print("V:BAJA");
    else                           pantalla.print("V:ALTA");

    pantalla.setCursor(0, 1);
    pantalla.print("TS:");
    pantalla.print(Ts, 1);
    pantalla.print(" TI:"); 
    pantalla.print(Ti, 1);
  }
}

// ── Teclado / ajustes ─────────────────────────────────────

void manejarTeclado(char tecla) {
  if (tecla == 'A') {
    iniciarAjuste(&ajustandoTs, "TS");
  } else if (tecla == 'B') {
    iniciarAjuste(&ajustandoTi, "TI");
  } else if (tecla == 'C') {
    iniciarAjuste(&ajustandoRetardo, "RETARDO");
  } else if (tecla == 'D') {
    iniciarAjuste(&ajustandoSnooze, "SNOOZE"); // Activar ajuste con letra D
  } else if ((ajustandoTs || ajustandoTi || ajustandoRetardo || ajustandoSnooze) && esDigito(tecla)) {
    entradaTeclado += tecla;
    mostrarEntrada();
  } else if ((ajustandoTs || ajustandoTi || ajustandoRetardo || ajustandoSnooze) && tecla == '#') {
    finalizarAjuste();
  } else if ((ajustandoTs || ajustandoTi || ajustandoRetardo || ajustandoSnooze) && tecla == '*') {
    cancelarAjuste();
  }
}

void iniciarAjuste(bool *ajustando, const char *parametro) {
  // Resetear cualquier otro ajuste activo antes de iniciar uno nuevo
  reiniciarAjustes();
  *ajustando     = true;
  entradaTeclado = "";
  pantalla.clear();
  pantalla.print("Ajustar " + String(parametro));
  pantalla.setCursor(0, 1);
  pantalla.print("Valor:");
}

void mostrarEntrada() {
  pantalla.setCursor(7, 1);
  pantalla.print("     ");
  pantalla.setCursor(7, 1);
  pantalla.print(entradaTeclado);
}

void finalizarAjuste() {
  if (entradaTeclado.length() > 0) {
    float nuevoValor = entradaTeclado.toFloat();

    if (ajustandoTs && nuevoValor > Ti && nuevoValor <= 50.0) {
      Ts = nuevoValor;
      EEPROM.put(dirTs, Ts);
      mostrarMensaje("TS: " + String(Ts, 1) + "C");
    } else if (ajustandoTi && nuevoValor < Ts && nuevoValor >= 0.0) {
      Ti = nuevoValor;
      EEPROM.put(dirTi, Ti);
      mostrarMensaje("TI: " + String(Ti, 1) + "C");
    } else if (ajustandoRetardo) {
      retardoVelocidad = (unsigned long)(nuevoValor * 1000);
      EEPROM.put(dirRetardo, retardoVelocidad);
      mostrarMensaje("Retardo: " + String(retardoVelocidad / 1000) + "s");
    } else if (ajustandoSnooze) {
      // Guardar el nuevo tiempo de Snooze convertido a milisegundos
      retardoApagadoSnooze = (unsigned long)(nuevoValor * 1000);
      EEPROM.put(dirSnooze, retardoApagadoSnooze);
      mostrarMensaje("Snooze: " + String(retardoApagadoSnooze / 1000) + "s");
    } else {
      mostrarMensaje("Error: Invalido");
    }
  }
  reiniciarAjustes();
}

void cancelarAjuste() {
  mostrarMensaje("Cancelado");
  reiniciarAjustes();
}

void reiniciarAjustes() {
  ajustandoTs      = false;
  ajustandoTi      = false;
  ajustandoRetardo = false;
  ajustandoSnooze  = false;
  entradaTeclado   = "";
}

void mostrarMensaje(String mensaje) {
  pantalla.clear();
  pantalla.print(mensaje);
  delay(2000);
  actualizarPantalla();
}

bool esDigito(char tecla) {
  return tecla >= '0' && tecla <= '9';
}