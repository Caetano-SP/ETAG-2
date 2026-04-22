#include <Wire.h>
#include "Adafruit_TCS34725.h"

// --- Definições de Pinos ---
#define LED_R11_PIN 2
#define LED_G_PIN   4
#define LED_R_PIN   3
#define FIMDECURSO_PIN 1

// --- Sensor de cor ---
Adafruit_TCS34725 tcs = Adafruit_TCS34725(TCS34725_INTEGRATIONTIME_24MS, TCS34725_GAIN_60X);

// --- Parâmetros da Média Móvel ---
#define N 50
int bufferR[N];
int originalR = 0, mediaR = 0;
int limiar = 0;

// --- Estados do Sistema ---
bool ledR11 = false, ledG = false, ledR = false;
bool fimdecurso    = false;
bool cicloPausado  = false;
bool laserAnterior = false;
bool avisoAtivo    = false;

unsigned long tempoLed = 0;
unsigned long tempoEspera = 0;
unsigned long tempoLedR = 0;
unsigned long tempoPisca = 0;
unsigned long tempoAguardar = 0;

bool piscando = false, aguardando = false;
int estadoPisca = 0;

const unsigned long TEMPO_ATIVACAO_MS = 200;
const unsigned long TEMPO_PISCA_MS = 100;
const unsigned long TEMPO_LED_R_MS = 2000;
const unsigned long TEMPO_AGUARDO_MIN = 500;
const unsigned long TEMPO_AGUARDO_MAX = 4500;
const unsigned long TEMPO_LED_DESLIGA = 500;
// ----------------- parametros DETEÇÃO -----------------
const float EMA_ALPHA = 0.50f;
const int   MIN_DELTA_ABS = 5;
const float PROPORTIONAL_TOL = 0.40f;
const float LASER_DOMINANCE = 1.08f;
const int   REQUIRED_COUNT_EVENT = 1;
const unsigned long EVENT_HOLD_MS = 50;

float emaR = 0.0f, emaG = 0.0f;
bool emaInitialized = false;

static int consecEventCount = 0;
static unsigned long lastEventTime = 0;

enum DetResult { DET_NONE = 0, DET_LANTERNA = 1, DET_LASER = 2 };
// --- Aviso de inatividade no modo normal ---
unsigned long ultimoLaserDetectado = 0;  
const unsigned long TEMPO_AVISO_NORMAL = 60000UL; // 10 minutos = 600000 ms
bool avisoPendente = false;
unsigned long tempoBeep = 0;
int etapaBeep = 0;



const unsigned long DUR_BEEP_MS = 500;   // duração de cada beep
const unsigned long PAUSA_ENTRE_BEEPS_MS = 100; // pausa entre os dois beeps


// --- Função de Média Móvel com Filtro ---
int media_movel_filtrada(int novoValor) {
  // Shift buffer
  for (int i = N - 1; i > 0; i--) {
    bufferR[i] = bufferR[i - 1];
  }
  bufferR[0] = novoValor;

  long soma = 0;
  for (int i = 0; i < N; i++) {
    soma += bufferR[i];
  }
  return soma / N;
}
static bool proporcional(float a, float b, float tol) {
  float ma = fabs(a), mb = fabs(b);
  float mx = (ma > mb) ? ma : mb;
  float mn = (ma > mb) ? mb : ma;
  if (mx == 0.0f) return true;
  float ratio = mn / mx;
  return (ratio >= (1.0f - tol));
}

DetResult detect_laser_vs_lantern(uint16_t R_u, uint16_t G_u, uint16_t limiar) {
  // inicializa EMA na primeira chamada
  if (!emaInitialized) {
    emaR = (float)R_u;
    emaG = (float)G_u;

    emaInitialized = true;
    consecEventCount = 0;
    lastEventTime = millis();
    return DET_NONE;
  }

  // atualiza EMA (baseline)
  emaR = EMA_ALPHA * (float)R_u + (1.0f - EMA_ALPHA) * emaR;
  emaG = EMA_ALPHA * (float)G_u + (1.0f - EMA_ALPHA) * emaG;
  

  // deltas
  float dR = (float)R_u - emaR;
  float dG = (float)G_u - emaG;
  

  // regra 0: delta mínimo em R
  if (dR < (float)MIN_DELTA_ABS) { consecEventCount = 0; return DET_NONE; }

  // regra 1: se dR,dG,dB sobem proporcionais -> lanterna
  bool propRG = proporcional(dR, dG, PROPORTIONAL_TOL);
  if (propRG &&  dG > 0.0f ) {
    unsigned long now = millis();
    if (now - lastEventTime > EVENT_HOLD_MS) consecEventCount = 1; else consecEventCount++;
    lastEventTime = now;
    if (consecEventCount >= REQUIRED_COUNT_EVENT) { consecEventCount = 0; return DET_LANTERNA; }
    else return DET_NONE;
  }

  // regra 2: R domina (dR >> dG,dB) e R ultrapassa limiar -> laser
  float maxOther = (dG) ;
  if (maxOther < 0.0f) maxOther = 0.0f;
  if ( ((dR > LASER_DOMINANCE * maxOther) || (dR > maxOther + (float)MIN_DELTA_ABS)) && ((int)R_u > (int)limiar) ) {
    unsigned long now = millis();
    if (now - lastEventTime > EVENT_HOLD_MS) consecEventCount = 1; else consecEventCount++;
    lastEventTime = now;
    if (consecEventCount >= REQUIRED_COUNT_EVENT) { consecEventCount = 0; return DET_LASER; }
    else return DET_NONE;
  }

  // nenhum critério satisfeito
  consecEventCount = 0;
  return DET_NONE;
}



void setup() {
  pinMode(LED_R11_PIN, OUTPUT);
  pinMode(LED_G_PIN, OUTPUT);
  pinMode(LED_R_PIN, OUTPUT);
  pinMode(FIMDECURSO_PIN, INPUT_PULLUP);

  // Inicializa I2C e sensor
  Wire.begin();

  if (!tcs.begin()) {
    // Se falhar, fica preso aqui (pode adaptar)
    while (1);
  }

  
  uint16_t r, g, b, c;
  for (int i = 0; i < N; i++) {
    tcs.getRawData(&r, &g, &b, &c);
    bufferR[i] = r;
    delay(5); // Pequeno atraso para estabilidade
  }
}

void loop() {
  uint16_t r, g, b, c;
  tcs.getRawData(&r, &g, &b, &c);
  originalR = r;

  fimdecurso = digitalRead(FIMDECURSO_PIN) == LOW;
  mediaR = media_movel_filtrada(originalR);

  limiar = mediaR + 5; 

DetResult resultado = detect_laser_vs_lantern(originalR, g, limiar);
bool laserDetectado = (resultado == DET_LASER);

if (laserDetectado) {
    ultimoLaserDetectado = millis();
}

// Agendar aviso somente no modo normal
if (!avisoPendente && !fimdecurso && (millis() - ultimoLaserDetectado >= TEMPO_AVISO_NORMAL)) {
    avisoPendente = true;
    etapaBeep = 0;
}



  if (!fimdecurso) {
    modo_normal(laserDetectado);
  } else {
    modo_fimdecurso(laserDetectado);
  }

if (!fimdecurso && avisoPendente) {
    beep_aviso_normal();
}


  digitalWrite(LED_R11_PIN, ledR11);
  digitalWrite(LED_G_PIN, ledG);
  digitalWrite(LED_R_PIN, ledR);

  laserAnterior = laserDetectado;

}

void modo_normal(bool detectado) {
  if(!avisoAtivo){
    ledR = false ;
  }  if (detectado && !laserAnterior) {
    ledG = true;
    ledR11 = true;
    tempoLed = millis();
  }
  if (ledG && millis() - tempoLed >= TEMPO_ATIVACAO_MS) {
    ledG = false;
    ledR11 = false;
  }
}

void modo_fimdecurso(bool detectado) {
  if (!cicloPausado && !ledG && !ledR && !ledR11 && !aguardando) {
    ledR = true;
    tempoLedR = millis();
    piscando = true;
    estadoPisca = 0;
    tempoPisca = millis();
  }

  piscar_ledR11();

  if (ledR && millis() - tempoLedR >= TEMPO_LED_R_MS) {
    ledR = false;
    aguardando = true;
    tempoAguardar = millis() + random(TEMPO_AGUARDO_MIN, TEMPO_AGUARDO_MAX);
  }

  if (aguardando && millis() >= tempoAguardar) {
    aguardando = false;
  }

  if (detectado && !cicloPausado && !ledG && ledR && !ledR11 && !aguardando && !piscando) {
    ledR = false;
    ledG = true;
    ledR11 = true;
    tempoLed = millis();
    tempoEspera = millis() + random(TEMPO_AGUARDO_MIN, TEMPO_AGUARDO_MAX);
    cicloPausado = true;
  }

  if (ledG && millis() - tempoLed >= TEMPO_LED_DESLIGA) {
    ledG = false;
    ledR11 = false;
  }

  if (cicloPausado && millis() >= tempoEspera && !ledG && !ledR && !ledR11) {
    cicloPausado = false;
  }
}
void beep_aviso_normal() {
    switch (etapaBeep) {

      case 0: // BEEP 1
        avisoAtivo    = true;
        ledR11        = true; 
        ledR          = true; 
        tempoBeep = millis();
        etapaBeep        = 1;
      break;

      case 1: // Final BEEP 1
        if (millis() - tempoBeep >= DUR_BEEP_MS) {
            
    ledR = false;
    ledR11 = false;  // led off
            tempoBeep = millis();
            etapaBeep = 2;
        }
      break;

      case 2: // Pausa entre os beeps
        if (millis() - tempoBeep >= PAUSA_ENTRE_BEEPS_MS) {
            
    ledR = true;
    ledR11 = true; // BEEP 2
            tempoBeep = millis();
            etapaBeep = 3;
        }
      break;

      case 3: // Final BEEP 2
        if (millis() - tempoBeep >= DUR_BEEP_MS) { 
            ledR = false;
            ledR11 = false;  // led off
            avisoAtivo = false;
            ultimoLaserDetectado = millis(); 
            avisoPendente = false;
            etapaBeep = 0;
        }
      break;
    }
}



void piscar_ledR11() {
  if (piscando) {
    if (estadoPisca < 4) {
      if (millis() - tempoPisca >= TEMPO_PISCA_MS) {
        ledR11 = !ledR11;
        tempoPisca = millis();
        estadoPisca++;
      }
    } else {
      piscando = false;
      ledR11 = false;
    }
  }
}
