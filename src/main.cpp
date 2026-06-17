/* Arquivo: main.cpp
 * Projeto: Aquisição de corrente e curva d proteção de um SEP.
 * Autor: Wirkley S. de Sousa
 * Data: 16/06/2023
 * Descrição: o código lê os dados do sensor de corrente por interrupção, calcula a curva de proteção e envia o sinal de trip.
*/

// --- Bibliotecas ---
#include <Arduino.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include <TrueRMS.h>

// --- Definição dos pinos ---
#define PIN_TESTE         12
#define PIN_TRIP          2
#define PIN_LEITURA_ADC   34

// --- Parâmetros de proteção ---
const float I_PICKUP = 0.3;
const float DIAL_T = 0.5367;
const float K = 13.5;        
const float ALPHA = 1.0;        
const float BETA = 1.0;
const float L = 0.0; 

// --- Variáveis para disparo e contagem de tempo e memoria de corrente anterior ---
bool pickup = false;
unsigned long t;
unsigned long i_rms_anterior;
unsigned long tempo_inicial;

// --- Variaveis da fila e da chamada da ICR ---
hw_timer_t * timer_ICR = NULL;
QueueHandle_t fila_ICR;

// --- Declaração da instância da classe Rms ---
Rms rms;

// --- Variável de contagem para publicação dos dados ---
volatile int cont = 0;
volatile int cont_pub = 0;

void IRAM_ATTR leitura_corrente_bits()
{
  int tensao_pino = analogRead(PIN_LEITURA_ADC);
  xQueueSendFromISR(fila_ICR, &tensao_pino, NULL);
}

void setup()
{
  Serial.begin(9600);

  fila_ICR = xQueueCreate(1, sizeof(int));

  timer_ICR = timerBegin(0, 80, true);
  timerAttachInterrupt(timer_ICR, &leitura_corrente_bits, true);
  timerAlarmWrite(timer_ICR, 100, true);
  timerAlarmEnable(timer_ICR);

  pinMode(PIN_LEITURA_ADC, INPUT);
  pinMode(PIN_TRIP, OUTPUT);
  digitalWrite(PIN_TRIP, LOW);
  
  rms.begin(3.9, 100, ADC_12BIT, BLR_OFF, CNT_SCAN);
  
  rms.start();

  ledcSetup(1, 10, 8);
  ledcAttachPin(PIN_TESTE, 1);
  ledcWrite(1, 128);
}

void init_cont(){
  tempo_inicial = millis();
  pickup = true;
}

void cancel_cont(){
  tempo_inicial = 0;
  pickup = false;
}

void protecao(float I_RMS){
  if (!pickup && I_RMS >= I_PICKUP){
    t = DIAL_T * ( K / (pow(I_RMS / I_PICKUP, ALPHA) - BETA) - L); 
    i_rms_anterior = I_RMS;
    init_cont();
  }
  else if (pickup && I_RMS > i_rms_anterior){
    t = DIAL_T * ( K / (pow(I_RMS / I_PICKUP, ALPHA) - BETA) - L);
  }
  else if (pickup && I_RMS < I_PICKUP){
    cancel_cont();
  }
  
}


void loop()
{
  int v_p;
  if (pickup && millis() - tempo_inicial >= t) {
    digitalWrite(PIN_TESTE, HIGH);
    cancel_cont();
  }

  
  if (xQueueReceive(fila_ICR, &v_p, portMAX_DELAY) == pdTRUE) {
    rms.update(v_p);
    cont++;
    if (cont == 1000) {
      rms.publish();
      protecao(rms.rmsVal);
      cont = 0;
      cont_pub++;
    }
    if (cont_pub == 10) {
      Serial.print("RMS: ");
      Serial.println(rms.rmsVal);
      cont_pub = 0;
    }
  }
}

