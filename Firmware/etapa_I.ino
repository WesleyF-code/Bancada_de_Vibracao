#include <Wire.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <arduinoFFT.h>
#include <math.h>
#include <string.h>
#include <ctype.h>
#include <stdlib.h>
#include "esp_timer.h"

// =====================================================
// ETAPA I - FFT DO DESLOCAMENTO + DECISAO DE RESSONANCIA
//           + DUAL-CORE (FreeRTOS)
// ESP32 DevKit | base: etapa_H.ino (mantida intacta)
// MPU1 = mesa (0x68) | MPU2 = placa em teste / DUT (0x69)
// Motor DC via L298N: ENA=25, IN1=26, IN2=27 | I2C SDA=21 SCL=22
//
// Fluxo por bloco:  aquisicao (core 0) -> fila -> filtro -> FFT da
//   aceleracao -> deslocamento X(f) = -A(f)/(2*pi*f)^2 -> pico de |X1|
//   -> amplitudes X1, X2 -> transmissibilidade T = |X2|/|X1|  (core 1)
//
// Core 0: tarefaControle  = temporizacao Fs (esp_timer), leitura dos MPUs,
//         motor/PWM, maquina de estados do SWEEP, comandos BLE/Serial,
//         SENSORS/STREAM. (a pilha BLE do ESP32 tambem roda no core 0)
// Core 1: tarefaProcessamento = filtro, deslocamento, FFT, resultado por
//         bloco, resultado por ponto, decisao final e envio.
//
// IMPORTANTE: "frequencia" do SWEEP continua sendo a referencia de comando
// PWM (FATOR_PWM 2,55). A Etapa I passa a MEDIR a frequencia de excitacao
// (pico do espectro de deslocamento da mesa) e usa essa medida na decisao.
// =====================================================

// -------------------- BLE ----------------------------
#define SERVICE_UUID           "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHARACTERISTIC_UUID_RX "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHARACTERISTIC_UUID_TX "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

BLECharacteristic *pTxCharacteristic = nullptr;
volatile bool dispositivoConectado = false;
volatile bool desconexaoBLE = false;
SemaphoreHandle_t mutexBLE = nullptr;

// -------------------- MOTOR --------------------------
#define ENA 25
#define IN1 26
#define IN2 27
#define PWM_FREQUENCY 5000
#define PWM_RESOLUTION 8
#define FREQUENCIA_MAXIMA 100.0f
#define FATOR_PWM 2.55f

int pwmAtual = 0;
float frequenciaAtual = 0.0f;
bool motorLigado = false;

// -------------------- I2C / MPUs ---------------------
#define SDA_PIN 21
#define SCL_PIN 22
#define MPU1_ADDR 0x68
#define MPU2_ADDR 0x69

// Faixa do acelerometro: +/-16 g (0x1C = 0x18; 2048 LSB/g).
// Motivo: com e = 0,5 mm a aceleracao da mesa e e*(2*pi*f)^2:
//   2 g ja satura em ~31 Hz; 16 g satura em ~89 Hz (ver setup()).
#define ACCEL_CONFIG_VAL 0x18
#define ACCEL_LSB_POR_G  2048.0f
// Filtro interno (DLPF) do sensor, antes da amostragem (anti-aliasing):
//   MPU6050 -> reg 0x1A = 0x02 (aceleracao ~94 Hz)
//   MPU9250/9255/6500 -> reg 0x1D = 0x02 (aceleracao ~92 Hz)
// PROVISORIO: o mesmo filtro nos dois sensores se cancela em T = X2/X1,
// mas atenua a amplitude absoluta (mm) perto de 100 Hz.
#define MPU_DLPF_VAL 0x02
#define RAW_SATURACAO 32700

struct LeituraAccel {
  float ax = 0.0f, ay = 0.0f, az = 0.0f;
  int16_t rawZ = 0;
};
LeituraAccel mpu1, mpu2;
bool mpu1Disponivel = false;
bool mpu2Disponivel = false;
uint8_t whoAmI1 = 0, whoAmI2 = 0;

bool transmitirSensores = false;
uint32_t ultimoEnvioStream = 0;
#define INTERVALO_STREAM_MS 100UL

// -------------------- AQUISICAO ----------------------
// Etapa H usava Fs=100 Hz -> Nyquist 50 Hz: pontos 55..100 Hz do sweep
// eram aliasados. Etapa I: Fs=500 Hz (Nyquist 250 Hz), N=512.
// PROVISORIO: validar na bancada (contador de atrasos deve ficar ~0).
#define SAMPLE_RATE       500.0
#define NUM_SAMPLES       512
#define SAMPLE_PERIOD_US  2000ULL
#define DF_HZ             (SAMPLE_RATE / NUM_SAMPLES)   // 0,977 Hz
#define FILTER_CUTOFF     150.0f  // PROVISORIO: passa-baixa digital (1a ordem)
#define F_HP_DESLOC       5.0f    // PROVISORIO: bins abaixo disto sao zerados
#define F_MAX_ANALISE     (0.8 * SAMPLE_RATE / 2.0)    // 200 Hz
#define G_MS2             9.80665

// -------------------- SWEEP --------------------------
enum EstadoSweep : uint8_t { SWEEP_PARADO, SWEEP_ESTABILIZANDO, SWEEP_MEDINDO };
volatile EstadoSweep estadoSweep = SWEEP_PARADO;

float sweepInicioHz = 10.0f;
float sweepFimHz = 100.0f;
float sweepPassoHz = 5.0f;
float sweepFrequenciaPonto = 10.0f;
int16_t sweepIndicePonto = 0;
uint32_t sweepEstabilizacaoMs = 2000UL;
uint8_t sweepBlocosPorPonto = 3;
uint8_t sweepBlocosColetados = 0;
uint32_t sweepPrazoEstabilizacao = 0;

#define MAX_PONTOS 101
// Excentricidade do came (amplitude teorica do garfo escoces) - dado do projeto.
#define EXCENTRICIDADE_MM 0.5f
// PROVISORIO: amplitude minima da mesa para o ponto entrar na decisao (10% de e).
#define X1_MIN_MM 0.05f

// -------------------- BLOCO PASSADO ENTRE OS CORES ----
enum TipoBloco : uint8_t { BLOCO_DADOS, BLOCO_INICIO_SWEEP, BLOCO_FIM_SWEEP };

struct Bloco {
  uint8_t tipo;
  uint32_t numero;
  int16_t ponto;          // -1 = fora da medicao do sweep
  uint8_t blocoNoPonto;
  float fCmd;
  uint16_t sat1, sat2;    // amostras saturadas no bloco
  // configuracao (so em BLOCO_INICIO_SWEEP) / motivo (BLOCO_FIM_SWEEP)
  float cfgInicio, cfgFim, cfgPasso;
  uint8_t cfgBlocos;
  bool concluido;
  float z1[NUM_SAMPLES];  // eixo Z bruto, em g
  float z2[NUM_SAMPLES];
};

struct ResultadoBloco {
  double rmsA1, rmsA2;   // RMS da aceleracao (g), como na Etapa H
  float fExc;            // frequencia de excitacao medida (pico de |X1|), Hz
  float x1mm, x2mm;      // amplitude de deslocamento (pico) na fExc, mm
  float T;               // transmissibilidade |X2|/|X1|
  float fPico2;          // pico proprio do espectro de X2, Hz
};

struct ResultadoPonto {
  float fCmd, fMed, x1mm, x2mm, T;
  uint8_t blocos;
  bool saturou, valido;
};

QueueHandle_t filaBlocos = nullptr;     // core 0 -> core 1 (copia por valor, 2 posicoes)
QueueHandle_t filaComandos = nullptr;   // callback BLE -> core 0
#define TAM_COMANDO 80

TaskHandle_t hControle = nullptr;
TaskHandle_t hProcessamento = nullptr;
esp_timer_handle_t timerAmostragem = nullptr;

Bloco blocoAquisicao;     // usado apenas no core 0
Bloco blocoProcessamento; // usado apenas no core 1
int indiceAmostra = 0;
uint32_t numeroBloco = 0;

// contadores (escritos no core 0, lidos no core 1 para impressao)
volatile uint32_t falhasMPU1 = 0, falhasMPU2 = 0;
volatile uint32_t atrasosExcessivos = 0, blocosDescartados = 0, filaCheia = 0;

volatile bool pedidoResultado = false;  // comando SWEEP RESULT (core 0 -> core 1)

// =====================================================
// BLE (protegido por mutex: chamado pelos dois cores)
// =====================================================
void enviarBT(const char *msg) {
  if (!dispositivoConectado || pTxCharacteristic == nullptr) return;
  if (xSemaphoreTake(mutexBLE, pdMS_TO_TICKS(50)) != pdTRUE) return;
  pTxCharacteristic->setValue((uint8_t *)msg, strlen(msg));
  pTxCharacteristic->notify();
  xSemaphoreGive(mutexBLE);
}

void enviarStatusMotorBT() {
  char msg[100];
  snprintf(msg, sizeof(msg), "MOTOR=%s PWM=%d FREQ=%.2fHz\n",
           motorLigado ? "ON" : "OFF", pwmAtual, frequenciaAtual);
  enviarBT(msg);
}

// =====================================================
// MPU (somente core 0)
// =====================================================
bool escreverRegistradorMPU(uint8_t endereco, uint8_t registrador, uint8_t valor) {
  Wire.beginTransmission(endereco);
  Wire.write(registrador);
  Wire.write(valor);
  return Wire.endTransmission() == 0;
}

uint8_t lerRegistradorMPU(uint8_t endereco, uint8_t registrador) {
  Wire.beginTransmission(endereco);
  Wire.write(registrador);
  if (Wire.endTransmission(false) != 0) return 0;
  if (Wire.requestFrom(endereco, (uint8_t)1) != 1) return 0;
  return Wire.read();
}

bool verificarMPU(uint8_t endereco) {
  Wire.beginTransmission(endereco);
  return Wire.endTransmission() == 0;
}

bool iniciarMPU(uint8_t endereco, uint8_t &whoAmI) {
  if (!verificarMPU(endereco)) return false;

  bool ok = true;
  ok &= escreverRegistradorMPU(endereco, 0x6B, 0x00);            // sair do sleep
  delay(50);
  whoAmI = lerRegistradorMPU(endereco, 0x75);                    // 0x68=MPU6050, 0x70/0x71/0x73=6500/9250/9255
  ok &= escreverRegistradorMPU(endereco, 0x1C, ACCEL_CONFIG_VAL); // +/-16 g
  ok &= escreverRegistradorMPU(endereco, 0x1A, MPU_DLPF_VAL);     // DLPF (no 6050 vale p/ acel.)
  if (whoAmI != 0x68) {
    ok &= escreverRegistradorMPU(endereco, 0x1D, MPU_DLPF_VAL);   // DLPF da acel. no 6500/9250
  }
  delay(20);
  return ok;
}

bool lerMPU(uint8_t endereco, LeituraAccel &leitura) {
  Wire.beginTransmission(endereco);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;

  uint8_t recebidos = Wire.requestFrom(endereco, (uint8_t)6);
  if (recebidos != 6 || Wire.available() < 6) {
    while (Wire.available()) Wire.read();
    return false;
  }

  int16_t rawAx = (int16_t)((Wire.read() << 8) | Wire.read());
  int16_t rawAy = (int16_t)((Wire.read() << 8) | Wire.read());
  int16_t rawAz = (int16_t)((Wire.read() << 8) | Wire.read());

  leitura.ax = rawAx / ACCEL_LSB_POR_G;
  leitura.ay = rawAy / ACCEL_LSB_POR_G;
  leitura.az = rawAz / ACCEL_LSB_POR_G;
  leitura.rawZ = rawAz;
  return true;
}

// =====================================================
// MOTOR (somente core 0)
// =====================================================
void atualizarMotor() {
  if (motorLigado && pwmAtual > 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    ledcWrite(ENA, pwmAtual);
  } else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
    ledcWrite(ENA, 0);
  }
}

void definirPWM(int valor, bool responder = true) {
  if (valor < 0) valor = 0;
  if (valor > 255) valor = 255;
  pwmAtual = valor;
  frequenciaAtual = pwmAtual / FATOR_PWM;
  atualizarMotor();
  if (responder) {
    char msg[48];
    snprintf(msg, sizeof(msg), "PWM %d | FREQ %.2f Hz\n", pwmAtual, frequenciaAtual);
    enviarBT(msg);
  }
}

bool definirFrequencia(float frequencia, bool responder = true) {
  if (!isfinite(frequencia) || frequencia < 0.0f || frequencia > FREQUENCIA_MAXIMA) {
    if (responder) enviarBT("Erro: frequencia entre 0 e 100 Hz\n");
    return false;
  }
  frequenciaAtual = frequencia;
  pwmAtual = (int)roundf(frequencia * FATOR_PWM);
  if (pwmAtual > 255) pwmAtual = 255;
  atualizarMotor();
  if (responder) {
    char msg[60];
    snprintf(msg, sizeof(msg), "FREQ %.2f Hz | PWM %d\n", frequenciaAtual, pwmAtual);
    enviarBT(msg);
  }
  return true;
}

// =====================================================
// SWEEP - maquina de estados (somente core 0)
// =====================================================
const char *nomeEstado() {
  return estadoSweep == SWEEP_PARADO ? "PARADO" :
         (estadoSweep == SWEEP_ESTABILIZANDO ? "ESTABILIZANDO" : "MEDINDO");
}

// Envia um bloco de controle (inicio/fim) pela mesma fila dos dados,
// garantindo a ordem: dados do ultimo ponto chegam antes do FIM.
void enviarMarcador(TipoBloco tipo, bool concluido) {
  blocoAquisicao.tipo = tipo;
  blocoAquisicao.cfgInicio = sweepInicioHz;
  blocoAquisicao.cfgFim = sweepFimHz;
  blocoAquisicao.cfgPasso = sweepPassoHz;
  blocoAquisicao.cfgBlocos = sweepBlocosPorPonto;
  blocoAquisicao.concluido = concluido;
  if (xQueueSend(filaBlocos, &blocoAquisicao, pdMS_TO_TICKS(500)) != pdTRUE) {
    Serial.println(F("AVISO: marcador do SWEEP nao entrou na fila"));
  }
  indiceAmostra = 0;  // o buffer foi reutilizado: recomeca o bloco
}

void entrarEstabilizacao() {
  sweepPrazoEstabilizacao = millis() + sweepEstabilizacaoMs;
  sweepBlocosColetados = 0;
  estadoSweep = SWEEP_ESTABILIZANDO;
}

void iniciarSweep() {
  if (!mpu1Disponivel || !mpu2Disponivel) {
    enviarBT("Erro: verifique os dois MPUs antes do SWEEP\n");
    Serial.println(F("SWEEP recusado: um ou ambos os MPUs nao inicializaram."));
    return;
  }
  if (estadoSweep != SWEEP_PARADO) {
    enviarBT("SWEEP ja esta ativo\n");
    return;
  }
  sweepFrequenciaPonto = sweepInicioHz;
  sweepIndicePonto = 0;
  motorLigado = true;
  if (!definirFrequencia(sweepFrequenciaPonto, false)) {
    motorLigado = false;
    atualizarMotor();
    enviarBT("Erro: configuracao invalida\n");
    return;
  }
  enviarMarcador(BLOCO_INICIO_SWEEP, false);
  entrarEstabilizacao();

  Serial.printf("SWEEP INICIADO: inicio=%.1f fim=%.1f passo=%.1f Hz; estabilizacao=%lu ms; blocos/ponto=%u\n",
                sweepInicioHz, sweepFimHz, sweepPassoHz,
                (unsigned long)sweepEstabilizacaoMs, sweepBlocosPorPonto);
  enviarBT("SWEEP INICIADO\n");
}

void pararSweep(const char *motivo, bool concluido) {
  if (estadoSweep == SWEEP_PARADO) return;
  estadoSweep = SWEEP_PARADO;
  motorLigado = false;
  atualizarMotor();
  enviarMarcador(BLOCO_FIM_SWEEP, concluido);  // core 1 executa a decisao
  Serial.printf("SWEEP PARADO: %s\n", motivo);
  enviarBT("SWEEP PARADO; MOTOR OFF\n");
}

void atualizarControleSweep() {
  if (estadoSweep == SWEEP_ESTABILIZANDO &&
      (int32_t)(millis() - sweepPrazoEstabilizacao) >= 0) {
    sweepBlocosColetados = 0;
    indiceAmostra = 0;  // correcao da Etapa H: o 1o bloco medido comeca agora
    estadoSweep = SWEEP_MEDINDO;
    Serial.printf("SWEEP medindo ponto %d: comando %.2f Hz (PWM=%d)\n",
                  sweepIndicePonto, sweepFrequenciaPonto, pwmAtual);
  }
}

// chamado quando um bloco de medicao do ponto atual foi enviado ao core 1
void avancarSweepSeCompleto() {
  if (sweepBlocosColetados < sweepBlocosPorPonto) return;

  float proxima = sweepFrequenciaPonto + sweepPassoHz;
  if (proxima > sweepFimHz + 0.001f) {
    pararSweep("varredura concluida", true);
    return;
  }
  sweepFrequenciaPonto = proxima;
  sweepIndicePonto++;
  if (!definirFrequencia(sweepFrequenciaPonto, false)) {
    pararSweep("erro ao definir frequencia", false);
    return;
  }
  entrarEstabilizacao();
}

// =====================================================
// COMANDOS (executados no core 0, vindos da fila)
// =====================================================
void imprimirSensores() {
  Serial.printf("MPU1 AX=%.3f AY=%.3f AZ=%.3f || MPU2 AX=%.3f AY=%.3f AZ=%.3f (g)\n",
                mpu1.ax, mpu1.ay, mpu1.az, mpu2.ax, mpu2.ay, mpu2.az);
  char msg[110];
  snprintf(msg, sizeof(msg), "M1 %.3f %.3f %.3f | M2 %.3f %.3f %.3f\n",
           mpu1.ax, mpu1.ay, mpu1.az, mpu2.ax, mpu2.ay, mpu2.az);
  enviarBT(msg);
}

void processarComando(char *comando) {
  for (size_t i = 0; comando[i]; i++) comando[i] = (char)toupper((unsigned char)comando[i]);

  if (strcmp(comando, "ON") == 0) {
    if (estadoSweep != SWEEP_PARADO) { enviarBT("SWEEP ativo; use SWEEP STOP\n"); return; }
    motorLigado = true;
    atualizarMotor();
    enviarBT("Motor LIGADO\n");
  } else if (strcmp(comando, "OFF") == 0) {
    if (estadoSweep != SWEEP_PARADO) {
      pararSweep("comando do usuario", false);
    } else {
      motorLigado = false;
      atualizarMotor();
      enviarBT("Motor DESLIGADO\n");
    }
  } else if (strcmp(comando, "STATUS") == 0) {
    enviarStatusMotorBT();
    char msg[80];
    snprintf(msg, sizeof(msg), "SWEEP=%s ponto=%.1f Hz\n", nomeEstado(), sweepFrequenciaPonto);
    enviarBT(msg);
  } else if (strncmp(comando, "PWM ", 4) == 0) {
    if (estadoSweep != SWEEP_PARADO) { enviarBT("Pare SWEEP antes de mudar PWM\n"); return; }
    int valor = atoi(comando + 4);
    if (valor >= 0 && valor <= 255) definirPWM(valor);
    else enviarBT("Erro: PWM 0-255\n");
  } else if (strncmp(comando, "FREQ ", 5) == 0) {
    if (estadoSweep != SWEEP_PARADO) { enviarBT("Pare SWEEP antes de mudar FREQ\n"); return; }
    definirFrequencia(atof(comando + 5));
  } else if (strcmp(comando, "SENSORS") == 0) {
    imprimirSensores();
  } else if (strcmp(comando, "STREAM ON") == 0) {
    transmitirSensores = true;
    enviarBT("STREAM MPU INICIADO\n");
  } else if (strcmp(comando, "STREAM OFF") == 0) {
    transmitirSensores = false;
    enviarBT("STREAM MPU PARADO\n");
  } else if (strcmp(comando, "SWEEP START") == 0 || strcmp(comando, "SWEEP ON") == 0) {
    iniciarSweep();
  } else if (strcmp(comando, "SWEEP STOP") == 0 || strcmp(comando, "SWEEP OFF") == 0) {
    pararSweep("comando do usuario", false);
  } else if (strcmp(comando, "SWEEP STATUS") == 0) {
    char msg[100];
    snprintf(msg, sizeof(msg), "SWEEP %s | f=%.1f | blocos=%u/%u\n",
             nomeEstado(), sweepFrequenciaPonto, sweepBlocosColetados, sweepBlocosPorPonto);
    enviarBT(msg);
  } else if (strcmp(comando, "SWEEP RESULT") == 0 || strcmp(comando, "RESULT") == 0) {
    pedidoResultado = true;  // o core 1 responde
  } else if (strncmp(comando, "SWEEP CONFIG ", 13) == 0) {
    if (estadoSweep != SWEEP_PARADO) { enviarBT("Pare SWEEP antes de CONFIG\n"); return; }
    float inicio, fim, passo;
    int lidos = sscanf(comando + 13, "%f %f %f", &inicio, &fim, &passo);
    if (lidos != 3 || !isfinite(inicio) || !isfinite(fim) || !isfinite(passo) ||
        inicio < 0.0f || fim > FREQUENCIA_MAXIMA || inicio > fim || passo <= 0.0f ||
        (fim - inicio) / passo > 100.0f) {
      enviarBT("Use: SWEEP CONFIG inicio fim passo\n");
      return;
    }
    float pontos = (fim - inicio) / passo;
    if (fabsf(pontos - roundf(pontos)) > 0.001f) {
      enviarBT("Erro: faixa deve fechar em passos inteiros\n");
      return;
    }
    sweepInicioHz = inicio;
    sweepFimHz = fim;
    sweepPassoHz = passo;
    char msg[100];
    snprintf(msg, sizeof(msg), "SWEEP CONFIG OK %.1f-%.1f passo %.1f Hz\n",
             sweepInicioHz, sweepFimHz, sweepPassoHz);
    enviarBT(msg);
    if (inicio < F_HP_DESLOC * 2.0f) {
      enviarBT("Aviso: inicio < 2x corte passa-alta do deslocamento\n");
    }
  } else {
    enviarBT("Cmd invalido\n");
  }
}

void normalizarComando(char *comando) {
  size_t len = strlen(comando);
  while (len > 0 && (comando[len - 1] == '\r' || comando[len - 1] == '\n' ||
                     comando[len - 1] == ' ' || comando[len - 1] == '\t')) {
    comando[--len] = '\0';
  }
  char *inicio = comando;
  while (*inicio == ' ' || *inicio == '\t') inicio++;
  if (inicio != comando) memmove(comando, inicio, strlen(inicio) + 1);
}

// Comandos tambem pelo Monitor Serial (util na bancada sem celular).
void lerComandoSerial() {
  static char linha[TAM_COMANDO];
  static size_t n = 0;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (n > 0) {
        linha[n] = '\0';
        normalizarComando(linha);
        Serial.printf("Comando Serial: %s\n", linha);
        processarComando(linha);
        n = 0;
      }
    } else if (n < TAM_COMANDO - 1) {
      linha[n++] = c;
    }
  }
}

// =====================================================
// CALLBACKS BLE (rodam na pilha BLE, core 0): so enfileiram
// =====================================================
class MyServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *pServer) override {
    dispositivoConectado = true;
    Serial.println("Dispositivo BLE conectado!");
  }
  void onDisconnect(BLEServer *pServer) override {
    dispositivoConectado = false;
    desconexaoBLE = true;  // tarefaControle para o STREAM e o SWEEP
    Serial.println("Dispositivo BLE desconectado.");
    pServer->startAdvertising();
  }
};

class MyCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *pCharacteristic) override {
    String rxValue = pCharacteristic->getValue();
    if (rxValue.length() == 0) return;
    char comando[TAM_COMANDO];
    rxValue.toCharArray(comando, sizeof(comando));
    comando[sizeof(comando) - 1] = '\0';
    normalizarComando(comando);
    Serial.printf("Comando BLE: %s\n", comando);
    if (xQueueSend(filaComandos, comando, 0) != pdTRUE) {
      Serial.println(F("AVISO: fila de comandos cheia"));
    }
  }
};

// =====================================================
// CORE 0 - tarefaControle
// =====================================================
void aoTimerAmostragem(void *) {
  // esp_timer (modo tarefa): acorda a aquisicao a cada 2 ms
  xTaskNotifyGive(hControle);
}

void descartarBlocoParcial() {
  if (indiceAmostra > 0) blocosDescartados++;
  indiceAmostra = 0;
}

void tarefaControle(void *) {
  char comando[TAM_COMANDO];
  for (;;) {
    uint32_t ticks = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50));

    // 1) comandos pendentes (BLE e Serial)
    while (xQueueReceive(filaComandos, comando, 0) == pdTRUE) processarComando(comando);
    lerComandoSerial();
    if (desconexaoBLE) {
      desconexaoBLE = false;
      transmitirSensores = false;
      pararSweep("BLE desconectado", false);
    }

    // 2) maquina de estados do sweep
    atualizarControleSweep();

    if (ticks == 0) continue;            // sem tick (timer parado?)
    if (ticks > 1) {                     // perdeu amostra(s): bloco nao e uniforme
      atrasosExcessivos++;
      descartarBlocoParcial();
    }

    // 3) aquisicao dos dois sensores
    LeituraAccel l1, l2;
    bool ok1 = lerMPU(MPU1_ADDR, l1);
    bool ok2 = lerMPU(MPU2_ADDR, l2);
    if (!ok1 || !ok2) {
      if (!ok1) falhasMPU1++;
      if (!ok2) falhasMPU2++;
      descartarBlocoParcial();
      continue;
    }
    mpu1 = l1;
    mpu2 = l2;

    if (indiceAmostra == 0) { blocoAquisicao.sat1 = 0; blocoAquisicao.sat2 = 0; }
    if (abs(l1.rawZ) >= RAW_SATURACAO) blocoAquisicao.sat1++;
    if (abs(l2.rawZ) >= RAW_SATURACAO) blocoAquisicao.sat2++;
    blocoAquisicao.z1[indiceAmostra] = l1.az;
    blocoAquisicao.z2[indiceAmostra] = l2.az;
    indiceAmostra++;

    // 4) bloco completo -> fila para o core 1
    if (indiceAmostra >= NUM_SAMPLES) {
      indiceAmostra = 0;
      numeroBloco++;
      bool medindo = (estadoSweep == SWEEP_MEDINDO);
      blocoAquisicao.tipo = BLOCO_DADOS;
      blocoAquisicao.numero = numeroBloco;
      blocoAquisicao.ponto = medindo ? sweepIndicePonto : -1;
      blocoAquisicao.blocoNoPonto = medindo ? sweepBlocosColetados : 0;
      blocoAquisicao.fCmd = motorLigado ? frequenciaAtual : 0.0f;
      if (xQueueSend(filaBlocos, &blocoAquisicao, 0) != pdTRUE) filaCheia++;
      if (medindo) {
        sweepBlocosColetados++;
        avancarSweepSeCompleto();
      }
    }

    // 5) stream das leituras (10 Hz)
    if (transmitirSensores && (millis() - ultimoEnvioStream >= INTERVALO_STREAM_MS)) {
      ultimoEnvioStream = millis();
      char msg[110];
      snprintf(msg, sizeof(msg), "M1 AX %.3f AY %.3f AZ %.3f | M2 AX %.3f AY %.3f AZ %.3f\n",
               mpu1.ax, mpu1.ay, mpu1.az, mpu2.ax, mpu2.ay, mpu2.az);
      enviarBT(msg);
    }
  }
}

// =====================================================
// CORE 1 - tarefaProcessamento
// =====================================================
double vReal1[NUM_SAMPLES], vImag1[NUM_SAMPLES];
double vReal2[NUM_SAMPLES], vImag2[NUM_SAMPLES];
ArduinoFFT<double> FFT1(vReal1, vImag1, NUM_SAMPLES, SAMPLE_RATE);
ArduinoFFT<double> FFT2(vReal2, vImag2, NUM_SAMPLES, SAMPLE_RATE);
float X1[NUM_SAMPLES / 2], X2[NUM_SAMPLES / 2];  // |X(f)| (escala FFT), em m
float ganhoFiltro[NUM_SAMPLES / 2];              // |H(f)| do passa-baixa digital
float alphaFiltro = 0.0f;
int kMin = 1, kMax = NUM_SAMPLES / 2 - 1;

ResultadoPonto pontos[MAX_PONTOS];
int nPontos = 0;
bool sweepConcluido = false, haResultado = false;
float cfgInicio = 0, cfgFim = 0, cfgPasso = 0;
uint8_t cfgBlocos = 3;

// acumuladores do ponto em curso
int16_t pontoAtual = -1;
uint8_t acBlocos = 0;
double acX1 = 0, acX2 = 0, acF = 0;
float acFCmd = 0;
bool acSat = false;

// Filtro passa-baixa de 1a ordem + remocao da media -> m/s^2.
double prepararSinal(const float *z, double *re, double *im) {
  float y = z[0];
  double soma = 0.0;
  for (int i = 0; i < NUM_SAMPLES; i++) {
    y += alphaFiltro * (z[i] - y);
    re[i] = y;
    soma += y;
  }
  double media = soma / NUM_SAMPLES;  // remove 1 g da gravidade e o offset
  double sq = 0.0;
  for (int i = 0; i < NUM_SAMPLES; i++) {
    double ac = re[i] - media;
    sq += ac * ac;
    re[i] = ac * G_MS2;
    im[i] = 0.0;
  }
  return sqrt(sq / NUM_SAMPLES);  // RMS da aceleracao, g
}

// FFT da aceleracao e conversao para o espectro de deslocamento:
//   X(f) = -A(f) / (2*pi*f)^2   (so o modulo e usado)
// Bins abaixo de F_HP_DESLOC (deriva/ruido amplificado por 1/w^2) e acima
// de F_MAX_ANALISE sao zerados. O ganho do filtro digital e compensado.
void espectroDeslocamento(double *re, double *im, ArduinoFFT<double> &fft, float *X) {
  fft.windowing(FFTWindow::Hann, FFTDirection::Forward);
  fft.compute(FFTDirection::Forward);
  fft.complexToMagnitude();
  for (int k = 0; k < NUM_SAMPLES / 2; k++) {
    if (k < kMin || k > kMax) { X[k] = 0.0f; continue; }
    double w = 2.0 * PI * k * DF_HZ;
    X[k] = (float)(re[k] / (w * w) / ganhoFiltro[k]);
  }
}

// Amplitude (pico) de uma senoide a partir da energia dos bins k-2..k+2.
// Janela de Hann: soma de |X|^2 no lobulo principal = 3*A^2*N^2/32.
// Usar a energia (e nao so o bin de pico) elimina o erro de "scalloping".
float amplitudeNoBin(const float *X, int k) {
  double s = 0.0;
  for (int j = k - 2; j <= k + 2; j++) {
    if (j >= 0 && j < NUM_SAMPLES / 2) s += (double)X[j] * X[j];
  }
  return (float)(sqrt(s * 32.0 / 3.0) / NUM_SAMPLES);
}

int indicePico(const float *X) {
  int kp = kMin;
  for (int k = kMin; k <= kMax; k++) if (X[k] > X[kp]) kp = k;
  return kp;
}

void processarBloco(const Bloco &b, ResultadoBloco &r) {
  r.rmsA1 = prepararSinal(b.z1, vReal1, vImag1);
  r.rmsA2 = prepararSinal(b.z2, vReal2, vImag2);
  espectroDeslocamento(vReal1, vImag1, FFT1, X1);
  espectroDeslocamento(vReal2, vImag2, FFT2, X2);

  // frequencia de excitacao = pico do deslocamento da MESA (MPU1)
  int k1 = indicePico(X1);
  double num = 0.0, den = 0.0;   // centroide dos bins k1-2..k1+2 (resolucao < DF)
  for (int j = k1 - 2; j <= k1 + 2; j++) {
    if (j < 0 || j >= NUM_SAMPLES / 2) continue;
    double e = (double)X1[j] * X1[j];
    num += e * j * DF_HZ;
    den += e;
  }
  r.fExc = den > 0 ? (float)(num / den) : (float)(k1 * DF_HZ);
  r.x1mm = amplitudeNoBin(X1, k1) * 1000.0f;
  r.x2mm = amplitudeNoBin(X2, k1) * 1000.0f;  // DUT na MESMA frequencia
  r.T = (r.x1mm > 1e-6f) ? r.x2mm / r.x1mm : 0.0f;
  r.fPico2 = indicePico(X2) * DF_HZ;
}

void fecharPonto() {
  if (pontoAtual < 0 || acBlocos == 0) { pontoAtual = -1; return; }
  if (nPontos < MAX_PONTOS) {
    ResultadoPonto &p = pontos[nPontos++];
    p.fCmd = acFCmd;
    p.blocos = acBlocos;
    p.x1mm = acX1 / acBlocos;
    p.x2mm = acX2 / acBlocos;
    p.fMed = acF / acBlocos;
    p.T = (p.x1mm > 1e-6f) ? p.x2mm / p.x1mm : 0.0f;  // razao das medias (mais robusto)
    p.saturou = acSat;
    p.valido = !acSat && p.x1mm >= X1_MIN_MM && p.fCmd <= F_MAX_ANALISE;

    Serial.println(F("----- RESULTADO PONTO SWEEP -----"));
    Serial.printf("Ponto %d | ComandoFREQ=%.2f Hz | fExc medida=%.2f Hz | Blocos=%u\n",
                  nPontos - 1, p.fCmd, p.fMed, p.blocos);
    Serial.printf("X1(mesa)=%.4f mm | X2(DUT)=%.4f mm | T=X2/X1=%.3f | %s%s\n",
                  p.x1mm, p.x2mm, p.T, p.valido ? "VALIDO" : "INVALIDO",
                  p.saturou ? " (SATUROU)" : (p.x1mm < X1_MIN_MM ? " (X1 baixo)" : ""));
    Serial.println(F("---------------------------------"));

    char msg[120];
    snprintf(msg, sizeof(msg), "SWEEP f=%.1f fm=%.1f X1=%.3f X2=%.3f mm T=%.3f%s\n",
             p.fCmd, p.fMed, p.x1mm, p.x2mm, p.T, p.valido ? "" : " INV");
    enviarBT(msg);
  }
  pontoAtual = -1;
  acBlocos = 0;
}

void acumularPonto(const Bloco &b, const ResultadoBloco &r) {
  if (b.ponto != pontoAtual) {
    fecharPonto();
    pontoAtual = b.ponto;
    acBlocos = 0; acX1 = acX2 = acF = 0; acSat = false;
    acFCmd = b.fCmd;
  }
  acX1 += r.x1mm;
  acX2 += r.x2mm;
  acF += r.fExc;
  acSat |= (b.sat1 > 0 || b.sat2 > 0);
  acBlocos++;
  if (b.blocoNoPonto + 1 >= cfgBlocos) fecharPonto();
}

// ---------- decisao: passo com maior transmissibilidade ----------
void enviarResultadoFinal() {
  char msg[160];
  if (!haResultado || nPontos == 0) {
    Serial.println(F("RESULTADO: nenhum SWEEP com pontos medidos."));
    enviarBT("RESULT: sem dados\n");
    return;
  }

  int iMax = -1;
  for (int i = 0; i < nPontos; i++) {
    if (pontos[i].valido && (iMax < 0 || pontos[i].T > pontos[iMax].T)) iMax = i;
  }

  Serial.println(F("========== RESULTADO FINAL DO SWEEP =========="));
  Serial.printf("Faixa %.1f-%.1f Hz passo %.1f | pontos=%d | %s\n",
                cfgInicio, cfgFim, cfgPasso, nPontos, sweepConcluido ? "COMPLETO" : "PARCIAL");
  Serial.println(F("i | fCmd  | fMed  | X1 mm  | X2 mm  | T     | ok"));
  for (int i = 0; i < nPontos; i++) {
    Serial.printf("%d | %5.1f | %5.1f | %.4f | %.4f | %.3f | %s\n", i,
                  pontos[i].fCmd, pontos[i].fMed, pontos[i].x1mm, pontos[i].x2mm,
                  pontos[i].T, pontos[i].valido ? "S" : "N");
  }

  if (iMax < 0) {
    Serial.println(F("Nenhum ponto valido (saturacao ou X1 abaixo do minimo)."));
    enviarBT("RESULT: nenhum ponto valido\n");
    return;
  }

  // vizinhos validos (em ordem de varredura) delimitam o intervalo provavel
  int iEsq = -1, iDir = -1;
  for (int i = iMax - 1; i >= 0; i--) if (pontos[i].valido) { iEsq = i; break; }
  for (int i = iMax + 1; i < nPontos; i++) if (pontos[i].valido) { iDir = i; break; }

  const ResultadoPonto &p = pontos[iMax];
  float fLo = (iEsq >= 0) ? pontos[iEsq].fMed : p.fMed;
  float fHi = (iDir >= 0) ? pontos[iDir].fMed : p.fMed;
  if (fLo > fHi) { float t = fLo; fLo = fHi; fHi = t; }

  // estimativa de fn: vertice da parabola pelos 3 pontos (se houver os vizinhos)
  float fn = p.fMed;
  if (iEsq >= 0 && iDir >= 0) {
    double x0 = pontos[iEsq].fMed, x1 = p.fMed, x2 = pontos[iDir].fMed;
    double y0 = pontos[iEsq].T, y1 = p.T, y2 = pontos[iDir].T;
    double d = (x0 - x1) * (x0 - x2) * (x1 - x2);
    if (fabs(d) > 1e-9) {
      double A = (x2 * (y1 - y0) + x1 * (y0 - y2) + x0 * (y2 - y1)) / d;
      double B = (x2 * x2 * (y0 - y1) + x1 * x1 * (y2 - y0) + x0 * x0 * (y1 - y2)) / d;
      if (A < 0) {
        double v = -B / (2 * A);
        if (v >= fLo && v <= fHi) fn = (float)v;
      }
    }
  }

  const char *obs = "";
  if (iEsq < 0 || iDir < 0) obs = "maximo na borda: ressonancia pode estar fora da faixa";
  else if (p.T <= 1.0f) obs = "T<=1: sem amplificacao clara";

  Serial.printf("Passo mais proximo da ressonancia: i=%d | fCmd=%.1f Hz | fMed=%.2f Hz | T=%.3f\n",
                iMax, p.fCmd, p.fMed, p.T);
  Serial.printf("Intervalo provavel da ressonancia: %.1f a %.1f Hz | fn estimada ~%.1f Hz\n",
                fLo, fHi, fn);
  if (obs[0]) Serial.printf("Observacao: %s\n", obs);
  Serial.println(F("=============================================="));

  snprintf(msg, sizeof(msg), "RESSONANCIA i=%d fCmd=%.1f fMed=%.1f T=%.2f\n",
           iMax, p.fCmd, p.fMed, p.T);
  enviarBT(msg);
  snprintf(msg, sizeof(msg), "FAIXA %.1f-%.1f Hz fn~%.1f Hz %s\n",
           fLo, fHi, fn, sweepConcluido ? "" : "(PARCIAL)");
  enviarBT(msg);
  if (obs[0]) { snprintf(msg, sizeof(msg), "OBS: %s\n", obs); enviarBT(msg); }
}

void tarefaProcessamento(void *) {
  for (;;) {
    if (xQueueReceive(filaBlocos, &blocoProcessamento, pdMS_TO_TICKS(100)) == pdTRUE) {
      const Bloco &b = blocoProcessamento;

      if (b.tipo == BLOCO_INICIO_SWEEP) {
        nPontos = 0; pontoAtual = -1; acBlocos = 0;
        haResultado = false; sweepConcluido = false;
        cfgInicio = b.cfgInicio; cfgFim = b.cfgFim; cfgPasso = b.cfgPasso; cfgBlocos = b.cfgBlocos;

      } else if (b.tipo == BLOCO_FIM_SWEEP) {
        fecharPonto();
        sweepConcluido = b.concluido;
        haResultado = true;
        enviarResultadoFinal();

      } else {
        ResultadoBloco r;
        processarBloco(b, r);
        Serial.printf(
          "BLOCO %lu | ponto=%d | fCmd=%.1f | fExc=%.2f Hz | X1=%.4f mm | X2=%.4f mm | T=%.3f | "
          "fPicoX2=%.2f Hz | RMSa1=%.4f g | RMSa2=%.4f g | Sat=%u/%u | "
          "Falhas1=%lu Falhas2=%lu Atrasos=%lu Descartes=%lu FilaCheia=%lu\n",
          (unsigned long)b.numero, b.ponto, b.fCmd, r.fExc, r.x1mm, r.x2mm, r.T,
          r.fPico2, r.rmsA1, r.rmsA2, b.sat1, b.sat2,
          (unsigned long)falhasMPU1, (unsigned long)falhasMPU2,
          (unsigned long)atrasosExcessivos, (unsigned long)blocosDescartados,
          (unsigned long)filaCheia);
        falhasMPU1 = 0;
        falhasMPU2 = 0;
        atrasosExcessivos = 0;
        if (b.ponto >= 0) acumularPonto(b, r);
      }
    }

    if (pedidoResultado) {
      pedidoResultado = false;
      enviarResultadoFinal();
    }
  }
}

// =====================================================
// SETUP
// =====================================================
void setup() {
  Serial.begin(115200);
  delay(800);

  Serial.println();
  Serial.println(F("ETAPA I - FFT DO DESLOCAMENTO + DECISAO + DUAL-CORE"));
  Serial.println(F("MPU1=mesa (0x68) | MPU2=DUT (0x69) | eixo Z"));

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  Wire.setTimeOut(3);

  mpu1Disponivel = iniciarMPU(MPU1_ADDR, whoAmI1);
  mpu2Disponivel = iniciarMPU(MPU2_ADDR, whoAmI2);
  Serial.printf("MPU1: %s (WHO_AM_I=0x%02X) | MPU2: %s (WHO_AM_I=0x%02X)\n",
                mpu1Disponivel ? "OK" : "FALHA", whoAmI1,
                mpu2Disponivel ? "OK" : "FALHA", whoAmI2);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  ledcAttach(ENA, PWM_FREQUENCY, PWM_RESOLUTION);
  motorLigado = false;
  pwmAtual = 0;
  frequenciaAtual = 0.0f;
  atualizarMotor();

  // passa-baixa digital y[n] = y[n-1] + a(x[n]-y[n-1]) e seu ganho |H(f)| por bin
  float dt = 1.0f / SAMPLE_RATE;
  float rc = 1.0f / (2.0f * PI * FILTER_CUTOFF);
  alphaFiltro = dt / (rc + dt);
  for (int k = 0; k < NUM_SAMPLES / 2; k++) {
    double th = 2.0 * PI * k / NUM_SAMPLES;
    double b = 1.0 - alphaFiltro;
    ganhoFiltro[k] = (float)(alphaFiltro / sqrt(1.0 - 2.0 * b * cos(th) + b * b));
  }
  kMin = (int)ceil(F_HP_DESLOC / DF_HZ);
  kMax = (int)floor(F_MAX_ANALISE / DF_HZ);
  if (kMax > NUM_SAMPLES / 2 - 3) kMax = NUM_SAMPLES / 2 - 3;

  mutexBLE = xSemaphoreCreateMutex();
  filaBlocos = xQueueCreate(2, sizeof(Bloco));
  filaComandos = xQueueCreate(8, TAM_COMANDO);
  if (!mutexBLE || !filaBlocos || !filaComandos) {
    Serial.println(F("ERRO: sem memoria para filas/mutex"));
    while (true) delay(1000);
  }

  BLEDevice::init("ESP32_BANCADA");
  BLEServer *pServer = BLEDevice::createServer();
  pServer->setCallbacks(new MyServerCallbacks());
  BLEService *pService = pServer->createService(SERVICE_UUID);
  pTxCharacteristic = pService->createCharacteristic(
    CHARACTERISTIC_UUID_TX, BLECharacteristic::PROPERTY_NOTIFY);
  pTxCharacteristic->addDescriptor(new BLE2902());
  BLECharacteristic *pRxCharacteristic = pService->createCharacteristic(
    CHARACTERISTIC_UUID_RX,
    BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  pRxCharacteristic->setCallbacks(new MyCallbacks());
  pService->start();
  BLEAdvertising *pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(SERVICE_UUID);
  pAdvertising->setScanResponse(true);
  pAdvertising->setMinPreferred(0x06);
  pAdvertising->setMinPreferred(0x12);
  BLEDevice::startAdvertising();

  double fSat = sqrt(16.0 * G_MS2 / (EXCENTRICIDADE_MM * 1e-3)) / (2.0 * PI);
  Serial.printf("Fs=%.0f Hz | N=%d | dF=%.3f Hz | Nyquist=%.0f Hz | analise %.1f-%.0f Hz\n",
                SAMPLE_RATE, NUM_SAMPLES, DF_HZ, SAMPLE_RATE / 2, kMin * DF_HZ, kMax * DF_HZ);
  Serial.printf("Acel. +/-16 g: com e=%.2f mm satura acima de ~%.0f Hz\n", EXCENTRICIDADE_MM, fSat);
  Serial.printf("SWEEP padrao: %.1f a %.1f Hz, passo %.1f Hz; estabilizacao=%lu ms; blocos/ponto=%u\n",
                sweepInicioHz, sweepFimHz, sweepPassoHz,
                (unsigned long)sweepEstabilizacaoMs, sweepBlocosPorPonto);
  Serial.println(F("Comandos (BLE ou Serial): ON, OFF, STATUS, PWM n, FREQ n, SENSORS, STREAM ON/OFF"));
  Serial.println(F("SWEEP START | SWEEP STOP | SWEEP STATUS | SWEEP CONFIG ini fim passo | SWEEP RESULT"));

  // Core 1: processamento (prioridade baixa, nao interfere na aquisicao)
  xTaskCreatePinnedToCore(tarefaProcessamento, "proc", 8192, nullptr, 2, &hProcessamento, 1);
  // Core 0: controle/aquisicao (prioridade alta)
  xTaskCreatePinnedToCore(tarefaControle, "ctrl", 8192, nullptr, 10, &hControle, 0);

  esp_timer_create_args_t args = {};
  args.callback = &aoTimerAmostragem;
  args.name = "amostragem";
  esp_timer_create(&args, &timerAmostragem);
  esp_timer_start_periodic(timerAmostragem, SAMPLE_PERIOD_US);

  Serial.println(F("BLE iniciado. Motor inicia desligado."));
}

void loop() {
  vTaskDelay(portMAX_DELAY);  // todo o trabalho esta nas tarefas FreeRTOS
}
