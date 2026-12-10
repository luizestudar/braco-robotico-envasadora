#include <Arduino.h>
#include <math.h>
#include <Preferences.h>

// =====================================================================
// BRACO ROBOTICO 6 GDL - ENVASADORA  |  ESP32-S3
// v2: base = todos_servos_MANUAL.ino + ESCRAVO MODBUS RTU para a IHM Beckhoff
//     v2 = HOME servo por servo (base primeiro) + manual mais suave (0,5 grau a cada 30 ms)
//     v5 = endereco Modbus do ESP passa para 2 (Delta fica no 1, padrao)
//     v7 = MODO DIGITAL (plano B): sem Modbus. O CLP manda um pulso pela saida Y4 ->
//          modulo optoacoplador PC817 -> pino 18 do ESP. Cada pulso = 1 ciclo (1 copo).
//          Home automatico ao ligar. USB: SINAL, SIMULAR, POS, HOME, CICLO, IR=1..4/IR=E
//          PUNHO ROTACAO TRAVADO em 90 graus (nao entra no home, no ciclo nem no manual)
//     v6 = CAIXA COM 4 COPOS: cada ciclo pega o proximo copo (1, 2, 3, 4) e depois
//          volta para o copo 1. Ensinar so 2 poses por copo + 2 na esteira.
//          HR8 = copo do proximo ciclo (1..4). Ordem fixa 1-2-3-4. USB: IR=1..4 / IR=E
//     v4 = volta a mostrar o angulo a cada 10 graus no manual
//     v3 = ciclo continuo: enquanto o bit13 estiver ligado o robo repete o ciclo;
//          bit14 (parar) congela onde estiver e o proximo inicio CONTINUA da mesma pose
//
// O QUE ESTE PROGRAMA FAZ
//  - Controla os 6 servos (mesmos pinos, limites, sentidos e PWM do teste manual)
//  - Responde a IHM pelo RS-485 (MAX485) como escravo Modbus RTU, endereco 2
//  - Manual pela IHM: enquanto o botao esta apertado o servo anda (1 grau/60 ms)
//  - HOME pela IHM: um servo de cada vez (base vai para o lado, os outros fazem
//    o home um a um, a base volta para o home e so entao avisa 'home concluido')
//  - Ciclo automatico: caixa com 4 copos, um copo por ciclo (copo 1, 2, 3, 4, volta ao 1)
//  - Continua aceitando os comandos pelo USB (POS, S1=120, TODOS=..., 1E, PARAR)
//    -> use o Monitor Serial para ENSINAR as posicoes do ciclo
//
// MAPA MODBUS (Holding Registers, igual ao programa COMUNICACAO da IHM)
//  HR0..HR5 (ESP->IHM) posicao comandada dos servos 1..6 da IHM (graus)
//  HR6      (ESP->IHM) status: bit0..5 servo 1..6 em movimento
//                              bit8 ESP em falha | bit9 home concluido | bit10 executando home
//                              bit11 ciclo em execucao | bit12 ciclo concluido
//  HR7      (ESP->IHM) codigo da falha (0 = sem falha)
//  HR8      (ESP->IHM) copo que o proximo ciclo vai pegar (1..4)  [v6, opcional na IHM]
//  HR10     (IHM->ESP) comandos: bit0 home | bit1..12 manual | bit13 rodar ciclo (enquanto TRUE repete)
//                                bit14 parar o ciclo onde estiver | bit15 reset falhas
//
// ATENCAO A NUMERACAO: na IHM o servo 4 e a ROTACAO da garra e o servo 5 e a
// ELEVACAO (inclinacao) da garra. No vetor deste programa a ordem e outra
// (indice 3 = inclinacao, indice 4 = rotacao). A tabela IHM_PARA_IDX converte.
// =====================================================================

const int N = 6;

const int pinos[N]  = {4, 5, 6, 7, 15, 16};
const int canais[N] = {0, 1, 2, 4, 3, 5};

const char* nomes[N] = {
  "BASE", "OMBRO", "COTOVELO", "ROTACAO GARRA", "SOBE/DESCE GARRA", "GARRA"   // v7e: S4 (GPIO7) = rotacao, S5 (GPIO15) = sobe/desce (testado no braco)
};

// ---------------- LIMITES MECANICOS ----------------
const int angMin[N]  = {  0,  50,   0,   0,   0,  95};
const int angMax[N]  = {180, 180, 180, 180, 180, 180};
const int inicial[N] = { 90, 170, 180,  90,  90, 180};   // tambem e a posicao de HOME

// ---------------- SENTIDOS ----------------
// 1 = sentido programado | -1 = invertido (se SUBIR fizer DESCER, troque)
const int inverter[N] = { 1, -1, -1, -1, 1, -1 };

// ---------------- PWM ----------------
const int frequencia = 50;
const int resolucao  = 14;
const int pwmMin[N] = {500, 500, 500, 500, 500, 500};
const int pwmMax[N] = {2500, 2500, 2500, 2500, 2500, 2500};

// ---------------- VELOCIDADES ----------------
const unsigned long intervaloManual = 30;   // manual: um passo a cada 30 ms
const float passoManual = 0.5f;             // tamanho do passo (graus) -> 0,5/30 ms = mesma velocidade de antes (16,7 graus/s), mais suave
const float velocidadeAuto = 25.0f;         // graus/s de referencia no movimento sincronizado
const unsigned long intervaloPWM = 20;
const unsigned long tempoMinimo = 600;

// =====================================================================
// RS-485 / MODBUS  (troque os pinos aqui se ligou diferente)
// =====================================================================
const int  RS485_RX    = 18;   // RO do MAX485
const int  RS485_TX    = 17;   // DI do MAX485
const int  RS485_DE_RE = 8;    // DE e RE do MAX485 ligados juntos
const long MB_BAUD     = 9600; // igual a IHM e ao Delta (9600, 8N1)
const uint8_t MB_ID    = 2;    // endereco do ESP (ID_ESP na IHM). O Delta fica com o 1
const unsigned long WATCHDOG_MS = 1000; // sem comando da IHM por 1 s -> para o manual

HardwareSerial& RS = Serial1;

// Registradores
const int NREG = 16;
uint16_t hr[NREG] = {0};
const int HR_STATUS = 6, HR_FALHA = 7, HR_CMD = 10;

// Servo da IHM (1..6) -> indice no vetor deste programa
const int IHM_PARA_IDX[N] = {0, 1, 2, 4, 3, 5};

// Bits de comando manual (HR10 bit1..12): {bit, indice, sentido como no teste serial}
struct Jog { int bit; int idx; int sentido; };
const Jog JOGS[12] = {
  { 1, 0,  1},  // S1 base anti-horario   (= comando 1E)
  { 2, 0, -1},  // S1 base horario        (= 1D)
  { 3, 1, -1},  // S2 ombro subir         (= 2S)
  { 4, 1,  1},  // S2 ombro descer        (= 2D)
  { 5, 2,  1},  // S3 cotovelo subir      (= 3S)
  { 6, 2, -1},  // S3 cotovelo descer     (= 3D)
  { 7, 4, -1},  // S4 rotacao anti-hor.   (= 4E)
  { 8, 4,  1},  // S4 rotacao horario     (= 4D)
  { 9, 3,  1},  // S5 elevacao subir      (= 5S)
  {10, 3, -1},  // S5 elevacao descer     (= 5D)
  {11, 5, -1},  // S6 garra abrir         (= 6A)
  {12, 5,  1},  // S6 garra fechar        (= 6F)
};

// =====================================================================
// MODO DIGITAL (v7) - sinal do CLP pelo optoacoplador
// Ligacao: saida V1 do modulo PC817 -> pino 18 | G do lado V -> GND do ESP
// Com o opto ligado o transistor puxa o pino para o GND -> sinal ATIVO EM NIVEL BAIXO.
// Se no teste (comando SINAL) o estado ficar invertido, troque SINAL_ATIVO_EM_LOW.
// =====================================================================
const bool MODO_DIGITAL       = true;   // true = plano B (sem Modbus) | false = volta a ser escravo Modbus
const int  PINO_LIBERA        = 18;     // entrada: "pode pegar o copo" (vem do Y4 do CLP)
const bool SINAL_ATIVO_EM_LOW = true;
const unsigned long FILTRO_MS = 50;     // filtro contra ruido/rebote (ms)
const bool HOME_AO_LIGAR      = true;   // faz o home sozinho 3 s depois de ligar
bool liberaFiltrado = false, liberaBruto = false;
unsigned long liberaMudou = 0;
bool homeInicialFeito = false;
bool simulacaoUSB = false;              // comando SIMULAR: repete o ciclo sem o CLP (teste/demonstracao)

// =====================================================================
// HOME SERVO POR SERVO
// 1) a base gira para o lado de referencia (BASE_LADO_HOME) e para
// 2) os outros servos vao para a posicao inicial, UM DE CADA VEZ, na ordem ORDEM_HOME
// 3) a base volta para a posicao inicial -> "home concluido"
// Quando o ENCODER da base estiver instalado, troque o passo 1 por:
// "girar ate o encoder achar a referencia" (veja o comentario em atualizarHome).
// =====================================================================
const int BASE_LADO_HOME = 0;                 // angulo do lado de referencia da base (AJUSTAR)
// PUNHO ROTACAO (indice 4) TRAVADO para a apresentacao: nao entra no home, no ciclo nem no manual.
// Ele recebe sempre o mesmo angulo (ANG_TRAVADO). Para liberar: SERVO_TRAVADO[4] = false e volte o 4 na ORDEM_HOME.
const bool SERVO_TRAVADO[N] = {false, false, false, false, false, false};   // v7e: nenhum servo travado
const int  ANG_TRAVADO = 90;                     // angulo fixo do punho rotacao (o mesmo da posicao inicial)
const int  NHOME = 5;                            // quantos servos fazem o home um a um (sem a base e sem o travado)
const int ORDEM_HOME[NHOME] = {1, 2, 3, 4, 5};      // ombro, cotovelo, punho incl., garra (punho rotacao TRAVADO)
int passoHome = 0;

// =====================================================================
// CICLO AUTOMATICO - CAIXA COM 4 COPOS (ENSINAR!)
// Cada ciclo pega UM copo: copo 1, depois 2, 3, 4 e volta para o 1.
// O sensor da caixa fica no copo 4: depois do 4o ciclo a caixa esvazia,
// a IHM mostra o alarme de caixa vazia e bloqueia o ciclo ate abastecer.
//
// So e preciso ENSINAR estas poses (Monitor Serial: mova com 1E/2S/... ou S1=...,
// digite POS e copie a linha "Para colar"). A coluna da GARRA destas tabelas
// e ignorada: a garra usa GARRA_ABERTA / GARRA_FECHADA.
//   ACIMA_COPO[c] = garra logo acima do copo c (altura segura para chegar e sair)
//   NO_COPO[c]    = garra em volta do copo c, pronta para fechar
//   ACIMA_ESTEIRA = acima do ponto da esteira
//   NA_ESTEIRA    = copo apoiado na esteira, pronto para soltar
// Os valores abaixo sao PROVISORIOS (so a posicao inicial).
//
// Sequencia de cada ciclo (9 poses):
//  1 acima do copo (aberta)    2 desce no copo (aberta)   3 fecha a garra
//  4 sobe com o copo           5 vai para acima da esteira 6 desce na esteira
//  7 abre a garra              8 sobe sem o copo           9 volta para o home
// =====================================================================
int GARRA_ABERTA  = 100;   // (ENSINAR) garra aberta, sem apertar o copo
int GARRA_FECHADA = 180;   // (ENSINAR) garra segurando o copo sem amassar

const int NCOPOS = 4;
const int COPOS_USADOS = 2;      // APRESENTACAO: so 2 copos (copo 1, copo 2, volta ao 1). Para usar 4, troque para 4
//                         BASE OMBRO COTOV PUNHO_I PUNHO_R GARRA(ignorada)
int ACIMA_COPO[NCOPOS][N] = {
  { 90, 170, 180,  90,  90, 100},  // copo 1 (ENSINAR)
  { 90, 170, 180,  90,  90, 100},  // copo 2 (ENSINAR)
  { 90, 170, 180,  90,  90, 100},  // copo 3 (ENSINAR)
  { 90, 170, 180,  90,  90, 100},  // copo 4 (ENSINAR) - e o copo do sensor
};
int NO_COPO[NCOPOS][N] = {
  { 90, 170, 180,  90,  90, 100},  // copo 1 (ENSINAR)
  { 90, 170, 180,  90,  90, 100},  // copo 2 (ENSINAR)
  { 90, 170, 180,  90,  90, 100},  // copo 3 (ENSINAR)
  { 90, 170, 180,  90,  90, 100},  // copo 4 (ENSINAR)
};
int ACIMA_ESTEIRA[N] = { 90, 170, 180,  90,  90, 100};  // (ENSINAR)
int NA_ESTEIRA[N]    = { 90, 170, 180,  90,  90, 100};  // (ENSINAR)

const int NPOSES = 9;
int copoAtual = 0;               // 0..3 = copo 1..4 que o proximo ciclo vai pegar

// ---------- v7c: ENSINO PELO MONITOR SERIAL (salva na memoria do ESP, sem regravar o programa) ----------
// Mova o braco (1E/1D, 2S/2D, 3S/3D, 5S/5D, 6A/6F ou S1=...), depois grave a pose:
//   GRAVA C1A = acima do copo 1   | GRAVA C1N = no copo 1 (pronto para fechar)
//   GRAVA C2A = acima do copo 2   | GRAVA C2N = no copo 2
//   GRAVA EA  = acima da esteira  | GRAVA EN  = na esteira (pronto para soltar)
//   GRAVA GA  = garra aberta (angulo atual do S6) | GRAVA GF = garra fechada
// POSES mostra tudo | APAGAPOSES volta para os valores do programa
Preferences prefs;
void salvarPoses() {
  prefs.begin("poses", false);
  prefs.putBytes("ac", ACIMA_COPO, sizeof(ACIMA_COPO));
  prefs.putBytes("nc", NO_COPO, sizeof(NO_COPO));
  prefs.putBytes("ae", ACIMA_ESTEIRA, sizeof(ACIMA_ESTEIRA));
  prefs.putBytes("ne", NA_ESTEIRA, sizeof(NA_ESTEIRA));
  prefs.putInt("ga", GARRA_ABERTA);
  prefs.putInt("gf", GARRA_FECHADA);
  prefs.end();
}
void carregarPoses() {
  prefs.begin("poses", true);
  if (prefs.getBytesLength("ac") == sizeof(ACIMA_COPO)) {
    prefs.getBytes("ac", ACIMA_COPO, sizeof(ACIMA_COPO));
    prefs.getBytes("nc", NO_COPO, sizeof(NO_COPO));
    prefs.getBytes("ae", ACIMA_ESTEIRA, sizeof(ACIMA_ESTEIRA));
    prefs.getBytes("ne", NA_ESTEIRA, sizeof(NA_ESTEIRA));
    GARRA_ABERTA  = prefs.getInt("ga", GARRA_ABERTA);
    GARRA_FECHADA = prefs.getInt("gf", GARRA_FECHADA);
    Serial.println("POSES CARREGADAS DA MEMORIA");
  } else {
    Serial.println("SEM POSES GRAVADAS: usando as do programa (ensine com GRAVA ...)");
  }
  prefs.end();
}
void imprimirPose(const char* nome, const int* p) {
  Serial.print(nome); Serial.print(" {");
  for (int i = 0; i < N; i++) { Serial.print(p[i]); Serial.print(i < N - 1 ? ", " : "}\n"); }
}
void mostrarPoses() {
  Serial.println("===== POSES DO CICLO =====");
  imprimirPose("C1A acima copo 1:", ACIMA_COPO[0]);
  imprimirPose("C1N no copo 1:   ", NO_COPO[0]);
  imprimirPose("C2A acima copo 2:", ACIMA_COPO[1]);
  imprimirPose("C2N no copo 2:   ", NO_COPO[1]);
  imprimirPose("EA acima esteira:", ACIMA_ESTEIRA);
  imprimirPose("EN na esteira:   ", NA_ESTEIRA);
  Serial.print("GA garra aberta = "); Serial.print(GARRA_ABERTA);
  Serial.print(" | GF garra fechada = "); Serial.println(GARRA_FECHADA);
}

// monta a pose 'passo' (0..8) do ciclo para o copo atual
void montarPose(int passo, int dest[N]) {
  const int* base;
  int garra;
  switch (passo) {
    case 0: base = ACIMA_COPO[copoAtual]; garra = GARRA_ABERTA;  break;
    case 1: base = NO_COPO[copoAtual];    garra = GARRA_ABERTA;  break;
    case 2: base = NO_COPO[copoAtual];    garra = GARRA_FECHADA; break;
    case 3: base = ACIMA_COPO[copoAtual]; garra = GARRA_FECHADA; break;
    case 4: base = ACIMA_ESTEIRA;         garra = GARRA_FECHADA; break;
    case 5: base = NA_ESTEIRA;            garra = GARRA_FECHADA; break;
    case 6: base = NA_ESTEIRA;            garra = GARRA_ABERTA;  break;
    case 7: base = ACIMA_ESTEIRA;         garra = GARRA_ABERTA;  break;
    default: base = inicial;              garra = inicial[5];    break;   // 9: home
  }
  for (int i = 0; i < N; i++) dest[i] = base[i];
  dest[5] = garra;
}

const char* NOME_POSE[NPOSES] = {
  "ACIMA DO COPO", "DESCE NO COPO", "FECHA A GARRA", "SOBE COM O COPO",
  "ACIMA DA ESTEIRA", "DESCE NA ESTEIRA", "ABRE A GARRA", "SOBE SEM O COPO", "VOLTA PARA O HOME"
};

// =====================================================================
// VARIAVEIS DE CONTROLE
// =====================================================================
float atual[N], origem[N], alvo[N];
int direcao[N] = {0};
unsigned long ultimoPasso[N] = {0};
bool automaticoAtivo = false;
unsigned long inicioAuto = 0, duracaoAuto = 0, ultimaAtualizacao = 0;
String entrada = "";
bool ignorarLF = false;

// estados para a IHM
bool homeOk = true, homeExecutando = false;   // v7d: sem rotina de home, sempre liberado
bool cicloExecutando = false, cicloConcluido = false;
int  passoCiclo = 0;
bool espFalha = false; uint16_t codFalha = 0;
uint16_t cmdAnterior = 0;
unsigned long ultimoCmdIHM = 0;
bool jogPelaIHM[N] = {false};

// =====================================================================
// PWM / MOVIMENTO (igual ao teste manual)
// =====================================================================
void enviarAngulo(int i, float angulo) {
  angulo = constrain(angulo, (float)angMin[i], (float)angMax[i]);
  float pulso = pwmMin[i] + (pwmMax[i] - pwmMin[i]) * angulo / 180.0f;
  uint32_t duty = (uint32_t)roundf(pulso * 16384.0f / 20000.0f);
  ledcWrite(pinos[i], duty);
}

float curvaSuave(float t) {
  t = constrain(t, 0.0f, 1.0f);
  return t*t*t*(t*(6.0f*t-15.0f)+10.0f);
}

void atualizarAutomatico() {
  if (!automaticoAtivo) return;
  float t = (float)(millis() - inicioAuto) / duracaoAuto;
  t = constrain(t, 0.0f, 1.0f);
  float s = curvaSuave(t);
  for (int i = 0; i < N; i++) {
    atual[i] = origem[i] + (alvo[i] - origem[i]) * s;
    enviarAngulo(i, atual[i]);
  }
  if (t >= 1.0f) {
    automaticoAtivo = false;
    Serial.println("TRAJETORIA COMANDADA CONCLUIDA");
  }
}

void congelarAutomatico() {
  atualizarAutomatico();
  automaticoAtivo = false;
  for (int i = 0; i < N; i++) { origem[i] = atual[i]; alvo[i] = atual[i]; }
}

void iniciarManual(int i, int sentido) {
  if (SERVO_TRAVADO[i]) { Serial.print("S"); Serial.print(i + 1); Serial.println(" TRAVADO (punho rotacao nao se move nesta versao)"); return; }
  if (automaticoAtivo) congelarAutomatico();
  direcao[i] = sentido * inverter[i];
  ultimoPasso[i] = millis();
  Serial.print("MANUAL S"); Serial.print(i + 1); Serial.print(" - "); Serial.println(nomes[i]);
}

void pararServo(int i) {
  if (automaticoAtivo) congelarAutomatico();
  direcao[i] = 0;
  alvo[i] = atual[i];
}

void pararTudo() {
  congelarAutomatico();
  for (int i = 0; i < N; i++) { direcao[i] = 0; alvo[i] = atual[i]; jogPelaIHM[i] = false; }
  homeExecutando = false;
  cicloExecutando = false;
  Serial.println("TODOS OS MOVIMENTOS INTERROMPIDOS");
}

void atualizarManual() {
  unsigned long agora = millis();
  for (int i = 0; i < N; i++) {
    if (direcao[i] == 0) continue;
    if (agora - ultimoPasso[i] < intervaloManual) continue;
    ultimoPasso[i] = agora;
    float proximo = constrain(atual[i] + direcao[i] * passoManual, (float)angMin[i], (float)angMax[i]);
    if (proximo == atual[i]) { direcao[i] = 0; continue; }   // chegou no limite
    atual[i] = proximo;
    alvo[i] = proximo;
    enviarAngulo(i, proximo);
    if (fmodf(proximo, 10.0f) == 0.0f) {         // mostra o angulo a cada 10 graus (como no programa antigo)
      Serial.print("S"); Serial.print(i + 1); Serial.print(" | Comando: "); Serial.println(proximo, 0);
    }
    if (proximo == angMin[i] || proximo == angMax[i]) {
      direcao[i] = 0;
      Serial.print("S"); Serial.print(i + 1); Serial.println(" | LIMITE ATINGIDO");
    }
  }
}

void iniciarAutomatico(const int destinos[N]) {
  congelarAutomatico();
  for (int i = 0; i < N; i++) direcao[i] = 0;
  float maior = 0;
  for (int i = 0; i < N; i++) {
    origem[i] = atual[i];
    alvo[i] = SERVO_TRAVADO[i] ? atual[i] : destinos[i];   // servo travado nao sai do lugar
    float d = fabsf(alvo[i] - origem[i]);
    if (d > maior) maior = d;
  }
  if (maior < 0.01f) return;            // ja esta no alvo
  duracaoAuto = (unsigned long)(maior / velocidadeAuto * 1000.0f);
  if (duracaoAuto < tempoMinimo) duracaoAuto = tempoMinimo;
  inicioAuto = millis();
  automaticoAtivo = true;
}

// =====================================================================
// HOME E CICLO
// =====================================================================
// move so um servo (os outros ficam onde estao)
void moverUmServo(int idx, int angulo) {
  int dest[N];
  for (int j = 0; j < N; j++) dest[j] = (int)roundf(atual[j]);
  dest[idx] = angulo;
  iniciarAutomatico(dest);
  if (!automaticoAtivo) {               // ja estava no lugar: segura 300 ms para a sequencia andar
    for (int i = 0; i < N; i++) { origem[i] = atual[i]; alvo[i] = atual[i]; }
    duracaoAuto = 300; inicioAuto = millis(); automaticoAtivo = true;
  }
}

void avancarCopo() {
  copoAtual++;
  if (copoAtual >= COPOS_USADOS) {
    copoAtual = 0;
    Serial.println("CAIXA VAZIA: o proximo ciclo comeca do COPO 1 (abastecer a caixa)");
  } else {
    Serial.print("PROXIMO: COPO "); Serial.println(copoAtual + 1);
  }
}

void iniciarHome() {
  // v7d: SEM sequencia de home. Vai direto (todos juntos, suave) para a posicao inicial.
  for (int i = 0; i < N; i++) { direcao[i] = 0; jogPelaIHM[i] = false; }
  if (cicloExecutando && passoCiclo >= 3) avancarCopo();   // o copo ja tinha saido da caixa
  cicloExecutando = false;
  passoCiclo = 0;
  homeExecutando = false;
  homeOk = true;
  iniciarAutomatico(inicial);
  Serial.println("INDO PARA A POSICAO INICIAL");
}

void atualizarHome() {
  if (!homeExecutando || automaticoAtivo) return;   // espera terminar o movimento atual
  // (FUTURO ENCODER) no passo 0, so avance quando o encoder confirmar a referencia
  passoHome++;
  if (passoHome <= NHOME) {                          // um servo de cada vez (sem o travado)
    int idx = ORDEM_HOME[passoHome - 1];
    moverUmServo(idx, inicial[idx]);
    Serial.print("HOME "); Serial.print(passoHome + 1); Serial.print("/"); Serial.print(NHOME + 2); Serial.print(": "); Serial.println(nomes[idx]);
  } else if (passoHome == NHOME + 1) {               // base volta para o home
    moverUmServo(0, inicial[0]);
    Serial.print("HOME "); Serial.print(NHOME + 2); Serial.print("/"); Serial.print(NHOME + 2); Serial.println(": BASE PARA O HOME");
  } else {                                           // fim
    homeExecutando = false;
    homeOk = true;
    Serial.println("HOME CONCLUIDO");
  }
}

// =====================================================================
// v8: SEQUENCIA DO PROJETO (1 COPO) - um servo por passo, na ordem abaixo.
// Para mudar: troque os numeros. SEQ_SERVO = qual servo (1..6), SEQ_ANG = angulo.
// SEQ_SERVO = 0 significa "voltar para a posicao inicial (home)".
// =====================================================================
const int NSEQ = 14;
const int SEQ_SERVO[NSEQ] = { 1,   6,  5,   3,  2,   3,    5,  6,   2,   1,   3,   2,  6, 0 };
const int SEQ_ANG[NSEQ]   = { 128, 175, 15, 168, 68, 164, 10, 150,  95,  90,  180, 90, 180, 0 };
void montarPasso(int k, int dest[N]) {
  if (SEQ_SERVO[k] == 0) { for (int i = 0; i < N; i++) dest[i] = inicial[i]; return; }
  for (int i = 0; i < N; i++) dest[i] = (int)roundf(atual[i]);     // os outros ficam onde estao
  dest[SEQ_SERVO[k] - 1] = SEQ_ANG[k];
}
void mostrarPasso(int k) {
  Serial.print("PASSO "); Serial.print(k + 1); Serial.print("/"); Serial.print(NSEQ); Serial.print(": ");
  if (SEQ_SERVO[k] == 0) { Serial.println("HOME (posicao inicial)"); return; }
  Serial.print("S"); Serial.print(SEQ_SERVO[k]); Serial.print(" "); Serial.print(nomes[SEQ_SERVO[k] - 1]);
  Serial.print(" -> "); Serial.println(SEQ_ANG[k]);
}

void iniciarCiclo() {
  if (homeExecutando || cicloExecutando) return;
  cicloExecutando = true;
  cicloConcluido = false;
  if (passoCiclo >= NSEQ) passoCiclo = 0;          // continua do passo onde parou (0 = comeco)
  Serial.println("=== SEQUENCIA INICIADA ===");
  int d[N]; montarPasso(passoCiclo, d);
  iniciarAutomatico(d);
  mostrarPasso(passoCiclo);
}

void iniciarCicloAntigo() {
  if (homeExecutando || cicloExecutando) return;
  cicloExecutando = true;
  cicloConcluido = false;
  if (passoCiclo >= NPOSES) passoCiclo = 0;       // continua da pose onde parou (0 = comeco)
  int d[N]; montarPose(passoCiclo, d);
  iniciarAutomatico(d);
  Serial.print("CICLO - COPO "); Serial.print(copoAtual + 1);
  Serial.print(" - POSE "); Serial.print(passoCiclo + 1); Serial.print(" "); Serial.println(NOME_POSE[passoCiclo]);
}

void atualizarCiclo() {
  if (!cicloExecutando || automaticoAtivo) return;   // espera terminar o passo atual
  passoCiclo++;
  if (passoCiclo >= NSEQ) {
    cicloExecutando = false;
    cicloConcluido = true;
    passoCiclo = 0;
    Serial.println("=== SEQUENCIA CONCLUIDA ===");
    return;
  }
  int d[N]; montarPasso(passoCiclo, d);
  iniciarAutomatico(d);
  mostrarPasso(passoCiclo);
}

void atualizarCicloAntigo() {
  if (!cicloExecutando || automaticoAtivo) return;
  passoCiclo++;
  if (passoCiclo >= NPOSES) {
    cicloExecutando = false;
    cicloConcluido = true;
    passoCiclo = 0;                                  // proximo ciclo comeca do inicio
    Serial.print("CICLO CONCLUIDO - COPO "); Serial.println(copoAtual + 1);
    avancarCopo();                                   // se o bit13 continuar ligado, recomeca sozinho
    return;
  }
  int d[N]; montarPose(passoCiclo, d);
  iniciarAutomatico(d);
  Serial.print("POSE "); Serial.print(passoCiclo + 1); Serial.print(" "); Serial.println(NOME_POSE[passoCiclo]);
}

// =====================================================================
// COMANDOS DA IHM (HR10)
// =====================================================================
bool bitDe(uint16_t w, int b) { return (w >> b) & 1; }

void tratarComandosIHM() {
  uint16_t cmd = hr[HR_CMD];
  bool ihmOnline = (millis() - ultimoCmdIHM) < WATCHDOG_MS;
  if (!ihmOnline) cmd = 0;               // sem IHM: considera tudo solto

  // reset de falhas (bit15)
  if (bitDe(cmd, 15)) { espFalha = false; codFalha = 0; }

  // home (bit0, borda de subida)
  if (bitDe(cmd, 0) && !bitDe(cmdAnterior, 0)) iniciarHome();

  // parar ciclo onde estiver (bit14) - guarda a pose para continuar depois
  if (bitDe(cmd, 14) && cicloExecutando) {
    congelarAutomatico();
    cicloExecutando = false;
    Serial.println("CICLO PARADO PELA IHM (continua da mesma pose no proximo inicio)");
  }

  // rodar ciclo (bit13): enquanto ligado e sem parar, inicia/repete o ciclo
  if (bitDe(cmd, 13) && !bitDe(cmd, 14)) iniciarCiclo();

  // manual (bit1..12): segura = anda, solta = para
  if (!homeExecutando && !cicloExecutando) {
    for (int i = 0; i < N; i++) {
      int sentido = 0;
      for (int k = 0; k < 12; k++)
        if (JOGS[k].idx == i && bitDe(cmd, JOGS[k].bit)) sentido = JOGS[k].sentido;
      if (sentido != 0) {
        if (!jogPelaIHM[i] || direcao[i] != sentido * inverter[i]) iniciarManual(i, sentido);
        jogPelaIHM[i] = true;
      } else if (jogPelaIHM[i]) {
        pararServo(i);
        jogPelaIHM[i] = false;
      }
    }
  }
  cmdAnterior = cmd;
}

bool lerLibera() {
  bool nivel = digitalRead(PINO_LIBERA);
  return SINAL_ATIVO_EM_LOW ? !nivel : nivel;
}

void tratarSinalDigital() {
  bool b = lerLibera();
  if (b != liberaBruto) { liberaBruto = b; liberaMudou = millis(); }
  if (millis() - liberaMudou >= FILTRO_MS && liberaFiltrado != liberaBruto) {
    liberaFiltrado = liberaBruto;
    Serial.println(liberaFiltrado ? "SINAL DO CLP: LIGOU (pode pegar o copo)" : "SINAL DO CLP: DESLIGOU");
    if (liberaFiltrado) {                       // borda de subida = 1 ciclo
      if (cicloExecutando)  Serial.println("  ignorado: ciclo ja em andamento");
      else                       iniciarCiclo();
    }
  }
  // home automatico ao ligar
  if (HOME_AO_LIGAR && !homeInicialFeito && millis() > 3000) {
    homeInicialFeito = true;
    Serial.println("POSICAO INICIAL AO LIGAR");
    iniciarHome();
  }
  // simulacao pelo USB: repete o ciclo sozinho
  if (simulacaoUSB && homeOk && !cicloExecutando && !homeExecutando) iniciarCiclo();
}

void atualizarRegistradores() {
  for (int n = 0; n < N; n++) hr[n] = (uint16_t)(int16_t)roundf(atual[IHM_PARA_IDX[n]]);
  uint16_t st = 0;
  for (int n = 0; n < N; n++) {
    int i = IHM_PARA_IDX[n];
    bool mov = (direcao[i] != 0) || (automaticoAtivo && fabsf(alvo[i] - origem[i]) > 0.01f);
    if (mov) st |= (1 << n);
  }
  if (espFalha)        st |= (1 << 8);
  if (homeOk)          st |= (1 << 9);
  if (homeExecutando)  st |= (1 << 10);
  if (cicloExecutando) st |= (1 << 11);
  if (cicloConcluido)  st |= (1 << 12);
  hr[HR_STATUS] = st;
  hr[HR_FALHA]  = codFalha;
  hr[8]         = copoAtual + 1;          // copo do proximo ciclo (1..4)
}

// =====================================================================
// MODBUS RTU ESCRAVO (FC03 ler, FC06 escrever 1, FC16 escrever varios)
// =====================================================================
uint8_t rxBuf[64]; int rxLen = 0; unsigned long ultimoByte = 0;
const unsigned long FIM_QUADRO_US = 4000;   // ~3,5 caracteres a 9600 bps

uint16_t crc16(const uint8_t* d, int n) {
  uint16_t crc = 0xFFFF;
  for (int i = 0; i < n; i++) {
    crc ^= d[i];
    for (int b = 0; b < 8; b++) crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : crc >> 1;
  }
  return crc;
}

void mbEnviar(uint8_t* d, int n) {
  uint16_t c = crc16(d, n);
  d[n] = c & 0xFF; d[n + 1] = c >> 8;
  digitalWrite(RS485_DE_RE, HIGH);
  RS.write(d, n + 2);
  RS.flush();                              // espera sair o ultimo byte
  digitalWrite(RS485_DE_RE, LOW);
}

void mbExcecao(uint8_t fc, uint8_t cod) {
  uint8_t r[5] = {MB_ID, (uint8_t)(fc | 0x80), cod};
  mbEnviar(r, 3);
}

void mbProcessar(uint8_t* f, int n) {
  if (n < 8 || f[0] != MB_ID) return;                       // nao e para mim
  uint16_t c = crc16(f, n - 2);
  if ((c & 0xFF) != f[n - 2] || (c >> 8) != f[n - 1]) return; // CRC errado
  uint8_t fc = f[1];
  uint16_t ad = (f[2] << 8) | f[3];
  uint16_t q  = (f[4] << 8) | f[5];
  uint8_t r[64];
  if (fc == 3) {                                            // ler registradores
    if (q < 1 || q > 25 || ad + q > NREG) { mbExcecao(fc, 2); return; }
    r[0] = MB_ID; r[1] = 3; r[2] = q * 2;
    for (int i = 0; i < q; i++) { r[3 + 2*i] = hr[ad + i] >> 8; r[4 + 2*i] = hr[ad + i] & 0xFF; }
    mbEnviar(r, 3 + q * 2);
  } else if (fc == 6) {                                     // escrever 1 registrador
    if (ad >= NREG) { mbExcecao(fc, 2); return; }
    hr[ad] = q;
    if (ad == HR_CMD) ultimoCmdIHM = millis();
    memcpy(r, f, 6); mbEnviar(r, 6);
  } else if (fc == 16) {                                    // escrever varios
    if (q < 1 || ad + q > NREG || n < 9 + q * 2) { mbExcecao(fc, 2); return; }
    for (int i = 0; i < q; i++) {
      hr[ad + i] = (f[7 + 2*i] << 8) | f[8 + 2*i];
      if (ad + i == HR_CMD) ultimoCmdIHM = millis();
    }
    memcpy(r, f, 6); mbEnviar(r, 6);
  } else {
    mbExcecao(fc, 1);                                       // funcao nao suportada
  }
}

void mbLoop() {
  while (RS.available()) {
    if (rxLen < (int)sizeof(rxBuf)) rxBuf[rxLen++] = RS.read(); else RS.read();
    ultimoByte = micros();
  }
  if (rxLen > 0 && (micros() - ultimoByte) > FIM_QUADRO_US) {
    mbProcessar(rxBuf, rxLen);
    rxLen = 0;
  }
}

// =====================================================================
// COMANDOS PELO USB (Monitor Serial 115200) - para teste e para ensinar poses
// =====================================================================
void mostrarPosicoes() {
  atualizarAutomatico();
  Serial.println("===== ESTADO DO BRACO (ordem do programa) =====");
  for (int i = 0; i < N; i++) {
    Serial.print("S"); Serial.print(i + 1); Serial.print(" "); Serial.print(nomes[i]);
    Serial.print(" | Comando: "); Serial.println(atual[i], 1);
  }
  Serial.print("Para colar (ACIMA_COPO / NO_COPO / ESTEIRA): {");
  for (int i = 0; i < N; i++) { Serial.print((int)roundf(atual[i])); Serial.print(i < N-1 ? ", " : "},\n"); }
  Serial.print("HR6 status = "); Serial.print(hr[HR_STATUS], BIN);
  Serial.print(" | HR10 cmd = "); Serial.println(hr[HR_CMD], BIN);
  Serial.print("Proximo ciclo: COPO "); Serial.print(copoAtual + 1);
  Serial.print(" | pose do ciclo: "); Serial.println(passoCiclo + 1);
}

bool numeroValido(String t) {
  t.trim();
  if (t.length() == 0 || t.length() > 3) return false;
  for (int i = 0; i < (int)t.length(); i++) if (t[i] < '0' || t[i] > '9') return false;
  return true;
}

// ---------- v7f: HISTORICO DOS COMANDOS (ultimos 20) ----------
const int NHIST = 20;
String historico[NHIST];
int histQtd = 0, histIni = 0;
void guardarHist(const String& c) {
  int pos = (histIni + histQtd) % NHIST;
  historico[pos] = c;
  if (histQtd < NHIST) histQtd++; else histIni = (histIni + 1) % NHIST;
}
void mostrarHist() {
  Serial.println("===== ULTIMOS COMANDOS (do mais antigo ao mais novo) =====");
  for (int k = 0; k < histQtd; k++) {
    Serial.print(k + 1); Serial.print(") "); Serial.println(historico[(histIni + k) % NHIST]);
  }
}
void mostrarPoseAlvo(const int d[N]) {
  Serial.print("Pose depois deste comando: {");
  for (int i = 0; i < N; i++) { Serial.print(d[i]); Serial.print(i < N - 1 ? ", " : "}\n"); }
}

void processar(String cmd) {
  cmd.trim(); cmd.toUpperCase();
  if (cmd != "" && cmd != "HIST" && cmd != "LIMPAHIST") guardarHist(cmd);
  if (cmd == "HIST") { mostrarHist(); return; }
  if (cmd == "LIMPAHIST") { histQtd = 0; histIni = 0; Serial.println("HISTORICO APAGADO"); return; }
  if (cmd == "" || cmd == "PARAR") { pararTudo(); return; }
  if (cmd.startsWith("PARAR S") && cmd.length() == 8 && cmd[7] >= '1' && cmd[7] <= '6') { pararServo(cmd[7] - '1'); return; }
  if (cmd == "POS")   { mostrarPosicoes(); return; }
  if (cmd == "HOME")  { iniciarHome(); return; }
  if (cmd == "CICLO" || cmd == "SEQ" || cmd == "TESTE") { iniciarCiclo(); return; }
  if (cmd == "POSES") { mostrarPoses(); return; }
  if (cmd == "APAGAPOSES") { prefs.begin("poses", false); prefs.clear(); prefs.end(); Serial.println("POSES APAGADAS: reinicie o ESP"); return; }
  if (cmd.startsWith("GRAVA ")) {
    if (cicloExecutando || homeExecutando || automaticoAtivo) { Serial.println("ESPERE O BRACO PARAR"); return; }
    String q = cmd.substring(6); q.trim();
    int cur[N]; for (int i = 0; i < N; i++) cur[i] = (int)roundf(atual[i]);
    int* dst = nullptr;
    if (q == "C1A") dst = ACIMA_COPO[0]; else if (q == "C1N") dst = NO_COPO[0];
    else if (q == "C2A") dst = ACIMA_COPO[1]; else if (q == "C2N") dst = NO_COPO[1];
    else if (q == "EA") dst = ACIMA_ESTEIRA; else if (q == "EN") dst = NA_ESTEIRA;
    if (dst) {
      for (int i = 0; i < N; i++) dst[i] = cur[i];
      salvarPoses(); Serial.print("GRAVADO "); Serial.print(q); Serial.print(": "); imprimirPose("", dst); return;
    }
    if (q == "GA") { GARRA_ABERTA = cur[5];  salvarPoses(); Serial.print("GRAVADO GARRA ABERTA = ");  Serial.println(GARRA_ABERTA);  return; }
    if (q == "GF") { GARRA_FECHADA = cur[5]; salvarPoses(); Serial.print("GRAVADO GARRA FECHADA = "); Serial.println(GARRA_FECHADA); return; }
    Serial.println("USE: GRAVA C1A | C1N | C2A | C2N | EA | EN | GA | GF"); return;
  }
  if (cmd == "SINAL") {
    Serial.print("PINO 18 (nivel eletrico) = "); Serial.print(digitalRead(PINO_LIBERA) ? "ALTO" : "BAIXO");
    Serial.print(" | sinal do CLP = "); Serial.println(lerLibera() ? "LIGADO" : "DESLIGADO");
    return;
  }
  if (cmd == "SIMULAR") {
    simulacaoUSB = !simulacaoUSB;
    Serial.println(simulacaoUSB ? "SIMULACAO LIGADA: o robo repete o ciclo (copo 1-2)" : "SIMULACAO DESLIGADA: termina o ciclo atual e para");
    return;
  }
  if (cmd.startsWith("IR=") && cmd.length() == 4) {        // conferir as poses ensinadas
    if (cicloExecutando || homeExecutando) { Serial.println("ESPERE O CICLO/HOME TERMINAR"); return; }
    int d[N];
    if (cmd[3] >= '1' && cmd[3] <= '4') {
      int c = cmd[3] - '1';
      for (int i = 0; i < N; i++) d[i] = ACIMA_COPO[c][i];
      d[5] = GARRA_ABERTA;
      Serial.print("INDO PARA ACIMA DO COPO "); Serial.println(c + 1);
    } else if (cmd[3] == 'E') {
      for (int i = 0; i < N; i++) d[i] = ACIMA_ESTEIRA[i];
      d[5] = (int)roundf(atual[5]);
      Serial.println("INDO PARA ACIMA DA ESTEIRA");
    } else { Serial.println("USE IR=1..4 OU IR=E"); return; }
    iniciarAutomatico(d); return;
  }
  if (cmd == "1E") { iniciarManual(0, 1); return; }
  if (cmd == "1D") { iniciarManual(0, -1); return; }
  if (cmd == "2D") { iniciarManual(1, 1); return; }
  if (cmd == "2S") { iniciarManual(1, -1); return; }
  if (cmd == "3S") { iniciarManual(2, 1); return; }
  if (cmd == "3D") { iniciarManual(2, -1); return; }
  if (cmd == "4D") { iniciarManual(3, 1); return; }    // v7e: S4 = rotacao da garra
  if (cmd == "4E") { iniciarManual(3, -1); return; }
  if (cmd == "5S") { iniciarManual(4, 1); return; }    // v7e: S5 = sobe/desce da garra
  if (cmd == "5D") { iniciarManual(4, -1); return; }
  if (cmd == "6A") { iniciarManual(5, -1); return; }
  if (cmd == "6F") { iniciarManual(5, 1); return; }
  if (cmd.startsWith("TODOS=")) {
    String dados = cmd.substring(6); int dest[N];
    for (int i = 0; i < N; i++) {
      int v = dados.indexOf(','); String valor;
      if (i < N - 1) { if (v < 0) { Serial.println("ERRO: faltam angulos"); return; } valor = dados.substring(0, v); dados = dados.substring(v + 1); }
      else { if (v >= 0) { Serial.println("ERRO: angulos demais"); return; } valor = dados; }
      valor.trim();
      if (!numeroValido(valor)) { Serial.println("Angulo invalido"); return; }
      int a = valor.toInt();
      if (a < angMin[i] || a > angMax[i]) { Serial.println("FORA DO LIMITE"); return; }
      dest[i] = a;
    }
    iniciarAutomatico(dest); mostrarHist(); mostrarPoseAlvo(dest); return;
  }
  if (cmd.length() >= 4 && cmd[0] == 'S' && cmd[1] >= '1' && cmd[1] <= '6' && cmd[2] == '=') {
    int i = cmd[1] - '1'; String valor = cmd.substring(3); valor.trim();
    if (!numeroValido(valor)) { Serial.println("Angulo invalido"); return; }
    int a = valor.toInt();
    if (a < angMin[i] || a > angMax[i]) { Serial.println("FORA DO LIMITE"); return; }
    int dest[N]; for (int j = 0; j < N; j++) dest[j] = (int)roundf(atual[j]);
    dest[i] = a; iniciarAutomatico(dest); mostrarHist(); mostrarPoseAlvo(dest); return;
  }
  Serial.println("COMANDO DESCONHECIDO");
}

// =====================================================================
// SETUP / LOOP
// =====================================================================
void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("INICIANDO BRACO ROBOTICO - v8 SEQUENCIA DO PROJETO (1 COPO) | teste: digite SEQ");

  for (int i = 0; i < N; i++) {
    if (!ledcAttachChannel(pinos[i], frequencia, resolucao, canais[i])) {
      Serial.print("ERRO PWM S"); Serial.println(i + 1);
      espFalha = true; codFalha = 10 + i;     // falha 11..16 = PWM do servo 1..6
      continue;
    }
    int a0 = SERVO_TRAVADO[i] ? ANG_TRAVADO : inicial[i];
    atual[i] = origem[i] = alvo[i] = a0;
    enviarAngulo(i, a0);
  }

  carregarPoses();
  if (MODO_DIGITAL) {
    pinMode(PINO_LIBERA, INPUT_PULLUP);       // opto puxa para o GND quando o CLP liga o Y4
    Serial.println("MODO DIGITAL: sinal do CLP no pino 18 (Y4 -> PC817)");
  } else {
    pinMode(RS485_DE_RE, OUTPUT);
    digitalWrite(RS485_DE_RE, LOW);           // comeca recebendo
    RS.begin(MB_BAUD, SERIAL_8N1, RS485_RX, RS485_TX);
  }

  if (!MODO_DIGITAL) Serial.println("MODBUS RTU: ID 2, 9600 8N1");
  Serial.println("USB: SEQ (roda a sequencia) | POS | HIST | LIMPAHIST | POSES | GRAVA C1A/C1N/C2A/C2N/EA/EN/GA/GF | HOME | CICLO | SINAL | SIMULAR | IR=1..4 / IR=E | 1E 1D 2S 2D ... | S1=120 | TODOS=... | ENTER = parar");
}

void loop() {
  // USB
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (ignorarLF) { ignorarLF = false; if (c == '\n') continue; }
    if (c == '\r' || c == '\n') { if (c == '\r') ignorarLF = true; processar(entrada); entrada = ""; }
    else if (entrada.length() < 100) entrada += c; else entrada = "";
  }

  // Modbus
  if (MODO_DIGITAL) {
    tratarSinalDigital();
  } else {
    mbLoop();
    tratarComandosIHM();
  }

  // Movimento
  unsigned long agora = millis();
  if (agora - ultimaAtualizacao >= intervaloPWM) {
    ultimaAtualizacao = agora;
    atualizarAutomatico();
    atualizarHome();
    atualizarCiclo();
  }
  atualizarManual();
  atualizarRegistradores();
}
