# Braço Robótico — Envasadora Automatizada

Firmware do manipulador robótico de 5 graus de liberdade integrado a uma envasadora automatizada de pequeno porte. Projeto da disciplina de Robótica — Engenharia de Controle e Automação, UNIUBE, 2026/2.

O braço retira um recipiente plástico vazio do suporte de alimentação e o posiciona na esteira, de onde ele segue para a estação de enchimento. Todo o ciclo é executado de forma autônoma após um único comando de início.

**Vídeo da demonstração:** https://www.youtube.com/shorts/Sn4stiHlI6A

---

## Hardware

| Item | Especificação |
|---|---|
| Controlador do braço | ESP32-S3 DevKitC-1 N16R8 |
| Estrutura | Kit BRBOTS BRB-RT5 (5 juntas rotacionais + garra) |
| Servos de maior torque | 3 × MG996R — base, ombro e cotovelo |
| Microservos | 3 × SG90 / MG90S — punho e garra |
| Interface com o CLP | Módulo optoacoplador PC817 |
| CLP da linha | Delta DVP20SX2 |
| IHM da envasadora | Delta DOP-107BV |
| Fonte dos servos | 5 V / 10 A, dedicada, com GND comum ao ESP32 |

---

## Ligações

### Saídas PWM
Periférico LEDC, 50 Hz, pulsos de 500 a 2500 µs.

| Servo | Função | GPIO | Faixa | Home |
|---|---|---|---|---|
| S1 | Base | 4 | 0°–180° | 90° |
| S2 | Ombro | 5 | 50°–180° | 170° |
| S3 | Cotovelo | 6 | 0°–180° | 180° |
| S4 | Rolamento do punho | 7 | 0°–180° | 90° |
| S5 | Inclinação do punho | 15 | 0°–180° | 90° |
| S6 | Garra | 16 | 95°–180° | 180° |

### Entrada digital

| Sinal | GPIO | Observação |
|---|---|---|
| Gatilho de início | 18 | Saída V1 do PC817; pull-up interno; ativo em nível baixo |

O terminal G do lado lógico do PC817 vai ao GND do ESP32. A fonte dos servos deve compartilhar o GND com o microcontrolador, caso contrário os sinais PWM não têm referência comum.

### Cadeia do gatilho

```
sensor de presença do suporte
        ↓ (entrada digital 24 V)
    CLP Delta DVP20SX2
        ↓ saída Y4 (24 V)
    módulo optoacoplador PC817
        ↓ 3,3 V, ativo em nível baixo
    ESP32-S3 — GPIO 18
```

Os sensores de presença são entradas do CLP, não do ESP32. O microcontrolador possui uma única entrada digital.

---

## Funcionamento

O firmware opera como uma máquina de estados não bloqueante. A constante `MODO_DIGITAL = true` seleciona a operação por entrada digital.

1. Na inicialização, o PWM é ativado e as juntas vão para a posição de repouso.
2. O programa aguarda o gatilho. O sinal é filtrado por 50 ms e o ciclo parte na transição para o nível ativo.
3. A sequência de 14 passos é executada: aproximação do suporte, preensão, transferência até a esteira, soltura e retorno ao Home.
4. O programa volta ao estado de espera. Pulsos recebidos durante a execução são ignorados, o que impede a sobreposição de ciclos.

### Interpolação de movimento

Cada segmento usa um polinômio de quinto grau, que anula velocidade e aceleração no início e no fim do movimento:

```
s(t) = 6t⁵ − 15t⁴ + 10t³
q(t) = q_inicial + (q_alvo − q_inicial) · s(t)
```

A duração do segmento é o maior deslocamento angular dividido pela velocidade de referência de 25 °/s, com mínimo de 600 ms. Os comandos são atualizados a cada 20 ms.

---

## Compilação e gravação

1. Instale a Arduino IDE.
2. Em *Arquivo → Preferências → URLs adicionais para gerenciadores de placas*, adicione:
   `https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json`
3. Em *Ferramentas → Placa → Gerenciador de placas*, instale o pacote **esp32** da Espressif.
4. Selecione a placa **ESP32S3 Dev Module** e a porta COM correspondente.
5. Abra o arquivo `.ino`, compile e grave.
6. Abra o monitor serial em **115200 bit/s** para os comandos de diagnóstico e ajuste individual de servos.

---

## Limitações conhecidas

- O controle é em malha aberta: o programa conhece a posição comandada, não a posição física real. Obstrução, perda de força ou erro mecânico não são detectados automaticamente.
- Não há sinal de retorno de "ciclo concluído" para o CLP.
- A comunicação Modbus RS-485 com o painel Beckhoff CP6608 não foi implementada; o arquivo ainda contém código legado dessa tentativa, inativo.
- As rotinas de quatro recipientes e de gravação de poses em `Preferences` permanecem no código, mas não fazem parte da sequência ativa.

---

## Equipe

| Nome | RA |
|---|---|
| Luiz Felipe Gomes Firmino | 5163134 |
| Maycon Jhonatan Silva Reis | 5161942 |
| Kayke Flausino de Oliveira | 5160379 |
| Erick Vinicios Ferreira | 5159707 |
| Kaio Ferreira Lino | 5160417 |
| Lorran Minaré Silva | 5162806 |

**Professor orientador:** Cleiton Silvano Goulart
