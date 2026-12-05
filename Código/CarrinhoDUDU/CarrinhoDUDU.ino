/**
 * @file CarrinhoDUDU.ino
 * @brief Firmware da unidade embarcada (ATmega328P) do Carrinho DUDU.
 *
 * Funcionamento geral:
 *  - Recebe comandos "direita,esquerda,botao\n" via UART (modulo BLE/HM-10).
 *  - Controla dois motores com PWM (Timer0) por um driver L293D.
 *  - Mantem o laser pulsando (Timer1).
 *  - Le o receptor optico (LDR) pelo ADC; ao detectar impacto, perde uma vida.
 *  - Maquina de estados: NORMAL -> ROTACIONANDO -> RECUPERACAO -> NORMAL,
 *    ou ELIMINADO apos perder as tres vidas.
 *  - Timer2 gera uma base de tempo de 1 ms para os temporizadores.
 *
 * REVISAO (resumo das alteracoes em relacao a versao anterior):
 *  [1] F_CPU protegido por #ifndef (evita aviso de redefinicao na Arduino IDE).
 *  [2] Laser: OCR1B definido explicitamente e comentario corrigido para
 *      descrever o comportamento real (alterna OC1B uma vez por periodo).
 *  [3] Removido o codigo morto que ficava depois do while(1) no main().
 *  [4] Comentarios ampliados em todo o arquivo.
 *
 * A estrutura, os nomes das funcoes, a maquina de estados e o protocolo
 * de comunicacao foram mantidos.
 */

#include <avr/io.h>
#include <stdint.h>
#include <avr/interrupt.h>

// ============================================================
// CONFIGURACOES E VARIAVEIS GLOBAIS
// ============================================================

// Numero de vidas perdidas (0 = tres vidas, 3 = eliminado)
volatile uint8_t cont = 0;

// Estados da maquina de estados do carrinho
#define ESTADO_NORMAL 0       // Anda normalmente e detecta impactos
#define ESTADO_ROTACIONANDO 1 // Gira no proprio eixo apos ser atingido
#define ESTADO_RECUPERACAO 2  // Parado, imune, aguardando o tempo de recuperacao
#define ESTADO_ELIMINADO 3    // Sem vidas; so reinicia pelo botao do joystick

// Tempos (em milissegundos, contados pelo Timer2)
#define TEMPO_RECUPERACAO 5000 // Duracao total (giro + parado) apos o impacto
#define TEMPO_GIRO 1000        // Parte inicial da recuperacao em que o carrinho gira

// Limiar do ADC (0 a 1023) a partir do qual considera-se que o laser atingiu o LDR.
// Depende da luz ambiente; ajuste conforme o local de teste.
#define LIMIAR_LDR 700

// Variaveis compartilhadas entre ISRs e o laco principal (por isso volatile)
volatile uint8_t estado = ESTADO_NORMAL;
volatile uint8_t flag_impacto = 0;          // Setada pela ISR do ADC ao detectar impacto
volatile uint16_t tempo_recuperacao_ms = 0; // Contador da recuperacao (incrementado no Timer2)
volatile uint16_t tempo_giro_ms = 0;        // Contador do giro (incrementado no Timer2)
volatile uint16_t leitura_ldr_atual = 0;    // Ultima leitura do ADC
volatile uint16_t contador_ldr_uart = 0;    // Conta ms para enviar o LDR pela UART

// [REVISAO 1] A Arduino IDE ja define F_CPU; so definimos se estiver ausente.
#ifndef F_CPU
#define F_CPU 16000000UL
#endif

// Configuracao da UART (9600 baud, 8N1)
#define BAUD 9600UL
#define UBRR_VALUE ((F_CPU / (16UL * BAUD)) - 1)

// Velocidades atuais dos motores (-255 a 255; sinal = sentido)
volatile int16_t velocidade_direita = 0;
volatile int16_t velocidade_esquerda = 0;

// Estado anterior do botao (para detectar a transicao solto -> pressionado)
volatile uint8_t botao_anterior = 0;

// Buffer circular de recepcao da UART (preenchido pela ISR)
#define RX_BUFFER_SIZE 32

volatile uint8_t rx_buffer[RX_BUFFER_SIZE];
volatile uint8_t rx_head = 0; // Indice de escrita (ISR)
volatile uint8_t rx_tail = 0; // Indice de leitura (laco principal)

// Buffer onde a linha de comando e montada ate receber '\n'
char buffer_comando[16];
uint8_t indice_comando = 0;

// ============================================================
// PROTOTIPOS
// ============================================================
void init_timer2(void);
void controlar_motor(void);
void valores_motor(void);
void perde_ponto(void);
void rotacionar(void);
void finalizar(void);
void atualizar_estado(void);
void desligar_sistema(void);
uint16_t ler_tempo_recuperacao(void);
uint16_t ler_tempo_giro(void);
void reiniciar_vidas(void);

// ============================================================
// INICIALIZACAO DOS PERIFERICOS
// ============================================================

// UART: 9600 baud, 8 bits de dados, interrupcao de recepcao habilitada
void init_uart(void) {

  UBRR0H = (uint8_t)(UBRR_VALUE >> 8);
  UBRR0L = (uint8_t)UBRR_VALUE;

  // Formato do quadro: 8 bits de dados
  UCSR0C = _BV(UCSZ01) | _BV(UCSZ00);

  // Habilita receptor, transmissor e interrupcao de recepcao
  UCSR0B = _BV(RXEN0) | _BV(TXEN0) | _BV(RXCIE0);
}

// Configura os motores (direcao + PWM)
void init_motor(void) {

  // Pinos de sentido do L293D: PB1/PB3 (direito) e PB4/PB5 (esquerdo)
  DDRB |= _BV(PB1) | _BV(PB3) | _BV(PB4) | _BV(PB5);

  // Saidas PWM: OC0A (PD6) e OC0B (PD5)
  DDRD |= _BV(PD5) | _BV(PD6);

  // Timer0: Fast PWM, saida nao invertida
  TCCR0A = _BV(COM0A1) | _BV(COM0B1) | _BV(WGM01) | _BV(WGM00);

  // Prescaler 64 (PWM de aproximadamente 976 Hz)
  TCCR0B = _BV(CS01) | _BV(CS00);

  // Duty cycle inicial: 0%
  OCR0A = 0;
  OCR0B = 0;
}

// Configura o laser
// [REVISAO 2] Comportamento real desta configuracao:
//  - Timer1 em modo CTC, com TOP = OCR1A = 15624 e prescaler 1024,
//    o que resulta em um periodo de 1 s (16 MHz / 1024 / 15625).
//  - O pino OC1B (PB2) alterna quando TCNT1 == OCR1B. Com OCR1B = 0, a
//    comparacao ocorre uma vez por periodo; logo o laser muda de estado
//    a cada 1 s (pisca a ~0,5 Hz: 1 s ligado, 1 s desligado).
//  - Para piscar mais rapido, reduza OCR1A mantendo OCR1B = 0.
void init_laser(void) {

  // PB2 / OC1B como saída
  DDRB |= _BV(PB2);

  // Timer1: alterna OC1B a cada comparacao com OCR1B
  TCCR1A = _BV(COM1B0);

  // CTC (TOP = OCR1A), prescaler 1024
  TCCR1B = _BV(WGM12) | _BV(CS12) | _BV(CS10);

  OCR1A = 15624; // TOP: define o periodo de 1 s
  OCR1B = 0;     // Ponto de alternancia do pino (agora explicito)

  TCNT1 = 0;
}

// Desliga o laser: para o Timer1 e forca o pino em nivel baixo
void desligar_laser(void) {
  TCCR1A = 0;
  TCCR1B = 0;
  PORTB &= ~_BV(PB2);
}

// Timer2: base de tempo de 1 ms
void init_timer2(void) {

  // Modo CTC
  TCCR2A = _BV(WGM21);

  // Prescaler 64
  TCCR2B = _BV(CS22);

  // Interrupção a cada 1 ms: 16 MHz / 64 / 250 = 1000 Hz
  OCR2A = 249;

  TCNT2 = 0;

  // Habilita interrupção de comparação A
  TIMSK2 |= _BV(OCIE2A);
}

// Configura o ADC (leitura continua do LDR em ADC0 / PC0)
void init_adc(void) {
  // PC0 / ADC0 como entrada
  DDRC &= ~_BV(PC0);

  // Referencia de tensao: AVcc
  ADMUX |= _BV(REFS0);

  // Desabilita o buffer digital do pino A0 (reduz ruido)
  DIDR0 |= _BV(ADC0D);

  // Habilita ADC, inicia conversao, auto-trigger (free running),
  // interrupcao do ADC e prescaler 128
  ADCSRA |= _BV(ADEN) | _BV(ADSC) | _BV(ADATE) | _BV(ADIE) | _BV(ADPS2) | _BV(ADPS1) | _BV(ADPS0);
}

// Inicializa os LEDs de vida (PC1, PC2 e PC3)
void ligar_vida(void) {
  DDRC |= _BV(PC1) | _BV(PC2) | _BV(PC3);  // Habilita os pinos como Saída

  PORTC |= _BV(PC1) | _BV(PC2) | _BV(PC3);  // LIGA O LED
}

// ============================================================
// FUNCOES DA UART
// ============================================================

// ISR de recepcao: guarda o byte recebido no buffer circular
ISR(USART_RX_vect) {
  uint8_t dado = UDR0;

  uint8_t proximo = (rx_head + 1) % RX_BUFFER_SIZE;

  // Se o buffer estiver cheio, o byte e descartado
  if (proximo != rx_tail) {
    rx_buffer[rx_head] = dado;
    rx_head = proximo;
  }
}

// Retorna 1 se ha dados no buffer
uint8_t uart_disponivel(void) {
  return rx_head != rx_tail;
}

// Le um byte do buffer (bloqueia se estiver vazio; sempre chame apos uart_disponivel)
uint8_t uart_ler(void) {

  while (rx_head == rx_tail)
    ;

  uint8_t dado = rx_buffer[rx_tail];

  rx_tail = (rx_tail + 1) % RX_BUFFER_SIZE;

  return dado;
}

// Envia um caractere pela UART
void uart_enviar(char dado) {

  while (!(UCSR0A & _BV(UDRE0)))
    ;

  UDR0 = dado;
}

// Envia uma string pela UART
void uart_enviar_string(const char *texto) {

  while (*texto) {

    uart_enviar(*texto);

    texto++;
  }
}

// Envia um numero inteiro (sem sinal) pela UART, em decimal
void uart_enviar_numero(uint16_t numero) {

  char buffer[5];
  uint8_t i = 0;

  if (numero == 0) {

    uart_enviar('0');
    return;
  }

  while (numero > 0) {

    buffer[i++] = (numero % 10) + '0';

    numero /= 10;
  }

  while (i > 0) {

    uart_enviar(buffer[--i]);
  }
}

// Envia a leitura atual do LDR no formato "LDR: 123\r\n"
void uart_enviar_ldr(void) {

  uart_enviar_string("LDR: ");

  uart_enviar_numero(leitura_ldr_atual);

  uart_enviar_string("\r\n");
}

// Converte um numero (com sinal) do texto recebido em inteiro.
// Avanca o ponteiro do texto. Retorna 0 se invalido ou se |valor| > 255.
uint8_t converter_numero(char **texto, int16_t *valor) {

  uint8_t negativo = 0;
  uint16_t numero = 0;
  uint8_t encontrou_digito = 0;

  // Ignora espacos
  while (**texto == ' ') {
    (*texto)++;
  }

  // Verifica o sinal
  if (**texto == '-') {
    negativo = 1;
    (*texto)++;
  } else if (**texto == '+') {
    (*texto)++;
  }

  // Converte os caracteres em numero
  while (**texto >= '0' && **texto <= '9') {

    encontrou_digito = 1;

    numero = numero * 10 + (**texto - '0');

    // Limite maximo do PWM
    if (numero > 255) {
      return 0;
    }

    (*texto)++;
  }

  if (!encontrou_digito) {
    return 0;
  }

  // Aplica o sinal
  if (negativo) {
    *valor = -(int16_t)numero;
  } else {
    *valor = (int16_t)numero;
  }

  return 1;
}

// Envia o LDR pela UART a cada 250 ms (o contador e incrementado no Timer2)
void atualizar_uart_ldr(void) {

  uint8_t enviar = 0;

  // Leitura atomica do contador, pois ele e alterado em uma ISR
  uint8_t sreg = SREG;
  cli();

  if (contador_ldr_uart >= 250) {

    contador_ldr_uart = 0;
    enviar = 1;
  }

  SREG = sreg;

  if (enviar) {

    uart_enviar_ldr();
  }
}

// ============================================================
// FUNCOES DO CARRINHO
// ============================================================

// Interpreta a linha "direita,esquerda,botao" que esta em buffer_comando
// e atualiza os motores. Qualquer erro de formato descarta o quadro inteiro.
void valores_motor(void) {

  char *texto = buffer_comando;

  int16_t direita;
  int16_t esquerda;
  int16_t botao;

  // Converte o primeiro valor (motor direito)
  if (!converter_numero(&texto, &direita)) {
    return;
  }

  if (*texto != ',') return;
  texto++;

  // Converte o segundo valor (motor esquerdo)
  if (!converter_numero(&texto, &esquerda)) {
    return;
  }

  if (*texto != ',') return;
  texto++;

  // Converte o botão
  if (!converter_numero(&texto, &botao)) {
    return;
  }

  // Aceita somente 0 ou 1
  if (botao != 0 && botao != 1) return;

  // Verifica se a mensagem terminou corretamente
  while (*texto == ' ' || *texto == '\r') {
    texto++;
  }

  if (*texto != '\0') return;

  // Detecta a transição de solto para pressionado
  uint8_t pressionado = (botao == 1 && botao_anterior == 0);

  // Atualiza o estado anterior do botão
  botao_anterior = botao;

  // Só permite reiniciar quando eliminado
  if (pressionado && estado == ESTADO_ELIMINADO) {

    reiniciar_vidas();

    return;
  }

  // Fora do estado normal, ignora os comandos dos motores
  if (estado != ESTADO_NORMAL) {
    return;
  }

  velocidade_direita = direita;
  velocidade_esquerda = esquerda;

  controlar_motor();
}

// Aplica as velocidades atuais: define sentido (pinos) e intensidade (PWM)
void controlar_motor(void) {

  uint8_t pwm_direita;
  uint8_t pwm_esquerda;

  // MOTOR DIREITO
  if (velocidade_direita > 0) {

    // Frente
    PORTB |= _BV(PB1);
    PORTB &= ~_BV(PB3);

    pwm_direita = velocidade_direita;

  } else if (velocidade_direita < 0) {

    // Re
    PORTB |= _BV(PB3);
    PORTB &= ~_BV(PB1);

    pwm_direita = -velocidade_direita;

  } else {

    // Parado
    PORTB &= ~(_BV(PB1) | _BV(PB3));

    pwm_direita = 0;
  }


  // MOTOR ESQUERDO
  if (velocidade_esquerda > 0) {

    // Frente
    PORTB |= _BV(PB4);
    PORTB &= ~_BV(PB5);

    pwm_esquerda = velocidade_esquerda;

  } else if (velocidade_esquerda < 0) {

    // Re
    PORTB |= _BV(PB5);
    PORTB &= ~_BV(PB4);

    pwm_esquerda = -velocidade_esquerda;

  } else {

    // Parado
    PORTB &= ~(_BV(PB4) | _BV(PB5));

    pwm_esquerda = 0;
  }

  // Atualiza os registradores PWM
  OCR0A = pwm_direita;
  OCR0B = pwm_esquerda;
}

// Desliga tudo (usado quando o carrinho e eliminado)
void desligar_sistema(void) {

  // Para os motores
  finalizar();

  // Desliga o laser e interrompe o Timer1
  TCCR1A = 0;
  TCCR1B = 0;

  PORTB &= ~_BV(PB2);

  // Desabilita o ADC
  ADCSRA &= ~(_BV(ADEN) | _BV(ADIE));

  // Zera as velocidades
  velocidade_direita = 0;
  velocidade_esquerda = 0;
}

// Restaura as tres vidas e volta ao estado normal (botao do joystick)
void reiniciar_vidas(void) {

  // Garante que os motores estejam parados
  finalizar();

  // Reinicia a quantidade de vidas
  cont = 0;

  // Acende novamente os três LEDs
  PORTC |= _BV(PC1) | _BV(PC2) | _BV(PC3);

  // Zera as velocidades
  velocidade_direita = 0;
  velocidade_esquerda = 0;

  // Reinicia os contadores
  tempo_recuperacao_ms = 0;
  tempo_giro_ms = 0;

  // Limpa possíveis eventos pendentes
  flag_impacto = 0;
  ADCSRA |= _BV(ADIF);

  // Retorna ao estado normal
  estado = ESTADO_NORMAL;

  // Reativa o laser e o ADC
  init_laser();
  init_adc();
}

// ISR do ADC: executada a cada conversao concluida do LDR
ISR(ADC_vect) {

  uint16_t leitura = ADC;

  // Guarda a leitura atual do LDR
  leitura_ldr_atual = leitura;

  // So detecta impacto no estado normal
  if (estado == ESTADO_NORMAL && leitura >= LIMIAR_LDR) {

    flag_impacto = 1;

    // Desativa a interrupção do receptor (reativada ao fim da recuperacao)
    ADCSRA &= ~_BV(ADIE);
  }
}

// Rotina para quando perde a vida
void perde_ponto(void) {
  // Descarta qualquer comando parcial que estivesse sendo montado
  indice_comando = 0;

  // Desliga o laser imediatamente
  desligar_laser();
  // Interrompe qualquer movimento anterior
  finalizar();

  // Apaga o LED correspondente
  switch (cont) {

    case 0:
      PORTC &= ~_BV(PC1);
      break;

    case 1:
      PORTC &= ~_BV(PC2);
      break;

    case 2:
      PORTC &= ~_BV(PC3);
      break;
  }

  cont++;

  // Verifica se perdeu todas as vidas
  if (cont >= 3) {

    estado = ESTADO_ELIMINADO;

    desligar_sistema();

    return;
  }

  // Reinicia os contadores (acesso atomico: sao alterados na ISR do Timer2)
  uint8_t sreg = SREG;
  cli();

  tempo_recuperacao_ms = 0;
  tempo_giro_ms = 0;

  SREG = sreg;

  // Inicia o estado de rotação
  estado = ESTADO_ROTACIONANDO;

  rotacionar();
}

// ISR do Timer2: dispara a cada 1 ms e atualiza os temporizadores
ISR(TIMER2_COMPA_vect) {

  // Controla o intervalo de envio do LDR
  if (contador_ldr_uart < 250) {
    contador_ldr_uart++;
  }

  switch (estado) {

    case ESTADO_ROTACIONANDO:

      // Durante o giro, os dois contadores correm juntos
      tempo_recuperacao_ms++;
      tempo_giro_ms++;

      break;

    case ESTADO_RECUPERACAO:

      tempo_recuperacao_ms++;

      break;

    default:

      break;
  }
}

// Gira o carrinho no proprio eixo (motores em sentidos opostos)
void rotacionar(void) {

  // Motor direito: frente
  PORTB |= _BV(PB1);
  PORTB &= ~_BV(PB3);

  // Motor esquerdo: ré
  PORTB |= _BV(PB5);
  PORTB &= ~_BV(PB4);

  // PWM dos motores
  OCR0A = 180;
  OCR0B = 180;
}

// Ativa quando perde e trava o carrinho
void finalizar(void) {
  // Zera o PWM
  OCR0A = 0;
  OCR0B = 0;

  // Desativa os sentidos
  PORTB &= ~(_BV(PB1) | _BV(PB3) | _BV(PB4) | _BV(PB5));
}

// Le o tempo de recuperacao de forma atomica (variavel de 16 bits)
uint16_t ler_tempo_recuperacao(void) {

  uint8_t sreg = SREG;
  cli();

  uint16_t tempo = tempo_recuperacao_ms;

  SREG = sreg;

  return tempo;
}


// Le o tempo de giro de forma atomica (variavel de 16 bits)
uint16_t ler_tempo_giro(void) {

  uint8_t sreg = SREG;
  cli();

  uint16_t tempo = tempo_giro_ms;

  SREG = sreg;

  return tempo;
}

// Maquina de estados: chamada a cada volta do laco principal
void atualizar_estado(void) {

  switch (estado) {

    case ESTADO_NORMAL:

      // A ISR do ADC sinaliza o impacto; o tratamento acontece aqui, fora da ISR
      if (flag_impacto) {

        flag_impacto = 0;

        perde_ponto();
      }

      break;


    case ESTADO_ROTACIONANDO:

      // Verifica se o tempo de giro terminou
      if (ler_tempo_giro() >= TEMPO_GIRO) {

        finalizar();

        // Passa para recuperação
        estado = ESTADO_RECUPERACAO;
      }

      break;


    case ESTADO_RECUPERACAO:

      // Verifica se completou os cinco segundos
      if (ler_tempo_recuperacao() >= TEMPO_RECUPERACAO) {

        uint8_t sreg = SREG;
        cli();

        tempo_recuperacao_ms = 0;
        tempo_giro_ms = 0;

        // Limpa eventual interrupção pendente do ADC
        ADCSRA |= _BV(ADIF);

        // Retorna ao funcionamento normal
        estado = ESTADO_NORMAL;

        // Reativa o laser e o receptor
        init_laser();
        ADCSRA |= _BV(ADIE);

        SREG = sreg;
      }

      break;


    case ESTADO_ELIMINADO:

      // Mantém o sistema completamente parado
      finalizar();

      break;
  }
}

// ============================================================
// MAIN
// ============================================================
int main(void) {

  // Inicializa os periféricos
  init_motor();
  init_laser();
  init_adc();
  init_uart();
  init_timer2();
  ligar_vida();

  // Habilita interrupções globais
  sei();

  while (1) {

    // Atualiza a maquina de estados (impacto, giro, recuperacao)
    atualizar_estado();

    // Atualiza a transmissão da leitura do LDR
    atualizar_uart_ldr();

    // Consome dados da UART, um byte por volta do laco
    if (uart_disponivel()) {

      char caractere = uart_ler();

      if (caractere == '\n') {

        // Fim da linha: fecha a string e interpreta o comando
        buffer_comando[indice_comando] = '\0';

        valores_motor();

        indice_comando = 0;

      } else {

        // Acumula o caractere, ignorando o excesso se a linha for longa demais
        if (indice_comando < sizeof(buffer_comando) - 1) {

          buffer_comando[indice_comando] = caractere;
          indice_comando++;
        }
      }
    }
  }

  // [REVISAO 3] O bloco duplicado de leitura da UART que existia aqui foi
  // removido: ele ficava depois do while(1) e nunca era executado.
}
