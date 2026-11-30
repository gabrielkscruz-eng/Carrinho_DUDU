#include <avr/io.h>
#include <stdint.h>
#include <avr/interrupt.h>

//Variavel global
volatile uint8_t cont = 0;
#define ESTADO_NORMAL 0
#define ESTADO_ROTACIONANDO 1
#define ESTADO_RECUPERACAO 2
#define ESTADO_ELIMINADO 3
#define TEMPO_RECUPERACAO 5000

#define TEMPO_GIRO 1000

#define LIMIAR_LDR 700

volatile uint8_t estado = ESTADO_NORMAL;
volatile uint8_t flag_impacto = 0;
volatile uint16_t tempo_recuperacao_ms = 0;
volatile uint16_t tempo_giro_ms = 0;
volatile uint16_t leitura_ldr_atual = 0;
volatile uint16_t contador_ldr_uart = 0;

// Frequência do clock
#define F_CPU 16000000UL

// Configuração UART
#define BAUD 9600UL
#define UBRR_VALUE ((F_CPU / (16UL * BAUD)) - 1)

// Variáveis globais de velocidade
volatile int16_t velocidade_direita = 0;
volatile int16_t velocidade_esquerda = 0;
volatile uint8_t botao_anterior = 0;

// Buffer de recepção UART
#define RX_BUFFER_SIZE 32

volatile uint8_t rx_buffer[RX_BUFFER_SIZE];
volatile uint8_t rx_head = 0;
volatile uint8_t rx_tail = 0;
char buffer_comando[16];
uint8_t indice_comando = 0;

// Inicialização ------------------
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

//UART
void init_uart(void) {

  UBRR0H = (uint8_t)(UBRR_VALUE >> 8);
  UBRR0L = (uint8_t)UBRR_VALUE;

  UCSR0C = _BV(UCSZ01) | _BV(UCSZ00);

  UCSR0B = _BV(RXEN0) | _BV(TXEN0) | _BV(RXCIE0);
}

// Configura os motores
void init_motor(void) {

  // Pinos de sentido
  DDRB |= _BV(PB1) | _BV(PB3) | _BV(PB4) | _BV(PB5);

  // Saidas PWM: OC0A (PD6) e OC0B (PD5)
  DDRD |= _BV(PD5) | _BV(PD6);

  // Timer0: Fast PWM, saida nao invertida
  TCCR0A = _BV(COM0A1) | _BV(COM0B1) | _BV(WGM01) | _BV(WGM00);

  // Prescaler 64
  TCCR0B = _BV(CS01) | _BV(CS00);

  // Duty cycle inicial: 0%
  OCR0A = 0;
  OCR0B = 0;
}

// Configura o laser
void init_laser(void) {

  // PB2 / OC1B como saída
  DDRB |= _BV(PB2);

  // Timer1: alterna OC1A a cada comparacao
  TCCR1A = _BV(COM1B0);  // Alterna OC1B

  // CTC, prescaler 1024
  TCCR1B = _BV(WGM12) | _BV(CS12) | _BV(CS10);

  OCR1A = 15624;

  TCNT1 = 0;
}

void desligar_laser(void) {
  TCCR1A = 0;
  TCCR1B = 0;
  PORTB &= ~_BV(PB2);
}

// timer 2
void init_timer2(void) {

  // Modo CTC
  TCCR2A = _BV(WGM21);

  // Prescaler 64
  TCCR2B = _BV(CS22);

  // Interrupção a cada 1 ms
  OCR2A = 249;

  TCNT2 = 0;

  // Habilita interrupção de comparação A
  TIMSK2 |= _BV(OCIE2A);
}

// Configura o ADC
void init_adc(void) {
  // PC0 / ADC0 como entrada
  DDRC &= ~_BV(PC0);

  // Configura a referencia
  ADMUX |= _BV(REFS0);

  // Desabilita o pino A0 como digital
  DIDR0 |= _BV(ADC0D);

  // Configura a interrupção e o Precaller
  ADCSRA |= _BV(ADEN) | _BV(ADSC) | _BV(ADATE) | _BV(ADIE) | _BV(ADPS2) | _BV(ADPS1) | _BV(ADPS0);
}

// Inicaializa a vida
void ligar_vida(void) {
  DDRC |= _BV(PC1) | _BV(PC2) | _BV(PC3);  // Habilita os pinos como Saída

  PORTC |= _BV(PC1) | _BV(PC2) | _BV(PC3);  // LIGA O LED
}
//------------------------------

//Fuções UART
//Recebe as instruçoes
ISR(USART_RX_vect) {
  uint8_t dado = UDR0;

  uint8_t proximo = (rx_head + 1) % RX_BUFFER_SIZE;

  if (proximo != rx_tail) {
    rx_buffer[rx_head] = dado;
    rx_head = proximo;
  }
}

//Verifica o UART
uint8_t uart_disponivel(void) {
  return rx_head != rx_tail;
}

// Le uart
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

// Envia um numero inteiro pela UART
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

// Envia a leitura atual do LDR
void uart_enviar_ldr(void) {

  uart_enviar_string("LDR: ");

  uart_enviar_numero(leitura_ldr_atual);

  uart_enviar_string("\r\n");
}

// Converte um numero recebido em inteiro com sinal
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

void atualizar_uart_ldr(void) {

  uint8_t enviar = 0;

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

// Funções do carrinho-----------------
void valores_motor(void) {

  char *texto = buffer_comando;

  int16_t direita;
  int16_t esquerda;
  int16_t botao;

  // Converte o primeiro valor
  if (!converter_numero(&texto, &direita)) {
    return;
  }

  if (*texto != ',') return;
  texto++;

  // Converte o segundo valor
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

ISR(ADC_vect) {

  uint16_t leitura = ADC;

  // Guarda a leitura atual do LDR
  leitura_ldr_atual = leitura;

  if (estado == ESTADO_NORMAL && leitura >= LIMIAR_LDR) {

    flag_impacto = 1;

    // Desativa a interrupção do receptor
    ADCSRA &= ~_BV(ADIE);
  }
}

// Rotina para quando perde a vida
void perde_ponto(void) {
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

  // Reinicia os contadores
  uint8_t sreg = SREG;
  cli();

  tempo_recuperacao_ms = 0;
  tempo_giro_ms = 0;

  SREG = sreg;

  // Inicia o estado de rotação
  estado = ESTADO_ROTACIONANDO;

  rotacionar();
}


ISR(TIMER2_COMPA_vect) {

  // Controla o intervalo de envio do LDR
  if (contador_ldr_uart < 250) {
    contador_ldr_uart++;
  }

  switch (estado) {

    case ESTADO_ROTACIONANDO:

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

uint16_t ler_tempo_recuperacao(void) {

  uint8_t sreg = SREG;
  cli();

  uint16_t tempo = tempo_recuperacao_ms;

  SREG = sreg;

  return tempo;
}


uint16_t ler_tempo_giro(void) {

  uint8_t sreg = SREG;
  cli();

  uint16_t tempo = tempo_giro_ms;

  SREG = sreg;

  return tempo;
}

void atualizar_estado(void) {

  switch (estado) {

    case ESTADO_NORMAL:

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
//--------------------------

// MAIN----------
int main(void) {

  init_motor();
  init_laser();
  init_adc();
  init_uart();
  init_timer2();
  ligar_vida();
  // Habilita interrupções globais
  sei();

  while (1) {

    atualizar_estado();

    // Atualiza a transmissão da leitura do LDR
    atualizar_uart_ldr();

    // Consome dados da UART
    if (uart_disponivel()) {

      char caractere = uart_ler();

      if (caractere == '\n') {

        buffer_comando[indice_comando] = '\0';

        valores_motor();

        indice_comando = 0;

      } else {

        if (indice_comando < sizeof(buffer_comando) - 1) {

          buffer_comando[indice_comando] = caractere;
          indice_comando++;
        }
      }
    }
  }

  atualizar_estado();
  // Consome dados da UART
  if (uart_disponivel()) {

    char caractere = uart_ler();

    if (caractere == '\n') {

      buffer_comando[indice_comando] = '\0';

      valores_motor();

      indice_comando = 0;
    } else {

      if (indice_comando < sizeof(buffer_comando) - 1) {

        buffer_comando[indice_comando] = caractere;
        indice_comando++;
      }
    }
  }
}

//-----------------------------------