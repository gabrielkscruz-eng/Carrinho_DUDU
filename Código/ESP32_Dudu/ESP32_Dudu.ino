/**
 * @file ESP32_Dudu.ino
 * @brief Firmware do controle remoto (ESP32) do Carrinho DUDU.
 *
 * Funcionamento geral:
 *  - Le um joystick analogico (eixos X e Y) e o botao (SW).
 *  - Converte os eixos em velocidades de cada roda (mistura diferencial).
 *  - Envia, por BLE, a mensagem "direita,esquerda,botao\n" para o modulo
 *    BLE do carrinho (servico FFE0, caracteristica FFE1).
 *  - Recebe as notificacoes com a leitura do LDR ("LDR: 123") e as imprime
 *    no monitor serial.
 *
 * REVISAO (resumo das alteracoes em relacao a versao anterior):
 *  [1] Mistura diferencial: o ATmega espera velocidade da roda direita e da
 *      esquerda, e nao os eixos X e Y. Agora: esquerda = y + x e
 *      direita = y - x, limitadas a +-255.
 *  [2] Ordem de envio corrigida: "direita,esquerda,botao".
 *  [3] Calibracao do centro do joystick na inicializacao.
 *  [4] Reconexao: se estiver conectado sem caracteristica valida, desconecta
 *      para tentar de novo (antes o loop() ficava preso).
 *  [5] MAC_HC05 renomeado para MAC_MODULO_BLE (FFE0/FFE1 e um modulo BLE,
 *      como o HM-10; o HC-05 classico nao usa GATT).
 *  [6] Constantes SINAL_X e SINAL_Y para corrigir a orientacao do joystick
 *      sem mexer na logica.
 *
 * A estrutura, os nomes das funcoes e o protocolo foram mantidos.
 */

#include <BLEDevice.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

// ---------------- CONFIGURACOES ----------------

// Pinos do joystick (GPIO 34 e 35 sao apenas de entrada, o que serve aqui)
#define JOYSTICK_X  34
#define JOYSTICK_Y  35
#define JOYSTICK_SW 27

// Valores padrao do centro do joystick (ADC de 12 bits: 0 a 4095).
// Sao usados se a calibracao automatica falhar.
#define CENTRO_X 1930
#define CENTRO_Y 1930

// Zona morta: leituras proximas ao centro sao tratadas como zero
#define DEADZONE 80

// [REVISAO 3] Calibracao do centro na inicializacao
#define AMOSTRAS_CALIBRACAO 50     // Quantidade de leituras para a media
#define TOLERANCIA_CALIBRACAO 500  // Desvio maximo aceito em relacao ao padrao

// [REVISAO 6] Ajuste de orientacao do joystick.
// Se o carrinho andar para tras ao empurrar para frente, troque SINAL_Y para -1.
// Se virar para o lado contrario ao do joystick, troque SINAL_X para -1.
#define SINAL_X  1
#define SINAL_Y  1

// [REVISAO 5] Endereco MAC do modulo BLE no carrinho (mesmo valor de antes)
#define MAC_MODULO_BLE "CF:F9:77:66:4C:A7"

// UUIDs do servico e da caracteristica de comunicacao serial do modulo BLE
#define SERVICE_UUID        "FFE0"
#define CHARACTERISTIC_UUID "FFE1"

// Intervalos (em milissegundos)
#define INTERVALO_ENVIO 200     // Envio do joystick
#define INTERVALO_CONEXAO 3000  // Tentativa de reconexao

// ---------------- OBJETOS BLE ----------------

BLEClient *cliente = nullptr;
BLERemoteCharacteristic *caracteristica = nullptr;

// ---------------- CALIBRACAO DO JOYSTICK ----------------

// Centros efetivos usados na conversao (iniciam no padrao e sao
// atualizados por calibrarJoystick())
int centroX = CENTRO_X;
int centroY = CENTRO_Y;

// ---------------- CONTROLE DE TEMPO ----------------

unsigned long ultimoEnvio = 0;
unsigned long ultimaTentativa = 0;

// ---------------- RECEPCAO DO LDR ----------------

char bufferLDR[40];
uint8_t indiceLDR = 0;


// =================================================
// 1. RECEPCAO DAS NOTIFICACOES BLE
// =================================================

// Chamada automaticamente a cada notificacao recebida do carrinho.
// Monta a linha caractere a caractere e imprime ao receber '\n'.
// (O parametro foi renomeado para nao ocultar a variavel global.)
void receberLDR(
    BLERemoteCharacteristic *caracteristicaRecebida,
    uint8_t *dados,
    size_t tamanho,
    bool isNotify
) {

    for (size_t i = 0; i < tamanho; i++) {

        char caractere = (char)dados[i];

        if (caractere == '\n') {

            bufferLDR[indiceLDR] = '\0';

            if (indiceLDR > 0) {
                Serial.print("Leitura do sensor: ");
                Serial.println(bufferLDR);
            }

            indiceLDR = 0;
        }

        else if (caractere != '\r') {

            if (indiceLDR < sizeof(bufferLDR) - 1) {
                bufferLDR[indiceLDR++] = caractere;
            } else {
                // Linha longa demais: descarta e recomeca
                indiceLDR = 0;
            }
        }
    }
}


// =================================================
// 2. INICIALIZACAO
// =================================================

void inicializarBLE() {

    // Inicia a pilha BLE (sem nome, pois o ESP32 atua so como cliente)
    BLEDevice::init("");

    cliente = BLEDevice::createClient();

    Serial.println("BLE inicializado!");
}


// =================================================
// 3. CONEXAO COM O MODULO BLE
// =================================================

// (O nome da funcao foi mantido; ela conecta ao modulo BLE do carrinho.)
bool conectarHC05() {

    Serial.println("Conectando ao modulo BLE...");

    if (!cliente->isConnected()) {

        bool conectado = cliente->connect(
            BLEAddress(MAC_MODULO_BLE)
        );

        if (!conectado) {
            Serial.println("Falha na conexao!");
            return false;
        }
    }

    Serial.println("Modulo BLE conectado!");

    // Procura o servico FFE0
    BLERemoteService *servico =
        cliente->getService(BLEUUID(SERVICE_UUID));

    if (servico == nullptr) {

        Serial.println("Servico FFE0 nao encontrado!");

        cliente->disconnect();
        return false;
    }

    // Procura a caracteristica FFE1
    caracteristica = servico->getCharacteristic(
        BLEUUID(CHARACTERISTIC_UUID)
    );

    if (caracteristica == nullptr) {

        Serial.println("Caracteristica FFE1 nao encontrada!");

        cliente->disconnect();
        return false;
    }

    // Verifica permissao de escrita

    if (!caracteristica->canWrite()) {

        Serial.println("Caracteristica sem permissao de escrita!");

        cliente->disconnect();
        caracteristica = nullptr;

        return false;
    }

    // Ativa recepcao de notificacoes (leituras do LDR enviadas pelo carrinho)

    if (caracteristica->canNotify()) {

        caracteristica->registerForNotify(receberLDR);

        Serial.println("Notificacoes do LDR ativadas!");

    } else {

        Serial.println("ATENCAO: FFE1 nao suporta notificacoes!");
    }

    Serial.println("Caracteristica FFE1 pronta!");

    return true;
}


// =================================================
// 4. CONVERSAO DO JOYSTICK
// =================================================

// Converte a leitura bruta (0 a 4095) de um eixo em -255 a 255,
// tomando "centro" como o ponto zero.
int converterEixo(int valor, int centro) {

    if (valor >= centro) {
        return map(valor, centro, 4095, 0, 255);
    }

    return map(valor, 0, centro, -255, 0);
}


// =================================================
// 4.1 CALIBRACAO DO CENTRO  [REVISAO 3]
// =================================================

// Mede o centro de repouso do joystick. Deve ser chamada com o joystick solto
// (ou seja, ao ligar o controle sem tocar nele). Se a media ficar muito
// distante do valor padrao, assume-se que o joystick estava sendo segurado
// e os valores padrao sao mantidos.
void calibrarJoystick() {

    long somaX = 0;
    long somaY = 0;

    for (int i = 0; i < AMOSTRAS_CALIBRACAO; i++) {

        somaX += analogRead(JOYSTICK_X);
        somaY += analogRead(JOYSTICK_Y);

        delay(5);
    }

    int mediaX = somaX / AMOSTRAS_CALIBRACAO;
    int mediaY = somaY / AMOSTRAS_CALIBRACAO;

    if (abs(mediaX - CENTRO_X) <= TOLERANCIA_CALIBRACAO) {
        centroX = mediaX;
    }

    if (abs(mediaY - CENTRO_Y) <= TOLERANCIA_CALIBRACAO) {
        centroY = mediaY;
    }

    Serial.print("Centro X: ");
    Serial.print(centroX);
    Serial.print(" | Centro Y: ");
    Serial.println(centroY);
}


// =================================================
// 5. LEITURA DO JOYSTICK
// =================================================

// Le os eixos e o botao. Ao final, x e y estao em -255 a 255
// (0 = centro) e botao vale 1 quando pressionado.
void lerJoystick(int &x, int &y, int &botao) {

    x = analogRead(JOYSTICK_X);
    y = analogRead(JOYSTICK_Y);

    // O botao usa pull-up: LOW = pressionado
    botao = (digitalRead(JOYSTICK_SW) == LOW) ? 1 : 0;

    // Zona morta ao redor do centro calibrado
    if (abs(x - centroX) < DEADZONE) {
        x = centroX;
    }

    if (abs(y - centroY) < DEADZONE) {
        y = centroY;
    }

    x = converterEixo(x, centroX) * SINAL_X;
    y = converterEixo(y, centroY) * SINAL_Y;
}


// =================================================
// 5.1 MISTURA DIFERENCIAL  [REVISAO 1]
// =================================================

// Converte os eixos do joystick em velocidade de cada roda:
//  - y positivo = frente; x positivo = virar para a direita.
//  - esquerda = y + x e direita = y - x.
//  - O resultado e limitado a +-255, pois o ATmega descarta o quadro
//    inteiro se qualquer valor passar desse limite.
void misturarEixos(int x, int y, int &direita, int &esquerda) {

    direita  = constrain(y - x, -255, 255);
    esquerda = constrain(y + x, -255, 255);
}


// =================================================
// 6. ENVIO DOS DADOS DO JOYSTICK
// =================================================

// Envia "direita,esquerda,botao\n" ao carrinho  [REVISAO 2]
void enviarDados(int direita, int esquerda, int botao) {

    if (caracteristica == nullptr) {
        return;
    }

    char mensagem[40];

    snprintf(
        mensagem,
        sizeof(mensagem),
        "%d,%d,%d\n",
        direita,
        esquerda,
        botao
    );

    // O terceiro parametro (true) pede confirmacao de escrita ao modulo
    caracteristica->writeValue(
        (uint8_t*)mensagem,
        strlen(mensagem),
        true
    );

    Serial.print("Enviado: ");
    Serial.print(mensagem);
}


// =================================================
// 7. SETUP
// =================================================

void setup() {

    Serial.begin(115200);

    pinMode(JOYSTICK_X, INPUT);
    pinMode(JOYSTICK_Y, INPUT);
    pinMode(JOYSTICK_SW, INPUT_PULLUP);

    // Mede o centro de repouso (nao toque no joystick ao ligar)
    calibrarJoystick();

    inicializarBLE();
}


// =================================================
// 8. LOOP PRINCIPAL
// =================================================

void loop() {

    if (cliente->isConnected()) {

        // [REVISAO 4] Conectado, mas sem caracteristica valida: antes a funcao
        // simplesmente retornava e ficava presa nesse estado. Agora desconecta
        // para que o proximo ciclo tente conectar de novo.
        if (caracteristica == nullptr) {
            cliente->disconnect();
            return;
        }

    } else {

        caracteristica = nullptr;

        // Tenta reconectar a cada INTERVALO_CONEXAO
        if (millis() - ultimaTentativa >= INTERVALO_CONEXAO) {

            ultimaTentativa = millis();

            conectarHC05();
        }

        return;
    }

    // Envio do joystick a cada 200 ms

    if (millis() - ultimoEnvio >= INTERVALO_ENVIO) {

        ultimoEnvio = millis();

        int x, y, botao;
        int direita, esquerda;

        lerJoystick(x, y, botao);

        misturarEixos(x, y, direita, esquerda);

        enviarDados(direita, esquerda, botao);
    }
}
