
#include <BLEDevice.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

// ---------------- CONFIGURACOES ----------------

#define JOYSTICK_X  34
#define JOYSTICK_Y  35
#define JOYSTICK_SW 27

#define CENTRO_X 1930
#define CENTRO_Y 1930
#define DEADZONE 80

#define MAC_HC05 "CF:F9:77:66:4C:A7"

#define SERVICE_UUID        "FFE0"
#define CHARACTERISTIC_UUID "FFE1"

#define INTERVALO_ENVIO 200
#define INTERVALO_CONEXAO 3000

// ---------------- OBJETOS BLE ----------------

BLEClient *cliente = nullptr;
BLERemoteCharacteristic *caracteristica = nullptr;

// ---------------- CONTROLE DE TEMPO ----------------

unsigned long ultimoEnvio = 0;
unsigned long ultimaTentativa = 0;

// ---------------- RECEPCAO DO LDR ----------------

char bufferLDR[40];
uint8_t indiceLDR = 0;


// =================================================
// 1. RECEPCAO DAS NOTIFICACOES BLE
// =================================================

void receberLDR(
    BLERemoteCharacteristic *caracteristica,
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
                indiceLDR = 0;
            }
        }
    }
}


// =================================================
// 2. INICIALIZACAO
// =================================================

void inicializarBLE() {

    BLEDevice::init("");

    cliente = BLEDevice::createClient();

    Serial.println("BLE inicializado!");
}


// =================================================
// 3. CONEXAO COM HC-05
// =================================================

bool conectarHC05() {

    Serial.println("Conectando ao HC-05...");

    if (!cliente->isConnected()) {

        bool conectado = cliente->connect(
            BLEAddress(MAC_HC05)
        );

        if (!conectado) {
            Serial.println("Falha na conexao!");
            return false;
        }
    }

    Serial.println("HC-05 conectado!");

    BLERemoteService *servico =
        cliente->getService(BLEUUID(SERVICE_UUID));

    if (servico == nullptr) {

        Serial.println("Servico FFE0 nao encontrado!");

        cliente->disconnect();
        return false;
    }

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

    // Ativa recepcao de notificacoes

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

int converterEixo(int valor, int centro) {

    if (valor >= centro) {
        return map(valor, centro, 4095, 0, 255);
    }

    return map(valor, 0, centro, -255, 0);
}


// =================================================
// 5. LEITURA DO JOYSTICK
// =================================================

void lerJoystick(int &x, int &y, int &botao) {

    x = analogRead(JOYSTICK_X);
    y = analogRead(JOYSTICK_Y);

    botao = (digitalRead(JOYSTICK_SW) == LOW) ? 1 : 0;

    if (abs(x - CENTRO_X) < DEADZONE) {
        x = CENTRO_X;
    }

    if (abs(y - CENTRO_Y) < DEADZONE) {
        y = CENTRO_Y;
    }

    x = converterEixo(x, CENTRO_X);
    y = converterEixo(y, CENTRO_Y);
}


// =================================================
// 6. ENVIO DOS DADOS DO JOYSTICK
// =================================================

void enviarDados(int x, int y, int botao) {

    if (caracteristica == nullptr) {
        return;
    }

    char mensagem[40];

    snprintf(
        mensagem,
        sizeof(mensagem),
        "%d,%d,%d\n",
        x,
        y,
        botao
    );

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

    inicializarBLE();
}


// =================================================
// 8. LOOP PRINCIPAL
// =================================================

void loop() {

    if (cliente->isConnected()) {

        if (caracteristica == nullptr) {
            return;
        }

    } else {

        caracteristica = nullptr;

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

        lerJoystick(x, y, botao);

        enviarDados(x, y, botao);
    }
}
