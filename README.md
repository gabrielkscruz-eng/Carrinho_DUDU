# Carrinho DUDU

> **Documentação dos firmwares (Doxygen):** [Acesse a documentação técnica no GitHub Pages](https://gabrielkscruz-eng.github.io/Carrinho_DUDU/).
>
> A documentação Doxygen reúne os detalhes da implementação dos firmwares. Esta página apresenta o projeto, seu funcionamento geral, os materiais utilizados e a organização dos arquivos.

## Sobre o Projeto

O **Carrinho DUDU** é um veículo de combate a laser desenvolvido para a disciplina de Programação de Hardware. O projeto reúne uma unidade embarcada no robô e um controle remoto sem fio. A proposta contempla movimentação diferencial, emissão de laser vermelho de até **300 mW**, receptor óptico com difusor de **20 mm**, três LEDs indicadores de vida e botão para reinicialização.

O projeto considera as dimensões máximas de **200 × 200 × 200 mm**, conforme os requisitos do trabalho.

## Funcionamento Geral

O carrinho é controlado remotamente por um joystick analógico conectado a um **ESP32**. Os comandos dos eixos são enviados por comunicação BLE ao sistema embarcado no robô, baseado no **ATmega328P**.

O estado do carrinho é indicado por três LEDs, que representam suas vidas. Quando o receptor óptico detecta um impacto de laser, uma vida é descontada, os motores são desativados e o carrinho executa uma rotação no próprio eixo. Em seguida, o sistema permanece em recuperação por cinco segundos antes de retomar o funcionamento normal. Ao perder as três vidas, o carrinho entra no estado de eliminado e permanece assim até que o botão integrado ao joystick seja pressionado para reiniciar as vidas.

A implementação detalhada desses comportamentos, incluindo funções, registradores, interrupções, temporizadores, comunicação e tratamento dos sensores, está descrita na documentação dos firmwares gerada pelo **Doxygen**.

## Materiais e Componentes Utilizados

### Estrutura e fabricação

- **Chassi e peças em MDF:** arquivos vetoriais e de corte disponíveis em `Estrutura/`, incluindo o desenho DXF, o arquivo de percurso/configuração de corte e uma imagem de referência.
- **Projeto eletrônico:** desenvolvido no **KiCad**, com os arquivos do projeto e o diagrama esquemático disponíveis em `Placa/`.

### Componentes eletrônicos

- **Microcontroladores e comunicação:** ATmega328P-P com cristal de 16 MHz e capacitores de 22 pF na unidade embarcada; ESP32 no controle remoto; módulo de comunicação BLE utilizando o serviço `FFE0` e a característica `FFE1`.
- **Acionamento e alimentação:** driver de motores L293D, regulador(es) linear(es) LM317, diodos 1N4004, capacitores eletrolíticos e cerâmicos, resistores e bornes de conexão para alimentação, motores, comunicação, laser e LEDs.
- **Sensores, atuadores e sinalização:** emissor laser vermelho de até 300 mW, receptor óptico com LDR e difusor de 20 mm, três LEDs indicadores de vida e botão de reinicialização.

## Estrutura do Repositório

```text
Carrinho_DUDU/
├── README.md
├── Código/
│   ├── CarrinhoDUDU/
│   │   └── CarrinhoDUDU.ino
│   └── ESP32_Dudu/
│       └── ESP32_Dudu.ino
├── Estrutura/
│   ├── Carrinho Schina corte.rld
│   ├── carrinho_schina.dxf
│   └── Corte do Carrinho.png
└── Placa/
    ├── carrinhodudu.kicad_pcb
    ├── carrinhodudu.kicad_prl
    ├── carrinhodudu.kicad_pro
    ├── carrinhodudu.kicad_sch
    ├── ERC.rpt
    └── carrinhodudu-backups/
```

### `Código/`

Contém os códigos-fonte das duas unidades do sistema:

- **`Código/CarrinhoDUDU/CarrinhoDUDU.ino`:** firmware da unidade embarcada, executado no ATmega328P. É responsável pelo controle dos motores, leitura do receptor óptico, gerenciamento das vidas, acionamento dos indicadores e comunicação com o controle remoto.
- **`Código/ESP32_Dudu/ESP32_Dudu.ino`:** firmware do controle remoto, executado no ESP32. Realiza a leitura do joystick e do botão, envia os comandos ao carrinho e recebe as notificações de leitura do LDR.

### `Estrutura/`

Reúne os arquivos relacionados ao projeto mecânico e à fabricação do chassi:

- **`Estrutura/carrinho_schina.dxf`:** desenho vetorial das peças para corte.
- **`Estrutura/Carrinho Schina corte.rld`:** arquivo de configuração e percurso de corte utilizado no RDWorks.
- **`Estrutura/Corte do Carrinho.png`:** imagem de referência do layout das peças.

### `Placa/`

Reúne os arquivos do projeto eletrônico desenvolvido no KiCad:

- **`Placa/carrinhodudu.kicad_pro`:** arquivo de configuração geral do projeto.
- **`Placa/carrinhodudu.kicad_sch`:** diagrama esquemático do circuito.
- **`Placa/carrinhodudu.kicad_pcb`:** arquivo destinado ao projeto do layout da placa de circuito impresso.
- **`Placa/carrinhodudu.kicad_prl`:** arquivo de estado e configurações locais do KiCad.
- **`Placa/ERC.rpt`:** relatório da verificação de regras elétricas (Electrical Rules Check) do esquemático.
- **`Placa/carrinhodudu-backups/`:** arquivos ZIP de backups gerados durante o desenvolvimento do projeto eletrônico.

## Integrantes

- Caique Caruso Toscani da Costa
- Eduardo dos Santos Silva
- Gabriel Kevin Souza Cruz
- Karina Vitoria Barbosa Moure
