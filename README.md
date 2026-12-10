# Manipulador robótico “Mãozinha”

Braço robótico de cinco articulações e garra, desenvolvido na Atividade Integradora de Robótica da Universidade de Uberaba (Uniube), oferta 2026/2. Depois de um único comando, o robô pega um objeto sobre um copo, transporta-o e o solta sobre outro copo, voltando à posição de repouso sem intervenção.

![Robô montado](imagens/robo_montado.jpg)

## Conteúdo do repositório

| Pasta ou arquivo | Conteúdo |
|---|---|
| `RoboTCC_Cinematica_Dinamica/RoboTCC_Cinematica_Dinamica.ino` | Programa do controlador ESP32-S3 (Arduino IDE) |
| `docs/Memorial_RoboTCC_DH_Completo.pdf` | Memorial de cálculo: cinemática direta, reversa e inversa pelo método de Denavit-Hartenberg |
| `imagens/` | Fotos e diagramas do projeto |

## Hardware

- Controlador ESP32-S3 N16R8 em placa de expansão
- Driver de servos LU9685 (16 canais, I²C)
- 6 servomotores MG996R alimentados em 5 V por fonte ATX de 200 W
- Pernas, peças de fixação e caixa eletrônica impressas em 3D

| Servo | Função | Canal LU9685 | Faixa (graus) |
|---|---|---|---|
| S1 | Garra (leitura ADC no GPIO 4) | 3 | 80 a 125 |
| S2 | Giro do punho | 4 | 15 a 170 |
| S3 | Articulação superior | 7 | 15 a 170 |
| S4 | Cotovelo | 8 | 15 a 170 |
| S5 | Ombro (leitura ADC no GPIO 6) | 11 | 15 a 170 |
| S6 | Base | 15 | 15 a 170 |

Comunicação I²C nos pinos GPIO 8 (SDA) e GPIO 9 (SCL). HOME de todos os servos em 90°.

![Diagrama elétrico](imagens/diagrama_eletrico.png)

## Como gravar o programa

1. Instale a Arduino IDE e, no Gerenciador de Placas, o pacote **esp32** da Espressif.
2. Abra `RoboTCC_Cinematica_Dinamica.ino` (o arquivo precisa ficar dentro da pasta de mesmo nome).
3. Selecione a placa ESP32-S3 correspondente e a porta USB, e clique em Carregar.

As bibliotecas usadas (Wire, WiFi e WebServer) já vêm com o pacote esp32.

## Como usar

1. Ligue o robô. O ESP32-S3 cria a rede Wi-Fi `ROBO_ESP32` (a senha está no código).
2. Conecte o celular a essa rede e abra no navegador o endereço exibido no monitor serial (normalmente `192.168.4.1`).
3. Com o braço em 90°, toque em **TESTE** para ativar o robô.
4. Coloque o objeto no copo de coleta e toque em **DIRETO** para executar o ciclo.

| Comando | Efeito |
|---|---|
| TESTE | Ativa o robô: leva todos os servos a 90°, depois a 100° e de volta a 90° |
| DIRETO | Executa HOME → P1 a P7 → HOME |
| INVERSO | Executa a sequência em ordem inversa |
| HOME | Leva todos os servos a 90° |
| PARAR | Interrompe o movimento imediatamente |
| Manual | Ex.: `s5 110; s4 160` move servos individualmente |

Os mesmos comandos podem ser enviados pelo monitor serial (115200 baud).

![Diagrama do software](imagens/diagrama_software.png)

## Trajetória

| Ponto | Etapa | S1 | S2 | S3 | S4 | S5 | S6 |
|---|---|---|---|---|---|---|---|
| P1 | Aproximação, garra aberta | 80 | 90 | 70 | 160 | 90 | 90 |
| P2 | Pega | 120 | 90 | 70 | 160 | 90 | 90 |
| P3 | Elevação | 120 | 90 | 90 | 140 | 110 | 90 |
| P4 | Transporte (giro da base) | 120 | 90 | 70 | 140 | 110 | 170 |
| P5 | Descida | 120 | 90 | 70 | 160 | 90 | 170 |
| P6 | Soltura | 80 | 90 | 70 | 160 | 90 | 170 |
| P7 | Recuo | 90 | 90 | 90 | 100 | 90 | 170 |

Os movimentos seguem perfil polinomial cúbico (padrão) ou quíntico, limitado a 55 °/s e 140 °/s². O ciclo completo dura cerca de 13 s. Os pontos podem ser alterados pelo editor da interface web (as alterações ficam na RAM).



https://github.com/user-attachments/assets/87004cb9-38fa-49c7-8e24-d7cc27c487c8



## Cinemática

O modelo usa a convenção clássica de Denavit-Hartenberg, com origem no eixo da base:

| Junta | Servo | θ | d (mm) | a (mm) | α |
|---|---|---|---|---|---|
| 1 | S6 | q₁ | 30 | 0 | −90° |
| 2 | S5 | q₂ − 90° | 0 | 100 | 0° |
| 3 | S4 | q₃ | 0 | 125 | 0° |
| 4 | S3 | q₄ + 90° | 0 | 0 | 90° |
| 5 | S2 | q₅ | 105 | 0 | 0° |

com q = (90 − S6, 90 − S5, S4 − 90, 90 − S3, 90 − S2) em graus. As matrizes completas, a transformação reversa e a cinemática inversa estão no memorial de cálculo.
