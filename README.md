# Firmware Zephyr — Yahboom MicroROS Self-balancing Robot

Duas apps Zephyr (v4.5.0, SDK 1.0.1) que substituem o firmware micro-ROS de fábrica:

- `apps/stm32_balance` (STM32F103RCT6, placa YB-EST01): equilíbrio do modo Normal portado do
  projeto HAL da Yahboom (Kalman + PD/PI/PD), sensores e telemetria a 200 Hz. Aceita PWM
  externo da ESP32 e volta ao controle interno 100 ms depois do último comando.
- `apps/esp32s3_link` (ESP32-S3, placa microROS): API C `src/stm32_link.h` + shell `stm`; política de RL na malha (`rl`).
- `lib/ybproto`: protocolo do link, compartilhado. Teste em `tests/ybproto`.

## Ambiente

Workspace west próprio em `mestrado-robo/` (manifest = esta pasta):

```sh
cd ~/mestrado/mestrado-robo
source .venv/bin/activate          # west, ninja, requisitos do Zephyr (uv)
west update                        # só se mudar o west.yml
```

## Build, teste e gravação

```sh
west build -p -b native_sim embedded-rl-fw/tests/ybproto -d build/test_ybproto -t run
west build -p -b stm32f103_mini embedded-rl-fw/apps/stm32_balance -d build/stm32_balance
west build -p -b esp32s3_devkitc/esp32s3/procpu embedded-rl-fw/apps/esp32s3_link -d build/esp32s3_link

west flash -d build/stm32_balance            # ST-Link (openocd)
python embedded-rl-fw/tools/ybflash.py write build/stm32_balance/zephyr/zephyr.bin  # sem probe: USB da placa (CH340)
west flash -d build/esp32s3_link             # esptool pelo CP2102 (/dev/ttyUSB0)
west espressif monitor -d build/esp32s3_link # shell
```

## Ligação

| | STM32 | ESP32-S3 |
|---|---|---|
| UART | USART3 remap: PC10 TX / PC11 RX | UART2: GPIO36 TX / GPIO35 RX |
| Baud | 460800 8N1 | 460800 8N1 |

A pinagem vem dos firmwares de fábrica (desmontados): STM32 `USART3_init(115200)` com
`GPIO_PartialRemap_USART3`; ESP32 `uart_set_pin(UART_NUM_2, 36, 35, -1, -1)` a 115200. O projeto usa
460800 nos dois lados; se uma das placas voltar ao firmware de fábrica, a outra precisa de 115200.
Outras UARTs da ESP32-S3: UART1 TX17/RX18 = LiDAR (230400), UART0 TX43/RX44 = CP2102.

## Protocolo

Frame: `0x55 | ID | LEN | DATA[LEN] | Σ DATA & 0xFF | 0xBB`, little-endian. IDs 0x01–0x06 e
0x10–0x12 iguais ao firmware de fábrica; 0x07, 0x13 e 0x14 são novos.

| ID | Sentido | LEN | Conteúdo |
|---|---|---|---|
| 0x01 | ESP→STM | 6 | dirX, X u16, dirZ, Z u16 (dir 0x00 = +, 0xFF = −). X limitado a ±42 (alvo de velocidade); Z = offset de PWM de giro |
| 0x05 | ESP→STM | 2 | 1 = liga telemetria, 0 = desliga |
| 0x06 | ESP→STM | 2 | buzzer 1/0 (ignorado com bateria baixa) |
| **0x07** | ESP→STM | 4 | i16 PWM esquerdo, i16 PWM direito (±2600 efetivos), com a mesma compensação de zona morta do PID (±1300). Assume os motores por 100 ms |
| 0x10 | STM→ESP | 6 | dirL, \|vL\| u16, dirR, \|vR\| u16 em mm/s — 200 Hz |
| 0x11 | STM→ESP | 12 | i16 gx gy gz ax ay az brutos (±2000 dps, ±2 g) — 200 Hz |
| 0x12 | STM→ESP | 2 | u16 bateria × 10 — 1 Hz |
| **0x13** | STM→ESP | 9 | i16 ângulo (0,01°), i16 giro bruto, i16 encL, i16 encR (contagens/5 ms), u8 flags — 200 Hz |
| **0x14** | STM→ESP | 21 | observação da política: u16 seq, i16 ângulo (0,01°), i16 `Gyro_Balance`, i16 gz, i16 encL, i16 encR, i32 cntL, i32 cntR (acumuladas desde o boot), u8 flags — 200 Hz, o primeiro frame de cada tick. Offsets em `YBP_OBS_*` |

Flags: bit0 = controle externo ativo, bit1 = motores cortados, bit2 = bateria < 9,6 V.

Os cortes valem nos dois modos: ângulo fora de ±40°, bateria < 9,6 V e motores parados até
KEY1 (ou até o robô ser posto de pé e uma roda girada à mão). A detecção de "robô levantado"
só roda no controle interno.

## Shell (ESP32)

```
stm report on          # liga a telemetria (main já religa sozinho)
stm state              # último estado
stm pwm 800 800 2000   # PWM externo por 2 s
stm move 20 0          # alvo de velocidade do controle interno
stm beep on
```

## Política de RL na ESP32 (`rl`)

A ESP32 roda o ator TD3 do `embedded-rl-quantized/sim/balancer_s2` (MLP 14 → 32 → 32 → 2) com o
RLtools (`src/policy.cpp`, device `arm::OPT`, `-O3 -ffast-math`). A cada frame 0x14 ela monta a
observação (porte de `balancer_s2/interface.py`), roda a política e responde com o 0x07
(PWM = a·2600; a STM32 soma a compensação de zona morta de ±1300, como no PID). A política é
treinada com essa mesma compensação no simulador (`--pwm-comp 1300`, presets `s2c_*` em
`sim/balancer_s2/configs/`), e a observação guarda as ações de antes dela, como aqui.
O limite de taxa da ação (`RL_MAX_DA`) vem desligado: ele atuaria antes da compensação, não evitaria
o salto de 2600 PWM ao cruzar o zero e mudaria a planta que a política aprendeu. Para uma política
treinada com `--max-da`, use `-DRL_MAX_DA=0.15`. O `rl status` mostra o maior |ΔPWM| entre passos.
O artefato vem de `embedded-rl-quantized/quantizacao/artefatos/`:
`s2_w8a32_b8_row_gptq` por padrão (P2, pesos int8 pelo GPTQ + bias correction, o mais próximo do float), ou
`-DPOLICY_ARTIFACT=<...>/s2_float` (ou `s2_w8a32_b8_row`, método max) para comparar. O `s3_*` (rodada U)
foi testado no robô e reprovado: tremia e não equilibrava.

**A malha liga sozinha no boot** (`RL_AUTOSTART`, padrão 1), para testar sem o cabo USB: a ESP32 liga o
report, calibra o bias do gyro em 200 frames (≈ 1 s; deixe o robô parado na haste) e liga a política; o
KEY1 inicia. Para testar o PID da STM32, `rl off` antes de iniciar. `-DRL_AUTOSTART=0` volta ao fluxo
`rl cal` + `rl on`.

```bash
west build -p -b esp32s3_devkitc/esp32s3/procpu embedded-rl-fw/apps/esp32s3_link -d build/esp32s3_link \
  [-- -DPOLICY_ARTIFACT=$HOME/mestrado/embedded-rl-quantized/quantizacao/artefatos/s2_float]
```

```
rl selftest   # política × reference.h do artefato: média |Δ| < 1e-5 = PASS
rl cal        # robô parado 1 s: bias do gyro e do gz (zera também pos_enc/pos_diff)
rl obs        # observação normalizada; conferir sinais à mão (abaixo)
rl gz [1|-1]  # sinal do gz, se a conferência pedir
rl on         # liga a malha; robô de pé e KEY1 para começar
rl status     # frames perdidos, tempo de inferência, latência frame -> PWM
rl off        # a STM32 volta ao PID em 100 ms
```

Conferência dos sinais com `rl obs` (malha desligada), como no simulador:
- inclinar para a frente → `theta_hat` > 0 e, durante o movimento, `gyro` > 0;
- rolar o robô para a frente → `vel_enc` > 0 durante e `pos_enc` > 0 depois;
- girar à esquerda (anti-horário visto de cima) → `gyro_z` > 0 e `pos_diff` > 0. Se só o `gyro_z`
  sair negativo, `rl gz -1`.

Com a STM32 parada (KEY1, queda, bateria) a ESP32 não manda PWM, e o episódio (contagens e
histórico de ações) recomeça do zero quando ela volta a andar.

## Gravação pela USB da placa (sem ST-Link)

O CH340 da YB-EST01 liga RTS ao NRST e DTR ao BOOT0 (RTS ativo = reset; DTR ativo = bootloader).
O `stm32flash -i` não entra no bootloader de forma confiável nesta placa; use `tools/ybflash.py`
(pyserial, protocolo AN3155):

```sh
python embedded-rl-fw/tools/ybflash.py write <arquivo.bin>   # apaga as páginas, grava, confere e roda
python embedded-rl-fw/tools/ybflash.py read dump.bin         # lê os 256 KiB (só leitura)
python embedded-rl-fw/tools/ybflash.py reset                 # reinicia na aplicação
```

Console do Zephyr: USART1, 115200, na mesma porta. Dump do firmware de fábrica:
`~/mestrado/stm32-fw/dump/yahboom_original_f103rc_256k.bin`.

## Zephyr 4.4 × 4.5

No workspace `~/mestrado` (Zephyr 4.4.0) o app compila com dois ajustes, compatíveis com o 4.5:
`link.c` usa `ring_buf_get_claim`/`ring_buf_get_finish`, e o overlay declara o clock `TIMPCLK2`
do TIM8, que falta no `stm32f103Xc.dtsi` do 4.4 (sem ele o PWM falha com
"Timer clock source is not specified" e o `main` aborta com -19).

ESP32-S3 (`esp32s3_link`) no 4.4: o `&flash0` do overlay só tem `reg` (no 4.4 o `flash@0` não tem
`ranges`; as partições padrão de 4 MB do devkitc servem). O build precisa do `esptool` ≥ 5.0.2 no
PATH (`pip install "esptool>=5.0.2"` no `.venv`), que também grava pelo CP2102.
