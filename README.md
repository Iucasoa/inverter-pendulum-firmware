# Firmware do pêndulo invertido rotacional (ESP32)

Pêndulo invertido rotacional (tipo Furuta) com braço acionado por motor de passo (A4988) e haste medida por encoder de quadratura. O firmware:

- **sobe a haste sozinho** (swing-up por bombeamento de energia, método de Åström–Furuta);
- **equilibra no topo** com o PID projetado pelo lugar das raízes (LGR);
- se a haste cair, **volta a balançar e sobe de novo**;
- protege o cabo limitando o giro do braço;
- envia telemetria para uma **interface no navegador** com gráficos e ganhos.

Não há rede neural: tudo é controle clássico, com parâmetros de significado físico.

---

## Estrutura

| Arquivo | Função |
|---|---|
| `esp32_pid_eng/esp32_pid_eng.ino` | Programa principal: hardware, máquina de estados, comandos, segurança, telemetria |
| `esp32_pid_eng/pid.c`, `pid.h` | PID do LGR (Kp = 2Kz, Ki = Kz², Kd = K) com filtro na derivada e anti-windup |
| `esp32_pid_eng/swingup.c`, `swingup.h` | Swing-up: tranco inicial, medição do período, bombeamento de energia, identificação do sentido |
| `interface_pendulo.html` | Painel no navegador (Chrome/Edge) via Web Serial |

Para compilar, abra `esp32_pid_eng/esp32_pid_eng.ino` na Arduino IDE (os outros arquivos da pasta aparecem como abas) com o core ESP32 instalado.

---

## Hardware

<p align="center">
  <img src="docs/img/pendulo_bancada.jpg" alt="Bancada do pêndulo invertido rotacional" width="360">
  <br>
  <em>Bancada: motor de passo na base, braço com o encoder e a haste equilibrada no topo.</em>
</p>

### Componentes

| Componente | Especificação | Função |
|---|---|---|
| **Microcontrolador** | ESP32 DevKit (30 pinos) | Lê o encoder, gera os pulsos do motor e roda o controle |
| **Driver do motor** | A4988, microstepping 1/16 | Aciona o motor de passo a partir dos sinais `STEP`/`DIR`/`ENABLE` |
| **Shield** | Shield para driver A4988 | Recebe o A4988 encaixado e concentra as ligações do driver, do motor e da alimentação |
| **Motor do braço** | Motor de passo bipolar NEMA 14 (200 passos/volta) | Gira o braço; com 1/16 dá **3200 passos/volta** (0,1125°/passo) |
| **Sensor da haste** | Encoder incremental óptico `E38S6G5-600B-G24N`, 600 PPR | Mede o ângulo da haste: **2400 contagens/volta** em quadratura 4×, ou **0,15°/contagem** |
| **Haste** | 8,5 g, 29 cm | Pêndulo (valores usados no modelo: `M_MASSA`, `L_COMP`) |
| **Alimentação** | Fonte para o motor no `VMOT` do A4988 + USB para o ESP32 | O motor não deve ser alimentado pelo ESP32 |

### Pinagem do ESP32

| Sinal | GPIO | Ligação | Observação |
|---|:---:|---|---|
| Encoder canal A | `32` | Fio verde do encoder | Pull-up para 3,3 V |
| Encoder canal B | `33` | Fio branco do encoder | Pull-up para 3,3 V |
| `STEP` | `25` | `STEP` do shield (A4988) | Pulsos gerados por DDS a 20 kHz |
| `DIR` | `26` | `DIR` do shield (A4988) | Sentido de giro |
| `ENABLE` | `27` | `EN` do shield (A4988) | Ativo em nível baixo; use `-1` em `PIN_EN` se o `EN` estiver fixo no GND |
| Botão BOOT | `0` | Botão da própria placa | Atalhos `c` / `a` / `u` |

> Os pinos `STEP` e `DIR` precisam ser **GPIO < 32**: o firmware escreve neles direto no registrador. O encoder fica nos GPIO 32/33, lidos de uma vez pelo registrador `GPIO.in1`.

### Driver A4988 e shield

O A4988 vai encaixado no **shield**, que faz as ligações do driver com o motor e com a fonte.

- **Microstepping 1/16:** `MS1`, `MS2` e `MS3` em nível alto (no shield, pelos jumpers de microstepping). Se mudar, ajuste `PASSOS_POR_VOLTA` no `.ino`.
- **Corrente:** ajuste o trimpot do A4988 (Vref) para a corrente nominal do motor e use dissipador no driver. Corrente baixa faz o motor **perder passos**, e o firmware perde a posição real do braço.
- **Encaixe:** confira a orientação do A4988 no shield (pino `EN` do módulo no lugar marcado como `EN`). Invertido, ele queima ao ligar a fonte.
- **Ligar e desligar:** só conecte ou desconecte o motor com a fonte desligada.
- **Velocidade máxima:** `FREQ_MAX_HZ` = 8000 passos/s, cerca de 2,5 voltas/s do braço.
- **Sentido:** se o motor girar para o lado contrário, use `DIR_INVERT` no `.ino` ou o comando `i`.

### Temporização no ESP32

- **Timer de hardware a 20 kHz (50 µs):** lê o encoder, gera os pulsos `STEP` e marca o ciclo de controle.
- **Malha de controle a 1 kHz (1 ms):** PID do equilíbrio e swing-up.
- **Serial a 115200 baud:** comandos, status a 10 Hz e telemetria a 50 Hz.

---

## Como o swing-up funciona

Energia normalizada da haste (0 = parada embaixo, 2 = parada no topo):

```
E = 0.5 * (velocidade / w0)^2 + (1 - cos(ângulo))
```

Lei de bombeamento:

```
u = A * sat(kE * (Eref - E)) * tanh(velocidade * cos(ângulo) / s0)
aceleração do braço = -sinal * u - kp*braço - kd*vel_braço
```

O termo `kp/kd` mantém o braço perto do centro, e uma guarda de frenagem impede o braço de passar de ±80° durante o swing.

| Fase | O que acontece |
|---|---|
| **Tranco** | O braço vai 20° e volta para tirar a haste do repouso; nesse tranco o firmware **identifica o sentido certo do bombeio** observando para que lado a haste se move. |
| **Medição** | Só na 1ª vez: o braço fica parado e o firmware cronometra a haste para calcular `w0` (com correção de amplitude). |
| **Bombeio** | O braço balança em sincronia e a oscilação cresce até o topo. O alvo de energia aumenta sozinho se o atrito impedir de chegar. |
| **Captura** | A ±8° do topo e com velocidade < 2 rad/s, o PID do LGR assume. |

Se a haste já estava balançando (sem como identificar no tranco), o sentido do bombeio é confirmado pelo ganho de altura a cada meia-oscilação; se os picos encolhem ou estagnam, ele tenta o sentido oposto.

---

## Modos

| Modo | Descrição |
|---|---|
| `PARADO` | Motor parado. Com o automático desligado, o PID assume se você levantar a haste até ±30° do topo. |
| `SWING` | Balançando para subir. |
| `EQUIL` | PID equilibrando. Se sair de ±30°: no automático volta ao swing; no manual para. |
| `RETORNO` | Braço volta devagar ao centro. |
| `FALHA` | Parada de segurança: braço passou de ±130° do centro do cabo. |

---

## Comandos (Monitor Serial, 115200 baud)

| Comando | Ação |
|---|---|
| `u` | Liga/desliga o swing-up automático |
| `c` | Zera o encoder (haste parada embaixo) e marca o centro do braço |
| `a` | Autocalibração do sentido do motor |
| `i` | Inverte `sinal_motor` (sentido do equilíbrio) |
| `+` / `-` | Aumenta / diminui a força do bombeio (5 a 80 rad/s²) |
| `b` | Inverte manualmente o sentido do bombeio |
| `l` | Imprime o log do último equilíbrio (motor parado) |
| `t` / `q` | Liga / desliga a telemetria rápida (50 Hz) |
| `g` | Envia os ganhos atuais |

Botão BOOT: clique = `c` · segurar 1–3 s = `a` · segurar > 3 s = `u`.

---

## Interface (`interface_pendulo.html`)

1. Grave o firmware e **feche o Monitor Serial** da Arduino IDE.
2. Abra `interface_pendulo.html` no **Chrome ou Edge**.
3. Clique em **Conectar** e escolha a porta do ESP32.

Mostra em tempo real o ângulo da haste, o braço, a energia, o torque do PID e os passos, além dos ganhos do PID e do swing-up. Tem botões para os comandos, pausa, exportação em CSV e um modo **Demo** que funciona sem a placa.

---

## Procedimento de uso

1. Braço no **centro do cabo**, livre para girar ±90°; fonte do motor ao alcance (parada de emergência).
2. Haste **parada embaixo** → `c`.
3. (Recomendado) Teste o equilíbrio manual levantando a haste com a mão. Se o PID não segurar, ajuste com `i`.
4. Haste parada, braço no centro → `c` → `u`.
5. Sequência esperada: tranco → medição → bombeio (pico crescendo) → `EQUIL`.

## Solução de problemas

| Sintoma | O que fazer |
|---|---|
| Oscilação cresce mas não chega ao topo | `+` algumas vezes |
| Oscilação não cresce | `b` |
| Motor faz barulho / perde passos | `-`; aumentar a corrente do A4988 (Vref); eliminar resistência no giro (cabo) |
| Passa pelo topo sem capturar | Aumentar `ZONA_CAPTURA_GRAUS` e `VEL_CAPTURA_RAD_S` |
| Braço balança demais | Reduzir `SWING_LIMITE_BRACO_DEG` ou aumentar `SWING_KP_BRACO` |
| `w0` fica com `p` (padrão) | Cronometrar 10 oscilações pequenas e colocar o período em `PERIODO_NATURAL_S` |

> **Atenção:** o motor de passo funciona em malha aberta. Se encontrar resistência e perder passos, o firmware deixa de saber a posição real do braço — o equilíbrio falha e o limite do cabo deixa de ser confiável. Depois disso, recoloque o braço no centro e envie `c`.

---

## Parâmetros principais (topo do `.ino`)

| `#define` | Padrão | Significado |
|---|---|---|
| `K_LGR`, `Z_LGR` | 0.01039, 4.5371 | Ganho e zero duplo do LGR |
| `ZONA_ATIVA_GRAUS` | 30° | Faixa em que o PID segura a haste |
| `LIMITE_BRACO_DEG` | 130° | Parada de segurança do cabo |
| `SWING_AUTO_NO_BOOT` | 0 | 1 = começa o swing sozinho ao ligar |
| `PERIODO_NATURAL_S` | 1.08 s | Período usado se a medição falhar |
| `SWING_ACEL_BOMBEIO` | 20 rad/s² | Força do bombeio |
| `SWING_LIMITE_BRACO_DEG` | 80° | Limite do braço no swing |
| `ZONA_CAPTURA_GRAUS` | 8° | Distância do topo para o PID assumir |
| `VEL_CAPTURA_RAD_S` | 2 rad/s | Velocidade máxima para capturar |

---

## Resultados do ensaio no hardware (09/11/2026)

![Painel durante o equilíbrio](docs/ensaio-2026-11-09/painel_equilibrando.png)

- 🎥 **Vídeo do ensaio:** [docs/ensaio-2026-11-09/video_equilibrio.mp4](docs/ensaio-2026-11-09/video_equilibrio.mp4)

### Desempenho do equilíbrio (PID do LGR)

Trechos em que o PID segurou a haste no topo (desconsiderando os 0,5 s iniciais da captura):

| Trecho | Duração | Erro RMS da haste | Erro máximo | Faixa do braço | Como terminou |
|---|---|---|---|---|---|
| 94,9 – 120,7 s | 25,8 s | 0,50° | 3,2° | −30° a +12° | parado pelo operador |
| 253,3 – 282,5 s | 29,2 s | 0,42° | 1,5° | −37° a +15° | parado pelo operador |
| 340,5 – 403,2 s | **62,7 s** | **0,42°** | **2,0°** | −33° a +34° | fim da gravação |

Em regime, a haste fica a **menos de 2° do topo** e o braço oscila dentro de **±40°**, longe do limite do cabo. O tempo total equilibrando no ensaio foi de **132,7 s**.

### Observações

- **Capturas com o braço em movimento terminaram em `FALHA`.** Em várias tentativas curtas (por exemplo 129–130 s e 135–139 s), a haste foi capturada logo depois de o braço voltar do limite (modo `RETORNO`). O PID segurou a haste, mas o braço derivou até **±130° em menos de 1 s** e a proteção do cabo desligou o motor. A realimentação do braço no equilíbrio (`K_POS_BRACO`, `K_VEL_BRACO`) é fraca para segurar essa deriva; é o próximo ponto a melhorar.
- **A subida automática a partir de baixo ainda não aparece neste registro:** as capturas do ensaio foram com a haste levada perto do topo. O swing-up completo deve ser registrado num próximo ensaio.
- O motor de passo não perdeu a referência: depois de cada `RETORNO` o braço voltou ao centro (±3°).

---

## Estado da validação

- **Equilíbrio no topo:** validado no hardware (resultados acima).
- **Swing-up:** a lógica foi validada em um simulador do pêndulo de Furuta que reproduzia o firmware linha a linha, variando comprimento do braço, atrito, tipo de haste e sinais do motor. O registro no hardware ainda está pendente.
