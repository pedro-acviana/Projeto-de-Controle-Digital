# proj2cdig — Plano do Projeto 2 (Prj2CDig)

**Controle digital PI anti-windup de processo térmico com atenuação de perturbações triangulares**
(observador de perturbações senoidais), ENE0167 Controle Digital, UnB (Prof. Adolfo Bauchspiess), grupo 2.

Este arquivo tem dois papéis:
1. Explicar ao grupo **o que** está sendo desenvolvido e **por quê**, passo a passo.
2. Servir de **contexto para o Claude Code**: caminhos, convenções, números já definidos e regras do repositório.

Atualize a seção [Status](#10-status) conforme as fases forem concluídas.

> **02/12/2026 — roteiro novo.** O professor publicou uma versão nova do Prj2 (`Referencias/Prj2CDig.pdf`,
> `Prj2CDig_m.m`, `Prj2CDig.slx`, `Prj2CDig_EEPI.slx`, `Prj2CDig_Obs.slx`, `show_fft_W.m`). Mudou: resposta de
> **2ª ordem** (Mp e Tr), **Ts = Td/2**, perturbação **triangular** (atenuar < 0,3 °C), métricas tr/Mp/ts no degrau de
> **2800 s** e **ISE de 2100 a 3000 s**. O projeto anterior (1ª ordem, Ts = Td, rejeição da senoide) foi refeito na
> estrutura do professor (decisão "plano A"). O que foi feito antes está no histórico do Git (commit 2feb041).

---

## 1. Objetivo em uma frase

Manter o processo térmico do Prj1 em 50 °C com resposta de **2ª ordem** (Mp = 10 %, Tr = 25 s, ts < 100 s),
rejeitar a perturbação constante do cooler pelo canal I e **atenuar a perturbação triangular para menos de
0,3 °C** com um observador de perturbações senoidais em ω0.

Fonte: `Referencias/Prj2CDig.pdf` (roteiro), `Prj2CDig_m.m` e `Prj2CDig.slx` (modelos do professor).

## 2. Especificações do grupo 2

| Item | Valor | Origem |
|---|---|---|
| Ponto de operação (P.O.) | 50 °C | tabela de grupos |
| Resposta à referência | **2ª ordem, Mp = 10 %** | §1 do roteiro + tabela |
| Tempo de subida Tr (10–90 %) | **25 s** | tabela de grupos |
| Tempo de acomodação ts | **< 100 s** | §1 do roteiro |
| Frequência da perturbação ω0 | **0,065 rad/s** (período 96,7 s) | tabela de grupos |
| Período de amostragem | **Ts = Td/2 = 2,743 s** (atraso = 2 amostras; regra de 6–8 amostras em Tr) | §1 do roteiro |
| Perturbação constante | rejeitada (canal I) | §1 |
| Perturbação senoidal/triangular em ω0 | **atenuada para < 0,3 °C** | §1 |
| Resolução de temperatura | filtro RC passa-baixas + ADC de 14 bits (minimizar o erro de quantização) | §1 |
| Atuador | PWM de 16 bits | §1 |
| Onde medir | tr, Mp, ts no **degrau de referência de t = 2800 s** (45 → 55 °C, com o cooler em triangular); **ISE de 2100 a 3000 s** | passo 8 |
| Ensaio | 1 h com Ta registrada | passo 7 |
| Entregas | relatório rPrj2CDig (template, código no GitHub), vídeo de 5–7 min (de preferência com slides), apresentação presencial **rodando o ensaio de 1 h e mostrando tr, Mp, ts e ISE na tela** | passos 10–12 |

## 3. O que vem pronto do Prj1

| Item | Valor / onde está |
|---|---|
| Bancada | ESP32-WROOM; LM35 do processo no GPIO35, ambiente no GPIO34 (ADC interno, média de 400 ms ≈ 1600 leituras); aquecedor 3 × 150 Ω 1/4 W em paralelo, 12 V, PWM 16 bits a 1 kHz no GPIO25; cooler 12 V, PWM 10 bits a 25 kHz no GPIO26 |
| Unidade do atuador | **contagens** de 16 bits (0–65535), limitadas a **U_MAX = 21000** |
| Ponto de operação | u0 ≈ 9800–10200 contagens → Tp ≈ 50 °C (depende de Ta: anotar no dia) |
| Modelo (PRBS de 12/11/2026, `proj1cdig/outputs/E/modelo_identificado.mat`) | y = Tp − Ta; **Kp = 0,0022006 °C/cont., Tz = 321,05 s, Tp1 = 441,96 s, Tp2 = 32,77 s, Td = 5,486 s**; fit 92,8 % (MATLAB) e 91,3 % em todos os dados |
| Ts = Td/2 | o mesmo do PI do Prj1 (`CTRL_TS_MS 2743`) |
| Firmware | `proj1cdig/firmware/` (ESP-IDF). Modos IDLE/SENS/OPEN/PRBS/CTRL, ensaio `e` (com ISE), cooler `w0/wc/ws/wt`. `proj2cdig/firmware/` = cópia com `wp` (Fase 0) e o modo OBS (Fase 3) |
| Logger | Prj1: `proj1cdig/proj1cdig_logger.py`. Prj2: `proj2cdig/proj2cdig_logger.py`, com as colunas `dhat,obs` |
| Sequência de ensaios | Prj1: `instrução.md` na raiz. Prj2: `proj2cdig/proj2cdig_instrucao.md` |

```
G(s) = (Tp − Ta)/U = Kp (1 + Tz s) / ((1 + Tp1 s)(1 + Tp2 s)) · e^(−Td s)
```

---

## 4. A ideia, explicada

### 4.1 Por que o PI do Prj1 não basta
Um controlador só zera em regime o erro causado por sinais que ele "sabe gerar" internamente (**princípio do
modelo interno**). O integrador gera degraus: rejeita a perturbação constante. Uma perturbação periódica em ω0
precisa de um modelo que oscile em ω0. A **triangular** tem só harmônicas ímpares, e a 3ª tem 1/9 da amplitude da
fundamental: rejeitando a fundamental (o observador de senoide em ω0) sobra cerca de 1 % da perturbação (nota 1
do roteiro), o que basta para a especificação de < 0,3 °C.

### 4.2 A estrutura (Figura 3 do roteiro, `Prj2CDig.slx`)

```
                 ┌──────────── canal PI ─────────────┐
  r ──┬── Nb ───►(+)                                  │
      │           ▲                                   ▼
      └─►(+)─ e ─►Σ─ xi ─► Ki ─►(+)── v ──►(+)── u ──► [sat 0..U_MAX] ──► processo ──┬── y
          ▲ −                             ▲ −  ▲ −                                    │
          y                        K·x̂ ───┘    └── d̂ (perturbação estimada)            │
                                          ▲         ▲                                  │
                                          └── observador aumentado ◄── u, y ───────────┘
                                             (modelo do processo + gerador de senoide em ω0)
```

- **Canal PI**: proporcional aplicado à **referência** (Nb), integral do **erro** (xi(k+1) = xi(k) + r − y).
- **Realimentação de estados** K·x̂: posiciona os polos de malha fechada.
- **Observador aumentado**: estima os estados do processo e a senoide da perturbação; u subtrai d̂.

### 4.3 Modelo discreto do professor (Ts = Td/2, Euler, atraso na saída)
Forma modal G(s)/Kp = Am/(Tp1 s + 1) + Bm/(Tp2 s + 1), com Am = (Tz − Tp1)/(Tp2 − Tp1) = 0,29549 e Bm = 0,70451.
O professor discretiza por **Euler** e põe o atraso de 2 amostras **na saída**:

```
x1(k+1) = (1 − Ts/Tp1) x1 + Kp u        x3(k+1) = Am·Ts/Tp1·x1 + Bm·Ts/Tp2·x2     (y sem atraso)
x2(k+1) = (1 − Ts/Tp2) x2 + Kp u        x4(k+1) = x3                  y(k) = x4(k)
```

Seguimos **exatamente essa estrutura** (plano A), para que os nossos K e L rodem no `Prj2CDig.slx` dele. O custo
é pequeno: a resposta ao degrau do modelo de Euler difere da do ZOH exato em 1,1 % do ganho; os polos de Euler
são 0,99379 e 0,91629 (exatos: 0,99381 e 0,91970). O zero do modelo fica em **1 − Ts/Tz = 0,99146**.

### 4.4 Controlador aumentado (canal I) — 5 polos
Estado [x1 x2 x3 x4 | xi]: 2 do processo, 2 do atraso, 1 do canal I. Receita do roteiro (passo 3) e do script do
professor:

| Polo em z | Valor | Papel |
|---|---|---|
| e^(−Ts/Tp2) | 0,9197 | **cancelado pelo zero do canal PI**: Nb(z − 1) + Ki = 0 → **Nb = Ki/(1 − 0,9197)** |
| 1 − Ts/Tz | 0,99146 | **sobre o zero do processo** (se cancela) |
| par complexo | **0,87657 ± j0,14283** | define Mp e Tr: ζ = 0,592, ωn = 0,07306 rad/s |
| 0 | 0 | um dos estados do atraso |

Sobra um Y/R de **2ª ordem** (com o atraso). O par não é o de uma 2ª ordem pura (ζ = 0,591, ωn = 0,0709 dariam
Tr maior por causa do atraso): ζ e ωn são ajustados por `fminsearch` para que o **Y/R discreto** tenha exatamente
**Mp = 10,00 % e Tr = 25,00 s**; sai **ts(2 %) = 87,8 s < 100 s** e ganho DC = 1.

**K = [−9,3068  −333,42  5442,8  21,386], Ki = 21,386, Nb = 266,33.** O salto imediato de u num degrau de 10 °C é
Nb·10 ≈ 2660 contagens; o resto vem da realimentação.

### 4.5 Observador aumentado (o do roteiro)
Gerador da senoide na forma do professor: s1(k+1) = 2cos(ω0Ts)·s1 − s2, s2(k+1) = s1, d = s1. Observador do
estado [x1 x2 x3 x4 | s1 s2] (6 polos), entrada conhecida = u **aplicado** (saturado):

```
ξ̂(k+1) = Ao ξ̂ + Bo u(k) + L (y − Co ξ̂),   Ao = [A  B·[1 0]; 0  Φs],   d̂(k) = ŝ1(k),   u = v − d̂(k)
```

Como o atraso está na saída, u(k) e d(k) entram juntos no modelo: a compensação usa d̂(k), sem predição.
Polos, **desde 03/12 à tarde**: **fator × [−1/Tp2, −1/Tz, −1/Tp1, −|Re(par)|]** levados a z por e^(s·Ts), e o **par do
oscilador em 0,9·e^(±jω0Ts)** (`OBS_R_OSC` no `.m`). Com o fator 14: |polos| = 0,19, 0,31, 0,89, 0,92 e 0,9 (par);
**L = [39,25  2,073  0,2312  −0,1969  92,15  118,4]'**. O oscilador mais lento (converge em ~26 s) amplifica menos as
harmônicas do cooler e passa 4× menos ruído a u (σ 36 contra 146 contagens); custo: Mp ~2 pontos maior se o ganho real
estiver 10 % acima do modelo (13,7 contra 11,8 %). Motivo da mudança: seção 5.1.

Até 03/12 de manhã (regra do professor): fator × [−1/Tp2, −1/Tz, −1/Tp1, par, par*, −|Re(par)|], |polos| = 0,19
(triplo), 0,31, 0,89 e 0,92; L = [1258,3  18,971  2,6276  1,8166  6532,5  6295,9]'.

Diferença para o `.slx` do professor: lá o observador recebe o u **antes** da saturação e da compensação. Na
nossa simulação e no firmware ele recebe o u **aplicado** (mais d̂ no modelo), que é a mesma coisa sem saturação e
não erra durante a saturação.

### 4.6 Anti-windup
Integração condicional, como no Prj1: o integrador **congela** quando u passa de U_MAX com erro positivo, ou fica
abaixo de 0 com erro negativo. (O `.slx` do professor congela sempre que satura.)

### 4.7 Sem observador a malha amplifica a perturbação periódica
O par complexo tem ωn = 0,073 rad/s, quase em cima de ω0 = 0,065 rad/s: a malha de 2ª ordem com Mp = 10 % tem um
pico de sensibilidade justamente na frequência da perturbação (ganho 4,7× o de malha aberta em ω0). **Medido na
bancada (03/12, faixa 750..950)**: ±1,8 °C com `b 0` contra **±0,09 °C** com `b 1` (simulação: ±1,85 e ±0,16 °C). É o
argumento central do relatório para o observador.

### 4.8 Extra: observador de degrau + senoide (`b 2`)
Mantido do projeto anterior: um estado a mais (s0, d = s0 + s1, s0(k+1) = s0) para o observador também estimar o
nível constante do cooler. No roteiro novo a perturbação constante fica a cargo do canal I, então o **padrão é o
`b 1` (só senoide, o do roteiro)**; o `b 2` fica como comparação. Na simulação ele estima o nível do cooler
(d̂ ≈ −2550), mas fica pior que o `b 1` no que o roteiro mede (simulação com o projeto atual: ts 192 s, Mp 11,2 %).

### 4.9 Compromisso do observador (fator 14 + oscilador em 0,9)
O roteiro manda refinar os polos do observador na simulação (passo 5) e justificar o compromisso (passo 9). A
seção 6 do `.m` imprime a tabela (observador só senoide **com o oscilador em 0,9**, ensaio `f` simulado com ruído de
0,05 °C, AMP_W = 1,55; MATLAB, 03/12 à noite):

| Fator | tr | Mp | ts | ISE | Triangular | σ(u) por ruído | Mp, Kp + 20 % | Mp, Kp − 20 % |
|---|---|---|---|---|---|---|---|---|
| 6 | 24,0 s | 22,5 % | — | 5142 | ±1,42 °C | 270 cont. | 26,6 % | 91,7 % |
| 10 | 25,6 s | 11,4 % | 88 s | 4019 | ±0,19 °C | 83 cont. | 7,9 % | 13,1 % |
| **14 (adotado)** | **26,1 s** | **10,0 %** | **88 s** | **3983** | **±0,16 °C** | **42 cont.** | **16,8 %** | **11,0 %** |
| 18 | 26,1 s | 10,1 % | 88 s | 3989 | ±0,16 °C | 39 cont. | 17,0 % | 11,8 % |

- Com o oscilador em 0,9, **o fator 6 não serve**: os polos do processo no observador (0,95 e 0,96) ficam lentos
  demais perto do oscilador e a resposta à perturbação fica mal amortecida. Isso **não** é o observador do professor
  testado na bancada (Etapa 2d: fator 6 com o oscilador em 0,49, a regra pura).
- 10× → 14×: o Mp nominal chega a 10 % e o ruído em u cai à metade; 14× → 18×: quase nada muda. **Adotado 14×.**
- Custo do oscilador lento: Mp mais sensível a erro de ganho (16,8 % com Kp + 20 %, contra 13,3 % com a regra do
  professor e fator 14). O ganho real ficou 5–10 % acima do modelo: Mp esperado na bancada de 11 a 14 %.
- **O ts não serve para escolher o fator**: a faixa de 2 % de um degrau de 10 °C é ±0,2 °C, da ordem do resíduo
  mais o ruído; um sorteio diferente do ruído muda o ts de um mesmo projeto de 88 para ~150 s.
- Histórico: com a regra do professor (oscilador rápido) e AMP_W 5,8 (02–03/12), os fatores 6 a 18 davam resíduo de
  0,19 a 0,24 °C com a triangular ideal e Mp com Kp + 20 % de 21 % (6×) a 12 % (18×).

### 4.10 Resultados das simulações (03/12/2026 à noite: faixa 750..950, AMP_W = 1,55, observador adotado)

**Seção 5 do `.m`** (nossa simulação, igual ao firmware: planta contínua, ruído de 0,05 °C, triangular ideal):

| `b` | tr | Mp | ts | ISE (2100–3000 s) | Triangular | Degrau de W (1000 s) | Saturado |
|---|---|---|---|---|---|---|---|
| 0 desligado | 22,8 s | 13,7 % | não acomoda | 5150 | ±1,85 °C | −2,0 / +3,3 °C | 11 s |
| **1 só senoide** | **26,1 s** | **10,0 %** | **88 s** | **3983** | **±0,16 °C** | −1,8 / +1,2 °C | 5 s |
| 2 degrau + senoide | 25,8 s | 11,2 % | 192 s | 4021 | ±0,18 °C | −1,7 / +1,8 °C | 5 s |

- `b 1` atende tudo. O resíduo de ±0,16 °C é quase todo ruído (a triangular ideal deixaria 0,02 °C); com as
  harmônicas reais a previsão era ±0,23 °C e o teste de confirmação mediu **±0,09 °C** periódicos (5.1).
- `b 0`: ±0,39 °C em malha aberta viram ±1,85 °C (4,7×); a bancada mediu ±1,8 °C.
- Com o oscilador lento, o observador ajuda menos no degrau da perturbação constante (−1,8 contra −1,3 °C com a regra
  do professor): esse degrau fica a cargo do canal I.
- ISE: com o observador, os dois degraus da janela dão 3952 de 3956 (Python); sem ele, ~1000 dos ~5000 vêm da
  triangular amplificada.
- Rodadas anteriores (faixa 577..1023, AMP_W 5,8, regra do professor): `b 0` ±6,25 °C e ISE 19395; `b 1` ±0,21 °C e
  ISE 3949 com a triangular ideal (na bancada essa configuração deu ±1,05 °C por causa das harmônicas).

**Seção 7 do `.m`** (`Prj2CDig.slx` do professor com os nossos K, Ki, Nb e o observador adotado — fator 14 +
oscilador em 0,9 —; faixa 750..950, AMP_W = 1,55; parte a frio, sem ruído; rodada em 03/12 à noite; prints em
`outputs/A/proj2cdig_slx_aw*_obs*_{y,w}.png`):

| Anti-windup | Observador | ISE (2100–3000 s) |
|---|---|---|
| sem | sem | 4119 |
| sem | com | 3754 |
| com | sem | 4077 |
| **com** | **com** | **3741** |

- sem observador, Y oscila visivelmente de 1800 a 3000 s (maior nos patamares de 55 °C); com observador, Y fica
  praticamente liso; o observador reduz o ISE em ~9 % (a maior parte do ISE são os dois degraus da janela);
- o anti-windup quase não muda o ISE nesta janela (a saturação é curta); ele aparece na partida a frio (0–300 s);
- prints de "com anti-windup, sem observador" (`aw1_obs0`) saíram com outras janelas por cima: refazer se forem para
  o relatório.
- Rodada anterior (02/12, AMP_W = 2, observador da regra do professor com fator 14): ISE 3733 com anti-windup e
  observador.

**Conferências**: o Python (`proj2cdig_sim.py`) e o Octave dão os mesmos números (com outro sorteio de ruído); a lei
do firmware, testada em C (float) contra planta contínua sem ruído, dá tr 25,6 s, Mp 10,1 %, ts 88 s e triangular
±0,04 °C (`b 1`).

**Para o relatório — o que o ISE mede**: na janela de 2100 a 3000 s há duas trocas de referência de 10 °C (2400 e
2800 s). Logo após cada uma o erro começa em 10 °C e cai em ~25 s: com o observador, esses dois transitórios dão
quase todo o ISE (3946 de 3954 no Python); a triangular atenuada soma 8. Por isso o ISE quase não muda com o fator do
observador (3940 a 3952). Sem observador o ISE vai a ~19400, 12400 deles da triangular amplificada.

**Para o relatório — a triangular**: o observador modela só a fundamental (ω0, 0,81 da amplitude); a 3ª harmônica
(1/9) e as seguintes não são compensadas e a 3ª ainda sai amplificada pelo zero em ω0 (ganho 0,24 em 3ω0, contra 0,12
em malha aberta). Com AMP_W = 5,8 a previsão linear é 0,15 °C de resíduo, contra 7,1 sem observador: rejeita ~98 %
(nota 1 do roteiro, "em torno de 99 %"). O d̂ aparece como senoide, não como triangular. O `show_fft_W.m` do
professor mostra os picos em ω0, 3ω0, 5ω0.

---

## 5. Fases

| Fase | O quê | Situação |
|---|---|---|
| 0A | curva estática do cooler (29/11) | **feita** |
| 0B | triangular em malha aberta → AMP_W | pendente (bancada) |
| 1 | rodar o `Prj2CDig.slx` do professor (passo 1) | **feita** (seção 7 do `.m`, 02/12) |
| 2 | projeto discreto (passos 2–5 e 9) | **feita** (seções 2–6, 8 e 9 do `.m`) |
| 3 | firmware (passo 6) | **pronto e compilado**; falta gravar e testar |
| 4 | ensaios (passo 7) | pendente (bancada) |
| 5 | análise, relatório, vídeo, apresentação (passos 8, 10–12) | ferramentas prontas; entregas pendentes |

### 5.1 Fase 0 — perturbação na bancada
**Parte A, curva do cooler: feita em 29/11/2026** (`proj2cdig/dados/proj1cdig_coleta_2026-11-29_13-13-23.csv`;
malha aberta, u = 10200, Ta ≈ 30 °C, cada nível até ESTÁVEL, `w0` entre eles):

| `wc` | ΔTp em regime | t63 | Observação |
|---|---|---|---|
| 700 | −1,1 a −1,8 °C | ~180 s | fraco |
| 800 | −4,5 °C | ~220 s | ~65 s até o motor ganhar rotação |
| 900 | −5,6 °C | ~190 s | ~50 s até o efeito começar |
| 1000 | −12,4 °C | ~60 s | salto entre 900 e 1000 |
| 1023 | −12,6 °C | ~60 s | quase igual a 1000 |

- Cada nível leva **13–26 min** para estabilizar. Ruído de Tp: σ ≈ 0,06 °C (0,075 com o cooler girando).
- Com Ta ≈ 30 °C, u = 10200 dá ~51 °C: o u0 para 50 °C cai para ~9750 (1 °C ≈ 450 contagens).
- **Só mexer no u de malha aberta depois do ESTÁVEL (25–30 min)**, numa tacada só. Anotar Ta e u0.
- A perturbação periódica precisa da região rápida do cooler, **800..1020** (`wp 910 110`).
- Perturbação constante: **w = 900** (−5,6 °C ≈ 2550 contagens de u) → `AMP_DC = 5.6`.

**Parte B, triangular em malha aberta: feita em 03/12/2026** (passo B1; u = 9800, Ta ≈ 29,9 °C):

| Faixa (`wp`) | Trecho | Média de Tp | Oscilação de Tp (pico a pico) | *a* = (pico − vale)/2 |
|---|---|---|---|---|
| 800..1020 (`wp 910 110`, padrão) | 13–51 min | ~44,5 °C | ~2,3 °C | ~1,15 °C |
| **577..1023 (`wp 800 223`, adotada)** | 71–97 min | ~45,5 °C | **2,9 °C** | **~1,45 °C** |

- Tp **não estabilizou** antes do `wt` (52,9 °C e subindo aos 13 min). Não invalida *a*: a deriva lenta se soma à
  oscilação; *a* foi lida nos últimos ciclos, com a média já parada.
- O ponto de operação durante a triangular foi ~45,5 °C, não 50. O cooler tira calor em proporção a Tp − Ta, então a
  50 °C deve mexer ~30 % mais (20/15,6): *a* ≈ 1,9 °C (estimativa).
- Com u = 9800, Tp ia para ~53,5–54 °C → **u0 para 50 °C ≈ 8200–8400** (Ta 30 °C). Sugere ganho do processo ~9 %
  acima do modelo (0,0024 contra 0,0022 °C/cont.) — estimativa grosseira, confirmar no ensaio de 1 h.
- A média de Tp caiu ~8 °C com a triangular (DC da perturbação), mais que os 5,6 °C do `w = 900` constante.
- **Análise do CSV** (`dados/proj2cdig_triangular_ma_2026-12-03_01-54-19.csv`, subido em 03/12, 11 h): na faixa
  577..1023, a **fundamental de Tp é ±1,63 °C** → `AMP_W` = 1,63/(0,81·0,309) ≈ **6,5** (o "2,9 pico a pico" foi lido
  do gráfico filtrado, que corta ~15 % da onda). Ta 29,9 °C.
- **A perturbação real não é triangular**: harmônicas de Tp em malha aberta (°C):

  | Faixa | 1ª | 2ª | 3ª | 4ª |
  |---|---|---|---|---|
  | 800..1020 | 1,25 | 0,37 | 0,14 | 0,02 |
  | 777..1023 | 1,30 | 0,40 | 0,17 | 0,05 |
  | 677..1023 | 1,38 | 0,36 | 0,22 | 0,12 |
  | **577..1023** | **1,63** | **0,25** | **0,22** | **0,13** |
  | (triangular ideal) | 1 | 0 | 0,04 | 0 |

  Causa: o cooler é muito não linear (quase nada abaixo de ~800, salto entre 900 e 1000).
- **Previsão de resíduo com essas harmônicas** (harmônicas medidas × resposta em frequência da malha fechada): a
  fundamental é zerada, mas a malha **amplifica ~2× as harmônicas de 2ω0 a 4ω0** (acima da banda, ~0,07 rad/s, que o
  Mp = 10 % e o tr = 25 s fixam). Resíduo previsto: **`b 1` ±1,0 °C** (limite 0,3), `b 0` ±7,8 °C.

  | Tentativa no controle | Resíduo previsto |
  |---|---|
  | atual (fator 14) | ±1,03 °C |
  | fator 6 | ±0,84 °C |
  | oscilador do observador mais lento (polo em 0,9; σ(u) 4× menor) | ±0,78 °C |
  | geradores extras em 2ω0 e 3ω0 | pior: ±1,1 a 2,3 °C (empurram a amplificação para as harmônicas seguintes) |
  | piso: harmônicas sem amplificar nem atenuar | ±0,61 °C |

  Mexendo só no controle não se chega a 0,3 °C. Opções: (1) linearizar o cooler no firmware (curva estática invertida)
  + oscilador mais lento; (2) perturbação menor; (3) manter e explicar no relatório.
- **Teste de resíduo em malha fechada (03/12, 11h31–13h08; `dados/proj2cdig_teste_residuo_2026-12-03_11-31-07.csv`;
  análise: `python proj2cdig_harmonicas.py`)** — **confirmou a previsão**:

  | Trecho | Medido | Previsto |
  |---|---|---|
  | `b 1`, 577..1023 | **±1,05 °C** (fundamental 0,01 °C; 2ª/3ª/4ª 0,57/0,35/0,20 °C) | ±1,03 °C |
  | `b 0`, 577..1023 | ±6,3 °C (fundamental 6,0 °C, 3,7× a malha aberta; u saturou) | ±7,8 °C |
  | `b 0`, 750..950 (o passo opcional rodou com `b 0`) | ±1,9 °C (fundamental 1,8 °C) | — |
  | OBS a 50 °C sem cooler | σ = 0,03 °C | — |

  O observador zera a fundamental; o resíduo são as harmônicas que a malha amplifica.
- **Mudança adotada (03/12 à tarde)**: faixa **750..950** como padrão do firmware (`COOLER_OFFSET 850`, `COOLER_AMP
  100`) e **oscilador do observador mais lento** (|z| = 0,9). Na faixa 750..950 a fundamental em malha aberta é só
  ±0,39 °C (`AMP_W` ≈ 1,55), e as harmônicas caem pouco em valor absoluto (3ª ≈ 0,15 °C, quase a mesma da faixa larga):
  o ganho vem de a perturbação ser menor, não de o cooler ficar linear. Previsões a partir do trecho de `b 0` em
  750..950 (`proj2cdig_harmonicas.py`):

  | Observador (faixa 750..950) | Resíduo previsto com `b 1` |
  |---|---|
  | regra do professor, fator 14 (o gravado até hoje) | ±0,37 °C |
  | regra do professor, fator 6 | ±0,29 °C |
  | **fator 14 + oscilador em 0,9 (adotado)** | **±0,23 °C** |

  Com `b 0` a malha leva os ±0,39 °C de malha aberta a ±1,9 °C: continua mostrando a necessidade do observador.
- **Teste de confirmação (03/12, 16h29–17h15; `dados/proj2cdig_teste_confirmacao_2026-12-03_16-29-04.csv`)** —
  firmware com faixa 750..950 e fator 14 + oscilador em 0,9:

  | Trecho | Medido | Previsto |
  |---|---|---|
  | `b 1` | **±0,09 °C** periódico (fundamental 0,003 °C; 2ª/3ª/4ª 0,030/0,061/0,007 °C); pico a pico/2 ±0,16 a ±0,24 °C com ruído | ±0,23 °C |
  | `b 0` | ±1,7 °C (fundamental 1,66 °C, 4,4× a malha aberta) | ±1,9 °C |

  A previsão foi conservadora (harmônicas medidas menores que as do teste de resíduo). Próximo: observador do
  professor puro (fator 6, oscilador em 0,49) na mesma faixa (instrução, Etapa 2d; previsão ±0,29 °C), para comparar.

### 5.2 Fase 3 — o firmware
- `proj2cdig/firmware/`: todos os modos do Prj1, `wp`, e o **modo OBS** na estrutura do professor, período
  `OBS_TS_MS = 2743`. Constantes no fim do `proj2cdig_config.h` (geradas pela seção 8 do `.m`; iguais às do MATLAB).
- Lei por amostra, em desvio em torno do ponto de entrada no modo (u0 = u atual, y0 = Tp da primeira leitura):

  ```
  1. y = Tp − y0, r = ref − y0, e = r − y
  2. d̂ = ŝ1 (b 1) ou ŝ0 + ŝ1 (b 2);   dc = 0 se b 0
  3. u = u0 + Nb·r + Ki·xi − (K1 x̂1 + K2 x̂2 + K3 x̂3 + K4 x̂4) − dc
  4. integração condicional: xi += e, exceto (u > U_MAX e e > 0) ou (u < 0 e e < 0)
  5. u_ap = sat(u, 0, U_MAX) → PWM
  6. os dois observadores avançam com o mesmo u_ap(k) − u0 e y:
     x̂1 ← A1 x̂1 + Kp (u + d̂) + L1 ε,  x̂2 ← A2 x̂2 + Kp (u + d̂) + L2 ε,  x̂3 ← C1 x̂1 + C2 x̂2 + L3 ε,  x̂4 ← x̂3 + L4 ε,
     ŝ1 ← 2cos(ω0Ts) ŝ1 − ŝ2 + L5 ε,  ŝ2 ← ŝ1 + L6 ε      (ε = y − x̂4)
  ```

- Comandos:

  | Comando | Faz |
  |---|---|
  | `n [ref]` | entra no modo OBS (ref padrão 50). Parte do u atual: entrar com Tp estável |
  | `b 0` / `b 1` / `b 2` | compensação desligada / **só senoide (padrão)** / degrau + senoide |
  | `f [r_baixa r_alta meio]` | ensaio da Fig. 4, 3600 s: quadrada 45/55 °C a cada 400 s (começa em 45), cooler desligado até 1000 s, `COOLER_CONST` até 1800 s, **triangular** `COOLER_OFFSET ± COOLER_AMP` até 3000 s, constante até 3600 s. Em 3000 s imprime **`#METRICAS ... tr= Mp= ts= \| ISE(2100-3000 s)=`** |
  | `r <ref>` | degrau de referência (vale no OBS) |

- Saída `D,t_s,k,modo,u,w,tp,ta,ref,aw,dhat,obs`. Logger `proj2cdig_logger.py`; figuras `proj2cdig_plot.py`;
  métricas `proj2cdig_analise.py`.

---

## 6. Sequência do que falta

Em ordem. Cada passo diz onde, o gatilho para seguir e o que sai dele. Os comandos detalhados da bancada estão no
`proj2cdig_instrucao.md` (Etapas 0–5).

### A. Fechar o MATLAB (sem bancada, ~15 min)

| # | Passo | Situação / saída |
|---|---|---|
| A1 | Rodar o `proj2cdig_m.m` inteiro; `dbcont` nas pausas da seção 7 | **feito** (02/12): figuras e `proj2cdig_matrizes.tex` em `outputs/A/` |
| A2 | Salvar prints dos scopes do `Prj2CDig.slx` (4 rodadas) e do diagrama com o ISE no Display, em `outputs/A/` | **pendente** (figura do passo 1 do roteiro no relatório) |
| A3 | Commit | **feito** (`16eb13e`, `eddf5c3`) |

### B. Bancada

| # | Passo | Situação |
|---|---|---|
| B0 | Gravar o firmware | **feito** (03/12) |
| B1 | Triangular em malha aberta (Fase 0B) | **feito** (03/12): faixa 577..1023, *a* ≈ 1,45 °C (5.1) |
| B2 | Atualizar o `.m` com a perturbação medida | **feito** (03/12): `b 1` ±0,21 °C com triangular ideal (4.10); com as harmônicas reais do CSV a previsão sobe para ±1,0 °C (5.1) |
| B2b | Teste de resíduo em malha fechada (instrução, Etapa 2b) | **feito** (03/12): ±1,05 °C com `b 1` na faixa 577..1023, como previsto (5.1) |
| B2c | Projeto novo: faixa 750..950 + oscilador em 0,9 (`.m`, `config.h`) | **feito** (03/12): firmware compila; `.m` rodado à noite (seções 0–9 e as 4 rodadas do `.slx`): figuras, `.tex` e tabelas 4.9/4.10 atualizados; `OBS_L` do MATLAB = `config.h` até o 6º dígito |
| B2d | Regravar a placa + teste de confirmação (instrução, Etapas 0 e 2c) | **feito** (03/12, 16h29): **±0,09 °C** com `b 1` (previsão ±0,23), ±1,8 °C com `b 0` |
| B2e | Observador do professor puro (fator 6, oscilador 0,49) na faixa 750..950 (instrução, Etapa 2d) | **feito** (03/12, 17h33): ±0,09 °C periódico, mas a média deriva ±0,35 °C e há períodos de ±0,48 °C; Etapa 2e (fator 14 da regra do professor) opcional |
| **B2f** | **Regravar o firmware adotado** (a 2d deixou os L do professor na placa) e conferir a alimentação do aquecedor (coleta das 20h47: u = 8400 por 38 min e Tp só +3 °C) | regravado (03/12, noite); **conferir o aquecedor** antes dos ensaios de 1 h |
| B3 | Degrau de conferência no OBS | pendente (opcional: pode ficar dentro do B5) |
| B4 | Ensaio de 1 h com `b 0` | pendente |
| B5 | Ensaio de 1 h com `b 1` (**o principal**) | pendente |
| B6 | *Opcional*: ensaio com `b 2` | pendente |

**Histórico — alerta da manhã de 03/12 (faixa 577..1023, já substituída; ver 5.1).** O resíduo cresce em proporção à amplitude da perturbação, e
um ganho acima do modelo piora:

| Cenário (faixa 577..1023, u0 = 8400) | `b 1`: resíduo | `b 1`: ts | `b 0`: oscilação |
|---|---|---|---|
| Kp do modelo, *a* sem correção (`AMP_W` 5,8) — **MATLAB, seção 5** | ±0,21 °C | 88 s | ±6,25 °C |
| Kp do modelo, *a* corrigido para 50 °C (`AMP_W` 7,4) | ±0,25 °C | 195 s | ±8 °C |
| Kp +9 %, sem correção | ±0,27 °C | 195 s | ±8,5 °C |
| Kp +9 %, corrigido para 50 °C | ±0,31 °C | 195 s | ±10 °C, saturando |

A faixa 800..1020 (*a* ≈ 1,15 °C) dá praticamente o mesmo (0,23–0,29 °C). Com `b 0`, Tp oscila ±6 a 10 °C com u
batendo em U_MAX: é seguro (longe do TRIP de 95 °C) e mostra a amplificação.

#### B2 — atualizar o `.m` (feito em 03/12; valores substituídos à tarde: `AMP_W = 1.55`, `U0_MEDIDO = 8000`, `OBS_R_OSC = 0.9`)

Na seção 0 do `proj2cdig_m.m`:

```matlab
AMP_W     = 5.8;    % 4*a, a = 1,45 °C medido em 03/12 (faixa 577..1023, Tp médio ~45,5 °C)
U0_MEDIDO = 8400;   % estimado de u = 9800 -> Tp ~53,5 °C; só aparece no fprintf da seção 1
```

Rodar o `.m` e olhar o resíduo e o ts do `b 1` na seção 5. Os ganhos e as linhas `OBS_*` não mudam; não é preciso
regravar a placa.

#### B4 e B5 — ensaios de 1 h (depois do B2d, ~2 h 40 min)

Passo a passo completo, com a tabela do que esperar em cada instante: **`proj2cdig_instrucao.md`, Etapas 2 a 4**.
Resumo:

1. **Aquecimento** (Etapa 2, ~30 min): `--tag aquecimento --cmd "b 1" --cmd "o 8000"` → ESTÁVEL →
   anotar u, Tp e Ta (u0 = u + 450·(Tp − 50)) → Ctrl+C. Notebook sem suspensão.
2. **B5, `b 1`** (Etapa 3, ~65 min): `--tag ensaio_obs1 --cmd "b 1" --cmd "f"`. O `f` entra
   sozinho no OBS (não precisa de `n 50`). Não digitar nada; anotar o `#METRICAS` em 3000 s. No fim a placa fica em
   OBS a 45 °C: `r 50` e Ctrl+C.
3. **Ponto de decisão**: `python proj2cdig_analise.py dados\proj2cdig_ensaio_obs1_*.csv`. Resíduo < 0,3 °C e
   ts < 100 s → B4. Senão, me mandar o CSV antes (faixa menor ou reprojeto com o ganho corrigido).
4. **B4, `b 0`** (Etapa 4, ~70 min): com Tp estável em 50 °C, `--tag ensaio_obs0 --cmd "b 0" --cmd "f"`. Tp vai
   oscilar ±1,9 °C: esperado.
5. *Opcional (B6)*: igual com `--tag ensaio_obs2` e `"b 2"`.

Com o firmware regravado, a faixa 750..950 é a padrão (não precisa de `wp`). O degrau de conferência (B3) ficou
opcional dentro das Etapas 2 e 2c: os degraus de 400 e 1200 s do ensaio já conferem tr e Mp.

Anotar em cada ensaio: data, u0 (o u com Tp parado em 50 °C antes do `f`) e Ta.

### C. Análise (sem bancada, ~1 h)

| # | Passo | Saída |
|---|---|---|
| C1 | `python proj2cdig_analise.py dados\proj2cdig_ensaio_obs0_*.csv dados\proj2cdig_ensaio_obs1_*.csv` | linha "ROTEIRO" (tr, Mp, ts, ISE), resíduo da triangular, figuras `_analise.png` e `proj2cdig_comparacao.png` |
| C2 | Conferir contra a especificação | Mp ≈ 10 %, tr ≈ 25 s, ts < 100 s, triangular < 0,3 °C com `b 1`; se algo falhar, discutir o compromisso (passo 9 do roteiro) ou refazer o par com os dados |
| C3 | Figuras do relatório: `python proj2cdig_plot.py dados\proj2cdig_ensaio_obs1_<data>.csv --relatorio --duas-colunas --senoide --formato pdf` | PDFs no visual do relatório |
| C4 | Comparar bancada × simulação (mesmo AMP_W) | tabela para o relatório |
| C5 | Commit (pedir ao Claude) | dados e figuras no GitHub (código no GitHub é exigido pelo roteiro) |

### D. Relatório rPrj2CDig (template do professor; LaTeX no Overleaf)

**Rascunho em `relatorios/proj2cdig_relatorio/`** (mesmo template do Prj1; atualizado em 03/12 à noite): projeto,
simulação, `.slx` (prints e ISE), harmônicas do cooler e testes em malha fechada escritos; falta em vermelho
(`\pendente{}`) quase só o que depende dos ensaios de 1 h (e foto, nomes, vídeo). Figuras de projeto e de bancada:
`python proj2cdig/proj2cdig_figs_relatorio.py`.

| Seção | Conteúdo | De onde vem |
|---|---|---|
| Introdução | objetivo, processo térmico do Prj1, perturbação triangular | seção 1 deste plano |
| Modelo | P2DZ do Prj1, forma modal, discretização de Euler com Ts = Td/2 e atraso na saída, comparação com o ZOH | 4.3; seção 2 do `.m`; `proj2cdig_matrizes.tex` |
| Controlador | canal I, alocação dos 5 polos, ajuste de ζ e ωn, K, Ki, Nb, Y/R | 4.4; seção 3; `.tex` |
| Observador | gerador da senoide, observador aumentado, polos, L; por que serve para a triangular | 4.5, 4.10; seção 4; `.tex` |
| Anti-windup | integração condicional | 4.6 |
| Simulação | ensaio da Fig. 4 (seção 5) e o `Prj2CDig.slx` do professor (seção 7); amplificação sem observador | 4.7, 4.10; figuras de `outputs/A/` |
| Compromisso | fator do observador, sensibilidade a erro de ganho, ts sensível ao ruído | 4.9 (passo 9 do roteiro) |
| Implementação | firmware, Ts, variáveis de desvio, comandos, métricas na placa; resolução (média de 1600 leituras ≈ 14 bits) | 5.2; nota da seção 2 |
| Resultados | ensaios `b 0` e `b 1`: tr, Mp, ts, ISE, resíduo da triangular, Ta | passo C |
| Conclusão | o que atendeu, compromissos, melhorias (3ª harmônica, observador de degrau) | — |
| Código | link do GitHub | — |

### E. Vídeo (5–7 min, de preferência com slides)
Roteiro sugerido: objetivo e especificações (30 s) → modelo e discretização (1 min) → controlador e polos (1 min) →
observador e por que serve para a triangular (1 min) → simulação com e sem observador (1 min) → bancada: ensaio de
1 h e `#METRICAS` (1,5 min) → conclusão (30 s). Slides: pedir ao Claude (tipo Slides) quando os resultados de
bancada existirem.

### F. Apresentação presencial (passo 12)
- Levar a placa montada, o notebook com o logger e o firmware já gravado.
- Antes: `o <u0>` até ESTÁVEL perto de 50 °C (30 min) → `n 50`.
- Rodar o ensaio de 1 h com `b 1` (`--cmd "b 1" --cmd "f"`) e mostrar na tela o gráfico ao vivo e, em 3000 s, a
  linha **`#METRICAS ... tr= Mp= ts= | ISE=`** (o roteiro pede tr, Mp, ts e ISE na tela).

---

## 7. Contexto para o Claude Code

### 7.1 Estrutura e caminhos

| Caminho | Conteúdo | Regra |
|---|---|---|
| `C:\Users\Pedro\Controle Digital 26_2\` | raiz do repositório `pedro-acviana/Projeto-de-Controle-Digital` | — |
| `proj1cdig/` | Prj1 completo (firmware, logger, MATLAB, dados, outputs A–E) | **não alterar** sem pedido explícito |
| `relatorios/` | relatórios em LaTeX (template IFAC): `proj1cdig_relatorio/` (+ PDF v1) e `proj2cdig_relatorio/` | o do Prj1: **não alterar** sem pedido explícito |
| `proj2cdig/` | **tudo do Prj2 vai aqui** | nomes de arquivo com prefixo `proj2cdig` |
| `proj2cdig/outputs/A/` | figuras e `proj2cdig_matrizes.tex` do `proj2cdig_m.m` e prints do `Prj2CDig.slx` | o `.m` grava aqui (`DIR_OUT`) |
| `proj2cdig/Prj2CDig*.slx` | cópias dos modelos do professor (para a seção 7 do `.m`) | fora do Git (do professor) |
| `Projeto-de-Controle-Digital/` | submódulo: repositório do colega Cristiano (`CristianoCTS`) | **somente leitura**. Nunca editar, commitar ou mover nada dentro |
| `Referencias/` | roteiros, scripts e modelos do professor; livro | **somente leitura**; fora do Git (direitos autorais) |
| `C:\cdig\fw2` | cópia de compilação do firmware do Prj2 | copiar de `proj2cdig/firmware` antes de gravar |

### 7.2 Convenções técnicas
- Atuador sempre em **contagens de 16 bits**; U_MAX = 21000. Cooler em 10 bits (0–1023), zona morta ≈ 530.
- Modelo identificado com **y = Tp − Ta**. No firmware, variáveis de desvio em torno do ponto de entrada no modo.
- Firmware em **ESP-IDF v5.3/v6.1** (C, FreeRTOS); toda configuração em `*_config.h` com `#define`.
- Mensagens da placa começam com `#`; linhas de dados com `D,`. O logger descarta linhas inválidas.
- MATLAB organizado em seções `%%`, uma etapa por seção, com prints dos critérios; funções locais no fim.

### 7.3 Git
- Commits em nome de **Pedro Viana <pedroacviana@outlook.com>**, **sem** linhas de coautoria de IA.
- Commit e push **só quando pedido**.
- `.gitignore` exclui `Referencias/`, `*.mp4`, `*.zip`, `build/`, `sdkconfig`, cache do Simulink.
- Outro colaborador (GitHub `Noites-Dias`) também envia commits: faça `git pull` antes de começar.

### 7.4 Ambiente
- Windows + PowerShell. Porta da ESP em `COMx` (Gerenciador de Dispositivos).
- Logger do Prj2: `python proj2cdig_logger.py COMx --tag NOME --cmd "COMANDO"` dentro de `proj2cdig/`.
- Não abrir `idf.py monitor` e o logger ao mesmo tempo.

---

## 8. Decisões já tomadas

| Decisão | Motivo |
|---|---|
| Modelo de 12/11/2026 | bancada remontada; fit 92,8 % |
| U_MAX = 21000 mantido | janela 16300 < U_MAX < ~28500; no ensaio simulado u satura só ~11 s |
| Estrutura discreta do professor (Euler, atraso na saída) — "plano A" | os K e L rodam no `Prj2CDig.slx` dele; erro de 1,1 % contra o ZOH exato |
| Polos: e^(−Ts/Tp2) cancelado por Nb, zero do processo, par complexo, 0 | receita do roteiro (passo 3) e do script do professor → Y/R de 2ª ordem |
| ζ e ωn ajustados no Y/R discreto | dá exatamente Mp = 10 % e Tr = 25 s com o atraso |
| Observador só senoide como padrão (`b 1`) | é o do roteiro; o canal I cuida da perturbação constante |
| Observador recebe u aplicado (saturado) | não erra durante a saturação |
| Observador 14× os polos-base do processo | menos sensibilidade a erro de ganho que 6× e 10×, sem o ruído do 18× (4.9) |
| Oscilador do observador em 0,9·e^(±jω0Ts) (03/12) | amplifica menos as harmônicas do cooler e 4× menos ruído em u (5.1) |
| Faixa do cooler 750..950 (03/12) | na 577..1023 as harmônicas do cooler deixavam ±1,05 °C de resíduo (medido); previsão ±0,23 °C (5.1) |

## 9. Questões em aberto

- [x] Faixa do cooler e AMP_W com `wt` (B1, 03/12): 577..1023, *a* ≈ 1,45 °C, `AMP_W` ≈ 5,8.
- [x] Resíduo de ±1,0 °C com as harmônicas do cooler na faixa 577..1023: **confirmado** no teste de resíduo (±1,05 °C).
- [x] Projeto novo (faixa 750..950 + oscilador em 0,9): **confirmado** no teste de confirmação (±0,09 °C, B2d).
- [ ] Ganho do processo ~10 % acima do modelo (OBS a 50 °C pediu u ≈ 8000 com Ta 30,5 °C; o modelo pede ~8860): Mp
      esperado 10–14 %. Se passar disso, corrigir Kp no projeto com os dados.
- [ ] Linearizar o cooler no firmware (curva estática invertida): não feito; fica como melhoria se a faixa menor não bastar.
- [x] CSV `triangular_ma` no repositório (03/12): `AMP_W` pela fundamental ≈ 6,5.
- [ ] ts medido na bancada perto do limite de 100 s (4.9): é sensível ao ruído; se passar, repetir o ensaio ou filtrar
      Tp com 5 amostras na métrica.
- [ ] Mp com erro de ganho: se a bancada der sobrepasso bem acima de 10 %, refazer o par (ζ maior) com os dados.
- [ ] Fator do observador: 14× (adotado) ou 6× do professor — decidir com o B3/B5 (4.9).
- [x] Seção 7 (`Prj2CDig.slx` do professor) rodada no MATLAB em 02/12: comportamento igual ao da seção 5; ISE 3733.
- [x] O observador de senoide serve para a triangular (4.10).

## 10. Status

| Fase | Situação |
|---|---|
| 0 — Perturbação na bancada | **feita**: parte A (29/11), parte B (03/12, faixa 577..1023, *a* ≈ 1,45 °C) |
| 1 — Modelo do professor | **feita** (02/12): seção 7 rodada, 4 combinações, ISE 3733 |
| 2 — Projeto discreto | **feita** (02/12; refeita em 03/12 com o oscilador em 0,9): MATLAB e Python conferem; figuras e `.tex` de 03/12 à noite |
| 3 — Firmware | versão adotada (faixa 750..950, oscilador em 0,9) gravada e testada (03/12); regravada à noite depois da 2d |
| 4 — Ensaios | malha aberta (B1), teste de resíduo (B2b), confirmação (B2d) e observador do professor (B2e) feitos; ensaios de 1 h (B4, B5) pendentes |
| 5 — Análise e entregas | ferramentas prontas (`proj2cdig_analise.py`, `proj2cdig_plot.py`, `outputs/A/proj2cdig_matrizes.tex`); relatório, vídeo e apresentação pendentes — passos C a F |
