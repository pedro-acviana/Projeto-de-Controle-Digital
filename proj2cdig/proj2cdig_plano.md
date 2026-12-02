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
Polos (como no professor, mudando só o fator): **fator × [−1/Tp2, −1/Tz, −1/Tp1, par, par*, −|Re(par)|]**, levados a z
por e^(s·Ts). Com o fator 14 (4.9): |polos| = 0,19 (triplo), 0,31, 0,89 e 0,92;
**L = [1258,3  18,971  2,6276  1,8166  6532,5  6295,9]'**.

Diferença para o `.slx` do professor: lá o observador recebe o u **antes** da saturação e da compensação. Na
nossa simulação e no firmware ele recebe o u **aplicado** (mais d̂ no modelo), que é a mesma coisa sem saturação e
não erra durante a saturação.

### 4.6 Anti-windup
Integração condicional, como no Prj1: o integrador **congela** quando u passa de U_MAX com erro positivo, ou fica
abaixo de 0 com erro negativo. (O `.slx` do professor congela sempre que satura.)

### 4.7 Sem observador a malha amplifica a triangular
O par complexo tem ωn = 0,073 rad/s, quase em cima de ω0 = 0,065 rad/s: a malha de 2ª ordem com Mp = 10 % tem um
pico de sensibilidade justamente na frequência da perturbação. Com o observador desligado (`b 0`) a triangular de
±0,50 °C em malha aberta vira **±2,2 °C** em malha fechada; com o observador, **±0,11 °C**. É o argumento central
do relatório para o observador.

### 4.8 Extra: observador de degrau + senoide (`b 2`)
Mantido do projeto anterior: um estado a mais (s0, d = s0 + s1, s0(k+1) = s0) para o observador também estimar o
nível constante do cooler. No roteiro novo a perturbação constante fica a cargo do canal I, então o **padrão é o
`b 1` (só senoide, o do roteiro)**; o `b 2` fica como comparação. Na simulação ele estima o nível do cooler
(d̂ ≈ −2550) e reduz um pouco a queda no degrau de W (−1,2 contra −1,3 °C), com resíduo da triangular um pouco
maior (±0,15 °C).

### 4.9 Por que 14× no observador (o professor usa 6×)
O roteiro manda refinar os polos do observador na simulação (passo 5) e justificar o compromisso (passo 9). A
seção 6 do `.m` imprime a tabela (observador só senoide, ensaio `f` simulado com ruído de 0,05 °C, AMP_W = 2):

| Fator | tr | Mp | ts | ISE | Triangular | σ(u) por ruído | Mp, Kp + 20 % | Mp, Kp − 20 % |
|---|---|---|---|---|---|---|---|---|
| 6 (professor) | 26,2 s | 9,8 % | 148 s | 3943 | ±0,17 °C | 64 cont. | 21 % | 4,2 % |
| 10 | 26,1 s | 10,3 % | 148 s | 3950 | ±0,12 °C | 100 cont. | 16 % | 7,0 % |
| **14 (adotado)** | **25,9 s** | **10,6 %** | **88 s** | **3951** | **±0,11 °C** | 168 cont. | **13 %** | 7,0 % |
| 18 | 25,8 s | 10,8 % | 88 s | 3951 | ±0,12 °C | 237 cont. | 12 % | 8,5 % |

- Com 6× e 10× o **ts passa de 100 s**: o resíduo da triangular mais o ruído deixa Tp fora da faixa de 2 % (±0,2 °C)
  depois do degrau. Com 14× o ts fica em 88 s.
- 14× também reduz o sobrepasso com erro de ganho (Kp + 20 %: 21 → 13 %).
- De 14× para 18× quase nada melhora e o ruído em u sobe 40 %. Com 14×, σ(u) ≈ 170 contagens (0,8 % de U_MAX).
- **Cuidado com o ts**: a faixa de 2 % de um degrau de 10 °C é ±0,2 °C, perto do resíduo da triangular mais o
  ruído (±0,11 °C + σ 0,05). O ts medido na bancada vai variar de um ensaio para outro; o Mp e o tr são mais estáveis.

### 4.10 Resultado da simulação (seção 5 do `.m`, planta contínua, ruído de 0,05 °C, triangular AMP_W = 2)

| `b` | tr | Mp | ts | ISE (2100–3000 s) | Triangular | Degrau de W (1000 s) | Saturado |
|---|---|---|---|---|---|---|---|
| 0 desligado | 22,4 s | 20 % | > 200 s | 5858 | ±2,21 °C | −4,2 / +1,9 °C | 11 s |
| **1 só senoide** | **25,9 s** | **10,6 %** | **88 s** | **3951** | **±0,11 °C** | −1,3 / +0,7 °C | 11 s |
| 2 degrau + senoide | 25,7 s | 11,2 % | (159 s)* | 3954 | ±0,15 °C | −1,2 / +0,8 °C | 11 s |

\* ts sensível ao ruído (ver 4.9). Conferências: o Python (`proj2cdig_sim.py`) dá os mesmos números; a lei do
firmware, testada em C (float) contra planta contínua sem ruído, dá tr 25,6 s, Mp 10,1 %, ts 88 s e triangular
±0,04 °C (`b 1`).

---

## 5. Fases

### Fase 0 — Ajustar a perturbação na bancada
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
- **Só mexer no u de malha aberta depois do ESTÁVEL (25–30 min)** e corrigir numa tacada só. Anotar Ta e u0.
- A perturbação periódica precisa da região rápida do cooler, **800..1020** (`wp 910 110`).
- Perturbação constante escolhida: **w = 900** (−5,6 °C ≈ 2550 contagens de u).

**Parte B, teste da triangular: pendente** (firmware `proj2cdig`, comando `wp` sem regravar):
1. `o 9800` (ou o u0 do dia) até ESTÁVEL em ~50 °C.
2. `wt` com a faixa padrão 800..1020, **15 min** (~9 períodos).
3. **Critério**: oscilação de Tp claramente acima de ±0,3 °C (senão não há o que atenuar), sem achatar num lado.
4. Se fraca: `wp 900 123`. Se deformada pelo salto 900–1000, recentrar a faixa.
5. Faixa final em `COOLER_OFFSET`/`COOLER_AMP`; amplitude medida *a* em **AMP_W = a/(0,81·0,31) ≈ 4·a** no `.m`.

### Fase 1 — Passo 1 do roteiro: rodar o modelo do professor
O roteiro novo pede "simular o controlador contínuo no espaço de estados Prj2CDig.slx", mas o `Prj2CDig.slx` novo é
o **digital** (Figura 3). A seção 7 do `.m` roda esse `.slx` com os nossos K, Ki, Nb, L e Lo, nas 4 combinações de
anti-windup e observador (como o script do professor), com perturbação triangular. **Copiar
`Referencias/Prj2CDig.slx` (e os `_EEPI`/`_Obs`, se quiser) para `proj2cdig/`.** O modelo contínuo da versão anterior
(1ª ordem) não faz mais parte do roteiro.

### Fase 2 — Projeto discreto (passos 2 a 5 e 9) — refeita em 02/12/2026
- `proj2cdig_m.m`: seções 2 (modelo), 3 (controlador), 4 (observadores), 5 (ensaio simulado com as métricas do
  roteiro, figuras em `outputs/fase2/`), 6 (compromisso do fator), 8 (linhas `OBS_*` do firmware), 9 (LaTeX).
- `proj2cdig_sim.py`: as mesmas contas em Python (conferência independente).
- **Ajustar com a bancada**: AMP_W (Fase 0B), u0/Ta do dia; fator do observador se aparecer sobrepasso.

### Fase 3 — Firmware (passo 6) — refeita (compila sem avisos no ESP-IDF 5.3; falta gravar e testar)
- `proj2cdig/firmware/`: todos os modos do Prj1, `wp`, e o **modo OBS** na estrutura do professor, período
  `OBS_TS_MS = 2743`. Constantes no fim do `proj2cdig_config.h` (geradas pela seção 8 do `.m`).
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
  | `f [r_baixa r_alta meio]` | ensaio da Fig. 4, 3600 s: quadrada 45/55 °C a cada 400 s (começa em 45), cooler desligado até 1000 s, `COOLER_CONST` até 1800 s, **triangular** `COOLER_OFFSET ± COOLER_AMP` até 3000 s, constante até 3600 s. Em 3000 s imprime **`#METRICAS ... tr= Mp= ts= | ISE(2100-3000 s)=`** (para mostrar na apresentação) |
  | `r <ref>` | degrau de referência (vale no OBS) |

- Saída `D,t_s,k,modo,u,w,tp,ta,ref,aw,dhat,obs`. Logger `proj2cdig_logger.py`; figuras `proj2cdig_plot.py`;
  métricas `proj2cdig_analise.py`.
- Gravar de um caminho curto, `C:\cdig\fw2` (o ESP-IDF falha com o caminho longo com espaços).

### Fase 4 — Ensaios (passo 7, ~3,5 h de bancada) — comandos em `proj2cdig_instrucao.md`
1. Fase 0B (triangular em malha aberta) → AMP_W.
2. Entrada no OBS e um degrau de 10 °C sem cooler (conferência rápida de tr, Mp, ts).
3. **Ensaio de 1 h com `b 0`** (Fig. 2 do roteiro: triangular amplificada).
4. **Ensaio de 1 h com `b 1`** (Fig. 4: o principal; tr, Mp, ts e ISE para o relatório).
5. *Opcional*: ensaio com `b 2`.

### Fase 5 — Análise e entregas
- `proj2cdig_analise.py`: tr, Mp, ts no degrau de 2800 s (Tp filtrado; Mp bruto entre parênteses), ISE de 2100 a
  3000 s, resíduo da triangular, degrau de W; figura estilo Fig. 4 e comparação dos arquivos.
- Relatório rPrj2CDig (template, código no GitHub; seção 9 do `.m` gera as equações em LaTeX), vídeo de 5–7 min
  (slides), apresentação presencial com o ensaio de 1 h e as métricas na tela.
- Justificar no relatório a "resolução de 14 bits": o ADC do ESP32 é de 12 bits, mas cada leitura é a média de
  ~1600 conversões em 400 ms (ganho de resolução de ~5 bits por sobreamostragem, com o ruído servindo de dither);
  o RC da entrada (75 Ω + 1 µF, corte ~2 kHz) só limpa o ruído de alta frequência, quem filtra de fato é a média.

---

## 6. Ordem prática

```
Fase 0B (bancada, AMP_W) ─┐
                          ├─► rodar o .m (seções 0–9) ─► gravar firmware ─► Fase 4 ─► Fase 5
Fase 2/3 (prontas) ───────┘
```

---

## 7. Contexto para o Claude Code

### 7.1 Estrutura e caminhos

| Caminho | Conteúdo | Regra |
|---|---|---|
| `C:\Users\Pedro\Controle Digital 26_2\` | raiz do repositório `pedro-acviana/Projeto-de-Controle-Digital` | — |
| `proj1cdig/` | Prj1 completo (firmware, logger, MATLAB, dados, outputs A–E) | **não alterar** sem pedido explícito |
| `proj1cdig_relatorio/` | relatório do Prj1 (LaTeX, template IFAC) | idem |
| `proj2cdig/` | **tudo do Prj2 vai aqui** | nomes de arquivo com prefixo `proj2cdig` |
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
| Observador 14× os polos-base | ts < 100 s e menos sensibilidade a erro de ganho que 6× e 10×, sem o ruído do 18× (4.9) |

## 9. Questões em aberto

- [ ] Faixa do cooler e AMP_W com `wt` (Fase 0B).
- [ ] ts medido na bancada perto do limite de 100 s (4.9): se passar, testar 18× ou filtrar Tp com 5 amostras na métrica.
- [ ] Mp com erro de ganho: se a bancada der sobrepasso bem acima de 10 %, refazer o par (ζ maior) com os dados.

## 10. Status

| Fase | Situação |
|---|---|
| 0 — Perturbação na bancada | parte A feita (29/11); parte B (triangular, `wt`) pendente |
| 1 — Modelo do professor | seção 7 do `.m` pronta; copiar o `Prj2CDig.slx` novo para `proj2cdig/` e rodar |
| 2 — Projeto discreto | refeito para o roteiro novo (02/12); testado no Octave e em Python |
| 3 — Firmware | refeito: modo OBS na estrutura do professor, ensaio `f` com triangular e métricas; compila; falta gravar e testar |
| 4 — Ensaios | pendente |
| 5 — Análise e entregas | `proj2cdig_analise.py` atualizado (testado com dados simulados); relatório e vídeo pendentes |
