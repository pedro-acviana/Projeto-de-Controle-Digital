# proj2cdig — Plano do Projeto 2 (Prj2CDig)

**Controle PI anti-windup com observador de perturbações senoidais**, ENE0167 Controle Digital, UnB
(Prof. Adolfo Bauchspiess), grupo 2.

Este arquivo tem dois papéis:
1. Explicar ao grupo **o que** está sendo desenvolvido e **por quê**, passo a passo.
2. Servir de **contexto para o Claude Code**: caminhos, convenções, números já definidos e regras do repositório.

Atualize a seção [Status](#10-status) conforme as fases forem concluídas.

---

## 1. Objetivo em uma frase

Manter o processo térmico do Prj1 em 50 °C com resposta de 1ª ordem (Tr = 30 s, sem sobrepasso) e
**zerar o efeito da perturbação senoidal do cooler**, que o PI do Prj1 só atenuava (sobrou ±0,4 a 0,8 °C).

Fonte: `Referencias/Prj2CDig/Prj2CDig.pdf` (roteiro), `Prj2CDig_m.m` e `Prj2CDig.slx` (modelos do professor).

## 2. Especificações do grupo 2

| Item | Valor | Origem |
|---|---|---|
| Ponto de operação (P.O.) | 50 °C | tabela de grupos |
| Resposta à referência | 1ª ordem, Mp = 0 % | §3 do roteiro |
| Tempo de subida Tr (10–90 %) | **30 s** | tabela de grupos |
| Frequência da senoide ω0 | **0,065 rad/s** (período 96,7 s) | tabela de grupos |
| Período de amostragem | **Ts = Td** (≈ 5,49 s; no Prj1 era Td/2) | §3 do roteiro |
| Rejeição | perturbações constantes por partes e senoidais em ω0 | §3 do roteiro |
| Resolução de temperatura | ≤ 0,1 °C | §3 do roteiro |
| Ensaio | 1 h com Ta registrada | passo 7 |
| Entregas | relatório (template IFAC), vídeo de 5–7 min, apresentação presencial | roteiro |

## 3. O que vem pronto do Prj1

| Item | Valor / onde está |
|---|---|
| Bancada | ESP32-WROOM; LM35 do processo no GPIO35, ambiente no GPIO34 (ADC interno, média de 400 ms); aquecedor 3 × 150 Ω 1/4 W em paralelo, 12 V, PWM 16 bits a 1 kHz no GPIO25; cooler 12 V, PWM 10 bits a 25 kHz no GPIO26 |
| Unidade do atuador | **contagens** de 16 bits (0–65535), limitadas a **U_MAX = 21000** |
| Ponto de operação | u0 = 10200 contagens → Tp ≈ 50 °C |
| Modelo (PRBS de 12/11/2026, `proj1cdig/outputs/E/modelo_identificado.mat`) | y = Tp − Ta; **Kp = 0,0022006 °C/cont., Tz = 321,05 s, Tp1 = 441,96 s, Tp2 = 32,77 s, Td = 5,486 s**; fit 92,8 % (MATLAB) e 91,3 % em todos os dados |
| Firmware | `proj1cdig/firmware/` (ESP-IDF). Modos IDLE/SENS/OPEN/PRBS/CTRL, ensaio `e`, cooler `w0/wc/ws/wt`. `proj2cdig/firmware/` = cópia com `wp` (Fase 0) e o modo OBS (Fase 3) |
| Logger | Prj1: `proj1cdig/proj1cdig_logger.py`, CSV `t_s,k,modo,u,w,tp,ta,ref,aw,pc_time`. Prj2: `proj2cdig/proj2cdig_logger.py`, com `dhat,obs` a mais |
| Sequência de ensaios | `instrução.md` na raiz |

Modelo:

```
G(s) = Tp−Ta / U = Kp (1 + Tz s) / ((1 + Tp1 s)(1 + Tp2 s)) · e^(−Td s)
```

---

## 4. A ideia, explicada

### 4.1 Por que o PI do Prj1 não basta
Um controlador só zera em regime o erro causado por sinais que ele "sabe gerar" internamente (**princípio
do modelo interno**). O integrador do PI gera degraus, então rejeita perturbação constante. Uma senoide
em ω0 precisa de um modelo que oscile em ω0, e o PI não tem.

### 4.2 A estrutura do Prj2 (Figura 2 do roteiro)

```
                 ┌──────────── canal PI ────────────┐
  r ──┬── Nb ───►(+)                                 │
      │           ▲                                  ▼
      └─►(+)─ e ─►∫─ xi ─► Ki ─►(+)── u_PI ──►(+)── u ──► [sat 0..U_MAX] ──► processo ──┬── y
          ▲ −                                    ▲ −  ▲ −                                │
          │                                      │    │                                  │
          y                               K·x̂ ───┘    └── d̂ (perturbação estimada)       │
                                                 ▲         ▲                             │
                                                 └── observador aumentado ◄── u, y ──────┘
                                                    (modelo do processo + gerador de senoide)
```

- **Canal PI**: proporcional aplicado à **referência** (ganho Nb) e integral aplicado ao **erro**.
  Assim a malha não ganha zeros indesejados e o projeto sai "por inspeção".
- **Realimentação de estados** K·x̂: posiciona os polos de malha fechada.
- **Observador aumentado**: estima os estados do processo e a senoide da perturbação, d̂. O controle
  subtrai d̂, cancelando a perturbação antes que ela apareça em y.

### 4.3 Espaço de estados do processo (forma modal, como no script do professor)

```
A = [−1/Tp1   0    ]    B = [Kp]    C = [a/Tp1   b/Tp2]
    [  0    −1/Tp2 ]        [Kp]

a = (Tz − Tp1)/(Tp2 − Tp1) = 0,29549     b = 1 − a = 0,70451
```

Cada estado é uma das duas "constantes de tempo" do processo. O atraso Td fica de fora no contínuo
e entra no discreto (Fase 2).

### 4.4 Controlador aumentado (canal I)
Acrescenta-se o integrador do erro, xi' = r − y, e escolhem-se 3 polos com `acker`:

| Polo | Valor | Por quê |
|---|---|---|
| p1 | −2,2/(3·Tr) = −0,02444 | será **cancelado** pelo zero do canal PI, com Nb = −Ki/p1 |
| p2 | −1/Tz = −0,003115 | fica **sobre o zero do processo** e se cancela com ele |
| p3 | 3·p1 = −2,2/Tr = −0,07333 | é o **único polo que sobra**: define Tr |

Resultado: Y/R = 1/(τ s + 1) com τ = Tr/2,2 = 13,6 s, ou seja, 1ª ordem e Mp = 0.

**Pré-cálculo contínuo, sem atraso** (Python, conferir no MATLAB):

```
K  = [1,309  29,64]     Ki = 36,75     Nb = 1503,3
Tr = 29,9 s  ·  Mp = 0 %  ·  ganho DC = 1
u logo após um degrau de r: Nb = 1503 contagens por °C
  → degrau de 5 °C: u0 + 7500 ≈ 17700 (abaixo de U_MAX)
  → degrau de 10 °C: ≈ 25200 (satura: o anti-windup tem papel)
```

### 4.5 Observador aumentado
O modelo do observador junta o processo e um **gerador de senoide**:

```
As = [  0    1 ]      Cs = [1 0]        (a saída do gerador soma na entrada do processo)
     [−ω0²   0 ]

Ao = [A   B·Cs]       Co = [C   0 0]
     [0    As ]
```

Os ganhos L saem de `acker(Ao', Co', polos)'`. O professor usa polos em 12× os do processo
(`12*[−1/Tp1, −1/Tp2, −1/Tp1, −1/Tp1]`): é o ponto de partida. No discreto adotamos **16×** (justificativa na 4.9). Polos rápidos demais
amplificam o ruído do sensor; lentos demais demoram a "aprender" a senoide.
O primeiro estado do gerador é **d̂**, a perturbação estimada, que é subtraída de u.

### 4.6 Discretização (o que o roteiro chama de "não trivial") — feita na Fase 2
- **Ts = Td = 5,486 s**: o atraso vira **exatamente uma amostra**, um estado extra `zv(k) = u(k−1)`,
  conhecido (é o que foi aplicado). O u calculado em k só chega ao processo em k+1.
- Processo discretizado por ZOH: `Φ = diag(0,98766, 0,84585)`, `Γ = [0,011998; 0,011116]`. O zero do
  processo vira `zz = 0,98306` (= e^(−Ts/Tz)). O gerador vira uma rotação exata `Φs = expm(As·Ts)`.
- Integrador discreto: `xi(k+1) = xi(k) + Ts·(r − y(k))`.
- Estado aumentado do controlador `[x1 x2 | zv | xi]`, polos em z (mesma receita da 4.4):

  | Polo z | Valor | Papel |
  |---|---|---|
  | z1 = e^(p1·Ts) | 0,8745 | cancelado pelo zero do canal PI: **Nb = Ki·Ts/(1 − z1)** |
  | zz | 0,98306 | sobre o zero do processo discreto |
  | z3 = e^(3·p1·Ts) | 0,6688 | o que sobra: define Tr |
  | 0 | 0 | estado do atraso |

  Resultado: **K = [1,3005  25,894], Kz = 0,30718, Ki = 30,676, Nb = 1340,96**; Y/R discreto com ganho 1,
  **Tr = 27,4 s e Mp = 0** (o contínuo da 4.4 tinha Ki = 36,7 e Nb = 1503: o discreto é outro projeto, não emulação).
- **Observador preditor** do estado `[x1 x2 s1 s2]`, entrada conhecida = u aplicado (saturado) em k−1;
  polos `e^(16·[−1/Tp1, −1/Tp2, −1/Tp1, −1/Tp1]·Ts)` = 0,820 (triplo) e 0,069 (4.9);
  **L = [402,01  42,357  1015,8  −75,185]'**. Com o gerador de degrau (4.8), estado [x1 x2 s0 s1 s2] e um polo
  a mais em 0,820: **L_D = [−3183,6  162,24  1862,3  1502,4  −35,415]'**.
- **Compensação**: `u(k) = v(k) − d̂(k+1)`, com a *predição* `d̂(k+1) = Cs·Φs·ŝ(k)`, porque o u de agora só
  encontra a perturbação de k+1.
- **Detalhe que decide a rejeição**: o estado do atraso que volta por Kz é a parte **nominal** de u(k−1),
  `zv = u_ap(k−1) + d̂`, sem a compensação. Se a compensação voltasse por Kz, sobraria ±0,3 °C de senoide
  mesmo no modelo exato (erro encontrado e corrigido na simulação).

### 4.7 Anti-windup
Mesmo critério do Prj1 (integração condicional): o integrador **congela** quando u passa de U_MAX
com erro positivo, ou fica abaixo de 0 com erro negativo. **O observador recebe sempre o u saturado**
(o que de fato foi aplicado). Senão ele "acha" que o aquecedor fez mais do que fez e a estimativa
diverge.

### 4.8 Limitação encontrada e melhoria: observador de degrau + senoide (implementado, `b 2`)
**O problema.** O gerador do observador só sabe produzir senoide em ω0: em z ele tem dois polos em
e^(±jω0·Ts) e **nenhum em z = 1** (o modo constante). Quando o cooler liga em degrau (t = 1000 s do ensaio),
o observador "explica" o degrau como o começo de uma senoide: d̂ dá um pico de ~6000 contagens e oscila por
~200 s até morrer, e a compensação −d̂ empurra u na direção errada nesse intervalo. Quem acaba rejeitando o
degrau é o integrador do canal PI, mais devagar. Resultado nas simulações (contínua e discreta, seções 8 e 9):

| Degrau de W em 1000 s (ref. 45 °C) | Queda máxima de Tp |
|---|---|
| observador desligado | −1,8 °C |
| observador ligado (só senoide) | **−3,6 °C** (o dobro) |

O mesmo aparece na Fig. 4 do roteiro (círculo laranja em t = 1000 s, mais fundo que na Fig. 3): é uma
característica da estrutura, não erro de projeto. Mas a especificação pede rejeitar **também** perturbações
constantes por partes, e com o observador só de senoide o degrau fica pior que sem observador.
Um segundo sintoma: o nível médio de d̂ não estima o nível do cooler (fica em +2100 com a perturbação real em
−2550); é um offset do observador, compensado pelo integrador.

**A melhoria.** O próprio roteiro (seção 2) diz que a forma usual é um observador aumentado com geradores de
**degrau**, rampa e senoide. Acrescentar o gerador de degrau é um estado a mais:

```
s0(k+1) = s0(k)                       (degrau: polo em z = 1)
d = s0 + s1                           (perturbação = constante + senoide)

Ao = [Φ   Γ·[1 1 0] ]     estado [x1 x2 | s0 s1 s2],  Co = [C 0 0 0]
     [0   diag(1, Φs)]     um polo a mais no observador (fator × −1/Tp1, como os outros)
d̂(k+1) = [1 1 0]·diag(1, Φs)·ŝ(k)
```

O controlador (K, Kz, Ki, Nb) não muda; só o observador passa de 4 para 5 estados (L com 5 ganhos).
O integrador continua: ele garante erro zero mesmo se o modelo errar o ganho; o modo constante do observador
só **antecipa** a compensação.

**Simulação (seção 9 do `.m`; ensaio `f`, ruído de 0,05 °C, mesma lei do firmware; observador 16×, 4.9):**

| | `b 0` desligado | `b 1` só senoide | `b 2` degrau + senoide |
|---|---|---|---|
| Degrau do cooler em 1000 s: queda / repique de y − r | −1,7 / +0,5 °C | −2,4 / +1,0 °C | **−1,6 / +1,5 °C** |
| Senoide residual (2200–2800 s, AMP_W = 2) | ±0,72 °C | ±0,16 °C | ±0,20 °C |
| Nível de d̂ com o cooler constante (real −2545) | +909 | +909 | **−2539** |
| Mp do degrau de 2 °C, modelo nominal | 0 % | 0 % | 0 % |
| Mp do degrau de 2 °C, Kp + 20 % | 0,6 % | 12 % | **4,8 %** |
| Mp do degrau de 2 °C, Kp − 20 % | 3,4 % | 4,9 % | 11 % |
| Mp do degrau de 2 °C, Tp1 − 15 % | 0 % | 9 % | **3,2 %** |
| σ(u) causado pelo ruído de medida | 95 cont. | 141 cont. | 196 cont. |

Ou seja: mantém a rejeição da senoide, faz d̂ estimar a perturbação de verdade (figura do relatório mais fácil
de ler) e erra menos que o só senoide com Kp maior ou Tp1 menor. **Não** iguala o `b 0` no degrau do cooler:
a queda é parecida, mas há um repique de +1,5 °C (a estimativa d̂ passa do valor real, ~−6000 contra −2545,
e a compensação se soma à do integrador por um tempo). Com Kp menor que o modelo o sobrepasso é maior que
no `b 1`, e u fica mais agitado pelo ruído.

**Situação: implementado (02/12/2026), com o observador 16× (4.9).**
- `proj2cdig_m.m`, seção 9: os dois observadores (`Ld` e `LdD`), ensaio simulado com `b 0`, `b 1` e `b 2`
  (figura de 3 colunas e figura do erro dos três casos), degrau de 2 °C com `b 2`; seção 10 imprime também
  `OBS_LD1..OBS_LD5`.
- Firmware: os dois observadores rodam sempre, em paralelo (trocar o `b` não exige reiniciar o modo);
  `b 0` sem compensação, `b 1` só senoide, **`b 2` degrau + senoide (padrão ao ligar)**. A coluna `obs` do
  CSV grava 0/1/2. Testado em C (float) contra planta contínua: queda −1,58 °C com `b 2` contra −2,38 °C
  com `b 1` e −1,71 °C com `b 0`; senoide ±0,001 °C com `b 1` e `b 2`.
- Na bancada, ensaiar `b 2` (principal) e `b 0`; `b 1` é opcional, para mostrar no relatório por que o
  modo constante foi acrescentado.

### 4.9 Por que 16× os polos do processo no observador
**O que o roteiro pede.** O roteiro não fixa os polos do observador. O passo 5 manda *"verificar o projeto
discreto na simulação. Refinar, ajustando a posição dos polos do controlador, dos polos do observador, ponto de
operação, saturação, amplitude das perturbações etc."* e o passo 8 manda *"justificar o compromisso adotado,
caso não seja possível atender a todas as especificações"*. Os 12× vêm do `Prj2CDig_m.m` do professor, como
ponto de partida para o contínuo sem atraso; o refino é tarefa do grupo.

**O compromisso.** O observador precisa ser rápido o bastante para "aprender" a perturbação antes que ela
afete Tp, mas cada aumento de velocidade passa mais ruído do sensor para u. A seção 9 do `.m` imprime a
tabela (observador degrau + senoide, ensaio `f` simulado, ruído de 0,05 °C):

| Fator | Polos em z | Degrau de W: queda / repique | Senoide | σ(u) por ruído | σ(Tp) | Mp, Kp + 20 % | Mp, Kp − 20 % |
|---|---|---|---|---|---|---|---|
| 12 (professor) | 0,862 / 0,134 | −1,9 / +2,0 °C | ±0,16 °C | 138 cont. | 0,066 °C | 8,6 % | 11 % |
| **16 (adotado)** | 0,820 / 0,069 | **−1,6 / +1,5 °C** | ±0,20 °C | 207 cont. | 0,077 °C | **4,8 %** | 11 % |
| 20 | 0,780 / 0,035 | −1,6 / +1,2 °C | ±0,23 °C | 274 cont. | 0,090 °C | 4,7 % | 9,6 % |

**Argumentos para o 16×** (texto para o relatório):
1. De 12× para 16×, o repique no degrau do cooler cai de +2,0 para +1,5 °C e o sobrepasso com Kp 20 % acima do
   modelo cai pela metade (8,6 → 4,8 %). O fit do modelo é ~92 %: erro de ganho dessa ordem é plausível.
2. De 16× para 20× quase nada melhora (queda igual, Mp com Kp + 20 % igual), mas o ruído em u sobe mais 30 %:
   o ganho marginal deixa de compensar.
3. O ruído em u com 16× (σ ≈ 200 contagens) é ~1 % de U_MAX e o efeito em Tp é pequeno (σ 0,077 contra
   0,05 °C do próprio sensor): continua dentro da resolução de 0,1 °C pedida.
4. Com Ts = Td = 5,486 s, os polos em z ficam em 0,82 (constante de tempo ≈ 28 s ≈ 5 amostras), ainda longe da
   origem: não há ganho de observador que só funcione no papel. A constante de tempo é menor que um terço do
   período da senoide (97 s), então d̂ converge em ~1 período.
5. A ressalva que fica: com Kp **abaixo** do modelo (−20 %) o sobrepasso continua ~11 %, com qualquer fator.
   O degrau de 2 °C da Etapa 2 da bancada mede isso; se aparecer, o relatório discute com os dados reais.

---

## 5. Fases

### Fase 0 — Ajustar a perturbação na bancada
**Parte A, curva do cooler: feita em 29/11/2026** (`proj1cdig_coleta_2026-11-29_13-13-23.csv`; malha aberta,
u = 10200, Ta ≈ 30 °C, cada nível até ESTÁVEL, `w0` entre eles):

| `wc` | ΔTp em regime | t63 | Observação |
|---|---|---|---|
| 700 | −1,1 a −1,8 °C | ~180 s | fraco |
| 800 | −4,5 °C | ~220 s | ~65 s até o motor ganhar rotação |
| 900 | −5,6 °C | ~190 s | ~50 s até o efeito começar |
| 1000 | −12,4 °C | ~60 s | salto entre 900 e 1000 |
| 1023 | −12,6 °C | ~60 s | quase igual a 1000 |

- Cada nível leva **13–26 min** para estabilizar (não 5 min). Ruído amostra a amostra ≈ 0,05 °C.
- Com Ta ≈ 30 °C, u = 10200 dá ~51 °C: o u0 para 50 °C cai para ~9750 (1 °C ≈ 450 contagens).
- Lição do dia (relato do grupo: 10200 "não chegava", 11200 passou, 10500 deu 51, 10200 ficou em 51): o u foi
  trocado antes de estabilizar (Tp ainda subia 0,2 °C/min). **Só mexer no u depois do ESTÁVEL (25–30 min)** e
  corrigir numa tacada só (~450 contagens por °C). O u0 depende de Ta: anotar Ta e u0 em cada ensaio.
- Conclusão: de 700 a 900 o cooler é fraco e lento para a senoide de 97 s (estimativa ±0,15 °C, abaixo da
  flutuação do ar). A senoide precisa da região rápida, **800..1020** (estimativa ±0,3 a 1 °C).
- Perturbação constante escolhida: **w = 900** (−5,6 °C; ~2550 contagens de u; em 60 °C u ≈ 17500 < 21000).

**Parte B, teste da senoide: pendente.** Usa o firmware `proj2cdig/firmware` (comando `wp`, sem regravar a cada
tentativa):
1. `o 9800` (ou o u0 do dia) até ESTÁVEL em ~50 °C.
2. `ws` com a faixa padrão 800..1020 (`wp 910 110`), **15 min** (~9 períodos).
3. **Critério**: oscilação de Tp claramente acima de ±0,3 °C, com forma senoidal (sem achatar num dos lados).
4. Se fraca: `wp 900 123` (777..1023). Se deformada pelo salto 900–1000, recentrar a faixa.
5. Copiar a faixa final para `COOLER_OFFSET`/`COOLER_AMP` e a amplitude medida *a* para `AMP_W = a/0,31` no `proj2cdig_m.m`.

### Fase 1 — Projeto contínuo no MATLAB (passo 1 do roteiro) — script pronto (seções 0–8)
- Criar `proj2cdig/proj2cdig_m.m` a partir de `Referencias/Prj2CDig/Prj2CDig_m.m` (copiar, nunca editar o original).
- Substituir: modelo da tabela da seção 3 (ou carregar `modelo_identificado.mat`), `umax = 21000`, `w0 = 0.065`,
  `PO = 50`, Ta medida, polos da seção 4.4.
- Copiar `Prj2CDig.slx` para `proj2cdig/` e simular.
- **Critério**: Tr ≈ 30 s, Mp = 0, perturbação senoidal rejeitada em regime, d̂ acompanhando a senoide.
- **Entrega**: figuras da simulação contínua, com observador ligado e desligado (o `.slx` do professor só tem
  o gerador de senoide; o de degrau entra no discreto, 4.8).

### Fase 2 — Projeto discreto (passos 2 a 5) — feita (02/12/2026, sem dados de bancada novos)
- `proj2cdig_m.m`, **seção 9**: c2d (ZOH) com Ts = Td, estado do atraso, gerador discreto, K/Kz/Ki/Nb e L no
  plano z (números na 4.6), e uma simulação do ensaio `f` (Fig. 4) com **planta contínua, atraso, saturação
  0..21000, integração condicional e ruído de 0,05 °C**, com `b 0`, `b 1` e `b 2` (4.8), mais um degrau
  pequeno de 2 °C. **Seção 10**: imprime as linhas `OBS_*` para o `proj2cdig_config.h`.
- `proj2cdig_sim.py`: as mesmas contas em Python (conferência independente; bate com o MATLAB). A lei do
  firmware também foi testada em C (float) contra uma planta contínua: senoide rejeitada (±0,00 °C contra
  ±1,30 °C sem compensação).
- Resultados (modelo nominal):

  | Caso | Tr | Mp | Erro em w0 na senoide | Obs. |
  |---|---|---|---|---|
  | Degrau de 2 °C, sem ruído | 27,4 s | 0 % | — | u máx. 13 200, não satura |
  | Ensaio `f`, `b 0` desligado | 44 s* | ~1 % | ±0,7 a 1,4 °C** | degrau de W: −1,7 / +0,5 °C |
  | Ensaio `f`, `b 1` só senoide | 44 s* | ~1 % | ±0,16 °C (só ruído) | degrau de W: −2,4 / +1,0 °C (4.8) |
  | Ensaio `f`, `b 2` degrau + senoide | 44 s* | ~1 % | ±0,20 °C (só ruído) | degrau de W: −1,6 / +1,5 °C |

  \* o degrau de 10 °C do ensaio satura u (Nb·10 ≈ 13 400 contagens de salto): Tr maior que 30 s é esperado
  e o anti-windup atua; Tr e Mp de projeto se medem no degrau pequeno.
  \*\* depende de AMP_W (perturbação senoidal ainda não medida).
- **Polos do observador: 16× os do processo** (o professor usa 12×), escolhidos pela tabela de compromisso
  da seção 9 (4.9). O observador deixa a malha **mais sensível a erro de modelo** (sobrepasso com `b 1`/`b 2`
  que não aparece com `b 0`); a tabela da 4.8 mostra quanto. O extra de ~0,4 s da média do ADC (amostra lida
  antes de aplicar u) quase não pesa (Mp de 1 % com Td + 0,4 s).
- **Ajustar com a bancada** (Fase 0B e ensaios): AMP_W (amplitude real da senoide), u0/Ta do dia, e o fator
  do observador (20×) se aparecer sobrepasso no degrau de 2 °C com `b 2`.

### Fase 3 — Firmware (passo 6) — feita (compila sem avisos no ESP-IDF 5.3; falta gravar e testar)
- `proj2cdig/firmware/`: todos os modos e comandos do Prj1, `wp` da Fase 0 e o **modo OBS**, com período
  `OBS_TS_MS = 5486`. Constantes no fim do `proj2cdig_config.h` (bloco gerado pela seção 10 do `.m`).
- Lei por amostra, em variáveis de desvio em torno do ponto de entrada no modo (u0 = u atual, y0 = Tp da
  primeira leitura; Ta não entra na lei, a variação lenta dela é perturbação que o integrador absorve):

  ```
  1. lê Tp → y = Tp − y0,  r = ref − y0,  e = r − y
  2. d̂(k+1) = predição do observador escolhido (b 1: Φs(1,:)·ŝ; b 2: ŝ0 + Φs(1,:)·[ŝ1 ŝ2]);  dc = 0 se b 0
  3. v = Nb·r + Ki·xi − K1·x̂1 − K2·x̂2 − Kz·zv;   u = u0 + v − dc
  4. integração condicional: xi += Ts·e, exceto (u > U_MAX e e > 0) ou (u < 0 e e < 0) com a 1
  5. u_ap = sat(u, 0, U_MAX) → PWM
  6. os dois observadores (S só senoide e D degrau + senoide) avançam com o mesmo u_ap(k−1) e y:
     x̂ ← Φ·x̂ + Γ·(u_ap(k−1) − u0 + d̂(k)) + L12·(y − C·x̂);  gerador ← Φgerador·gerador + L·(y − C·x̂)
  7. zu = u_ap − u0;  zv = zu + dc
  ```

- Comandos novos:

  | Comando | Faz |
  |---|---|
  | `n [ref]` | entra no modo OBS (ref padrão 50). Parte do u atual: entrar com Tp estável |
  | `b 0` / `b 1` / `b 2` | compensação desligada / só senoide / **degrau + senoide (padrão)**. Os observadores continuam estimando em qualquer caso |
  | `f [r_baixa r_alta meio]` | ensaio da Fig. 4 em OBS, 3600 s: quadrada 45/55 °C a cada 400 s (começa em 45), cooler desligado até 1000 s, `COOLER_CONST` até 1800 s, senoide `COOLER_OFFSET ± COOLER_AMP` até 3000 s, constante até 3600 s |
  | `r <ref>` | degrau de referência (vale no OBS) |

- Saída `D,t_s,k,modo,u,w,tp,ta,ref,aw,dhat,obs`; mensagem de início `#proj2cdig iniciado (Fase 3)`.
- Logger novo: `proj2cdig_logger.py` (o do Prj1 descarta as linhas de 12 campos). Figuras: `proj2cdig_plot.py`
  (mostra −d̂ no painel de u; lê também o CSV da Fase 0). Métricas: `proj2cdig_analise.py`.
- Gravar de um caminho curto, `C:\cdig\fw2` (o ESP-IDF falha com o caminho longo com espaços).

### Fase 4 — Ensaios (passo 7, ~3 h de bancada) — comandos em `proj2cdig_instrucao.md`
1. **Preparo**: `o 9800` (u0 do dia) até ESTÁVEL perto de 50 °C, depois `n 50` e esperar estabilizar.
2. **Degrau de referência** de 50 para 52 °C (`r 52`), sem cooler e sem saturar: medir Tr (≈ 27 s) e Mp (≈ 0),
   com `b 2` e, se der tempo, com `b 0`.
3. **Ensaio 1 h com observador desligado** (`b 0`, `f`): deve parecer a Fig. 3 do roteiro, com a senoide atenuada mas presente.
4. **Ensaio 1 h com observador degrau + senoide** (`b 2`, `f`): senoide rejeitada, degrau do cooler como no `b 0`, d̂ acompanhando o cooler.
5. *Opcional*: **ensaio 1 h só senoide** (`b 1`, `f`): deve parecer a Fig. 4 do roteiro, com a queda maior em 1000 s (4.8).
- Cada ensaio num CSV próprio em `proj2cdig/dados/`, com `--tag` descritivo.

### Fase 5 — Análise e entregas
- Script de análise **pronto** (`proj2cdig_analise.py`): Tr/Mp de cada degrau, erro médio nos patamares de cooler
  constante, amplitude do erro em w0 nas janelas 2200–2400 e 2600–2800 s, d̂ em w0, tempo saturado, faixa de Ta;
  queda no degrau de W; figura no estilo da Fig. 4 e comparação dos arquivos (`b 0` × `b 1` × `b 2`).
- Relatório no template IFAC, vídeo de 5–7 min e apresentação presencial.

---

## 6. Ordem prática

```
Fase 0 (bancada) ─┐
                  ├─► Fase 2 ─► Fase 3 ─► Fase 4 ─► Fase 5
Fase 1 (MATLAB) ──┘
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
| `Projeto-de-Controle-Digital/` | submódulo: repositório do colega Cristiano (`CristianoCTS`) | **somente leitura**. Nunca editar, commitar ou mover nada dentro |
| `Referencias/` | roteiros, scripts e modelos do professor; livro | **somente leitura**; fora do Git (direitos autorais) |
| `C:\cdig\fw` | cópia de compilação do firmware do Prj1 | criar `C:\cdig\fw2` para o Prj2 |
| `instrução.md` | sequência de comandos dos ensaios do Prj1 | modelo para escrever a do Prj2 |

A branch `Prj2CDig` do repositório do Cristiano tem o script e os resultados dele da parte 2. Serve de referência para ler, sem copiar para o nosso repositório.

### 7.2 Convenções técnicas
- Atuador sempre em **contagens de 16 bits**; U_MAX = 21000. Cooler em 10 bits (0–1023), zona morta ≈ 530.
- Modelo identificado com **y = Tp − Ta** (variáveis de desvio em torno de u0 e da média).
- Firmware em **ESP-IDF v5.3/v6.1** (C, FreeRTOS); toda configuração em `*_config.h` com `#define`.
- Mensagens da placa começam com `#`; linhas de dados com `D,`. O logger descarta linhas inválidas.
- Comandos de uma letra + argumentos, terminados em `\n`. A placa responde `#ESTADO ...` a cada comando aceito.
- MATLAB organizado em seções `%%`, uma etapa por seção, com prints dos critérios.

### 7.3 Git
- Commits em nome de **Pedro Viana <pedroacviana@outlook.com>**, **sem** linhas de coautoria de IA.
- Commit e push **só quando pedido**.
- `.gitignore` já exclui `Referencias/`, `*.mp4`, `*.zip`, `build/`, `sdkconfig`.
- Outro colaborador (GitHub `Noites-Dias`) também envia commits: faça `git pull` antes de começar.

### 7.4 Ambiente
- Windows + PowerShell. Porta da ESP em `COMx` (Gerenciador de Dispositivos).
- Logger: `python proj1cdig_logger.py COMx --tag NOME --cmd "COMANDO"` dentro de `proj1cdig/` (Prj1) e
  `python proj2cdig_logger.py COMx --tag NOME --cmd "COMANDO"` dentro de `proj2cdig/` (firmware do Prj2, Fase 3).
- Não abrir `idf.py monitor` e o logger ao mesmo tempo.

---

## 8. Decisões já tomadas

| Decisão | Motivo |
|---|---|
| Modelo de 12/11/2026 | bancada remontada; fit 92,8 %; Tp1 = 442 s, próximo da faixa do roteiro (200–400 s) |
| U_MAX = 21000 mantido | janela 16300 < U_MAX < ~28500 respeitada na bancada atual |
| Polo sobre −1/Tz e p1 cancelado por Nb | receita do roteiro (passo 3) → Y/R de 1ª ordem |
| Polo restante em −2,2/Tr | Tr = 30 s do grupo 2 |
| Observador recebe u saturado | evita divergência da estimativa durante a saturação |
| Observador com degrau + senoide como padrão (`b 2`) | o só senoide piora o degrau do cooler e o d̂ dele não estima a perturbação (4.8) |
| Polos do observador 16× os do processo | refino do passo 5: menos repique e menos sensibilidade a erro de ganho que 12×, sem o ruído do 20× (4.9) |

## 9. Questões em aberto

- [ ] Faixa do cooler para a senoide (Fase 0, parte B): candidata 800..1020, confirmar com `ws`; depois AMP_W.
- [x] Onde a perturbação entra no modelo discreto: na entrada do processo **sem** o atraso, somada ao u(k−1)
      que chega em k; por isso a compensação usa a predição d̂(k+1).
- [x] Polos do observador: 16× os do processo (4.9); 20× se aparecer sobrepasso com `b 2` na bancada.
- [x] Observador de degrau + senoide (4.8): implementado (`b 2`, padrão); `b 1` mantido para comparação.
- [x] Perfil do ensaio de 1 h (Fig. 3/4 do roteiro): quadrada P.O. ± 5 °C a cada 400 s começando embaixo,
      W constante em 1000 s, senoide de 1800 a 3000 s, constante até 3600 s. Implementado no comando `f`.

## 10. Status

| Fase | Situação |
|---|---|
| 0 — Perturbação na bancada | parte A feita (29/11); parte B (teste com `ws`) pendente |
| 1 — Projeto contínuo | script pronto (seções 0–8 do `.m`); rodar no MATLAB e salvar as figuras |
| 2 — Projeto discreto | feita (seções 9–10 do `.m`, `proj2cdig_sim.py`), com observador de degrau + senoide; ajustar AMP_W/fator com a bancada |
| 3 — Firmware | feita: modo OBS, `n`/`b 0-2`/`f`, compila; falta gravar e testar na bancada |
| 4 — Ensaios | pendente |
| 5 — Análise e entregas | `proj2cdig_analise.py` pronto (testado com dados simulados); relatório e vídeo pendentes |
