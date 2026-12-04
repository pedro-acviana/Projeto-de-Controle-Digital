# proj2cdig — Sequência de bancada do Prj2 (roteiro novo, dez/2026)

Comandos, na ordem, com o gatilho para passar ao próximo. Mesmo formato do `instrução.md` da raiz (Prj1).
O porquê de cada coisa está no `proj2cdig_plano.md`.

Situação (03/12, 17h): Etapas 0, 1, 2b e **2c feitas**. O teste de resíduo (2b) mostrou que a faixa 577..1023 deixa
±1,0 °C com o observador; o projeto mudou (faixa **750..950** como padrão e observador com o oscilador em 0,9), a placa
foi regravada e o teste de confirmação (2c) mediu **±0,09 °C** com `b 1` (limite 0,3): Etapas 3 e 4 liberadas.
**2d feita** (18h09): o observador do professor (fator 6) empata na parte periódica (±0,09 °C), mas a média de Tp deriva
±0,35 °C e há períodos de ±0,48 °C. **Firmware adotado regravado** (03/12, noite). Falta a 2e (opcional; se fizer, restaurar
o firmware depois) e **conferir a alimentação do aquecedor** antes da Etapa 3 (na coleta das 20h47, u = 8400 por 38 min
subiu Tp só 3 °C).

**Ordem daqui para frente: 0 (regravar) → 2 (aquecimento) → 2c (teste de confirmação, ~1 h) → 2d e 2e (observadores
do professor, ~45 min cada, regrava e depois restaura) → 3 (`b 1`, o principal) → 4 (`b 0`)**. Tempo: ~15 min +
30 min + 65 min + 2 × 45 min + 2 × 70 min.

Observador (comando `b`, aparece na coluna `obs` do CSV): **`b 0`** sem compensação, **`b 1`** só senoide
(**padrão ao ligar a placa**, o do roteiro), **`b 2`** degrau + senoide (extra, seção 4.8 do plano).

Especificação (grupo 2): Mp = 10 %, Tr = 25 s, ts < 100 s no degrau de 2800 s; triangular atenuada para < 0,3 °C;
ISE de 2100 a 3000 s para comparar projetos.

---

## Antes de começar

| O quê | Onde | Terminal |
|---|---|---|
| Gravar firmware | `C:\cdig\fw2` (caminho curto) | ESP-IDF (PowerShell do ESP-IDF) |
| Logger, figuras, análise | `C:\Users\Pedro\Controle Digital 26_2\proj2cdig` | PowerShell comum (`pip install pyserial matplotlib numpy`) |
| Projeto | `proj2cdig_m.m`, Current Folder = `proj2cdig` | MATLAB |

```
python proj2cdig_logger.py COMx --tag NOME --cmd "COMANDO" [--cmd "OUTRO"]
```

- **Use o `proj2cdig_logger.py`**: o firmware manda 12 colunas (`...,aw,dhat,obs`) e o logger do Prj1 descartaria todas.
- Cada execução gera `dados/proj2cdig_NOME_data-hora.csv`, `.log` e `.png`. Comandos digitados no terminal + Enter.
- **Ctrl+C** fecha o arquivo; reabrir o logger **não reseta** a placa.
- **ESTÁVEL** = selo verde do gráfico (média de 30 s a menos de 0,1 °C da média de 5 min atrás).
  Malha aberta: **25–30 min** depois de mudar u. Modo OBS: 3–10 min.
- Mexer no u de malha aberta **só depois do ESTÁVEL**, numa tacada só: **~450 contagens por °C**. Anotar Ta e u0.

---

## Etapa 0 — Gravar o firmware (uma vez, e de novo sempre que o `config.h` mudar)

1. Copiar a pasta do firmware para o caminho curto (PowerShell comum):
   ```
   robocopy "C:\Users\Pedro\Controle Digital 26_2\proj2cdig\firmware" C:\cdig\fw2 /E /XD build
   ```
2. No terminal do ESP-IDF:
   ```
   cd C:\cdig\fw2
   idf.py set-target esp32        ← só na primeira vez nesta pasta
   idf.py -p COMx flash
   ```
   "Failed to connect" → segure **BOOT** enquanto a gravação começa.
3. **Gatilho**: `Hard resetting via RTS pin...`. Feche o terminal do ESP-IDF.
4. Ao abrir o logger deve aparecer `#proj2cdig iniciado (Fase 3). ... Ts_OBS=2743 ms ... cooler 750..950 cte 900`
   (firmware de 03/12, tarde: faixa 750..950 e o observador novo). Se aparecer `cooler 800..1020`, a gravação é a antiga
   e, no `h`, as linhas `n`, `b <0|1|2>` e `f` (com "triangular" e "imprime tr, Mp, ts ... e ISE").

---

## Etapa 1 — Triangular do cooler em malha aberta (Fase 0, parte B, ~50 min) — FEITA em 03/12

> Resultado (CSV `proj2cdig_triangular_ma_2026-12-03_01-54-19`): faixa **577..1023 (`wp 800 223`)**, fundamental de Tp
> **±1,63 °C** (`AMP_W` ≈ 6,5), u0 para 50 °C ≈ 8000–8400. **A perturbação não é triangular**: 2ª, 3ª e 4ª harmônicas de
> Tp com 15, 14 e 8 % da fundamental (cooler não linear). O teste de resíduo (Etapa 2b) confirmou ±1,0 °C com o
> `b 1` nessa faixa; por isso a **faixa padrão passou a ser 750..950** (firmware regravado). Detalhes na seção 5.1 do plano.

Objetivo: confirmar a faixa 800..1020 e medir a amplitude *a* que a triangular causa em Tp (vira `AMP_W` no MATLAB).

```
python proj2cdig_logger.py COMx --tag triangular_ma --cmd "o 9800"
```

| Passo | Comando | Gatilho para o próximo |
|---|---|---|
| 1.1 | (já enviado) `o 9800` | **ESTÁVEL** (25–30 min). Se Tp parar longe de 50 °C, um ajuste: `o <9800 + 450·(50 − Tp)>` e esperar o ESTÁVEL de novo |
| 1.2 | `wt` | **15 min** (~9 períodos de 97 s) |
| 1.3 | — | Tp oscila **claramente acima de ±0,3 °C**? Sim → 1.5. Não → 1.4 (sem oscilação visível não há o que atenuar) |
| 1.4 | `wp 900 123` e `wt` | mais 15 min (faixa 777..1023). Se a onda ficar achatada de um lado (salto de força entre 900 e 1000), recentrar: `wp 950 70` |
| 1.5 | `w0` | Ctrl+C |

**Anotar**: a faixa usada (`wp`), a amplitude *a* = (pico − vale)/2 de Tp nos últimos ciclos, o u0 e a Ta.

Depois (sem bancada):
- `proj2cdig_m.m`, seção 0: **`AMP_W = 4*a`** (= a/(0,81·0,31): fundamental da triangular e ganho do processo em ω0)
  e `U0_MEDIDO` = u0 do dia; rodar o `.m` (as linhas `OBS_*` não dependem de AMP_W; as simulações e as figuras sim).
- Se a faixa mudou: `COOLER_OFFSET`/`COOLER_AMP` no `proj2cdig_config.h`. Não é preciso regravar já: o `wp` vale até a
  placa reiniciar e o ensaio `f` usa a faixa do `wp`.

---

## Etapa 2 — Aquecimento até 50 °C (~30 min)

**Antes**: notebook na tomada e **sem suspensão** (se dormir, o logger para e o ensaio se perde); nada soprando na
bancada (ventilador, ar-condicionado, janela); `idf.py monitor` fechado. PowerShell comum na pasta `proj2cdig`.

```
python proj2cdig_logger.py COMx --tag aquecimento --cmd "b 1" --cmd "o 8000"
```

| Passo | Comando | Gatilho / o que olhar |
|---|---|---|
| 2.1 | (já enviados) | a linha `#ESTADO ... wp=[850 100 900]` confirma a faixa 750..950 (firmware novo) |
| 2.2 | — | **ESTÁVEL** (25–30 min). Se Tp parar longe de 50 °C: `o <8000 + 450·(50 − Tp)>` **uma vez** (ex.: Tp 52 → `o 7100`) e esperar o ESTÁVEL de novo |
| 2.3 | — | **Anotar** u, Tp parado e Ta. u0 do dia = u + 450·(Tp − 50) |
| 2.4 | Ctrl+C | a placa continua aquecendo; seguir para a Etapa 3 |

Por que dá para fechar o logger: reabrir o logger **não reinicia** a placa. A faixa 750..950 agora é a padrão do
firmware, então não precisa mais de `wp` nos comandos (se alguém mandar outro `wp`, ele vale até a placa reiniciar).

*Opcional — degrau de conferência (~15 min, antes do 2.4)*: `n 45` → ESTÁVEL (5–10 min) → `r 55` (5 min) → `r 50`
→ ESTÁVEL. Esperado: sobe passando ~1 °C de 55, tr ≈ 26 s. **Se o Mp passar de ~20 %** ou oscilar várias vezes, parar
e me mandar o CSV (erro de ganho do modelo). Os degraus de 400 e 1200 s do ensaio já fazem essa conferência, por isso
é opcional.

---

## Etapa 2b — Teste de resíduo em malha fechada — FEITA em 03/12 (11h31–13h08)

CSV `dados\proj2cdig_teste_residuo_2026-12-03_11-31-07.csv`; análise: `python proj2cdig_harmonicas.py`.

| Trecho | Medido | Previsto |
|---|---|---|
| `b 1`, faixa 577..1023 | **±1,05 °C**; fundamental 0,01 °C, 2ª/3ª/4ª 0,57/0,35/0,20 °C | ±1,03 °C |
| `b 0`, faixa 577..1023 | ±6,3 °C (fundamental 6,0 °C; u saturou) | ±7,8 °C |
| `b 0`, faixa 750..950 (o passo 2b.6 rodou com `b 0`) | ±1,9 °C (fundamental 1,8 °C) → ±0,39 °C em malha aberta | — |
| OBS em 50 °C sem cooler | σ = 0,03 °C | — |

Conclusão: o observador zera a fundamental, mas na faixa larga o cooler gera harmônicas que a malha amplifica.
Mudanças (plano, 5.1): faixa **750..950** (perturbação menor; previsão a partir do trecho de `b 0`) e **oscilador do
observador mais lento** (|z| = 0,9). Previsão para o `b 1` com as duas: **±0,23 °C**.

---

## Etapa 2c — Teste de confirmação com o firmware novo (~65 min) — FEITA em 03/12 (16h29–17h15)

CSV `dados\proj2cdig_teste_confirmacao_2026-12-03_16-29-04.csv` (fator 14 + oscilador em 0,9, faixa 750..950):

| Trecho | Medido | Previsto |
|---|---|---|
| `b 1` + `wt` (16h42–17h02, 9 períodos sem os 4 min iniciais) | **±0,09 °C** periódico (fundamental 0,003 °C; 2ª/3ª/4ª 0,030/0,061/0,007 °C); ±0,16 a ±0,24 °C pico a pico/2 com ruído (σ 0,09 °C) | ±0,23 °C |
| entrada do `wt` | Tp cai até ~49,1 °C; o canal I compensa em ~3 min (u médio 10200 → 13100, ±700, sem saturar) | — |
| `b 0` + `wt` (17h02–17h10) | **±1,7 °C** (fundamental 1,66 °C; 4,4× a malha aberta) | ±1,9 °C |
| `b 1` + `w0` (17h10) | desligar o cooler é um degrau que o observador só senoide não modela: Tp 51,9 → 48,1 °C, volta a 50 °C em ~4 min | — |

Conclusão: resíduo bem abaixo de 0,3 °C, fundamental cancelada; seguir para a 2d (comparação) e as Etapas 3 e 4.
Roteiro usado:

Mesmo roteiro da 2b, com a placa **regravada** (Etapa 0; o logger deve mostrar `cooler 750..950`). Confirma a
previsão de ±0,23 °C antes de gastar 2 h 20 min nos ensaios de 1 h.

```
python proj2cdig_logger.py COMx --tag teste_confirmacao --cmd "b 1" --cmd "o 8000"
```

Tudo no mesmo terminal (comandos digitados + Enter):

| Passo | Comando | Duração / gatilho | O que olhar |
|---|---|---|---|
| 2c.1 | (já enviados) | **ESTÁVEL** (25–30 min; pular se a placa já estiver quente) | `#ESTADO ... wp=[850 100 900]` |
| 2c.2 | `n 50` | **ESTÁVEL** (5–10 min) | `#ESTADO modo=OBS ... obs=1(so senoide)`; Tp cravado em 50 °C |
| 2c.3 | `wt` | **20 min** (~12 períodos) | o canal I compensa a queda média em alguns minutos; depois, quanto Tp oscila em torno de 50 °C. **Previsão: ±0,23 °C** (sobra quase só a 3ª harmônica, 3 ondinhas por período do cooler) |
| 2c.4 | `b 0` | **8 min** (~5 períodos) | Tp oscila no ritmo do cooler. **Previsão: ±1,9 °C** (a malha sem observador amplifica a perturbação) |
| 2c.5 | `b 1` e `w0` | ~5 min | volta a 50 °C, ESTÁVEL |
| 2c.6 | *opcional*: `r 55`, 5 min, e `r 50` | +10 min | degrau de conferência: tr ≈ 26 s; Mp entre 10 e 14 % (o ganho real parece ~10 % acima do modelo) |
| 2c.7 | Ctrl+C | — | subir o CSV `dados\proj2cdig_teste_confirmacao_*.csv` |

| Medida (eu faço com o CSV) | Previsão | Leitura |
|---|---|---|
| Resíduo total com `b 1` | ±0,23 °C | **≤ 0,3 °C → seguir para as Etapas 3 e 4**; acima → me mandar o CSV antes |
| Fundamental com `b 1` | ≈ 0 | o observador novo ainda cancela a fundamental |
| Oscilação com `b 0` | ±1,9 °C | confirma a amplificação sem observador (≈ 4,7× a malha aberta) |
| Mp do degrau (se fez o 2c.6) | 10–14 % | acima de ~20 %: me mandar o CSV (erro de ganho) |

---

## Etapa 2d — Observador do professor (fator 6, regra pura) na faixa 750..950 (~45 min) — FEITA em 03/12 (17h33–18h09)

CSV `dados\proj2cdig_teste_obs_professor_2026-12-03_17-33-29.csv` (partida a frio, sem o passo 2d.3b; `wt` de 17h42m30
a 18h09m18, 10–11 períodos analisados depois de descartar 8–10 min). Comparação com a 2c (fator 14 + oscilador 0,9):

| Medida | 2c (14 + 0,9) | 2d (fator 6, professor) | Previsão 2d |
|---|---|---|---|
| Resíduo periódico (ajuste de harmônicas) | ±0,09 °C | **±0,09 °C** | ±0,29 °C |
| Fundamental; 2ª/3ª/4ª | 0,003; 0,028/0,064/0,006 °C | 0,003–0,007; 0,013/0,069/0,011 °C | — |
| Parte não periódica (σ do que sobra do ajuste) | 0,09 °C (≈ ruído) | **0,21 °C** | — |
| Média de Tp em janelas de 1 período | ±0,06 °C | **±0,35 °C** (deriva lenta, ciclos de vários minutos) | — |
| Pico a pico/2 por período | 0,16–0,24 °C (mediana 0,20) | **0,09–0,48 °C** (mediana 0,23) | — |
| Faixa total de Tp | 49,75–50,37 °C | 49,23–50,60 °C | — |
| u (σ / máximo) | 520 / 13964 | 650 / 14791 | — |
| Entrada do cooler | queda até 49,2 °C, volta em ~3 min | queda até 48,6 °C, volta em ~7 min | — |

Leitura: nesta faixa a parte periódica empata (as harmônicas são pequenas e o oscilador rápido do professor não as
amplificou como previsto). A diferença é a **deriva lenta** da média (Ta estável, 27,74–27,83 °C: não é o ambiente):
hipótese, os polos reais lentos do observador com fator 6 (0,95 e 0,963, τ 53 e 73 s) demoram a separar o efeito
médio do cooler da senoide e jogam a diferença no canal I. Com ela, a 2d tem períodos de até ±0,48 °C, ou seja,
**não cumpre o 0,3 °C de forma consistente**; a 2c cumpre em todos os períodos. A 2e (fator 14 com oscilador 0,19)
separa se a deriva é do fator ou do oscilador.

Roteiro usado (com as correções aprendidas: 2d.3b e `wt` de 25 min):

Mede na bancada a alternativa "pura" do professor, para o relatório: **fator 6** e o par do oscilador também em
6 × o par do controlador (`OBS_FATOR = 6`, `OBS_R_OSC = []` no `.m`). Polos: 4 reais em 0,605, 0,950, 0,963 e
0,491 e o par do oscilador em 0,278 ± j0,405 (módulo 0,491).
O gravado (Etapa 2c) é fator 14 + oscilador em 0,9. **Previsão: ±0,29 °C** (contra ±0,23 °C do gravado e ±0,37 °C
da regra do professor com fator 14). Só muda o observador `b 1` (L1..L6); K, Ki e Nb são os mesmos.

**Fazer logo depois da 2c**, com a placa ainda quente. Grava-se da pasta `proj2cdig\firmware` do repositório (ou da
cópia `C:\cdig\fw2`, se o caminho longo der erro): **não fazer commit do `proj2cdig_config.h` com esses L**; o passo
2d.6 (ou 2e.6) restaura.

Terminal do ESP-IDF: atalho "ESP-IDF 6.1 PowerShell", ou num PowerShell comum `conda deactivate` e
`. C:\Espressif\tools\Microsoft.v6.1.PowerShell_profile.ps1` (sem isso, `idf.py` não é reconhecido).

| Passo | O quê | Gatilho / o que olhar |
|---|---|---|
| 2d.1 | Ctrl+C no logger da 2c (se ainda aberto). Em `firmware\main\proj2cdig_config.h`, trocar **só** as 6 linhas `OBS_L1`..`OBS_L6` pelas de baixo | salvar o arquivo |
| 2d.2 | No terminal do ESP-IDF, na pasta `firmware`: `idf.py -p COMx flash` | `Hard resetting via RTS pin...`. **A placa reinicia em IDLE (u = 0) e começa a esfriar**: ir direto ao 2d.3 |
| 2d.3 | `python proj2cdig_logger.py COMx --tag teste_obs_professor --cmd "b 1" --cmd "n 50"` | banner `cooler 750..950`; `#ESTADO modo=OBS ... obs=1(so senoide)`; **ESTÁVEL** em 50 °C (5–15 min, depende de quanto esfriou) |
| 2d.3b | `n 50` **de novo**, depois do ESTÁVEL | reinicia o observador com estados zerados no u e no Tp atuais (sem solavanco). Sem isso, a partida a frio (u0 = 0) deixa o observador com d̂ ≈ 3000 parado e o `wt` começa com ele fora do equilíbrio (aconteceu na 2d de 03/12). Esperar ~2 min |
| 2d.4 | `wt` | **25 min** (~15 períodos; a entrada do cooler é mais lenta com fator 6). Previsão: **±0,29 °C** |
| 2d.5 | `w0` e Ctrl+C | CSV `dados\proj2cdig_teste_obs_professor_*.csv` |
| 2d.6 | Se for fazer a 2e: ir direto ao 2e.1. Senão, **restaurar o firmware adotado**: `git restore proj2cdig/firmware/main/proj2cdig_config.h` (ou o `robocopy` da Etapa 0, se gravou da cópia) e `idf.py -p COMx flash` | **obrigatório antes da Etapa 3**. O `#ESTADO` não mostra os L, então não dá para conferir pelo logger: não pule este passo |

Linhas do passo 2d.1 (fator 6, regra do professor; conferidas reproduzindo os L atuais e os antigos com 6 dígitos):

```
#define OBS_L1             48.893228f
#define OBS_L2             11.484188f
#define OBS_L3             0.76744680f
#define OBS_L4             0.31348980f
#define OBS_L5             783.79495f
#define OBS_L6             918.32717f
```

| Medida (eu faço com o CSV) | Previsão | Leitura |
|---|---|---|
| Resíduo total com `b 1`, fator 6 puro | ±0,29 °C | comparar com o medido na 2c: a diferença entre os dois é o argumento do relatório para o oscilador em 0,9 (ou para ficar com o do professor, se der parecido) |
| Fundamental | ≈ 0 | o observador do professor também cancela a fundamental, e mais rápido |

---

## Etapa 2e — Regra do professor com fator 14 (oscilador em |z| ≈ 0,19) na faixa 750..950 (~45 min) — comparação

É o **mesmo observador do teste de resíduo (Etapa 2b, 03/12 às 11h31)**, que lá deu ±1,05 °C na faixa 577..1023, agora
na faixa **750..950**. Com ele, a comparação fica isolada, uma variável por vez:

| Comparação | Testes | Só muda |
|---|---|---|
| efeito da faixa do cooler | 2b (`b 1`) × **2e** | faixa 577..1023 → 750..950 |
| efeito do oscilador em 0,9 | **2e** × 2c | par do oscilador 0,19 → 0,9 (fator 14 nos dois) |
| efeito do fator (regra do professor) | **2e** × 2d | fator 14 → 6 |

Polos (fator 14, `OBS_R_OSC = []`): 4 reais em 0,917, 0,887, 0,310 e 0,190 e o par do oscilador em −0,121 ± j0,146
(módulo 0,190). **Previsão: ±0,37 °C** (acima do limite de 0,3). Só muda o observador `b 1` (L1..L6).

| Passo | O quê | Gatilho / o que olhar |
|---|---|---|
| 2e.1 | Ctrl+C no logger da 2d (se aberto). Em `firmware\main\proj2cdig_config.h`, trocar **só** as 6 linhas `OBS_L1`..`OBS_L6` pelas de baixo | salvar o arquivo |
| 2e.2 | No terminal do ESP-IDF, na pasta `firmware`: `idf.py -p COMx flash` | `Hard resetting via RTS pin...`; placa em IDLE, esfriando: ir direto ao 2e.3 |
| 2e.3 | `python proj2cdig_logger.py COMx --tag teste_obs_prof14 --cmd "b 1" --cmd "n 50"` | `#ESTADO modo=OBS ... obs=1(so senoide)`; **ESTÁVEL** em 50 °C |
| 2e.3b | `n 50` **de novo** | reinicia o observador perto do equilíbrio (ver 2d.3b). Esperar ~2 min |
| 2e.4 | `wt` | **20 min** (~12 períodos). Previsão: **±0,37 °C** |
| 2e.5 | `w0` e Ctrl+C | CSV `dados\proj2cdig_teste_obs_prof14_*.csv` |
| 2e.6 | **Restaurar o firmware adotado**: `git restore proj2cdig/firmware/main/proj2cdig_config.h` (ou o `robocopy` da Etapa 0, se gravou da cópia) e `idf.py -p COMx flash` | **obrigatório antes da Etapa 3**: o logger não mostra os L |

Linhas do passo 2e.1 (as do firmware até 03/12 de manhã, commit 3dfa8be):

```
#define OBS_L1             1258.2597f
#define OBS_L2             18.971288f
#define OBS_L3             2.6276324f
#define OBS_L4             1.8165936f
#define OBS_L5             6532.526f
#define OBS_L6             6295.8939f
```

| Medida (eu faço com o CSV) | Previsão | Leitura |
|---|---|---|
| Resíduo total com `b 1` | ±0,37 °C | contra o ±0,09 °C da 2c: o ganho do oscilador em 0,9 isolado, com o mesmo fator e a mesma faixa |

---

## Etapa 3 — Ensaio de 1 h com o observador SÓ SENOIDE (`b 1`, Fig. 4 do roteiro, ~65 min) — o principal

O `f` entra sozinho no modo OBS, partindo do u e do Tp do momento: não precisa de `n 50` antes, basta Tp parado
perto de 50 °C (fim da Etapa 2).

```
python proj2cdig_logger.py COMx --tag ensaio_obs1 --cmd "b 1" --cmd "f"
```

Deve aparecer `#ENSAIO2 iniciado ... observador so senoide`. **Não digite nada por 1 h**: `r`, `n`, `x`, `o`, `w`,
`s`, `p`, `c` encerram o ensaio.

| Tempo | O que a placa faz | O que esperar (simulação com o projeto de 03/12, faixa 750..950) |
|---|---|---|
| 0 s | referência vai para 45 °C | Tp desce de ~50 para 45 |
| 400 s | 45 → 55 °C | sobe com sobrepasso de ~10–14 % (pico ~56 °C), tr ≈ 26 s |
| 800 s | 55 → 45 °C | desce e assenta |
| 1000 s | `#ENSAIO2 t=1000 s: perturbacao constante` (cooler 900) | Tp cai ~1,8 °C e volta à referência em alguns minutos (canal I) |
| 1200, 1600 s | degraus | iguais aos anteriores, com o cooler ligado |
| 1800 s | `perturbacao periodica (w0)` (triangular 750..950) | **o principal**: o cooler oscila e Tp quase não mexe (±0,2–0,3 °C); a curva roxa −d̂ oscila no ritmo do cooler e u oscila para compensar |
| 2000, 2400 s | degraus com a triangular | sobrepasso de ~10–14 %, Tp quase liso |
| **2800 s** | degrau 45 → 55 °C | **o degrau medido pelo roteiro** |
| **3000 s** | `#METRICAS degrau de 2800 s ... tr= Mp= ts= \| ISE(2100-3000 s)=` | **anotar a linha inteira**. Esperado: tr ≈ 26 s, Mp ≈ 10–14 %, ts ≈ 90 s, ISE ≈ 3950 |
| 3000 s | cooler volta a constante | — |
| 3600 s | `#ENSAIO2 concluido` | a placa **continua em OBS a 45 °C**, cooler desligado |

Depois do `#ENSAIO2 concluido`: digitar `r 50` (para seguir para a Etapa 4) e só então Ctrl+C. O CSV fica em
`dados\proj2cdig_ensaio_obs1_<data-hora>.csv` (com `.log` e `.png`).

**Quando parar antes do fim**: `#TRIP` (a placa desliga sozinha; conferir o sensor); Tp oscilando cada vez mais
→ `x` (desliga tudo). Se u ficar preso em 21000 por muito tempo a 55 °C, **não parar**, mas anotar: é saturação e o
resíduo daquele trecho sai pior.

**Conferir antes de seguir** (5 min):

```
python proj2cdig_analise.py dados\proj2cdig_ensaio_obs1_*.csv
```

A linha "ROTEIRO" deve bater com o `#METRICAS` da placa; a análise imprime também o **resíduo da triangular**
(2100–2400 e 2500–2800 s), que a placa não calcula. (O CSV pode incluir o trecho antes do `f`: a análise usa o último
trecho em OBS, que é o ensaio.)

- **Resíduo < 0,3 °C e ts < 100 s**: especificação atendida → Etapa 4.
- **Resíduo ≥ 0,3 °C ou ts ≥ 100 s**: me mandar o CSV antes da Etapa 4 (suspeitas: ganho ~10 % acima do modelo ou
  harmônicas do cooler; dá para reprojetar com os dados deste ensaio).

## Etapa 4 — Ensaio de 1 h com o observador DESLIGADO (`b 0`, Fig. 2 do roteiro, ~70 min)

Com a placa em OBS e ESTÁVEL em 50 °C (`r 50` no fim da Etapa 3, ~10 min):

```
python proj2cdig_logger.py COMx --tag ensaio_obs0 --cmd "b 0" --cmd "f"
```

Mesma sequência da Etapa 3. O que muda: a partir de 1800 s **Tp oscila ±1,9 °C** no ritmo do cooler — a malha sem
observador amplifica a perturbação perto de ω0 (≈ 4,7× a malha aberta). É o esperado e é seguro. O
`#METRICAS` deste ensaio dá números sem significado (o degrau de 2800 s cai no meio da oscilação); anotar mesmo assim
(ISE esperado ≈ 5000). Depois do `#ENSAIO2 concluido`: Ctrl+C (ou `r 50` se for fazer a 4b).

Se só der tempo para um ensaio, fazer a Etapa 3.

## Etapa 4b (opcional) — Ensaio de 1 h com degrau + senoide (`b 2`, ~70 min)

```
python proj2cdig_logger.py COMx --tag ensaio_obs2 --cmd "b 2" --cmd "f"
```

Parecido com o `b 1`; a diferença está no degrau do cooler em 1000 s (−d̂ assenta no nível do cooler, ~+2500). Na
simulação com a triangular medida ele fica pior que o `b 1` (resíduo ±0,29 °C, ts 112 s).

---

## Etapa 5 — Análise (sem bancada)

```
python proj2cdig_analise.py dados\proj2cdig_ensaio_obs0_*.csv dados\proj2cdig_ensaio_obs1_*.csv [dados\proj2cdig_ensaio_obs2_*.csv]
python proj2cdig_plot.py dados\proj2cdig_ensaio_obs1_<data>.csv --relatorio --duas-colunas --senoide --formato pdf
```

| Métrica | Critério |
|---|---|
| tr, Mp, ts no degrau de 2800 s (linha "ROTEIRO") | tr ≈ 25 s, Mp ≈ 10 %, ts < 100 s com `b 1` |
| ISE (2100–3000 s) | `b 1` menor que `b 0` (simulação: ~3950 contra ~5000) |
| Resíduo da triangular (2100–2400 e 2500–2800 s) | < 0,3 °C com `b 1` |
| Erro médio no fim dos patamares de cooler constante | ≈ 0 (rejeição de perturbação constante pelo canal I) |
| Ta | registrada (passo 7 do roteiro) |

O Mp é medido sobre Tp filtrado (média de 3 amostras), porque o ruído do sensor (σ ≈ 0,06 °C) não é sobrepasso; o Mp
do sinal bruto aparece entre parênteses. Os números do `#METRICAS` da placa usam a mesma conta.

Figuras: `<csv>_analise.png` (estilo Fig. 4) e `dados\proj2cdig_comparacao.png` (erro y − r dos arquivos, um por `b`).

## Se algo der errado

| Sintoma | Causa provável | O que fazer |
|---|---|---|
| Logger não mostra nada, só mensagens `#` | logger do Prj1 com o firmware novo | usar `proj2cdig_logger.py` |
| `#ESTADO` mostra `wp=[910 110 ...]` ou `[800 223 ...]` | firmware antigo gravado, ou alguém mandou `wp` | regravar (Etapa 0) ou mandar `wp 850 100` |
| Logger parou no meio do ensaio | notebook suspendeu ou cabo mexeu | se a placa não reiniciou, o ensaio continua nela: reabrir o logger (sem `--cmd`) para registrar o resto e anotar o `#METRICAS`; o trecho perdido fica fora do CSV |
| Salto grande de u ao dar `n 50` | entrou no OBS com Tp longe de 50 | normal (degrau de referência); para partir liso, entrar com Tp estável perto de 50 |
| u preso em 21000 a 55 °C com o cooler | u de regime acima de U_MAX (Ta alta ou cooler forte) | ensaio com quadrada menor: `f 46 54` (o degrau medido vira 8 °C; anotar) |
| ts acima de 100 s com `b 1` | resíduo da triangular + ruído perto da faixa de 2 % (±0,2 °C) | o ts é sensível ao ruído (seção 4.9 do plano): olhar a curva; se Tp só encosta na faixa por ruído, citar no relatório. Se for oscilação de verdade, me chamar com o CSV |
| Sobrepasso bem acima de 10 % | erro de ganho do modelo | degrau de conferência da Etapa 2; me chamar com o CSV |
| `#TRIP` | Tp > 95 °C | conferir sensor/fios antes de continuar |
