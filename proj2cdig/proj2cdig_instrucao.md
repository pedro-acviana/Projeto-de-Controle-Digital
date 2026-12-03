# proj2cdig — Sequência de bancada do Prj2 (roteiro novo, dez/2026)

Comandos, na ordem, com o gatilho para passar ao próximo. Mesmo formato do `instrução.md` da raiz (Prj1).
O porquê de cada coisa está no `proj2cdig_plano.md`.

Tempo total: **~4 h** (Etapa 1 ≈ 50 min, feita; Etapa 2 ≈ 30 min; Etapas 3 e 4 ≈ 70 min cada), mais 70 min se fizer a
Etapa 4b opcional. **Ordem: 2 → 2b (teste de resíduo, ~1 h) → 3 (`b 1`, o principal) → 4 (`b 0`)**.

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
4. Ao abrir o logger (Etapa 1) deve aparecer `#proj2cdig iniciado (Fase 3). ... Ts_OBS=2743 ms ... cooler 800..1020 cte 900`
   e, no `h`, as linhas `n`, `b <0|1|2>` e `f` (com "triangular" e "imprime tr, Mp, ts ... e ISE").

---

## Etapa 1 — Triangular do cooler em malha aberta (Fase 0, parte B, ~50 min) — FEITA em 03/12

> Resultado (CSV `proj2cdig_triangular_ma_2026-12-03_01-54-19`): faixa **577..1023 (`wp 800 223`)**, fundamental de Tp
> **±1,63 °C** (`AMP_W` ≈ 6,5), u0 para 50 °C ≈ 8000–8400. **A perturbação não é triangular**: 2ª, 3ª e 4ª harmônicas de
> Tp com 15, 14 e 8 % da fundamental (cooler não linear). Previsão para o `b 1`: resíduo de **±1,0 °C** → **fazer a
> Etapa 2b antes dos ensaios de 1 h**. Detalhes na seção 5.1 do plano.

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
python proj2cdig_logger.py COMx --tag aquecimento --cmd "wp 800 223" --cmd "b 1" --cmd "o 8400"
```

| Passo | Comando | Gatilho / o que olhar |
|---|---|---|
| 2.1 | (já enviados) | `#COOLER senoide/triangular 577..1023 ...` confirma a faixa |
| 2.2 | — | **ESTÁVEL** (25–30 min). Se Tp parar longe de 50 °C: `o <8400 + 450·(50 − Tp)>` **uma vez** (ex.: Tp 52 → `o 7500`) e esperar o ESTÁVEL de novo |
| 2.3 | — | **Anotar** u, Tp parado e Ta. u0 do dia = u + 450·(Tp − 50) |
| 2.4 | Ctrl+C | a placa continua aquecendo; seguir para a Etapa 3 |

Por que dá para fechar o logger: reabrir o logger **não reinicia** a placa, e o `wp` continua valendo. Ele só volta ao
padrão (800..1020) se a placa reiniciar (USB desconectado, botão EN, nova gravação) — por isso o `wp 800 223` vai em
todo comando de ensaio.

*Opcional — degrau de conferência (~15 min, antes do 2.4)*: `n 45` → ESTÁVEL (5–10 min) → `r 55` (5 min) → `r 50`
→ ESTÁVEL. Esperado: sobe passando ~1 °C de 55, tr ≈ 26 s. **Se o Mp passar de ~20 %** ou oscilar várias vezes, parar
e me mandar o CSV (erro de ganho do modelo). Os degraus de 400 e 1200 s do ensaio já fazem essa conferência, por isso
é opcional.

---

## Etapa 2b — Teste de resíduo em malha fechada (~65 min) — FAZER ANTES DAS ETAPAS 3 E 4

Objetivo: confirmar (ou não) a previsão de ±1,0 °C de resíduo com o `b 1`, feita a partir das harmônicas medidas em
malha aberta. Firmware atual, nada a mudar. Se o resíduo der ≤ 0,3 °C, seguir direto para as Etapas 3 e 4; se
confirmar, mudar a perturbação ou o observador antes (seção 5.1 do plano).

```
python proj2cdig_logger.py COMx --tag teste_residuo --cmd "wp 800 223" --cmd "o 8400"
```

Tudo no mesmo terminal (comandos digitados + Enter):

| Passo | Comando | Duração / gatilho | O que olhar |
|---|---|---|---|
| 2b.1 | (já enviados) | **ESTÁVEL** (25–30 min; pular se a placa já estiver quente) | `#COOLER ... 577..1023` |
| 2b.2 | `n 50` | **ESTÁVEL** (5–10 min) | `#ESTADO modo=OBS ... obs=1(so senoide)` |
| 2b.3 | `wt` | **20 min** (~12 períodos) | o canal I compensa a queda média (~8 °C) em alguns minutos; depois, quanto Tp oscila em torno de 50 °C. Previsão: ±1,0 °C, sem a fundamental (forma "de dois picos" por período, 2ª e 3ª harmônicas) |
| 2b.4 | `b 0` | **8 min** (~5 períodos) | Tp oscila muito (previsão ±6 a 8 °C, fundamental). Se passar de 65 °C ou u ficar preso em 0/21000 o tempo todo: `b 1` antes dos 8 min |
| 2b.5 | `b 1` e `w0` | ~2 min | volta a 50 °C |
| 2b.6 | *opcional*: `wp 850 100` e `wt` | +15 min, com `b 1` | resíduo com uma perturbação menor (750..950), direto em malha fechada; depois `w0` |
| 2b.7 | Ctrl+C | — | subir o CSV `dados\proj2cdig_teste_residuo_*.csv` |

| Medida (eu faço com o CSV) | Previsão | Leitura |
|---|---|---|
| Resíduo total com `b 1` | ±1,0 °C | ≈ previsão → problema confirmado; ≤ 0,3 °C → seguir para as Etapas 3 e 4 sem mudanças |
| Fundamental com `b 1` | ≈ 0 | o observador faz o que deve |
| 2ª e 3ª harmônicas com `b 1` | ~0,5 e ~0,45 °C | as harmônicas é que estouram o limite |
| Fundamental com `b 0` | ~7,7 °C (4,7 × 1,63) | confirma a amplificação sem observador |

---

## Etapa 3 — Ensaio de 1 h com o observador SÓ SENOIDE (`b 1`, Fig. 4 do roteiro, ~65 min) — o principal

O `f` entra sozinho no modo OBS, partindo do u e do Tp do momento: não precisa de `n 50` antes, basta Tp parado
perto de 50 °C (fim da Etapa 2).

```
python proj2cdig_logger.py COMx --tag ensaio_obs1 --cmd "wp 800 223" --cmd "b 1" --cmd "f"
```

Deve aparecer `#ENSAIO2 iniciado ... observador so senoide`. **Não digite nada por 1 h**: `r`, `n`, `x`, `o`, `w`,
`s`, `p`, `c` encerram o ensaio.

| Tempo | O que a placa faz | O que esperar (simulação, AMP_W = 5,8) |
|---|---|---|
| 0 s | referência vai para 45 °C | Tp desce de ~50 para 45 |
| 400 s | 45 → 55 °C | sobe com sobrepasso de ~10 % (pico ~56 °C), tr ≈ 26 s |
| 800 s | 55 → 45 °C | desce e assenta |
| 1000 s | `#ENSAIO2 t=1000 s: perturbacao constante` (cooler 900) | Tp cai ~1,3 °C e volta à referência em alguns minutos (canal I) |
| 1200, 1600 s | degraus | iguais aos anteriores, com o cooler ligado |
| 1800 s | `perturbacao periodica (w0)` (triangular 577..1023) | **o principal**: o cooler oscila e Tp quase não mexe (±0,2 °C); a curva roxa −d̂ oscila no ritmo do cooler e u oscila para compensar |
| 2000, 2400 s | degraus com a triangular | sobrepasso de ~10 %, Tp liso |
| **2800 s** | degrau 45 → 55 °C | **o degrau medido pelo roteiro** |
| **3000 s** | `#METRICAS degrau de 2800 s ... tr= Mp= ts= \| ISE(2100-3000 s)=` | **anotar a linha inteira**. Esperado: tr ≈ 26 s, Mp ≈ 9–10 %, ts ≈ 88 s, ISE ≈ 3950 |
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
- **Resíduo ≥ 0,3 °C ou ts ≥ 100 s**: me mandar o CSV antes da Etapa 4 (suspeitas: ganho ~9 % acima do modelo ou
  perturbação mais forte a 50 °C; dá para reprojetar com os dados deste ensaio).

## Etapa 4 — Ensaio de 1 h com o observador DESLIGADO (`b 0`, Fig. 2 do roteiro, ~70 min)

Com a placa em OBS e ESTÁVEL em 50 °C (`r 50` no fim da Etapa 3, ~10 min):

```
python proj2cdig_logger.py COMx --tag ensaio_obs0 --cmd "wp 800 223" --cmd "b 0" --cmd "f"
```

Mesma sequência da Etapa 3. O que muda: a partir de 1800 s **Tp oscila ±6 °C (39 a 60 °C) com u batendo em 21000**
— a malha sem observador amplifica a perturbação perto de ω0. É o esperado e é seguro (TRIP só em 95 °C). O
`#METRICAS` deste ensaio dá números sem significado (o degrau de 2800 s cai no meio da oscilação); anotar mesmo assim
(ISE esperado ≈ 19400). Depois do `#ENSAIO2 concluido`: Ctrl+C (ou `r 50` se for fazer a 4b).

Se só der tempo para um ensaio, fazer a Etapa 3.

## Etapa 4b (opcional) — Ensaio de 1 h com degrau + senoide (`b 2`, ~70 min)

```
python proj2cdig_logger.py COMx --tag ensaio_obs2 --cmd "wp 800 223" --cmd "b 2" --cmd "f"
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
| ISE (2100–3000 s) | `b 1` bem menor que `b 0` (simulação: ~3950 contra ~19400) |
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
| Faixa do cooler voltou a 800..1020 | a placa reiniciou | mandar `wp 800 223` de novo (os comandos dos ensaios já mandam) |
| Logger parou no meio do ensaio | notebook suspendeu ou cabo mexeu | se a placa não reiniciou, o ensaio continua nela: reabrir o logger (sem `--cmd`) para registrar o resto e anotar o `#METRICAS`; o trecho perdido fica fora do CSV |
| Salto grande de u ao dar `n 50` | entrou no OBS com Tp longe de 50 | normal (degrau de referência); para partir liso, entrar com Tp estável perto de 50 |
| u preso em 21000 a 55 °C com o cooler | u de regime acima de U_MAX (Ta alta ou cooler forte) | ensaio com quadrada menor: `f 46 54` (o degrau medido vira 8 °C; anotar) |
| ts acima de 100 s com `b 1` | resíduo da triangular + ruído perto da faixa de 2 % (±0,2 °C) | o ts é sensível ao ruído (seção 4.9 do plano): olhar a curva; se Tp só encosta na faixa por ruído, citar no relatório. Se for oscilação de verdade, me chamar com o CSV |
| Sobrepasso bem acima de 10 % | erro de ganho do modelo | degrau de conferência da Etapa 2; me chamar com o CSV |
| `#TRIP` | Tp > 95 °C | conferir sensor/fios antes de continuar |
