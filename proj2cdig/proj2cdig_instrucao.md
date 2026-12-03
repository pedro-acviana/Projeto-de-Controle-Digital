# proj2cdig — Sequência de bancada do Prj2 (roteiro novo, dez/2026)

Comandos, na ordem, com o gatilho para passar ao próximo. Mesmo formato do `instrução.md` da raiz (Prj1).
O porquê de cada coisa está no `proj2cdig_plano.md`.

Tempo total: **~4 h** (Etapa 1 ≈ 50 min, Etapa 2 ≈ 30 min, Etapas 3 e 4 ≈ 70 min cada), mais 70 min se fizer a
Etapa 4b opcional.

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

> Resultado: faixa **577..1023 (`wp 800 223`)**, *a* ≈ 1,45 °C (2,9 °C pico a pico), u0 para 50 °C ≈ 8400.
> Detalhes e o alerta sobre o resíduo na seção 5.1 e no passo B2 do plano.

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

## Etapa 2 — Entrada no modo OBS e degrau de conferência (~30 min)

Conferência rápida antes dos ensaios de 1 h: o mesmo degrau de 10 °C que o roteiro mede, mas sem cooler.

```
python proj2cdig_logger.py COMx --tag degrau_obs --cmd "o 8400"
```

| Passo | Comando | Gatilho / o que olhar |
|---|---|---|
| 2.1 | (já enviado) `o 8400` | ESTÁVEL perto de 50 °C (25–30 min). Se parar longe: `o <8400 + 450·(50 − Tp)>` uma vez |
| 2.2 | `n 45` | `#ESTADO modo=OBS ... obs=1(so senoide)`. Desce para 45 °C; esperar ESTÁVEL (5–10 min) |
| 2.3 | `r 55` | 5 min. Esperado (simulação): **sobe passando ~1 °C de 55** e volta; tr ≈ 26 s, ts ≈ 90 s; u satura em 21000 por poucos segundos |
| 2.4 | `r 50` | Ctrl+C |

```
python proj2cdig_analise.py dados\proj2cdig_degrau_obs_*.csv
```
Imprime tr e Mp de cada degrau (sobre Tp filtrado). **Se o Mp passar de ~20 %** ou oscilar várias vezes: o modelo errou
o ganho da bancada. Primeiro tente `OBS_FATOR = 18` na seção 0 do `.m`; se não bastar, me chame para refazer o par
complexo com os dados.

---

## Etapa 3 — Ensaio de 1 h com o observador DESLIGADO (`b 0`, Fig. 2 do roteiro, ~70 min)

A placa deve estar em OBS, ESTÁVEL em 50 °C (`r 50` no fim da Etapa 2, ou `n 50` e esperar).

```
python proj2cdig_logger.py COMx --tag ensaio_obs0 --cmd "wp 800 223" --cmd "b 0" --cmd "f"
```

| Tempo | O que acontece | O que olhar |
|---|---|---|
| 0 s | `#ENSAIO2 iniciado ... observador desligado`; ref vai para 45 °C | descida para 45 |
| 400, 800, ... s | quadrada 45 ↔ 55 °C a cada 400 s | subidas com sobrepasso de ~10–20 % |
| 1000 s | `#ENSAIO2 t=1000 s: perturbacao constante` (cooler 900) | queda de Tp e volta à referência (canal I) |
| 1800 s | `perturbacao periodica (w0)` (triangular) | **oscilação grande em Tp** (simulação com a faixa 577..1023: ±6 a 10 °C, u batendo em 21000 — a malha amplifica a perturbação perto de ω0; é seguro) |
| 2800 s | degrau 45 → 55 °C | o degrau medido pelo roteiro |
| 3000 s | `#METRICAS degrau de 2800 s ... tr=.. Mp=.. ts=.. \| ISE(2100-3000 s)=..` | **anotar** |
| 3600 s | `#ENSAIO2 concluido` | Ctrl+C |

Não digite nada durante o ensaio: `r`, `n`, `x`, `o`, `w...` encerram o ensaio.

## Etapa 4 — Ensaio de 1 h com o observador SÓ SENOIDE (`b 1`, Fig. 4 do roteiro, ~70 min) — o principal

**Faça esta etapa antes da 3** (é a principal; se o resíduo passar de 0,3 °C ou o ts de 100 s, mande o CSV antes de
seguir). O `wp 800 223` vai em todo ensaio: a placa volta à faixa padrão quando reinicia.

Volte ao mesmo ponto de partida: `r 50` e esperar ESTÁVEL (~10 min) — pode ser no logger da Etapa 3 antes do Ctrl+C.

```
python proj2cdig_logger.py COMx --tag ensaio_obs1 --cmd "wp 800 223" --cmd "b 1" --cmd "f"
```

Mesmo roteiro da Etapa 3. O que muda:
- de 1800 a 3000 s a **oscilação de Tp quase desaparece** (simulação com a faixa 577..1023: ±0,19 a 0,31 °C — no limite) e a curva roxa −d̂ oscila em ω0
  acompanhando o cooler;
- em 3000 s o `#METRICAS` deve dar algo perto de **tr ≈ 26 s, Mp ≈ 9,5 %, ts ≈ 88 s, ISE ≈ 3950, resíduo ±0,21 °C** (simulação com AMP_W = 5,8).
  São esses os números que vão para o relatório e para a apresentação presencial.

## Etapa 4b (opcional) — Ensaio de 1 h com degrau + senoide (`b 2`, ~70 min)

```
python proj2cdig_logger.py COMx --tag ensaio_obs2 --cmd "wp 800 223" --cmd "b 2" --cmd "f"
```

Parecido com o `b 1`; a diferença está no degrau do cooler em 1000 s (−d̂ assenta no nível do cooler, ~+2500).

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
| Salto grande de u ao dar `n 50` | entrou no OBS com Tp longe de 50 | normal (degrau de referência); para partir liso, entrar com Tp estável perto de 50 |
| u preso em 21000 a 55 °C com o cooler | u de regime acima de U_MAX (Ta alta ou cooler forte) | ensaio com quadrada menor: `f 46 54` (o degrau medido vira 8 °C; anotar) |
| ts acima de 100 s com `b 1` | resíduo da triangular + ruído perto da faixa de 2 % (±0,2 °C) | o ts é sensível ao ruído (seção 4.9 do plano): olhar a curva; se Tp só encosta na faixa por ruído, citar no relatório. Se for oscilação de verdade, me chamar com o CSV |
| Sobrepasso bem acima de 10 % | erro de ganho do modelo | Etapa 2; me chamar com o CSV |
| `#TRIP` | Tp > 95 °C | conferir sensor/fios antes de continuar |
