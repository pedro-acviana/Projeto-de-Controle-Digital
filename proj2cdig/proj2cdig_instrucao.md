# proj2cdig — Sequência de bancada do Prj2

Comandos, na ordem, com o gatilho para passar ao próximo. Mesmo formato do `instrução.md` da raiz (Prj1).
O porquê de cada coisa está no `proj2cdig_plano.md`.

Tempo total: **~4 h** (Etapa 1 ≈ 50 min, Etapa 2 ≈ 40 min, Etapas 3 e 4 ≈ 70 min cada), mais 70 min se fizer a
Etapa 4b opcional.

Observador (comando `b`, aparece na coluna `obs` do CSV): **`b 0`** sem compensação, **`b 1`** só senoide,
**`b 2`** degrau + senoide (padrão ao ligar a placa; o porquê está na seção 4.8 do plano).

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

- **Use o `proj2cdig_logger.py`**: o firmware novo manda 12 colunas (`...,aw,dhat,obs`) e o logger do Prj1 descartaria todas.
- Cada execução gera `dados/proj2cdig_NOME_data-hora.csv`, `.log` e `.png`. Comandos digitados no terminal + Enter.
- **Ctrl+C** fecha o arquivo; reabrir o logger **não reseta** a placa.
- **ESTÁVEL** = selo verde do gráfico (média de 30 s a menos de 0,1 °C da média de 5 min atrás).
  Malha aberta: **25–30 min** depois de mudar u. Modo OBS: 5–15 min.
- Mexer no u de malha aberta **só depois do ESTÁVEL**, numa tacada só: **~450 contagens por °C**. Anotar Ta e u0.

---

## Etapa 0 — Gravar o firmware da Fase 3 (uma vez)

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
4. Ao abrir o logger (Etapa 1) deve aparecer `#proj2cdig iniciado (Fase 3). ... Ts_OBS=5486 ms ... cooler 800..1020 cte 900`
   e, no `h`, as linhas `n`, `b`, `f`.

`C:\cdig\fw2` e `proj2cdig\firmware` têm de ficar iguais: mudou o `config.h`, copie de novo (passo 1) e regrave.

---

## Etapa 1 — Senoide do cooler em malha aberta (Fase 0, parte B, ~50 min)

Objetivo: confirmar a faixa 800..1020 e medir a amplitude *a* que a senoide causa em Tp (vira `AMP_W` no MATLAB).

```
python proj2cdig_logger.py COMx --tag senoide_ma --cmd "o 9800"
```

| Passo | Comando | Gatilho para o próximo |
|---|---|---|
| 1.1 | (já enviado) `o 9800` | **ESTÁVEL** (25–30 min). Se Tp parar longe de 50 °C, um ajuste: `o <9800 + 450·(50 − Tp)>` e esperar o ESTÁVEL de novo |
| 1.2 | `ws` | **15 min** (~9 períodos de 97 s) |
| 1.3 | — | Tp oscila de forma senoidal e **claramente acima de ±0,3 °C**? Sim → 1.5. Não → 1.4 |
| 1.4 | `wp 900 123` e `ws` | mais 15 min (faixa 777..1023). Se a onda ficar achatada de um lado (salto de força entre 900 e 1000), recentrar: `wp 950 70` |
| 1.5 | `w0` | Ctrl+C |

**Anotar**: a faixa usada (`wp`), a amplitude *a* = (pico − vale)/2 de Tp nos últimos ciclos, o u0 e a Ta.

Depois (sem bancada):
- `proj2cdig_m.m`, seção 0: `AMP_W = a / 0.31` e `U0_MEDIDO` = u0 do dia; rodar as seções 0–10 (as linhas `OBS_*`
  não dependem de AMP_W; as simulações sim).
- Se a faixa mudou: `COOLER_OFFSET`/`COOLER_AMP` no `proj2cdig_config.h` (e copiar para `C:\cdig\fw2`). Não é preciso
  regravar já: o `wp` vale até a placa reiniciar e o ensaio `f` usa a faixa do `wp`.

---

## Etapa 2 — Entrada no modo OBS e degrau pequeno (~40 min)

Mede Tr e Mp **sem saturar** (a especificação: 1ª ordem, Tr = 30 s, Mp = 0).

```
python proj2cdig_logger.py COMx --tag degrau_obs --cmd "o 9800"
```

| Passo | Comando | Gatilho / o que olhar |
|---|---|---|
| 2.1 | (já enviado) `o <u0 do dia>` | ESTÁVEL perto de 50 °C (pule se a placa já estiver assim da Etapa 1) |
| 2.2 | `n 50` | `#ESTADO modo=OBS ... obs=2(degrau + senoide)`. u não pode dar salto (parte do u atual). Esperar ESTÁVEL em 50 °C (5–15 min); a curva roxa −d̂ fica pequena e parada (sem cooler não há senoide) |
| 2.3 | `r 52` | 5 min. Esperado: subida **sem passar de 52**, Tr ≈ 27 s, u de pico ≈ u0 + 2700 (sem saturar) |
| 2.4 | `r 50` | 5 min (descida igual) |
| 2.5 | `b 0`, `r 52`, `r 50` (5 min cada) | opcional: mesmo degrau sem a compensação, para comparar |
| 2.6 | `b 2` | Ctrl+C |

```
python proj2cdig_analise.py dados\proj2cdig_degrau_obs_*.csv
```
Imprime Tr e Mp de cada degrau. **Se Mp passar de ~5 % com `b 2` e não com `b 0`**: o observador está sensível ao erro de
modelo. Correção: `OBS_FATOR = 20` na seção 0 do `.m` (o padrão já é 16), rodar as seções 9 e 10, copiar as linhas `OBS_*` para o
`config.h`, copiar para `C:\cdig\fw2`, regravar (Etapa 0) e repetir esta etapa.

---

## Etapa 3 — Ensaio de 1 h com o observador DESLIGADO (Fig. 3 do roteiro, ~70 min)

A placa deve estar em OBS, ESTÁVEL em 50 °C (fim da Etapa 2; se não, `n 50` e esperar).

```
python proj2cdig_logger.py COMx --tag ensaio_obs0 --cmd "b 0" --cmd "f"
```

| Tempo | O que acontece | O que olhar |
|---|---|---|
| 0 s | `#ENSAIO2 iniciado ... observador desligado`; ref vai para 45 °C | descida do P.O. para 45 |
| 400, 800, ... s | quadrada 45 ↔ 55 °C a cada 400 s | subidas saturam u em 21000 por alguns segundos (esperado: Nb·10 ≈ 13 400 de salto); sem sobrepasso grande (anti-windup) |
| 1000 s | `#ENSAIO2 t=1000 s: perturbacao constante` (cooler 900) | queda de Tp e volta à referência (integrador) |
| 1800 s | `perturbacao senoidal` | **senoide presente em Tp** (atenuada, mas visível) |
| 3000 s | `perturbacao constante` | senoide some |
| 3600 s | `#ENSAIO2 concluido` | Ctrl+C |

Não digite nada durante o ensaio: `r`, `n`, `x`, `o`, `w...` encerram o ensaio.

## Etapa 4 — Ensaio de 1 h com o observador DEGRAU + SENOIDE (`b 2`, ~70 min)

Volte ao mesmo ponto de partida: `n 50` (ou `r 50`) e esperar ESTÁVEL (~10 min) — pode ser no logger da Etapa 3 antes do Ctrl+C.

```
python proj2cdig_logger.py COMx --tag ensaio_obs2 --cmd "b 2" --cmd "f"
```

Mesmo roteiro da Etapa 3. O que muda:
- de 1800 a 3000 s a **senoide de Tp desaparece** (fica só o ruído, ~±0,1 °C) e a curva roxa −d̂ oscila em w0
  acompanhando o cooler;
- em 1000 s a queda de Tp fica **parecida com a do `b 0`** (simulação: −1,6 contra −1,7 °C), mas logo depois Tp passa
  da referência por ~1,5 °C antes de voltar (repique; o `b 0` passa só 0,5). −d̂ dá um pico e assenta no nível do
  cooler constante (~+2500 contagens).

## Etapa 4b (opcional) — Ensaio de 1 h só com a senoide (`b 1`, Fig. 4 do roteiro, ~70 min)

Mostra no relatório por que o gerador de degrau foi acrescentado. Mesmo preparo da Etapa 4.

```
python proj2cdig_logger.py COMx --tag ensaio_obs1 --cmd "b 1" --cmd "f"
```

Senoide rejeitada como no `b 2`, mas em 1000 s a queda de Tp é **maior** (simulação: −2,4 °C) e −d̂ dá um pico
e oscila por ~200 s; o nível médio de d̂ fica com o sinal errado (é o offset que o integrador compensa).

---

## Etapa 5 — Análise (sem bancada)

```
python proj2cdig_analise.py dados\proj2cdig_ensaio_obs0_*.csv dados\proj2cdig_ensaio_obs2_*.csv [dados\proj2cdig_ensaio_obs1_*.csv]
python proj2cdig_plot.py dados\proj2cdig_ensaio_obs2_<data>.csv --relatorio --duas-colunas --senoide --formato pdf
```

| Métrica | Critério |
|---|---|
| Erro em w0 nas janelas 2200–2400 e 2600–2800 s | com `b 2` (e `b 1`) ≈ nível do ruído e bem menor que com `b 0` |
| Queda e repique no degrau de W em 1000 s | queda do `b 2` parecida com a do `b 0`, repique maior; `b 1` com queda maior |
| Erro médio no fim dos patamares de cooler constante | ≈ 0 (rejeição de perturbação constante por partes) |
| Tr e Mp dos degraus de 10 °C | saturam: só mostrar que o anti-windup segura o sobrepasso |
| Tr e Mp do degrau de 2 °C (Etapa 2) | Tr ≈ 30 s, Mp ≈ 0 (especificação) |
| Ta | registrada (passo 7 do roteiro) |

Figuras: `<csv>_analise.png` (estilo Fig. 4) e `dados\proj2cdig_comparacao.png` (erro y − r dos arquivos dados, um por `b`).

## Se algo der errado

| Sintoma | Causa provável | O que fazer |
|---|---|---|
| Logger não mostra nada, só mensagens `#` | logger do Prj1 com o firmware novo | usar `proj2cdig_logger.py` |
| Salto grande de u ao dar `n 50` | entrou no OBS com Tp longe de 50 | normal (degrau de referência); para partir liso, entrar com Tp estável perto de 50 |
| u preso em 21000 a 55 °C com o cooler | u de regime acima de U_MAX (Ta alta ou cooler forte) | ensaio com quadrada menor: `f 46 54` |
| Oscilação lenta ou sobrepasso só com `b 1`/`b 2` | erro de modelo + observador lento | `OBS_FATOR = 20` (Etapa 2) |
| `#TRIP` | Tp > 95 °C | conferir sensor/fios antes de continuar |
