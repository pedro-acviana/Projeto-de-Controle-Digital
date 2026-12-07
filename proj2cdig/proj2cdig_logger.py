#!/usr/bin/env python3
"""
proj2cdig_logger.py — coleta serial do firmware proj2cdig, grava CSV e plota em tempo real.
Cópia do proj1cdig_logger.py com as colunas novas do Prj2 (dhat, obs) e o modo OBS.
Use este logger com o firmware proj2cdig da Fase 3 (o do Prj1 descarta as linhas de 12 campos).

Uso (dentro da pasta proj2cdig/):
    python proj2cdig_logger.py COM5 --tag triangular_ma --cmd "o 9800"
    python proj2cdig_logger.py COM5 --tag obs_entrada --cmd "n 50"
    python proj2cdig_logger.py COM5 --tag ensaio_obs1 --cmd "b 1" --cmd "f"

Enquanto roda, o que você digitar no terminal (e Enter) vai direto para a ESP32:
    n 50      modo OBS (estados + PI + observador)   b 0/1/2     compensação: off / senoide / degrau+senoide
    f         ensaio da Fig. 4 do Prj2 (1 h)         a 0 / a 1   anti-windup off/on
    r 52      degrau de referência                   wc 900      cooler constante
    wt        perturbação triangular (ws: senoidal)  wp 910 110  faixa da perturbação
    w0        cooler off                             x           para tudo

Dependências: pip install pyserial matplotlib

Notas para a coleta de 8 h:
  * A porta é aberta com DTR/RTS desligados para NÃO resetar a ESP32. Se a conexão cair,
    o script tenta reabrir sozinho, sem reset, e a coleta continua.
  * Desative a suspensão do Windows (Configurações > Energia) e o "USB selective suspend".
  * --noplot economiza CPU se o notebook for fraco; o CSV é gravado do mesmo jeito.

Gráfico: Tp (bruto + média de 30 s; ref em malha fechada), Ta, u e −d̂ (eixo da esquerda, com a
linha de U_MAX) e w (eixo da direita). Selo verde = ESTÁVEL.
Quadro de requisitos (canto do gráfico de Tp; contas em proj2cdig_metricas.py, as mesmas do firmware e
do proj2cdig_analise.py): no último degrau de referência, tr, Mp e ts (faixa verde = ±2 % do degrau,
tracejado laranja = limite de Mp 10 %, traço-ponto = ts); com o cooler periódico, o resíduo ± de y − r
no último período (faixa azul = ref ± 0,3 °C); com tudo constante, o erro de regime; e a linha
#METRICAS do firmware quando chega. Verde = ok, laranja = perto, vermelho = fora. Ao fechar (Ctrl+C ou fechando a
janela) o logger salva dados/<mesmo nome do CSV>.png com o arquivo inteiro.
Figuras para o relatório: proj2cdig_plot.py  (python proj2cdig_plot.py -h)
Métricas do ensaio de 1 h: proj2cdig_analise.py
"""
import argparse
import queue
import sys
import threading
import time
from collections import deque
from pathlib import Path

import numpy as np
import serial

FIELDS = ["t_s", "k", "modo", "u", "w", "tp", "ta", "ref", "aw", "dhat", "obs"]
MODOS = {"IDLE", "SENS", "OPEN", "PRBS", "CTRL", "OBS"}


def open_port(port, baud):
    s = serial.Serial()
    s.port, s.baudrate, s.timeout = port, baud, 1
    s.dtr = False          # evita o auto-reset da DevKit ao abrir a porta
    s.rts = False
    s.open()
    # O CH340 costuma mandar um byte de lixo para a ESP ao abrir a porta; ele grudaria no
    # primeiro comando ("#? comando desconhecido"). Um Enter sozinho encerra essa linha.
    time.sleep(0.1)
    s.write(b"\n")
    time.sleep(0.2)
    return s


class Link:
    """Serial com reconexão automática (sem reset)."""

    def __init__(self, port, baud):
        self.port, self.baud = port, baud
        self.ser = None
        self.lock = threading.Lock()
        self.connect()

    def connect(self):
        while True:
            try:
                self.ser = open_port(self.port, self.baud)
                print(f"[logger] conectado em {self.port}")
                return
            except serial.SerialException as e:
                print(f"[logger] aguardando {self.port}: {e}")
                time.sleep(2)

    def readline(self):
        try:
            return self.ser.readline()
        except (serial.SerialException, OSError) as e:
            print(f"[logger] conexão caiu ({e}); reconectando...")
            try:
                self.ser.close()
            except Exception:
                pass
            self.connect()
            return b""

    def send(self, text):
        with self.lock:
            try:
                self.ser.write((text.strip() + "\n").encode())
            except (serial.SerialException, OSError) as e:
                print(f"[logger] falha ao enviar '{text}': {e}")


def reader(link, q, csv_f, log_f, stop):
    n_dados = 0
    while not stop.is_set():
        raw = link.readline()
        if not raw:
            continue
        line = raw.decode("utf-8", errors="replace").strip()
        if line.startswith("D,"):
            # Só vai para o CSV a linha que passa inteira na conversão: um byte corrompido
            # numa linha de 9 h deixaria a coluna como texto no readtable do MATLAB.
            parts = line[2:].split(",")
            try:
                if len(parts) != len(FIELDS) or parts[2] not in MODOS:
                    raise ValueError
                rec = dict(zip(FIELDS, parts))
                d = {
                    "t": float(rec["t_s"]), "modo": rec["modo"],
                    "u": float(rec["u"]), "w": float(rec["w"]),
                    "tp": float(rec["tp"]), "ta": float(rec["ta"]),
                    "ref": float(rec["ref"]), "dhat": float(rec["dhat"]),
                }
                int(rec["k"]); int(rec["aw"]); int(rec["obs"])
            except ValueError:
                log_f.write(f"{time.strftime('%H:%M:%S')} [descartada] {line}\n")
                log_f.flush()
                continue
            csv_f.write(",".join(parts) + f",{time.time():.3f}\n")
            csv_f.flush()
            n_dados += 1
            q.put(d)
        elif line:
            print(line)
            log_f.write(f"{time.strftime('%H:%M:%S')} {line}\n")
            log_f.flush()
            if line.startswith("#METRICAS"):          # valor oficial do firmware vai para o quadro do gráfico
                q.put({"msg": line})
            if (line.startswith("#proj2cdig iniciado") or line.startswith("#proj1cdig iniciado")) and n_dados > 0:
                aviso = ("[logger] *** A ESP32 REINICIOU depois de {} amostras: voltou para IDLE e a coleta "
                         "parou. Confira alimentação/USB e reenvie o comando. ***".format(n_dados))
                print(aviso)
                log_f.write(f"{time.strftime('%H:%M:%S')} {aviso}\n")
                log_f.flush()


def stdin_forward(link, stop):
    for line in sys.stdin:
        if stop.is_set():
            break
        if line.strip():
            link.send(line)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--tag", default="coleta", help="vai no nome do arquivo")
    ap.add_argument("--cmd", action="append", default=[], help="comando(s) enviados ao abrir")
    ap.add_argument("--dir", default="dados")
    ap.add_argument("--noplot", action="store_true")
    ap.add_argument("--window", type=float, default=0, help="janela do gráfico [s]; 0 = tudo")
    ap.add_argument("--umax", type=int, default=21000, help="linha do limite do aquecedor")
    a = ap.parse_args()

    Path(a.dir).mkdir(exist_ok=True)
    stamp = time.strftime("%Y-%m-%d_%H-%M-%S")
    csv_path = Path(a.dir) / f"proj2cdig_{a.tag}_{stamp}.csv"
    log_path = csv_path.with_suffix(".log")
    csv_f = open(csv_path, "w", encoding="utf-8")
    csv_f.write(",".join(FIELDS) + ",pc_time\n")
    log_f = open(log_path, "w", encoding="utf-8")
    print(f"[logger] gravando {csv_path}")

    link = Link(a.port, a.baud)
    time.sleep(0.5)
    for c in a.cmd:
        link.send(c)

    q, stop = queue.Queue(), threading.Event()
    threading.Thread(target=reader, args=(link, q, csv_f, log_f, stop), daemon=True).start()
    threading.Thread(target=stdin_forward, args=(link, stop), daemon=True).start()

    try:
        if a.noplot:
            n = 0
            while True:
                d = q.get()
                if "msg" in d:
                    continue
                n += 1
                if n % 10 == 0:
                    print(f"t={d['t']:.0f}s {d['modo']} u={d['u']:.0f} w={d['w']:.0f} "
                          f"Tp={d['tp']:.3f} Ta={d['ta']:.3f}")
        else:
            plot_loop(q, a.window, a.umax, csv_path.name)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        csv_f.close()
        log_f.close()
        print(f"[logger] salvo em {csv_path}")
        try:                                   # figura do arquivo inteiro, para o relatório/avaliação
            from proj2cdig_plot import salvar
            salvar(csv_path, umax=a.umax)
        except Exception as e:
            print(f"[logger] não consegui salvar o PNG: {e}")


def plot_loop(q, window, umax, titulo):
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation
    from proj2cdig_plot import Painel, LARG_TELA_MET

    N = int(window) if window and window > 0 else None      # None = guarda tudo
    buf = {k: deque(maxlen=N) for k in ("t", "tp", "ta", "ref", "u", "w", "dhat", "modo")}

    fig = plt.figure(figsize=(LARG_TELA_MET, 7.5))
    try:
        fig.canvas.manager.set_window_title(f"proj2cdig — {titulo}")
    except Exception:
        pass
    painel = Painel(fig, "tela", umax)

    def upd(_):
        got = False
        while not q.empty():
            d = q.get_nowait()
            if "msg" in d:                            # linha #METRICAS do firmware
                painel.firmware(d["msg"])
                got = True
                continue
            for k in buf:
                buf[k].append(d[k])
            got = True
        if not got or len(buf["t"]) < 2:
            return
        painel.atualizar({k: (list(v) if k == "modo" else np.fromiter(v, float, len(v)))
                          for k, v in buf.items()})

    _ani = FuncAnimation(fig, upd, interval=1000, cache_frame_data=False)
    plt.show()


if __name__ == "__main__":
    main()
