"""
Host application - STM_H_T_GYRO_SENSOR
Lit les donnees UART du STM32L432KC, les affiche en graphique temps reel
et les enregistre dans un fichier CSV.

Format recu du STM32 :
  T=25.36 C | RH=48.12 % | GX=120 (2.10 dps) | GY=-34 (-0.60 dps) | GZ=5 (0.09 dps)

Usage :
  cd logger.py file location and excute this cmd in terminal:
  python logger.py --port COM3
  python logger.py --port COM3 --baud 115200 --output data.csv
"""

import argparse
import csv
import os
import re
import sys
import threading
from collections import deque
from datetime import datetime

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    print("Erreur : module 'pyserial' manquant. Installez-le avec :")
    print("  pip install pyserial")
    sys.exit(1)

try:
    import matplotlib.pyplot as plt
    import matplotlib.animation as animation
except ImportError:
    print("Erreur : module 'matplotlib' manquant. Installez-le avec :")
    print("  pip install matplotlib")
    sys.exit(1)


# ── Configuration ───────────────────────────────────────────────────────────────
MAX_POINTS = 100   # nombre de points affiches sur le graphique

# ── Regex ───────────────────────────────────────────────────────────────────────
LINE_RE = re.compile(
    r"T=([+-]?\d+\.\d+)\s*C\s*\|\s*"
    r"RH=([+-]?\d+\.\d+)\s*%\s*\|\s*"
    r"GX=([+-]?\d+)\s*\(([+-]?\d+\.\d+)\s*dps\)\s*\|\s*"
    r"GY=([+-]?\d+)\s*\(([+-]?\d+\.\d+)\s*dps\)\s*\|\s*"
    r"GZ=([+-]?\d+)\s*\(([+-]?\d+\.\d+)\s*dps\)"
)

CSV_HEADER = [
    "timestamp",
    "temperature_C",
    "humidity_pct",
    "gyro_x_raw", "gyro_x_dps",
    "gyro_y_raw", "gyro_y_dps",
    "gyro_z_raw", "gyro_z_dps",
]

# ── Buffers partages (thread-safe avec deque) ────────────────────────────────────
buf_temp = deque(maxlen=MAX_POINTS)
buf_hum  = deque(maxlen=MAX_POINTS)
buf_gx   = deque(maxlen=MAX_POINTS)
buf_gy   = deque(maxlen=MAX_POINTS)
buf_gz   = deque(maxlen=MAX_POINTS)
csv_rows = []   # toutes les lignes pour sauvegarde CSV


# ── Selection du port ────────────────────────────────────────────────────────────
def list_serial_ports():
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        print("Aucun port serie detecte.")
        return []
    print("\nPorts serie disponibles :")
    for i, p in enumerate(ports):
        print(f"  [{i}] {p.device} — {p.description}")
    return [p.device for p in ports]


def select_port_interactive():
    ports = list_serial_ports()
    if not ports:
        sys.exit(1)
    if len(ports) == 1:
        print(f"Port selectionne automatiquement : {ports[0]}")
        return ports[0]
    while True:
        choix = input("\nEntrez le numero du port : ").strip()
        if choix.isdigit() and 0 <= int(choix) < len(ports):
            return ports[int(choix)]
        print("Choix invalide.")


# ── Thread de lecture serie ──────────────────────────────────────────────────────
def serial_reader(port, baud):
    try:
        ser = serial.Serial(port, baud, timeout=2)
    except serial.SerialException as e:
        print(f"Erreur d'ouverture du port : {e}")
        sys.exit(1)

    print(f"Lecture sur {port} a {baud} bauds. Fermez la fenetre pour arreter.\n")

    try:
        while True:
            raw = ser.readline()
            if not raw:
                continue
            line = raw.decode("utf-8", errors="replace").strip()

            m = LINE_RE.search(line)
            if not m:
                if line:
                    print(f"  [STM32] {line}")
                continue

            ts      = datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
            temp    = float(m.group(1))
            hum     = float(m.group(2))
            gx_raw  = int(m.group(3))
            gx_dps  = float(m.group(4))
            gy_raw  = int(m.group(5))
            gy_dps  = float(m.group(6))
            gz_raw  = int(m.group(7))
            gz_dps  = float(m.group(8))

            buf_temp.append(temp)
            buf_hum.append(hum)
            buf_gx.append(gx_dps)
            buf_gy.append(gy_dps)
            buf_gz.append(gz_dps)
            csv_rows.append([ts, temp, hum, gx_raw, gx_dps, gy_raw, gy_dps, gz_raw, gz_dps])

            print(
                f"[{ts}]  T={temp:6.2f}C  RH={hum:6.2f}%  "
                f"GX={gx_raw:5d}({gx_dps:7.2f}dps)  "
                f"GY={gy_raw:5d}({gy_dps:7.2f}dps)  "
                f"GZ={gz_raw:5d}({gz_dps:7.2f}dps)"
            )

    except Exception:
        pass
    finally:
        ser.close()


# ── Sauvegarde CSV ───────────────────────────────────────────────────────────────
def save_csv(output_file):
    with open(output_file, "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(CSV_HEADER)
        writer.writerows(csv_rows)
    print(f"\nDonnees sauvegardees dans '{os.path.abspath(output_file)}' ({len(csv_rows)} lignes).")


# ── Main ─────────────────────────────────────────────────────────────────────────
def main():
    parser = argparse.ArgumentParser(description="Logger UART + graphique temps reel pour STM_H_T_GYRO_SENSOR")
    parser.add_argument("--port",   default=None,            help="Port serie (ex: COM3). Interactif si omis.")
    parser.add_argument("--baud",   type=int, default=115200, help="Baud rate (defaut: 115200)")
    parser.add_argument("--output", default="sensor_data.csv", help="Fichier CSV de sortie (defaut: sensor_data.csv)")
    args = parser.parse_args()

    port = args.port if args.port else select_port_interactive()

    # Lecture serie dans un thread daemon
    t = threading.Thread(target=serial_reader, args=(port, args.baud), daemon=True)
    t.start()

    # ── Graphique temps reel ─────────────────────────────────────────────────────
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11, 7))
    fig.suptitle("STM32L432KC — Donnees capteurs en temps reel", fontsize=13)

    line_temp, = ax1.plot([], [], color="tomato",       label="Temperature (C)")
    line_hum,  = ax1.plot([], [], color="steelblue",    label="Humidite (%)")
    line_gx,   = ax2.plot([], [], color="limegreen",    label="GX (dps)")
    line_gy,   = ax2.plot([], [], color="orange",       label="GY (dps)")
    line_gz,   = ax2.plot([], [], color="mediumpurple", label="GZ (dps)")

    ax1.set_ylabel("Valeur")
    ax1.set_title("Temperature & Humidite")
    ax1.legend(loc="upper left")
    ax1.grid(True, alpha=0.3)

    ax2.set_ylabel("dps")
    ax2.set_title("Gyroscope X / Y / Z")
    ax2.legend(loc="upper left")
    ax2.grid(True, alpha=0.3)
    ax2.axhline(0, color="gray", linewidth=0.8)

    plt.tight_layout()

    def update(_):
        n = len(buf_temp)
        if n == 0:
            return line_temp, line_hum, line_gx, line_gy, line_gz

        xs = list(range(n))

        line_temp.set_data(xs, list(buf_temp))
        line_hum.set_data(xs,  list(buf_hum))
        line_gx.set_data(xs,   list(buf_gx))
        line_gy.set_data(xs,   list(buf_gy))
        line_gz.set_data(xs,   list(buf_gz))

        ax1.set_xlim(0, max(n, 10))
        ax1.set_ylim(
            min(min(buf_temp), min(buf_hum)) - 5,
            max(max(buf_temp), max(buf_hum)) + 5
        )

        ax2.set_xlim(0, max(n, 10))
        all_gyro = list(buf_gx) + list(buf_gy) + list(buf_gz)
        spread = max(abs(min(all_gyro)), abs(max(all_gyro)), 1.0) + 5
        ax2.set_ylim(-spread, spread)

        return line_temp, line_hum, line_gx, line_gy, line_gz

    ani = animation.FuncAnimation(fig, update, interval=500, blit=False, cache_frame_data=False)

    try:
        plt.show()
    finally:
        save_csv(args.output)


if __name__ == "__main__":
    main()
