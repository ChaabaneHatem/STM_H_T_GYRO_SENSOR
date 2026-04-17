"""
GEI1083 - Application hôte Python
Lecture UART STM32L432KC (HTU21D + L3G4200D) avec graphique temps réel
Format reçu: T=xx.xx C | RH=xx.xx % | GX=xx (xx.xx dps) | GY=xx (xx.xx dps) | GZ=xx (xx.xx dps)
"""

import serial
import csv
import re
import sys
import os
import threading
from datetime import datetime
from collections import deque

import matplotlib.pyplot as plt
import matplotlib.animation as animation

# ── Configuration ──────────────────────────────────────────────────────────────
BAUD_RATE    = 115200
CSV_FILE     = "donnees_capteurs.csv"
MAX_POINTS   = 100  # nombre de points affichés sur le graphique

# ── Regex ──────────────────────────────────────────────────────────────────────
DATA_PATTERN = re.compile(
    r"T=([+-]?\d+\.\d+)\s*C\s*\|\s*"
    r"RH=([+-]?\d+\.\d+)\s*%\s*\|\s*"
    r"GX=[+-]?\d+\s*\(([+-]?\d+\.\d+)\s*dps\)\s*\|\s*"
    r"GY=[+-]?\d+\s*\(([+-]?\d+\.\d+)\s*dps\)\s*\|\s*"
    r"GZ=[+-]?\d+\s*\(([+-]?\d+\.\d+)\s*dps\)"
)

CSV_HEADER = ["Timestamp", "Temperature_C", "Humidite_%", "Gyro_X_dps", "Gyro_Y_dps", "Gyro_Z_dps"]

# ── Buffers partagés (thread-safe avec deque) ──────────────────────────────────
timestamps  = deque(maxlen=MAX_POINTS)
buf_temp    = deque(maxlen=MAX_POINTS)
buf_hum     = deque(maxlen=MAX_POINTS)
buf_gx      = deque(maxlen=MAX_POINTS)
buf_gy      = deque(maxlen=MAX_POINTS)
buf_gz      = deque(maxlen=MAX_POINTS)
csv_rows    = []  # toutes les lignes pour sauvegarde finale


def list_serial_ports():
    import serial.tools.list_ports
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        print("Aucun port série détecté.")
        return []
    print("\nPorts série disponibles:")
    for i, p in enumerate(ports):
        print(f"  [{i}] {p.device} — {p.description}")
    return [p.device for p in ports]


def select_port():
    if len(sys.argv) > 1:
        return sys.argv[1]
    ports = list_serial_ports()
    if not ports:
        sys.exit(1)
    if len(ports) == 1:
        print(f"Port sélectionné: {ports[0]}")
        return ports[0]
    while True:
        choix = input("\nEntrez le numéro du port: ").strip()
        if choix.isdigit() and 0 <= int(choix) < len(ports):
            return ports[int(choix)]
        print("Choix invalide.")


def serial_reader(port):
    """Thread qui lit le port série en continu."""
    try:
        ser = serial.Serial(port, BAUD_RATE, timeout=2)
    except serial.SerialException as e:
        print(f"Erreur port série: {e}")
        sys.exit(1)

    print(f"Lecture sur {port} à {BAUD_RATE} bauds. Fermez la fenêtre pour arrêter.\n")

    try:
        while True:
            raw = ser.readline()
            if not raw:
                continue
            line = raw.decode("utf-8", errors="replace").strip()

            if not DATA_PATTERN.search(line):
                if line:
                    print(f"  [STM32] {line}")
                continue

            m = DATA_PATTERN.search(line)
            if not m:
                continue

            ts   = datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
            temp = float(m.group(1))
            hum  = float(m.group(2))
            gx   = float(m.group(3))
            gy   = float(m.group(4))
            gz   = float(m.group(5))

            timestamps.append(ts)
            buf_temp.append(temp)
            buf_hum.append(hum)
            buf_gx.append(gx)
            buf_gy.append(gy)
            buf_gz.append(gz)
            csv_rows.append([ts, temp, hum, gx, gy, gz])

            print(f"[{ts}]  T={temp:6.2f}°C  RH={hum:6.2f}%  "
                  f"GX={gx:7.2f}  GY={gy:7.2f}  GZ={gz:7.2f} dps")

    except Exception:
        pass
    finally:
        ser.close()


def save_csv():
    """Sauvegarde toutes les données dans le fichier CSV."""
    with open(CSV_FILE, "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(CSV_HEADER)
        writer.writerows(csv_rows)
    print(f"\nDonnées sauvegardées dans '{os.path.abspath(CSV_FILE)}' ({len(csv_rows)} lignes).")


def main():
    port = select_port()

    # Démarre la lecture série dans un thread séparé
    t = threading.Thread(target=serial_reader, args=(port,), daemon=True)
    t.start()

    # ── Graphique ──────────────────────────────────────────────────────────────
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11, 7))
    fig.suptitle("STM32L432KC — Données capteurs en temps réel", fontsize=13)

    line_temp, = ax1.plot([], [], color="tomato",      label="Température (°C)")
    line_hum,  = ax1.plot([], [], color="steelblue",   label="Humidité (%)")
    line_gx,   = ax2.plot([], [], color="limegreen",   label="GX (dps)")
    line_gy,   = ax2.plot([], [], color="orange",      label="GY (dps)")
    line_gz,   = ax2.plot([], [], color="mediumpurple", label="GZ (dps)")

    ax1.set_ylabel("Valeur")
    ax1.set_title("Température & Humidité")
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
        spread = max(abs(min(all_gyro)), abs(max(all_gyro))) + 5
        ax2.set_ylim(-spread, spread)

        return line_temp, line_hum, line_gx, line_gy, line_gz

    ani = animation.FuncAnimation(fig, update, interval=500, blit=False)

    try:
        plt.show()
    finally:
        save_csv()


if __name__ == "__main__":
    main()
