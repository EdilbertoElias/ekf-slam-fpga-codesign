"""Enregistre la sortie UART de la Zybo jusqu'a la fin de la campagne.

usage : python serial_log.py COM7 sortie.txt [timeout_total_s] [timeout_silence_s]

Le fichier de sortie est cree juste apres l'ouverture du port : campanha_q2.sh
attend son apparition avant de lancer le programme sur la carte.
Code de retour : 0 = AUTO_CAMPAIGN_COMPLETE recu, 2 = timeout (total ou silence).
"""
import sys
import time

import serial

port, out = sys.argv[1], sys.argv[2]
timeout_total = float(sys.argv[3]) if len(sys.argv) > 3 else 4 * 3600
timeout_idle = float(sys.argv[4]) if len(sys.argv) > 4 else 15 * 60

ser = serial.Serial(port, 115200, timeout=1)
ser.reset_input_buffer()

t0 = last = time.time()
done_at = None
with open(out, "w", encoding="utf-8", newline="\n") as f:
    while True:
        now = time.time()
        if done_at is not None and now - done_at > 3:
            break  # laisse passer les lignes FOREST0x_STATUS apres la fin
        if now - t0 > timeout_total or now - last > timeout_idle:
            print(f"[serial_log] TIMEOUT ({out})", flush=True)
            sys.exit(2)
        raw = ser.readline()
        if not raw:
            continue
        last = now
        line = raw.decode("utf-8", errors="replace").rstrip("\r\n")
        f.write(line + "\n")
        f.flush()
        print(line, flush=True)
        if line.startswith("AUTO_CAMPAIGN_COMPLETE"):
            done_at = now

ser.close()
sys.exit(0)
