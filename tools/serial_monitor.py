"""Moniteur serie simple pour SafeStep : python tools/serial_monitor.py [COM6] [--reset]
Affiche les logs de la carte jusqu'a Ctrl+C. --reset redemarre la carte avant."""
import re, sys, time
import serial

port = next((a for a in sys.argv[1:] if not a.startswith("--")), "COM6")
s = serial.Serial()
s.port, s.baudrate, s.timeout = port, 115200, 0.2
s.dtr = False  # ne pas redemarrer la carte en ouvrant le port
s.rts = False
s.open()
if "--reset" in sys.argv:
    s.rts = True
    time.sleep(0.1)
    s.rts = False
print(f"--- Moniteur {port} (Ctrl+C pour quitter) ---", flush=True)
ansi = re.compile(r"\x1b\[[0-9;]*m")
try:
    while True:
        data = s.read(4096)
        if data:
            sys.stdout.write(ansi.sub("", data.decode("utf-8", errors="replace")))
            sys.stdout.flush()
except KeyboardInterrupt:
    pass
finally:
    s.close()
