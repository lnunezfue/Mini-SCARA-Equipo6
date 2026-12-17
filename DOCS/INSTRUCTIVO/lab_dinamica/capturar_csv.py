"""Captura un ensayo desde el Arduino y lo guarda en CSV.
Uso:  python capturar_csv.py PUERTO COMANDO ARCHIVO
  ej. python capturar_csv.py COM5 l lenta_sin_carga_1.csv
      python capturar_csv.py /dev/ttyACM0 r rapida_sin_carga_1.csv
Requiere: pip install pyserial"""
import sys, time, serial
puerto, cmd, salida = sys.argv[1], sys.argv[2], sys.argv[3]
with serial.Serial(puerto, 115200, timeout=1) as s, open(salida, "w") as f:
    time.sleep(2.5)                       # el UNO se reinicia al abrir el puerto
    s.reset_input_buffer(); s.write((cmd + "\n").encode())
    grabando = False; t0 = time.time()
    while time.time() - t0 < 60:
        l = s.readline().decode(errors="ignore").strip()
        if not l: continue
        if l.startswith("tiempo_ms"): grabando = True
        if l in ("FIN", "DETENIDO"): print(l); break
        if grabando: f.write(l + "\n")
        elif l.startswith("#"): print(l)
print("Guardado en", salida)
