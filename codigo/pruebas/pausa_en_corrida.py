import re, time, os, signal, subprocess, serial
LOG="/home/wilder/Documents/articulo_2_mpc_imu/01_controladores/sesion_1/log.txt"
def pid():
    r=subprocess.run(["pgrep","-f","python3 -u corrida.py"],capture_output=True,text=True).stdout.split()
    return [int(p) for p in r if "corrida" in open(f"/proc/{p}/cmdline").read() and "bash" not in open(f"/proc/{p}/cmdline").read()]
while True:
    t=open(LOG).read()
    i=t.find("== S1_050:")
    if i>=0 and ("\n   {" in t[i:] or "INCOMPLETA" in t[i:]): break
    time.sleep(0.3)
for p in pid(): os.kill(p, signal.SIGINT)
print("SIGINT enviado", flush=True)
while pid(): time.sleep(0.5)
print("corrida.py terminó", flush=True); time.sleep(1.0)
s=serial.Serial("/dev/delta_stm32",115200,timeout=2); time.sleep(0.5); s.reset_input_buffer()
s.write(b"E 0\n"); print("respuesta E 0:", s.readline(), flush=True)
s.write(b"?\n"); print("estado:", s.readline(), s.readline(), flush=True); s.close()
