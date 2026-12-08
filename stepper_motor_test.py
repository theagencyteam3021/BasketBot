import socket

s = socket.create_connection(("192.168.0.1", 23), timeout=5)

def send(cmd):
    s.sendall((cmd + "\n").encode())
    while True:
        line = s.recv(4096).decode(errors="ignore")
        if "ok" in line or "error" in line:
            return line

send("G21 G91")                 # mm, relative moves

data = [(30, -20), (-20, -20), (10, -10), (-20, -10)]
for cmd in ["G1 X30 Z-20 F600", "G1 X-20 Z-20 F600", "G1 X10 Z-10 F600", "G1 X-20 Z-10 F600"]:
    send(cmd) 

print("done!")