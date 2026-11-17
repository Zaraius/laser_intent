# Captures LASER_FRAME datagrams; prints one summary line per 0.5 s window.
import socket, sys, time
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.bind(("127.0.0.1", 2345)); s.settimeout(0.1)
t0 = time.time(); win = time.time(); n = blanks = 0; last = None
end = t0 + float(sys.argv[1])
while time.time() < end:
    try: data = s.recv(70000).decode()
    except socket.timeout: data = None
    if data:
        lines = data.strip().split("\n"); hdr = lines[0].split()
        if int(hdr[2]) == 0: blanks += 1
        else:
            n += 1
            lit = [l.split() for l in lines[1:] if l.split()[5] == "0"]
            last = (len(lines) - 1, float(lit[0][0]), float(lit[0][1])) if lit else (len(lines)-1, None, None)
    if time.time() - win >= 0.5:
        print(f"t={time.time()-t0:4.1f}s frames={n:3d} blackouts={blanks} last(pts, first lit u,v)={last}", flush=True)
        win = time.time(); n = blanks = 0
