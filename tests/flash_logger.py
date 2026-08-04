import serial, time, struct, sys, os

def wait_boot(s):
    s.timeout = 1.0
    t0 = time.time()
    last_data = time.time()
    while time.time() - t0 < 10:
        if s.in_waiting:
            s.read(s.in_waiting)
            last_data = time.time()
        elif time.time() - last_data > 1.0:
            break
        else:
            time.sleep(0.05)
    s.reset_input_buffer()

def recvn(s, n, timeout=30):
    s.timeout = timeout
    data = b""
    while len(data) < n:
        chunk = s.read(n - len(data))
        if not chunk:
            raise RuntimeError("connection closed, got %d/%d" % (len(data), n))
        data += chunk
    return data

def cmd(s, byte, params=b""):
    s.write(bytes([byte]) + params)
    return recvn(s, 2)

def cmd_payload(s, byte, params=b"", n=0):
    s.write(bytes([byte]) + params)
    st, det = recvn(s, 2)
    payload = recvn(s, n) if n else b""
    return st, det, payload

def u32(x):
    return struct.pack("<I", x)

def main():
    port = "COM10"
    binpath = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "logger", "logger.bin")
    for i, arg in enumerate(sys.argv[1:], 1):
        if arg == "--serial" and i + 1 < len(sys.argv):
            port = sys.argv[i + 1]
        if arg == "--bin" and i + 1 < len(sys.argv):
            binpath = sys.argv[i + 1]

    fdata = open(binpath, "rb").read()
    faddr = 0x08000000
    print("flashing %s (%d bytes) to 0x%08x via probe on %s" % (binpath, len(fdata), faddr, port))

    s = serial.Serial(port, 115200, timeout=5)
    wait_boot(s)

    st, det = cmd(s, ord("A"))
    print("A alive: st=%d" % st)
    if st != 0:
        return 1

    erase_len = ((len(fdata) + 1023) // 1024) * 1024
    st, det = cmd(s, ord("Y"), u32(faddr) + u32(erase_len))
    print("Y erase %d bytes: st=%d" % (erase_len, st))
    if st != 0:
        return 1

    st, det = cmd(s, ord("P"), u32(faddr) + u32(len(fdata)) + fdata)
    print("P program+verify %d bytes: st=%d" % (len(fdata), st))
    if st != 0:
        return 1

    st, det, pl = cmd_payload(s, ord("X"), u32(faddr) + struct.pack("<H", (len(fdata) + 3) // 4), n=((len(fdata) + 3) // 4) * 4)
    match = st == 0 and pl[:len(fdata)] == fdata
    print("X readback verify: %s" % ("MATCH" if match else "MISMATCH"))
    if not match:
        return 1

    st, det = cmd(s, ord("U"))
    print("U sysreset (boot logger): st=%d" % st)

    s.close()
    print("OK: logger flashed")
    return 0

if __name__ == "__main__":
    raise SystemExit(main())
