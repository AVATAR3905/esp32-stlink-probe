import serial, time, struct, sys

HDR = 0x20003F00
BUF = 0x20004000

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

def recvn(s, n, timeout=10):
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

def rd(s, addr, nwords):
    st, det, pl = cmd_payload(s, ord("X"), u32(addr) + struct.pack("<H", nwords), n=nwords * 4)
    return st, pl

def main():
    port = "COM10"
    for i, arg in enumerate(sys.argv[1:], 1):
        if arg == "--serial" and i + 1 < len(sys.argv):
            port = sys.argv[i + 1]

    s = serial.Serial(port, 115200, timeout=5)
    wait_boot(s)

    st, det = cmd(s, ord("A"))
    print("A alive: st=%d" % st)

    # header (8 words)
    st, hdr = rd(s, HDR, 8)
    if st != 0:
        print("FAIL reading header"); return 1
    magic, recsize, cap, wix, total, rate, running, _ = struct.unpack("<8I", hdr)
    print("magic=%08x recsize=%d cap=%d wix=%d total=%d rate=%dHz running=%d" %
          (magic, recsize, cap, wix, total, rate, running))
    if magic != 0x4C4F4731:
        print("FAIL: bad magic — logger not running"); return 1
    if not running:
        print("FAIL: running flag not set"); return 1

    # read up to last 8 records
    time.sleep(0.5)
    st, hdr = rd(s, HDR, 8)
    _, recsize, cap, wix, total, rate, running, _ = struct.unpack("<8I", hdr)
    n = min(8, cap)
    start = (wix - n) % cap
    st, pl = rd(s, BUF + start * recsize, n * recsize // 4)
    if st != 0:
        print("FAIL reading records"); return 1
    print("--- last %d records ---" % n)
    for i in range(n):
        rec = pl[i * recsize:(i + 1) * recsize]
        t_ms, ax, ay, az, gx, gy, gz, mx, my, mz, tmp, \
            lat, lon, alt, spd, hdg, fix, sats = struct.unpack("<I10h2ih2H2B", rec)
        print("t=%7d ax=%5d ay=%5d az=%5d gx=%5d gy=%5d gz=%5d | lat=%d lon=%d alt=%d spd=%d hdg=%d fix=%d sats=%d"
              % (t_ms, ax, ay, az, gx, gy, gz, lat, lon, alt, spd, hdg, fix, sats))
    s.close()
    return 0

if __name__ == "__main__":
    raise SystemExit(main())
