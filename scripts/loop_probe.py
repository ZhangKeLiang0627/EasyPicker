import re
import sys
import time

import serial


def open_port(name="COM4", baud=115200):
    port = serial.Serial(name, baud, timeout=0.2)
    port.dtr = False
    port.rts = False
    time.sleep(0.3)
    port.reset_input_buffer()
    return port


def send(port, line):
    port.reset_input_buffer()
    port.write((line + "\n").encode())
    time.sleep(0.12)


STATE_RE = re.compile(
    r"enable=(\d+) vq=([+-][\d.]+) win avg=([+-][\d.]+) min=([+-][\d.]+) max=([+-][\d.]+) deg=\s*([+-]?[\d.]+)"
)


def read_states(port, duration, interval=0.04):
    rows = []
    end = time.time() + duration
    while time.time() < end:
        send(port, "s")
        buf = b""
        deadline = time.time() + 0.12
        while time.time() < deadline:
            chunk = port.read(256)
            if chunk:
                buf += chunk
        for line in buf.decode("utf-8", "replace").splitlines():
            hit = STATE_RE.search(line)
            if hit:
                rows.append(
                    (
                        int(hit.group(1)),
                        float(hit.group(2)),
                        float(hit.group(3)),
                        float(hit.group(4)),
                        float(hit.group(5)),
                        float(hit.group(6)),
                    )
                )
        time.sleep(interval)
    return rows


RAD_TO_REV = 6.2831853


def summary(rows, tag, target_rps):
    if not rows:
        print("  %-22s 无数据" % tag)
        return
    avg = sum(r[2] for r in rows) / len(rows) / RAD_TO_REV
    lo = min(r[3] for r in rows) / RAD_TO_REV
    hi = max(r[4] for r in rows) / RAD_TO_REV
    vq_lo = min(r[1] for r in rows)
    vq_hi = max(r[1] for r in rows)
    ripple = (hi - lo) / 2.0 / abs(target_rps) * 100 if target_rps else 0.0
    err = (avg - target_rps) / target_rps * 100 if target_rps else 0.0
    print(
        "  %-22s avg=%+7.3f err=%+6.1f%% 瞬时 %+6.2f~%+6.2f 纹波=%6.1f%% vq %+.2f~%+.2f n=%d"
        % (tag, avg, err, lo, hi, ripple, vq_lo, vq_hi, len(rows))
    )


if __name__ == "__main__":
    cmd = sys.argv[1] if len(sys.argv) > 1 else "probe"
    port = open_port()
    try:
        if cmd == "stop":
            send(port, "v0")
            time.sleep(2.0)
            summary(read_states(port, 4.0), "静止", 0.0)
        elif cmd == "probe":
            rev = float(sys.argv[2])
            settle = float(sys.argv[3]) if len(sys.argv) > 3 else 5.0
            send(port, "r")
            send(port, "v%.3f" % rev)
            time.sleep(settle)
            summary(read_states(port, 5.0), "%.2f rev/s" % rev, rev)
        elif cmd == "cmd":
            for c in sys.argv[2:]:
                send(port, c)
            time.sleep(0.4)
            summary(read_states(port, 2.0), "after " + " ".join(sys.argv[2:]), 0.0)
    finally:
        port.close()
