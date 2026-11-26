import re
import sys
import time

import serial

ENC_RE = re.compile(
    r"enc: deg=\s*([+-]?[\d.]+) \| lib=([+-][\d.]+) meas=([+-][\d.]+) tgt=([+-][\d.]+) rev/s \| vq=([+-][\d.]+)"
)


def capture(port_name, duration, commands, interval_ms=25, baud=115200):
    port = serial.Serial(port_name, baud, timeout=0.05)
    port.dtr = False
    port.rts = False
    time.sleep(0.3)
    port.reset_input_buffer()
    for cmd in commands:
        port.write((cmd + "\n").encode())
        time.sleep(0.15)
    port.write(("g%d\n" % interval_ms).encode())
    time.sleep(0.1)
    port.reset_input_buffer()

    rows = []
    start = time.time()
    pending = b""
    while time.time() - start < duration:
        chunk = port.read(1024)
        if not chunk:
            continue
        pending += chunk
        while b"\n" in pending:
            line, pending = pending.split(b"\n", 1)
            hit = ENC_RE.search(line.decode("utf-8", "replace"))
            if hit:
                rows.append(
                    (
                        time.time() - start,
                        float(hit.group(1)),
                        float(hit.group(2)),
                        float(hit.group(3)),
                        float(hit.group(5)),
                    )
                )
    port.close()
    return rows


def stats(rows, tag, target):
    if len(rows) < 10:
        print("  %-26s 样本不足 (%d)" % (tag, len(rows)))
        return None
    vel = [r[3] for r in rows]
    vq = [r[4] for r in rows]
    n = len(vel)
    avg = sum(vel) / n
    var = sum((v - avg) ** 2 for v in vel) / n
    std = var ** 0.5
    lo, hi = min(vel), max(vel)
    crossings = sum(1 for i in range(1, n) if (vel[i - 1] - avg) * (vel[i] - avg) < 0)
    span = rows[-1][0] - rows[0][0]
    freq = crossings / 2.0 / span if span > 0 else 0.0
    print(
        "  %-26s avg=%+6.3f std=%5.3f 峰峰=%5.3f (~%5.1f%%) 摆动=%4.1fHz vq=%+.2f~%+.2f n=%d"
        % (
            tag,
            avg,
            std,
            hi - lo,
            (hi - lo) / target * 100 if target else 0.0,
            freq,
            min(vq),
            max(vq),
            n,
        )
    )
    return avg, std, hi - lo, freq


if __name__ == "__main__":
    target = float(sys.argv[1])
    duration = float(sys.argv[2]) if len(sys.argv) > 2 else 5.0
    cmds = sys.argv[3:] if len(sys.argv) > 3 else ["v%.3f" % target]
    rows = capture("COM4", duration, cmds)
    stats(rows, " ".join(cmds), target)
