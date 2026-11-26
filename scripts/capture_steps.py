import time

import serial

from capture import ENC_RE


def capture_steps(
    port_name, setup_cmds, steps, duration, interval_ms=20, baud=115200
):
    port = serial.Serial(port_name, baud, timeout=0.05)
    port.dtr = False
    port.rts = False
    time.sleep(0.3)
    port.reset_input_buffer()
    for cmd in setup_cmds:
        port.write((cmd + "\n").encode())
        time.sleep(0.12)
    port.write(("g%d\n" % interval_ms).encode())
    time.sleep(0.1)
    port.reset_input_buffer()

    rows = []
    pending = b""
    start = time.time()
    pending_steps = sorted(steps, key=lambda s: s[0])
    while True:
        elapsed = time.time() - start
        while pending_steps and elapsed >= pending_steps[0][0]:
            _, cmd = pending_steps.pop(0)
            port.write((cmd + "\n").encode())
        if elapsed >= duration:
            break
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


def step_report(rows, t_step, target, label, settle_band=0.1):
    after = [r for r in rows if r[0] >= t_step]
    if len(after) < 10:
        print("  %-28s 无数据" % label)
        return
    value = [r[3] for r in after]
    peak = max(value)
    trough = min(value)
    settle_t = None
    band = abs(target) * settle_band
    for i in range(len(after)):
        if all(abs(after[j][3] - target) <= band for j in range(i, len(after))):
            settle_t = after[i][0] - t_step
            break
    steady = [r[3] for r in after if r[0] - t_step > 2.0]
    steady_avg = sum(steady) / len(steady) if steady else 0.0
    print(
        "  %-28s 峰值=%+6.3f 谷值=%+6.3f 稳定值=%+6.3f 误差=%+5.1f%% 稳定时间=%.2fs"
        % (
            label,
            peak,
            trough,
            steady_avg,
            (steady_avg - target) / target * 100 if target else 0.0,
            settle_t if settle_t is not None else -1.0,
        )
    )
