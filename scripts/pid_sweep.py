import re
import statistics
import time

import serial

PORT = "COM4"
TARGET = 3.14


def ask(port, cmd, settle=0.12, window=0.5):
    port.reset_input_buffer()
    port.write((cmd + "\n").encode())
    time.sleep(settle)
    deadline = time.time() + window
    buf = b""
    while time.time() < deadline:
        chunk = port.read(512)
        if chunk:
            buf += chunk
    return buf.decode("utf-8", errors="replace")


def state(port):
    text = ask(port, "s")
    for line in text.splitlines():
        match = re.search(
            r"state: enable=(\d) vq=([+-][\d.]+) win avg=([+-][\d.]+) min=([+-][\d.]+) max=([+-][\d.]+)",
            line,
        )
        if match:
            return {
                "enable": int(match.group(1)),
                "vq": float(match.group(2)),
                "avg": float(match.group(3)),
                "min": float(match.group(4)),
                "max": float(match.group(5)),
            }
    return None


def trial(port, p, i, lpf, settle):
    ask(port, "p%.4f" % p)
    ask(port, "i%.4f" % i)
    ask(port, "f%.4f" % lpf)
    ask(port, "v%.3f" % (TARGET / 6.2831853))
    time.sleep(0.15)
    ask(port, "r")
    time.sleep(settle)

    samples = []
    for _ in range(5):
        item = state(port)
        if item:
            samples.append(item)
        time.sleep(0.3)

    if len(samples) < 3:
        return None

    avgs = [s["avg"] for s in samples]
    mins = [s["min"] for s in samples]
    maxs = [s["max"] for s in samples]

    mean = statistics.mean(avgs)
    return {
        "mean": mean,
        "error": mean - TARGET,
        "ripple": (statistics.mean(maxs) - statistics.mean(mins)) / 2.0 / TARGET,
        "drift": statistics.pstdev(avgs),
    }


def main():
    port = serial.Serial(PORT, 115200, timeout=0.25, write_timeout=1.5)
    time.sleep(0.4)
    ask(port, "q0")
    print("target %.2f rad/s, quiet mode on" % TARGET)

    grid = [(p, i, 0.03) for p in (0.01, 0.02, 0.04, 0.06) for i in (0.2, 0.5, 1.0)]
    grid += [(p, 0.5, lpf) for lpf in (0.06, 0.12) for p in (0.02, 0.04)]

    results = []
    for p, i, lpf in grid:
        item = trial(port, p, i, lpf, settle=5.0)
        if item is None:
            print("P=%.3f I=%.2f LPF=%.3f -> no data" % (p, i, lpf))
            continue
        score = abs(item["error"]) / TARGET + item["ripple"] + item["drift"]
        results.append((score, p, i, lpf, item))
        print(
            "P=%.3f I=%.2f LPF=%.3f | mean=%+.3f err=%+.3f ripple=%5.1f%% drift=%.3f"
            % (p, i, lpf, item["mean"], item["error"], item["ripple"] * 100, item["drift"])
        )

    port.close()

    results.sort(key=lambda row: row[0])
    print("\n=== best 4 ===")
    for score, p, i, lpf, item in results[:4]:
        print(
            "P=%.3f I=%.2f LPF=%.3f | mean=%+.3f err=%+.3f ripple=%5.1f%% score=%.3f"
            % (p, i, lpf, item["mean"], item["error"], item["ripple"] * 100, score)
        )


if __name__ == "__main__":
    main()
