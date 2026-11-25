import re
import statistics
import sys
import time

import serial

PORT = "COM11"
BAUD = 115200


def open_port():
    port = serial.Serial(PORT, BAUD, timeout=0.2)
    port.setDTR(False)
    port.setRTS(True)
    time.sleep(0.1)
    port.setRTS(False)
    time.sleep(0.1)
    return port


def collect(port, seconds):
    buf = b""
    start = time.time()
    while time.time() - start < seconds:
        chunk = port.read(512)
        if chunk:
            buf += chunk
    return buf.decode("utf-8", errors="replace")


def parse_velocity(text):
    values = []
    for line in text.splitlines():
        match = re.search(r"meas=([+-][\d.]+)", line)
        if match:
            values.append(float(match.group(1)))
    return values


def score(values, target):
    if len(values) < 10:
        return None

    tail = values[len(values) // 2:]
    if not tail:
        return None

    mean = statistics.mean(tail)
    stdev = statistics.pstdev(tail)
    error = abs(mean - target)

    return {
        "n": len(tail),
        "mean": mean,
        "stdev": stdev,
        "error": error,
        "score": error + stdev,
    }


def trial(port, p, i, target_rev, settle=6.0, measure=8.0):
    port.write(("p%.4f\n" % p).encode())
    port.write(("i%.4f\n" % i).encode())
    port.write(("v%.3f\n" % target_rev).encode())
    time.sleep(settle)
    port.reset_input_buffer()
    text = collect(port, measure)
    return score(parse_velocity(text), target_rev)


def main():
    target_rev = float(sys.argv[1]) if len(sys.argv) > 1 else 0.5

    port = open_port()
    print("target = %.3f rev/s" % target_rev)
    time.sleep(3)

    grid_p = [0.005, 0.01, 0.02, 0.03, 0.05]
    grid_i = [0.0, 0.2, 0.5, 1.0, 2.0]

    results = []
    for p in grid_p:
        for i in grid_i:
            result = trial(port, p, i, target_rev)
            if result is None:
                print("P=%.3f I=%.2f -> no data" % (p, i))
                continue
            results.append((result["score"], p, i, result))
            print("P=%.3f I=%.2f | mean=%+.3f std=%.3f err=%.3f score=%.3f"
                  % (p, i, result["mean"], result["stdev"], result["error"], result["score"]))

    port.close()

    results.sort(key=lambda item: item[0])
    print("\n=== best 5 ===")
    for s, p, i, r in results[:5]:
        print("P=%.3f I=%.2f | mean=%+.3f std=%.3f err=%.3f"
              % (p, i, r["mean"], r["stdev"], r["error"]))


if __name__ == "__main__":
    main()
