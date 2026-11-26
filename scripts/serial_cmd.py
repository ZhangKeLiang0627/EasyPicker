import sys
import time

import serial

PORT = "COM4"
BAUD = 115200


def open_port(name=PORT, baud=BAUD, boot_wait=4.0, reset=False):
    port = serial.Serial(name, baud, timeout=0.1, write_timeout=0.3)
    port.dtr = False
    port.rts = False
    if reset:
        port.dtr = False
        port.rts = True
        time.sleep(0.15)
        port.rts = False
    drain(port, boot_wait)
    return port


def drain(port, duration):
    buf = b""
    end = time.time() + duration
    while time.time() < end:
        chunk = port.read(1024)
        if chunk:
            buf += chunk
    return buf


def write_line(port, line, budget=6.0):
    payload = (line + "\n").encode()
    end = time.time() + budget
    sent = 0
    while sent < len(payload) and time.time() < end:
        try:
            sent += port.write(payload[sent:])
        except serial.SerialTimeoutException:
            continue
    return sent == len(payload)


def main():
    commands = sys.argv[1:]
    watch = 0.6
    reset = False
    if commands and commands[0] == "--reset":
        reset = True
        commands = commands[1:]
    if commands and commands[0].startswith("--watch="):
        watch = float(commands[0].split("=", 1)[1])
        commands = commands[1:]
    port = open_port(reset=reset)
    try:
        for command in commands:
            port.reset_input_buffer()
            ok = write_line(port, command)
            text = drain(port, watch)
            print(">> %s%s" % (command, "" if ok else "  [write stalled]"), flush=True)
            print(text.strip(), flush=True)
    finally:
        port.close()


if __name__ == "__main__":
    main()
