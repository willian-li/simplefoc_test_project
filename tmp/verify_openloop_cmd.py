import time

import serial
import serial.tools.list_ports


def find_port():
    for p in serial.tools.list_ports.comports():
        if p.vid == 0x0483 and p.pid == 0x5740:
            return p.device
    return None


def main():
    target = find_port()
    print("TARGET", target)
    if not target:
        raise SystemExit(2)
    ser = serial.Serial(target, 115200, timeout=0.3)
    ser.dtr = True
    time.sleep(3.0)
    boot = ser.read(16384).decode("utf-8", "replace")
    print("BOOT", repr(boot[:500]))
    ok = False
    for cmd in (b"MC\n", b"MLU\n", b"P11\n", b"MMD0\n"):
        ser.reset_input_buffer()
        ser.write(cmd)
        ser.flush()
        time.sleep(0.4)
        raw = ser.read(4096).decode("utf-8", "replace")
        lines = [ln for ln in raw.splitlines() if ln.strip()]
        print(cmd.decode().strip(), "->", lines[:8])
        if any("Motion" in ln or "volt" in ln or "pole_pairs" in ln or "downsample" in ln for ln in lines):
            ok = True
    ser.close()
    raise SystemExit(0 if ok else 1)


if __name__ == "__main__":
    main()
