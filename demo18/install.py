"""Install only on supported Uno R3 with propulsion and servo supply disconnected."""
import argparse
import hashlib
from pathlib import Path
import subprocess
import time

IMAGE = Path(__file__).resolve().parent / "firmware" / "firmware.ino.hex"
SHA = "f836a095d5ff438be8af267850c5d601b474440119600d1746f029bd1b2e408c"


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def parse(data):
    lines = data.splitlines()
    require(lines and lines.pop() == ":00000001FF", "Нет EOF")
    buf = bytearray()
    for line in lines:
        row = bytes.fromhex(line[1:])
        require(line[0] == ":" and len(row) >= 5 and len(row) == row[0] + 5 and
                not sum(row) % 256 and int.from_bytes(row[1:3], "big") == len(buf)
                and row[3] == 0, "Ошибка Intel HEX")
        buf.extend(row[4:-1])
    require(len(buf) == 10502 and hashlib.sha256(buf).hexdigest() == SHA, "Другая сборка")
    return bytes(buf)


def install(device, folder, write=False):
    code = parse(IMAGE.read_text(encoding="ascii"))
    folder.mkdir(mode=0o700, exist_ok=False)
    resolved = device.resolve(strict=True)
    require(resolved.name.startswith("ttyACM") and resolved.is_char_device(), "Проверьте USB Uno")

    def step(op):
        require(device.resolve(strict=True) == resolved, "Плата изменилась")
        require(subprocess.run(["fuser", "-s", str(device)]).returncode == 1, "Порт занят")
        voltage = subprocess.check_output(["vcgencmd", "get_throttled"], text=True)
        require((int(voltage.split("=")[1], 16) & 0xffff) == 0, "Нестабильное питание или перегрев Pi")
        subprocess.run(["avrdude", "-p", "atmega328p", "-c", "arduino", "-P", str(device),
                        "-b", "115200", "-D", "-U", op], cwd=folder, check=True, timeout=60)
        time.sleep(2)

    step("flash:r:read1.bin:r")
    step("flash:r:read2.bin:r")
    before = (folder / "read1.bin").read_bytes()
    require(len(before) == 32768 and before == (folder / "read2.bin").read_bytes()
            and len(set(before[:4096])) > 1, "Нет полной совпадающей копии")
    (folder / "original_app.bin").write_bytes(before[:32256])
    step("flash:v:read1.bin:r")
    print("Копия проверена", folder, hashlib.sha256(before).hexdigest(), flush=True)
    if not write:
        return
    # Preserve the bootloader, do not write fuses or EEPROM. No automatic retries.
    (folder / "new.hex").write_bytes(IMAGE.read_bytes())
    require(parse((folder / "new.hex").read_text(encoding="ascii")) == code, "Образ изменился")
    (folder / "write_started.txt").write_text(SHA)
    step("flash:w:new.hex:i")
    step("flash:r:after.bin:r")
    after = (folder / "after.bin").read_bytes()
    require(after[:len(code)] == code and before[32256:] == after[32256:], "Сверка после записи не пройдена")
    print("DEMO18 записана и сверена. Питание приводов пока оставьте выключенным.")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--device", type=Path)
    p.add_argument("--power-off", action="store_true")
    p.add_argument("--write", action="store_true")
    args = p.parse_args()
    if not args.device and not args.write:
        print("HEX OK", len(parse(IMAGE.read_text(encoding="ascii"))), SHA)
        return
    if not args.power_off or not args.device or not args.device.is_absolute():
        p.error("Нужны --device с полным путём к Uno и --power-off при опоре и снятом питании приводов")
    install(args.device, Path(time.strftime("backup-uno-%Y%m%d-%H%M%S")), args.write)


if __name__ == "__main__":
    main()
