#!/usr/bin/env python3
"""Conectar, cargar o reiniciar el WBA55 con una sesion de CubeProgrammer por accion."""
import argparse
from pathlib import Path
import re
import subprocess
import sys

EXPECTED_DEVICE_ID = 0x492
ANSI = re.compile(r"\x1b\[[0-?]*[ -/]*[@-~]")


def parse_device_id(output):
    match = re.search(r"Device\s+ID\s*:\s*0x([0-9a-fA-F]+)", ANSI.sub("", output), re.I)
    return int(match.group(1), 16) if match else None


def verify_target(programmer, connection):
    result = subprocess.run([programmer, "-c", *connection], stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, text=True)
    print(result.stdout, end="", flush=True)
    if result.returncode:
        raise RuntimeError("No se pudo conectar por SWD; no se escribio firmware.")
    device_id = parse_device_id(result.stdout)
    if device_id != EXPECTED_DEVICE_ID:
        detected = f"0x{device_id:03X}" if device_id is not None else "no identificado"
        raise RuntimeError(f"Dispositivo {detected}: se esperaba la familia WBA52/WBA54/WBA55 (0x492). "
                           "Este proyecto es para el STM32WBA55 de la PCB; no se escribio firmware.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--programmer", required=True)
    parser.add_argument("--freq", type=int, default=1000)
    parser.add_argument("--mode", choices=["NORMAL", "UR", "HOTPLUG"], default="NORMAL")
    parser.add_argument("--reset", choices=["SWrst", "HWrst", "Crst"], default="SWrst")
    parser.add_argument("--serial")
    parser.add_argument("action", choices=["connect", "flash", "run"])
    parser.add_argument("images", nargs="*")
    args = parser.parse_args()
    if args.mode == "UR" and args.reset != "HWrst":
        parser.error("CONNECT_MODE=UR requiere RESET=HWrst y el cable NRST.")
    if args.freq <= 0:
        parser.error("SWD_FREQ debe ser positivo.")
    if args.action == "flash" and not args.images:
        parser.error("Falta el ELF que se desea cargar.")
    for image in args.images:
        if not Path(image).is_file():
            parser.error("No existe el firmware: " + image)
    connection = ["port=SWD", f"freq={args.freq}", f"mode={args.mode}", f"reset={args.reset}"]
    if args.serial:
        connection.append("sn=" + args.serial)
    if args.action == "connect":
        try:
            verify_target(args.programmer, connection)
        except (RuntimeError, OSError) as exc:
            print(str(exc), file=sys.stderr)
            return 1
        return 0
    # Cargar y reiniciar en la misma sesion; no abrir otra conexion previa.
    # La comprobacion del ID de familia se conserva en la accion connect.
    command = [args.programmer, "-c", *connection]
    if args.action == "flash":
        for image in args.images:
            command.extend(["-w", image, "-v"])
    command.append("-rst")
    try:
        return subprocess.run(command).returncode
    except OSError as exc:
        print("No se pudo ejecutar CubeProgrammer: " + str(exc), file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
