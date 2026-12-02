#!/usr/bin/env python3
"""Zapis czasu, kąta i błędu dopasowania modelu z ESP32 do pliku TXT."""
import argparse
from datetime import datetime
import math
from pathlib import Path
import sys
import time
from zoneinfo import ZoneInfo

import serial


class LineReader:
    def __init__(self, port):
        self.port = port
        self.buffer = bytearray()

    def readline(self, deadline):
        while time.monotonic() < deadline:
            end = self.buffer.find(b'\n')
            if end >= 0:
                raw = bytes(self.buffer[:end]).rstrip(b'\r')
                del self.buffer[:end + 1]
                try:
                    return raw.decode('ascii')
                except UnicodeDecodeError as error:
                    raise RuntimeError('Odebrano dane binarne. Wgraj profil lokalizacji.') from error
            if len(self.buffer) > 4096:
                raise RuntimeError('Nieprawidłowy strumień. Wgraj profil lokalizacji.')
            size = max(1, min(self.port.in_waiting, 4096))
            self.buffer.extend(self.port.read(size))
        return None


def send_command(port, command):
    port.write((command + '\n').encode('ascii'))
    port.flush()


def check_device_error(line):
    if not line.startswith('ERR '):
        return
    if line in ('ERR unknown_command', 'ERR localization_profile_required'):
        raise RuntimeError('Wgraj aktualny profil esp32-s3-devkitc-1; wymagane jest polecenie MEASURE.')
    raise RuntimeError('ESP32: ' + line)


def wait_reply(reader, prefix, timeout=5):
    deadline = time.monotonic() + timeout
    while True:
        line = reader.readline(deadline)
        if line is None:
            raise RuntimeError(f'ESP32 nie odpowiedział: {prefix}. Sprawdź USB i firmware.')
        check_device_error(line)
        if line.startswith(prefix):
            return line


def parse_measurement(line):
    fields = line.split()
    if len(fields) != 4 or fields[0] != 'MEASUREMENT':
        raise RuntimeError(f'Nieprawidłowy pomiar: {line!r}')
    try:
        elapsed_us = int(fields[1])
        angle = float(fields[2])
        residual_cm = float(fields[3])
    except ValueError as error:
        raise RuntimeError(f'Nieprawidłowe liczby w pomiarze: {line!r}') from error
    if (elapsed_us < 0 or not math.isfinite(angle) or not 0 <= angle <= 360
            or not math.isfinite(residual_cm) or residual_cm < 0):
        raise RuntimeError(f'Pomiar poza zakresem: {line!r}')
    return elapsed_us, angle % 360.0, residual_cm


def record(port, output, seconds):
    """Record one finite MEASURE session. Device times are relative to its start."""
    output = Path(output)
    if output.exists():
        raise FileExistsError(f'Plik już istnieje: {output}')
    output.parent.mkdir(parents=True, exist_ok=True)
    reader = LineReader(port)
    send_command(port, 'STOP')
    wait_reply(reader, 'OK STOP ')
    reader.buffer.clear()
    port.reset_input_buffer()

    running = True
    count = 0
    try:
        send_command(port, f'MEASURE {seconds}')
        reply = wait_reply(reader, 'OK MEASURE ')
        if reply != f'OK MEASURE {seconds}':
            raise RuntimeError(f'ESP32 potwierdził inny czas pomiaru: {reply}')
        deadline = time.monotonic() + seconds + 5
        last_elapsed_us = -1
        with output.open('x', encoding='utf-8', newline='') as file:
            file.write('czas_s\tkat_deg\tblad_dopasowania_cm\n')
            file.flush()
            print(f'Zbieram pomiary przez {seconds} s: {output}', flush=True)
            while True:
                line = reader.readline(deadline)
                if line is None:
                    raise RuntimeError('Brak potwierdzenia zakończenia pomiaru z ESP32.')
                check_device_error(line)
                if line == 'OK STOP TIMEOUT':
                    running = False
                    break
                if line.startswith('OK STOP'):
                    running = False
                    raise RuntimeError('ESP32 zatrzymał pomiar przed upływem zadanego czasu.')
                if line.startswith(('OK READY', 'ESP-ROM:')):
                    raise RuntimeError('ESP32 uruchomił się ponownie podczas pomiaru.')
                if line.startswith('ANGLE '):
                    raise RuntimeError('Odebrano zwykły ANGLE. Wgraj aktualny firmware z MEASURE.')
                if not line.startswith('MEASUREMENT'):
                    continue  # E.g. SCOUT diagnostics in the motion-scout profile.
                elapsed_us, angle, residual_cm = parse_measurement(line)
                if elapsed_us < last_elapsed_us:
                    raise RuntimeError('Czas pomiaru cofnął się; sesja została przerwana.')
                last_elapsed_us = elapsed_us
                if elapsed_us >= seconds * 1_000_000:
                    continue
                file.write(f'{elapsed_us / 1_000_000:.6f}\t{angle:.2f}\t{residual_cm:.4f}\n')
                file.flush()
                count += 1
    finally:
        if running:
            try:
                send_command(port, 'STOP')
                wait_reply(reader, 'OK STOP ', timeout=2)
            except (serial.SerialException, RuntimeError, OSError) as error:
                print(f'Zatrzymanie ESP32: {error}', file=sys.stderr)
    print(f'Zapisano {count} pomiarów: {output.resolve()}')
    if count == 0:
        print('Brak pomiarów zaakceptowanych przez filtry lokalizacji.')
    return count


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default='/dev/ttyACM0')
    parser.add_argument('--seconds', type=int, default=30)
    parser.add_argument('--output', type=Path,
                        default=Path('pomiary') / datetime.now(ZoneInfo('Europe/Warsaw')).strftime('%Y%m%d_%H%M%S_%f.txt'))
    args = parser.parse_args()
    if not 1 <= args.seconds <= 300:
        parser.error('--seconds musi być liczbą całkowitą w zakresie 1–300')
    if args.output.exists():
        parser.error(f'Plik już istnieje: {args.output}. Wybierz inny --output.')
    try:
        with serial.Serial(args.port, 115200, timeout=0.2, write_timeout=3, exclusive=True) as port:
            time.sleep(1)
            record(port, args.output, args.seconds)
    except (serial.SerialException, RuntimeError, OSError, KeyboardInterrupt) as error:
        message = str(error) or 'Przerwano pomiar.'
        if args.output.exists():
            message += f'\nPlik częściowy: {args.output.resolve()}'
        raise SystemExit(message)


if __name__ == '__main__':
    main()
