import contextlib
import io
import os
from pathlib import Path
import select
import sys
import tempfile
import threading
import time
import unittest

import serial

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import record_angles


class FragmentedPort:
    def __init__(self, data):
        self.data = io.BytesIO(data)

    @property
    def in_waiting(self):
        return 4096

    def read(self, size):
        return self.data.read(min(size, 3))


class Device:
    """Independent serial peer using a real Linux pseudo-terminal."""
    def __init__(self, response):
        self.response = response
        self.commands = []
        self.master, self.slave = os.openpty()
        self.port = serial.Serial(os.ttyname(self.slave), 115200,
                                  timeout=0.01, write_timeout=1, exclusive=True)
        self.stopped = threading.Event()
        self.error = None
        self.thread = threading.Thread(target=self.run, daemon=True)

    def run(self):
        buffer = bytearray()
        try:
            while not self.stopped.is_set():
                ready, _, _ = select.select([self.master], [], [], 0.05)
                if not ready:
                    continue
                buffer.extend(os.read(self.master, 4096))
                while b'\n' in buffer:
                    raw, _, tail = buffer.partition(b'\n')
                    buffer = bytearray(tail)
                    command = raw.decode('ascii').strip()
                    self.commands.append(command)
                    if command == 'STOP':
                        os.write(self.master, b'OK STOP REQUEST\r\n')
                    elif command == 'MEASURE 1':
                        for offset in range(0, len(self.response), 7):
                            os.write(self.master, self.response[offset:offset + 7])
                    else:
                        os.write(self.master, b'ERR unknown_command\r\n')
        except Exception as error:
            self.error = error

    def __enter__(self):
        self.thread.start()
        return self

    def __exit__(self, *exc):
        self.stopped.set()
        self.thread.join(timeout=2)
        self.port.close()
        os.close(self.master)
        os.close(self.slave)
        if self.thread.is_alive():
            raise AssertionError('Serial peer did not stop')
        if self.error:
            raise self.error


class RecordAnglesTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.output = Path(self.tmp.name) / 'pomiary' / 'test.txt'

    def record(self, device):
        with contextlib.redirect_stdout(io.StringIO()):
            return record_angles.record(device.port, self.output, 1)

    def test_fragmented_lines_keep_pending_data(self):
        reader = record_angles.LineReader(FragmentedPort(
            b'OK READY\r\nMEASUREMENT 200000 90.00 0.1250\r\n'))
        deadline = time.monotonic() + 1
        self.assertEqual(reader.readline(deadline), 'OK READY')
        self.assertEqual(reader.readline(deadline), 'MEASUREMENT 200000 90.00 0.1250')

    def test_serial_session_and_three_txt_columns(self):
        response = (b'OK MEASURE 1\r\n'
                    b'SCOUT snr=12.0 matching=4 detected=1\r\n'
                    b'MEASUREMENT 200000 359.25 0.1250\r\n'
                    b'MEASUREMENT 750000 360.00 1.5000\r\n'
                    b'MEASUREMENT 1000000 1.00 2.0000\r\n'
                    b'OK STOP TIMEOUT\r\n')
        with Device(response) as device:
            self.assertEqual(self.record(device), 2)
            self.assertEqual(device.commands, ['STOP', 'MEASURE 1'])
        self.assertEqual(self.output.read_text().splitlines(), [
            'czas_s\tkat_deg\tblad_dopasowania_cm',
            '0.200000\t359.25\t0.1250',
            '0.750000\t0.00\t1.5000',
        ])

    def test_no_accepted_measurements_is_valid_empty_session(self):
        with Device(b'OK MEASURE 1\r\nOK STOP TIMEOUT\r\n') as device:
            self.assertEqual(self.record(device), 0)
        self.assertEqual(len(self.output.read_text().splitlines()), 1)

    def test_old_firmware_gets_actionable_error(self):
        with Device(b'ERR unknown_command\r\n') as device:
            with self.assertRaisesRegex(RuntimeError, 'aktualny profil'):
                self.record(device)
            self.assertEqual(device.commands[-1], 'STOP')
        self.assertFalse(self.output.exists())

    def test_wrong_profile_is_rejected(self):
        with Device(b'ERR localization_profile_required\r\n') as device:
            with self.assertRaisesRegex(RuntimeError, 'aktualny profil'):
                self.record(device)

    def test_reset_preserves_partial_file_and_stops_device(self):
        response = (b'OK MEASURE 1\r\nMEASUREMENT 200000 90.00 0.2500\r\n'
                    b'OK READY use START <seconds>\r\n')
        with Device(response) as device:
            with self.assertRaisesRegex(RuntimeError, 'ponownie'):
                self.record(device)
            self.assertEqual(device.commands[-1], 'STOP')
        self.assertEqual(len(self.output.read_text().splitlines()), 2)

    def test_clock_regression_is_rejected(self):
        response = (b'OK MEASURE 1\r\nMEASUREMENT 700000 90.00 0.2500\r\n'
                    b'MEASUREMENT 200000 91.00 0.3000\r\n')
        with Device(response) as device:
            with self.assertRaisesRegex(RuntimeError, 'cofnął'):
                self.record(device)

    def test_existing_file_is_not_overwritten(self):
        self.output.parent.mkdir()
        self.output.write_text('existing data')
        with self.assertRaises(FileExistsError):
            record_angles.record(None, self.output, 1)
        self.assertEqual(self.output.read_text(), 'existing data')

    def test_invalid_measurements_are_rejected(self):
        for line in ['MEASUREMENT -1 90 0.1', 'MEASUREMENT 1 nan 0.1',
                     'MEASUREMENT 1 361 0.1', 'MEASUREMENT 1 90 -1',
                     'MEASUREMENT 1 90 inf', 'MEASUREMENT 1 90',
                     'MEASUREMENT 1 x 0.1']:
            with self.subTest(line=line), self.assertRaises(RuntimeError):
                record_angles.parse_measurement(line)


if __name__ == '__main__':
    unittest.main()
