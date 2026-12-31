"""Run programs on the Nexys Video, one after another. Runs on the machine that has the board.

cases.json lists {"name", "bitstream", "elf", "kind"} and optionally "settle",
seconds to wait after programming; kind is "program" or "check". The bitstream
is loaded into the FPGA's volatile memory before every case, then the ELF is
uploaded through the boot service. For a program, the host times each
measurement from the start byte to the stop byte.
Writes results.json and one log per case to $COMPUTE_OUT.
"""
import json
import os
import struct
import subprocess
import sys
import time
from pathlib import Path

import uart_upload

# Override with BOARD_SERIAL_PORT when multiple FTDI boards are attached.
PORT = (
    os.environ.get('BOARD_SERIAL_PORT')
    or next((str(path) for path in sorted(Path('/dev/serial/by-id').glob('usb-FTDI_*'))), '/dev/ttyUSB0')
)
QUIET_LIMIT = 300  # seconds without output before a case is given up


def program_fpga(bitstream):
    """Load bitstream into the Nexys Video's volatile configuration memory."""
    result = subprocess.run(
        ['openFPGALoader', '-c', 'digilent_b', bitstream], capture_output=True, timeout=120, check=False
    )
    if result.returncode:
        raise RuntimeError(f'openFPGALoader exit {result.returncode}: {(result.stdout + result.stderr)[-300:]!r}')
    time.sleep(1)


def load(elf):
    """The upload image. The ELF's own header states the end of its RAM."""
    raw = Path(elf).read_bytes()
    offset = struct.unpack_from('<I', raw, struct.unpack_from('<I', raw, 28)[0] + 4)[0]
    base = struct.unpack_from('<I', raw, struct.unpack_from('<I', raw, 28)[0] + 8)[0]
    limit = struct.unpack_from('<I', raw, offset + 16)[0]
    return uart_upload.load_image(elf, base, limit - base)


def listen(port, log, finished):
    """Append output to log until finished(log); return the arrival time of each start and stop byte."""
    marks, last = [], time.monotonic()
    while not finished(log):
        data = port.read_some(timeout=1)
        arrived = time.monotonic()
        if data:
            marks += [(chr(byte), arrived) for byte in data if byte in b'<>']
            log += data
            last = arrived
        elif arrived - last > QUIET_LIMIT:
            raise TimeoutError(f'no output for {QUIET_LIMIT} s after {bytes(log[-80:])!r}')
    return marks


def main():
    """Program, upload and record every case listed in cases.json."""
    if not os.path.exists(PORT):
        sys.exit('the Nexys Video is not attached to this machine')
    if subprocess.run(['fuser', os.path.realpath(PORT)], capture_output=True, check=False).returncode == 0:
        sys.exit("the board's serial port is in use")
    out = Path(os.environ['COMPUTE_OUT'])
    out.mkdir(exist_ok=True)
    results = {}
    for case in json.loads(Path('cases.json').read_text()):
        name, result, log = case['name'], {}, bytearray()
        try:
            program_fpga(case['bitstream'])
            time.sleep(case.get('settle', 0))  # a DDR3 controller trains the memory before the boot service starts
            image = load(case['elf'])
            port = uart_upload.SerialPort(PORT, uart_upload.BOOT_SERVICE_BAUD)
            try:
                try:
                    port.connection.set_low_latency_mode(True)  # pyright: ignore[reportAttributeAccessIssue]
                except (AttributeError, OSError, ValueError):
                    pass
                uart_upload.upload(port, image)
                if case['kind'] == 'check':
                    listen(port, log, lambda text: b'BOARD CHECK PASS' in text or b'BOARD CHECK FAIL' in text)
                    result['pass'] = b'BOARD CHECK PASS' in log
                else:
                    marks = listen(port, log, lambda text: text.endswith(b'END\n'))
                    if [mark for mark, _ in marks] != ['<', '>'] * (len(marks) // 2):
                        raise ValueError('start and stop bytes are out of order')
                    result['host_seconds'] = [stop[1] - start[1] for start, stop in zip(marks[::2], marks[1::2])]
            finally:
                port.close()
        except Exception as error:  # noqa: BLE001 (one bad case must not lose the others)
            result['error'] = f'{type(error).__name__}: {error}'
        result['output'] = log.decode(errors='replace')
        results[name] = result
        (out / 'results.json').write_text(json.dumps(results, indent=1))
        print(name, result.get('error') or result.get('host_seconds') or result.get('pass'), flush=True)


if __name__ == '__main__':
    main()
