#!/usr/bin/env python3
# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
The arm's serial port, served as a TCP port, on the host.

Docker Desktop on a Mac cannot hand a USB device to a container, so the
robot stack inside it cannot open /dev/cu.usbmodem... directly. This
runs on the Mac, opens the port, and passes bytes both ways, unchanged,
between it and one TCP client: the robot's FeetechSystemInterface with
its tcp transport, exactly as it talks to `make fake-bus`.

    python3 scripts/serial_relay.py                     # the first /dev/cu.usbmodem*
    python3 scripts/serial_relay.py /dev/cu.usbmodem... --listen 127.0.0.1:6560
    make robot TRANSPORT=tcp ENDPOINT=host.docker.internal:6560   # then, in the container

It listens on 127.0.0.1 only: a motor bus is not something to put on the
network (stage 5, who-can-reach-it), and Docker Desktop's
host.docker.internal reaches the Mac's loopback. One client at a time,
because two controllers on one bus would talk over each other: a second
connection is refused while the first is open.

It never writes anything of its own to the bus. When the client goes
away it stops passing bytes and waits for the next one; the servos keep
whatever they were last told, which is the bus's behaviour, not this
relay's.
"""

import argparse
import glob
import socket
import sys
import threading
import time

BAUD = 1_000_000
DEFAULT_LISTEN = '127.0.0.1:6560'


def first_port():
    patterns = ('/dev/cu.usbmodem*', '/dev/ttyACM*', '/dev/ttyUSB*')
    ports = sorted(p for pattern in patterns for p in glob.glob(pattern))
    return ports[0] if ports else None


def open_serial(port, baud=BAUD):
    try:
        import serial  # noqa: PLC0415
    except ImportError:
        sys.exit('This needs pyserial: .venv-host/bin/pip install pyserial')
    if '://' in port:                    # loop:// and friends, for the tests
        return serial.serial_for_url(port, baudrate=baud, timeout=0.002)
    return serial.Serial(port, baud, timeout=0.002)


def parse_listen(text):
    host, _, port = text.rpartition(':')
    if not host or not port.isdigit():
        raise ValueError(f'--listen wants HOST:PORT, not {text!r}')
    return host, int(port)


class Relay:
    """Pass bytes between one serial port and one TCP client at a time."""

    def __init__(self, ser, listen, log=print):
        self.ser, self.log = ser, log
        self.server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.server.bind(listen)
        self.server.listen(2)
        self.address = self.server.getsockname()
        self.stopping = threading.Event()
        self.busy = threading.Lock()
        self.clients = 0

    def serve_forever(self):
        while not self.stopping.is_set():
            try:
                conn, peer = self.server.accept()
            except OSError:
                return
            if not self.busy.acquire(blocking=False):
                self.log(f'  refused {peer[0]}:{peer[1]}: the bus already has a client')
                conn.close()
                continue
            threading.Thread(target=self._client, args=(conn, peer), daemon=True).start()

    def _client(self, conn, peer):
        self.clients += 1
        # The bus is request and reply, a few bytes each: wait for nothing.
        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.log(f'  client {peer[0]}:{peer[1]} connected')
        self.ser.reset_input_buffer()    # nothing stale from before it came
        counts = {'to_bus': 0, 'from_bus': 0}
        done = threading.Event()

        def bus_to_client():
            while not done.is_set():
                data = self.ser.read(self.ser.in_waiting or 1)
                if data:
                    try:
                        conn.sendall(data)
                    except OSError:
                        break
                    counts['from_bus'] += len(data)
            done.set()

        reader = threading.Thread(target=bus_to_client, daemon=True)
        reader.start()
        started = time.monotonic()
        try:
            while not done.is_set():
                data = conn.recv(4096)
                if not data:
                    break
                self.ser.write(data)
                counts['to_bus'] += len(data)
        except OSError:
            pass
        finally:
            done.set()
            reader.join(timeout=1)
            conn.close()
            self.busy.release()
            self.log(f'  client {peer[0]}:{peer[1]} left after '
                     f'{time.monotonic() - started:.1f} s: {counts["to_bus"]} bytes to the bus, '
                     f'{counts["from_bus"]} back')

    def close(self):
        self.stopping.set()
        self.server.close()


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    p.add_argument('port', nargs='?', help='serial device; default the first /dev/cu.usbmodem*')
    p.add_argument('--listen', default=DEFAULT_LISTEN,
                   help=f'HOST:PORT (default {DEFAULT_LISTEN})')
    p.add_argument('--baud', type=int, default=BAUD)
    a = p.parse_args(argv)
    sys.stdout.reconfigure(line_buffering=True)   # its log is read while it runs
    port = a.port or first_port()
    if not port:
        print('  FAIL  no serial device found. Is the servo board plugged in and powered?')
        return 1
    try:
        listen = parse_listen(a.listen)
    except ValueError as error:
        print(f'  FAIL  {error}')
        return 1
    if listen[0] not in ('127.0.0.1', 'localhost'):
        print(f'  note  listening on {listen[0]}, not loopback: anyone who can reach this '
              f'address can drive the arm.')
    ser = open_serial(port, a.baud)
    relay = Relay(ser, listen)
    print(f'  {port} at {a.baud} baud  <->  tcp {relay.address[0]}:{relay.address[1]}')
    print(f'  in the container:  make robot TRANSPORT=tcp '
          f'ENDPOINT=host.docker.internal:{relay.address[1]}')
    print('  Ctrl-C stops.')
    try:
        relay.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        relay.close()
        ser.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
