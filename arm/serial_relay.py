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

    python3 arm/serial_relay.py                     # the first board found
    python3 arm/serial_relay.py /dev/cu.usbmodem... --listen 127.0.0.1:6560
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

If the port itself fails, a cable pulled out while the robot runs, it
says so and hangs up, so the robot sees the bus go rather than fall
silent. Ctrl-C lets go of the port before closing it.
"""

import argparse
import pathlib
import socket
import sys
import threading
import time

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import servo_ids as si  # noqa: E402  (find_ports)

BAUD = 1_000_000
DEFAULT_LISTEN = '127.0.0.1:6560'


def first_port():
    ports = si.find_ports()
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


def receive(conn):
    """The client's next bytes; none once it has left, however it left."""
    try:
        return conn.recv(4096)
    except OSError:
        return b''


def hang_up(conn):
    """End the connection, which also wakes a receive() waiting on it."""
    try:
        conn.shutdown(socket.SHUT_RDWR)
    except OSError:
        pass                             # the client was first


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
        """The bus is this client's until it leaves, and is given back however it does."""
        try:
            self._pass_bytes(conn, peer)
        finally:
            conn.close()
            self.busy.release()          # last: close() waits for it

    def _pass_bytes(self, conn, peer):
        self.clients += 1
        try:
            # The bus is request and reply, a few bytes each: wait for nothing.
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except OSError:
            return                       # it has left already, which macOS says here
        self.log(f'  client {peer[0]}:{peer[1]} connected')
        counts = {'to_bus': 0, 'from_bus': 0}
        done = threading.Event()
        # What the port raised, if it failed: a SerialException, an OSError or
        # a termios.error, depending on the call that found out. The client's
        # own errors are dealt with where they happen, and are no fault.
        faults = []

        def bus_to_client():
            try:
                while not (done.is_set() or self.stopping.is_set()):
                    data = self.ser.read(self.ser.in_waiting or 1)
                    if data:
                        try:
                            conn.sendall(data)
                        except OSError:
                            break
                        counts['from_bus'] += len(data)
            except Exception as error:
                faults.append(error)
            finally:
                done.set()
                hang_up(conn)

        reader = threading.Thread(target=bus_to_client, daemon=True)
        started = time.monotonic()
        try:
            self.ser.reset_input_buffer()    # nothing stale from before it came
            reader.start()
            while not done.is_set():
                data = receive(conn)
                if not data:
                    break
                self.ser.write(data)
                counts['to_bus'] += len(data)
        except Exception as error:
            faults.append(error)
        finally:
            done.set()
            if reader.is_alive():
                reader.join(timeout=1)
            if faults and not self.stopping.is_set():
                self.log(f'  FAIL  the serial port stopped working: {faults[0]}\n'
                         f'        If its cable came out, plug it back in and start this again.')
            self.log(f'  client {peer[0]}:{peer[1]} left after '
                     f'{time.monotonic() - started:.1f} s: {counts["to_bus"]} bytes to the bus, '
                     f'{counts["from_bus"]} back')

    def close(self):
        """
        Stop, and let go of the port: once this returns nothing here uses
        it, and whoever opened it can close it. Closing it under a thread
        that still reads it would look, to that thread, like a lost cable.
        """
        if self.stopping.is_set():
            return
        self.stopping.set()
        self.server.close()
        # A client holds this until both its threads are done with the port.
        # Not given back: nobody after this gets a port about to be closed.
        self.busy.acquire(timeout=2)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    p.add_argument('port', nargs='?', help='serial device; default the first board plugged in')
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
