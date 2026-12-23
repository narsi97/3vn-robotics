#!/usr/bin/env python3
"""
serial_relay.py against pyserial's loop:// port, which echoes what is
written to it: what goes in over TCP must come back unchanged, and a
second client must be turned away while the first holds the bus.
"""

import pathlib
import socket
import sys
import threading
import time
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import serial_relay as sr  # noqa: E402

try:
    import serial  # noqa: F401
    HAVE_SERIAL = True
except ImportError:
    HAVE_SERIAL = False


def collect(sock, size, seconds=2.0):
    data, end = b'', time.monotonic() + seconds
    sock.settimeout(0.05)
    while len(data) < size and time.monotonic() < end:
        try:
            data += sock.recv(4096)
        except socket.timeout:
            pass
    return data


@unittest.skipUnless(HAVE_SERIAL, 'needs pyserial')
class TestRelay(unittest.TestCase):

    def setUp(self):
        self.ser = sr.open_serial('loop://')
        self.logs = []
        self.relay = sr.Relay(self.ser, ('127.0.0.1', 0), log=self.logs.append)
        threading.Thread(target=self.relay.serve_forever, daemon=True).start()

    def tearDown(self):
        self.relay.close()
        self.ser.close()

    def connect(self):
        return socket.create_connection(self.relay.address, timeout=2)

    def test_bytes_cross_unchanged_both_ways(self):
        packet = bytes([0xFF, 0xFF, 1, 4, 2, 56, 2, 0xBE])   # read position, id 1
        with self.connect() as c:
            c.sendall(packet)
            self.assertEqual(collect(c, len(packet)), packet)

    def test_a_second_client_is_refused_while_the_first_holds_the_bus(self):
        with self.connect() as first:
            first.sendall(b'\x01')
            collect(first, 1)
            with self.connect() as second:
                second.settimeout(1)
                self.assertEqual(second.recv(1), b'')          # closed at once
            self.assertTrue(any('refused' in line for line in self.logs))
            first.sendall(b'\x02')                             # the first is untouched
            self.assertEqual(collect(first, 1), b'\x02')

    def test_the_next_client_gets_the_bus_when_the_first_leaves(self):
        with self.connect() as first:
            first.sendall(b'a')
            collect(first, 1)
        for _ in range(50):                                    # its thread lets go
            if not self.relay.busy.locked():
                break
            time.sleep(0.02)
        with self.connect() as second:
            second.sendall(b'b')
            self.assertEqual(collect(second, 1), b'b')


class TestArguments(unittest.TestCase):

    def test_listen_is_host_and_port(self):
        self.assertEqual(sr.parse_listen('127.0.0.1:6560'), ('127.0.0.1', 6560))
        for bad in ('6560', 'localhost:', ':6560', 'host:port'):
            with self.assertRaises(ValueError):
                sr.parse_listen(bad)


if __name__ == '__main__':
    unittest.main(verbosity=1)
