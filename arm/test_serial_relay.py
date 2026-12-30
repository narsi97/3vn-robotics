#!/usr/bin/env python3
"""
serial_relay.py against pyserial's loop:// port, which echoes what is
written to it: what goes in over TCP must come back unchanged, and a
second client must be turned away while the first holds the bus. Then
against a pseudo-terminal, which pyserial opens as it opens the board
itself: how the relay ends when its port is closed, or pulled out.
"""

import os
import pathlib
import select
import socket
import struct
import sys
import threading
import time
import unittest
from unittest import mock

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


class RelayCase(unittest.TestCase):
    """A relay, none of whose threads may die. One that does prints a
    traceback and fails no test by itself (and if it is still printing when
    Python exits, that aborts the run: CI, 2026-12-28), so it is caught."""

    def setUp(self):
        self.crashes = []
        hook = mock.patch.object(threading, 'excepthook', lambda a: self.crashes.append(
            f'{a.thread.name}: {a.exc_type.__name__}: {a.exc_value}'))
        hook.start()
        self.addCleanup(hook.stop)

    def serve(self, ser):
        self.ser, self.logs = ser, []
        self.relay = sr.Relay(self.ser, ('127.0.0.1', 0), log=self.logs.append)
        threading.Thread(target=self.relay.serve_forever, daemon=True).start()

    def tearDown(self):
        self.relay.close()
        self.ser.close()
        self.assertEqual(self.crashes, [])

    def connect(self):
        return socket.create_connection(self.relay.address, timeout=2)

    def wait_for_the_bus(self, clients=0):
        """Until this many clients have had it, and the last has let go."""
        for _ in range(50):
            if self.relay.clients >= clients and not self.relay.busy.locked():
                break
            time.sleep(0.02)

    def said(self, word):
        return sum(word in line for line in self.logs)


@unittest.skipUnless(HAVE_SERIAL, 'needs pyserial')
class TestRelay(RelayCase):

    def setUp(self):
        super().setUp()
        self.serve(sr.open_serial('loop://'))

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
        self.wait_for_the_bus()
        with self.connect() as second:
            second.sendall(b'b')
            self.assertEqual(collect(second, 1), b'b')

    def test_a_client_that_resets_at_once_does_not_keep_the_bus(self):
        first = self.connect()
        first.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER, struct.pack('ii', 1, 0))
        first.close()                                          # a reset, not a goodbye
        self.wait_for_the_bus(clients=1)
        with self.connect() as second:
            second.sendall(b'b')
            self.assertEqual(collect(second, 1), b'b')


@unittest.skipUnless(HAVE_SERIAL and hasattr(os, 'openpty'), 'needs pyserial and a pty')
class TestRelayOnADevice(RelayCase):
    """How it ends, with a client still there. Not on loop://, which raises
    PortNotOpenError once closed: a device raises whatever its dead
    descriptor gives, and that is what the real board does."""

    def setUp(self):
        super().setUp()
        self.board, device = os.openpty()
        self.addCleanup(self.unplug)
        self.serve(sr.open_serial(os.ttyname(device), baud=115200))
        os.close(device)                                       # the relay's own is the only one
        self.client = self.connect()
        self.addCleanup(self.client.close)
        self.client.sendall(b'a')
        self.assertTrue(select.select([self.board], [], [], 2)[0], 'nothing reached the port')

    def unplug(self):
        if self.board is not None:
            os.close(self.board)
            self.board = None

    def test_closed_on_purpose_it_ends_quietly(self):
        self.relay.close()
        self.ser.close()
        self.assertEqual(self.client.recv(1), b'')             # told, not left waiting
        time.sleep(0.05)                                       # for a thread still reading to trip
        self.assertEqual(self.crashes, [])
        self.assertEqual(self.said('FAIL'), 0, self.logs)

    def test_pulled_out_it_says_so_once_and_hangs_up(self):
        self.unplug()
        self.assertEqual(self.client.recv(1), b'')
        self.wait_for_the_bus()
        self.assertEqual(self.said('FAIL'), 1, self.logs)
        with self.connect() as second:                         # and to the next one too
            self.assertEqual(second.recv(1), b'')
        self.wait_for_the_bus()
        self.assertEqual(self.said('FAIL'), 2, self.logs)
        self.assertEqual(self.said('refused'), 0, self.logs)


class TestArguments(unittest.TestCase):

    def test_listen_is_host_and_port(self):
        self.assertEqual(sr.parse_listen('127.0.0.1:6560'), ('127.0.0.1', 6560))
        for bad in ('6560', 'localhost:', ':6560', 'host:port'):
            with self.assertRaises(ValueError):
                sr.parse_listen(bad)


if __name__ == '__main__':
    unittest.main(verbosity=1)
