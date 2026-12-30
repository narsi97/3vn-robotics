#!/usr/bin/env python3
"""
What the two fetch scripts do when a server refuses them a file.

scripts/fetch_so101.sh and lab/fetch_lab.sh download with one function,
`fetch`, the same in both. Here it runs as they have it, with the real
curl, against a web server on this machine that answers as it is told to.

    python3 lab/test_fetch.py       (make lab-test runs it too)

On the host, where the scripts run, and not in lab-test's container, which
has neither bash nor curl. It needs those two and openssl, for the
server's certificate: the scripts take nothing but https.
"""

import http.server
import os
import pathlib
import re
import shutil
import ssl
import subprocess
import tempfile
import threading
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
SCRIPTS = [ROOT / 'scripts/fetch_so101.sh', ROOT / 'lab/fetch_lab.sh']
FETCH = re.compile(r'^fetch\(\) \{.*?^\}\n', re.MULTILINE | re.DOTALL)
FILE = b'solid arm\n' * 100

# Around the function, what the scripts have around it. The pauses are
# said and not slept.
SCRIPT = '''set -euo pipefail
sleep() { echo "paused $1"; }
%s
fetch "$1" "$2"
echo "the script goes on"
'''


class Answers(http.server.BaseHTTPRequestHandler):
    """The next of the server's `answers` to each request; the last one stays."""

    def do_GET(self):
        self.server.asked += 1
        answers = self.server.answers
        answer = answers.pop(0) if len(answers) > 1 else answers[0]
        self.send_response(200 if answer == 'cut short' else answer)
        self.send_header('Content-Length', str(len(FILE)))
        self.end_headers()
        self.wfile.write(FILE[:50] if answer == 'cut short' else FILE)

    def log_message(self, *args):
        pass


class Server(http.server.ThreadingHTTPServer):

    def handle_error(self, request, client_address):
        pass                        # curl hangs up on a refusal's body; that is not news


@unittest.skipUnless(all(map(shutil.which, ('bash', 'curl', 'openssl'))),
                     'needs bash, curl and openssl')
class TestFetch(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        folder = tempfile.TemporaryDirectory()
        cls.addClassCleanup(folder.cleanup)
        cls.folder = pathlib.Path(folder.name)
        cert, key = cls.folder / 'cert.pem', cls.folder / 'key.pem'
        subprocess.run(['openssl', 'req', '-x509', '-newkey', 'rsa:2048', '-nodes', '-days', '2',
                        '-subj', '/CN=localhost', '-addext', 'subjectAltName=IP:127.0.0.1',
                        '-keyout', key, '-out', cert], check=True, capture_output=True)
        tls = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        tls.load_cert_chain(cert, key)
        cls.server = Server(('127.0.0.1', 0), Answers)
        cls.server.socket = tls.wrap_socket(cls.server.socket, server_side=True)
        cls.addClassCleanup(cls.server.server_close)
        cls.addClassCleanup(cls.server.shutdown)
        threading.Thread(target=cls.server.serve_forever, daemon=True).start()
        cls.url = f'https://127.0.0.1:{cls.server.server_port}/arm.stl'
        cls.env = {'PATH': os.environ['PATH'], 'HOME': folder.name, 'CURL_CA_BUNDLE': str(cert)}

    def fetch(self, *answers, url=None):
        """Fetch one file the server answers for like this. The run, the pauses, the file."""
        self.server.answers, self.server.asked = list(answers), 0
        file = self.folder / 'arm.stl.part'
        file.unlink(missing_ok=True)
        run = subprocess.run(
            ['bash', '-c', SCRIPT % FETCH.search(SCRIPTS[0].read_text()).group(), 'fetch',
             url or self.url, file], env=self.env, capture_output=True, text=True, timeout=60)
        pauses = [int(p) for p in re.findall(r'^paused (\d+)$', run.stdout, re.MULTILINE)]
        return run, pauses, file.read_bytes() if file.exists() else None

    def assert_stopped(self, run):
        self.assertNotEqual(run.returncode, 0)
        self.assertNotIn('the script goes on', run.stdout)

    def test_both_scripts_have_it_and_download_with_nothing_else(self):
        texts = [script.read_text() for script in SCRIPTS]
        self.assertEqual(*(FETCH.search(text).group() for text in texts))
        for text in texts:
            self.assertEqual(re.findall(r'^[^#\n]*\bcurl\b.*', FETCH.sub('', text), re.M), [])

    def test_a_refused_file_is_asked_for_again(self):
        for refusal in (403, 429, 500, 503, 'cut short'):
            with self.subTest(refusal=refusal):
                run, pauses, file = self.fetch(refusal, refusal, 200)
                self.assertEqual(run.returncode, 0, run.stderr)
                self.assertEqual((self.server.asked, pauses), (3, [2, 4]))
                self.assertEqual(file, FILE)

    def test_it_gives_up_after_five_tries(self):
        run, pauses, file = self.fetch(503)
        self.assert_stopped(run)
        self.assertEqual((self.server.asked, pauses), (5, [2, 4, 8, 16]))
        self.assertIn('error: 503', run.stderr)
        self.assertIn(f'gave up after 5 tries: {self.url}', run.stderr)
        self.assertIsNone(file)

    def test_a_wrong_address_is_not_asked_for_again(self):
        run, pauses, file = self.fetch(404)
        self.assert_stopped(run)
        self.assertEqual((self.server.asked, pauses), (1, []))
        self.assertIn('error: 404', run.stderr)
        self.assertIn(f'no such file, so not asked for again: {self.url}', run.stderr)
        self.assertIsNone(file)

    def test_a_server_that_is_not_there_is_asked_for_again_too(self):
        run, pauses, _ = self.fetch(200, url='https://127.0.0.1:1/arm.stl')
        self.assert_stopped(run)
        self.assertEqual(pauses, [2, 4, 8, 16])
        self.assertIn('gave up after 5 tries', run.stderr)


if __name__ == '__main__':
    unittest.main(verbosity=1)
