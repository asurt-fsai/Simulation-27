"""Regression tests for interrupted release downloads."""
import hashlib
from http.server import BaseHTTPRequestHandler, HTTPServer
import io
from pathlib import Path
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from urllib.error import HTTPError, URLError

import asurt_update as updater


class Response(io.BytesIO):
    def __init__(self, data, status=200, headers=None, fail=False):
        super().__init__(data)
        self.status = status
        self.headers = headers or {}
        self.fail = fail

    def read1(self, size):
        result = self.read(size)
        if not result and self.fail:
            raise TimeoutError("The read operation timed out")
        return result


class ResumableDownloadTest(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.cache = Path(self.directory.name)
        self.payload = b"0123456789"
        self.asset = {"file": "archive.tar.gz", "sha256": hashlib.sha256(self.payload).hexdigest(),
                      "bytes": len(self.payload)}
        self.args = SimpleNamespace(manifest="https://example.org/manifest.json",
                                    tag="testing-84", repository="test/repo", github_cli=False)
        self.target = self.cache / (self.asset["sha256"] + "-" + self.asset["file"])
        self.partial = self.target.with_name(self.target.name + ".part")
        sleeper = patch("asurt_update.time.sleep")
        sleeper.start()
        self.addCleanup(sleeper.stop)

    def fetch(self):
        return updater.fetch(self.asset, self.args, self.cache)

    def test_timeout_at_99_percent_resumes_remaining_byte(self):
        self.payload = bytes(range(100))
        self.asset.update(sha256=hashlib.sha256(self.payload).hexdigest(), bytes=100)
        self.target = self.cache / (self.asset["sha256"] + "-" + self.asset["file"])
        self.partial = self.target.with_name(self.target.name + ".part")
        with patch("asurt_update.urlopen", side_effect=[
            Response(self.payload[:99], fail=True),
            Response(self.payload[99:], 206, {"Content-Range": "bytes 99-99/100"}),
        ]) as request:
            self.assertEqual(self.fetch().read_bytes(), self.payload)
        self.assertEqual(request.call_args_list[1].args[0].get_header("Range"), "bytes=99-")
        self.assertFalse(self.partial.exists())

    def test_retries_exhausted_then_new_run_resumes(self):
        with patch("asurt_update.urlopen", side_effect=[
            Response(self.payload[:9], fail=True), *[URLError("offline")] * 5,
        ]):
            with self.assertRaises(RuntimeError):
                self.fetch()
        self.assertEqual(self.partial.read_bytes(), self.payload[:9])
        self.assertFalse(self.target.exists())
        with patch("asurt_update.urlopen", return_value=Response(
                self.payload[9:], 206, {"Content-Range": "bytes 9-9/10"})) as request:
            self.assertEqual(self.fetch().read_bytes(), self.payload)
            self.assertEqual(request.call_args.args[0].get_header("Range"), "bytes=9-")

    def test_server_ignores_range_and_replaces_partial(self):
        self.partial.write_bytes(self.payload[:7])
        with patch("asurt_update.urlopen", return_value=Response(self.payload)):
            self.assertEqual(self.fetch().read_bytes(), self.payload)

    def test_invalid_range_restarts_without_appending(self):
        self.partial.write_bytes(self.payload[:7])
        with patch("asurt_update.urlopen", side_effect=[
            Response(b"6789", 206, {"Content-Range": "bytes 6-9/10"}),
            Response(self.payload),
        ]) as request:
            self.assertEqual(self.fetch().read_bytes(), self.payload)
            self.assertIsNone(request.call_args.args[0].get_header("Range"))

    def test_corrupt_partial_restarts_after_checksum_mismatch(self):
        self.partial.write_bytes(b"xxxxxxx")
        with patch("asurt_update.urlopen", side_effect=[
            Response(self.payload[7:], 206, {"Content-Range": "bytes 7-9/10"}),
            Response(self.payload),
        ]) as request:
            self.assertEqual(self.fetch().read_bytes(), self.payload)
            self.assertIsNone(request.call_args.args[0].get_header("Range"))

    def test_completed_partial_is_reused_without_network(self):
        self.partial.write_bytes(self.payload)
        with patch("asurt_update.urlopen", side_effect=AssertionError("unexpected network")):
            self.assertEqual(self.fetch().read_bytes(), self.payload)

    def test_early_eof_resumes(self):
        with patch("asurt_update.urlopen", side_effect=[
            Response(self.payload[:8]),
            Response(self.payload[8:], 206, {"Content-Range": "bytes 8-9/10"}),
        ]) as request:
            self.assertEqual(self.fetch().read_bytes(), self.payload)
            self.assertEqual(request.call_args.args[0].get_header("Range"), "bytes=8-")

    def test_range_not_satisfiable_restarts(self):
        self.partial.write_bytes(self.payload[:8])
        with patch("asurt_update.urlopen", side_effect=[
            HTTPError("https://example.org", 416, "range", {}, None),
            Response(self.payload),
        ]) as request:
            self.assertEqual(self.fetch().read_bytes(), self.payload)
            self.assertIsNone(request.call_args.args[0].get_header("Range"))

    def test_permanent_http_error_is_not_retried(self):
        with patch("asurt_update.urlopen", side_effect=HTTPError(
                "https://example.org", 404, "not found", {}, None)) as request:
            with self.assertRaises(HTTPError):
                self.fetch()
            self.assertEqual(request.call_count, 1)

    def test_actual_http_connection_closes_then_resumes(self):
        payload = self.payload
        requests = []

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                byte_range = self.headers.get("Range")
                requests.append(byte_range)
                if byte_range is None:
                    self.send_response(200)
                    self.send_header("Content-Length", str(len(payload)))
                    self.end_headers()
                    self.wfile.write(payload[:9])
                    self.close_connection = True
                else:
                    self.send_response(206)
                    self.send_header("Content-Length", "1")
                    self.send_header("Content-Range", "bytes 9-9/10")
                    self.end_headers()
                    self.wfile.write(payload[9:])

            def log_message(self, *args):
                pass

        with HTTPServer(("127.0.0.1", 0), Handler) as server:
            thread = threading.Thread(target=server.serve_forever, daemon=True)
            thread.start()
            try:
                updater.download_https(f"http://127.0.0.1:{server.server_port}/archive",
                                       self.partial, self.asset["sha256"], len(payload))
            finally:
                server.shutdown()
                thread.join()
        self.assertEqual(requests, [None, "bytes=9-"])
        self.assertEqual(self.partial.read_bytes(), payload)
