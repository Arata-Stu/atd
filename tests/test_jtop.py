"""jtop サービスとの版照合を、Jetson や実ソケットを使わずに検証する。"""

from contextlib import redirect_stderr, redirect_stdout
import io
from pathlib import Path
import runpy
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch


DOCKER = Path(__file__).resolve().parents[1] / "docker"
PIN = next(line.split("=", 1)[1] for line in (DOCKER / "jetson-stats.env").read_text().splitlines()
           if line.startswith("JETSON_STATS_VERSION="))
CHECK = runpy.run_path(str(DOCKER / "scripts/check-jtop.py"))["main"]
DIFFERENT_PATCH = f"{PIN.rsplit('.', 1)[0]}.999"


class JtopTests(unittest.TestCase):
    def check_versions(self, client_version, server_version, *, has_socket=True, has_stats=True):
        class Client:
            def _get_configuration(self):
                return {"version": server_version}

            def __enter__(self):
                self._get_configuration()
                return self

            def __exit__(self, *_):
                return False

            def ok(self):
                return has_stats

        module = SimpleNamespace(__version__=client_version, jtop=Client)
        output = io.StringIO()
        with patch.dict(sys.modules, {"jtop": module}), patch.object(Path, "is_socket", return_value=has_socket):
            with redirect_stdout(output), redirect_stderr(output):
                result = CHECK()
        return result, output.getvalue()

    def test_checks_exact_patch_version_on_client_and_server(self):
        for client, server, expected_status, message in (
            (PIN, PIN, 0, "接続を確認"),
            (DIFFERENT_PATCH, PIN, 1, f"クライアント {DIFFERENT_PATCH}"),
            (PIN, DIFFERENT_PATCH, 1, f"ホストサービス {DIFFERENT_PATCH}"),
        ):
            with self.subTest(client=client, server=server):
                status, output = self.check_versions(client, server)
                self.assertEqual(status, expected_status)
                self.assertIn(message, output)

    def test_requires_socket_and_statistics(self):
        for kwargs, message in (
            ({"has_socket": False}, "/run/jtop.sock"),
            ({"has_stats": False}, "統計を取得できません"),
        ):
            with self.subTest(**kwargs):
                status, output = self.check_versions(PIN, PIN, **kwargs)
                self.assertEqual(status, 1)
                self.assertIn(message, output)
