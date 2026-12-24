import os
import unittest
from unittest.mock import patch

from backend.app import app, main, manager


class StartupTests(unittest.TestCase):
    def check_startup(self, env, host, port):
        with patch.dict(os.environ, env, clear=True), patch.object(manager, "start"), \
                patch.object(app, "run") as run, patch("builtins.print") as output:
            main()
            run.assert_called_once_with(host=host, port=port, threaded=True)
            self.assertIn(f"{host}:{port}", output.call_args_list[0].args[0])

    def test_loopback_by_default(self):
        self.check_startup({}, "127.0.0.1", 5050)

    def test_explicit_network_binding(self):
        for host in ("192.168.1.20", "0.0.0.0"):
            with self.subTest(host=host):
                self.check_startup({"BOAT_HOST": host, "PORT": "5060"}, host, 5060)

    def test_invalid_host_stops_before_startup(self):
        for host in ("", " ", "0", "*", "300.0.0.1", "0.0.0.0 "):
            with self.subTest(host=host), patch.dict(os.environ, BOAT_HOST=host), \
                    patch.object(manager, "start") as start, patch.object(app, "run") as run:
                with self.assertRaisesRegex(SystemExit, "BOAT_HOST"):
                    main()
                start.assert_not_called()
                run.assert_not_called()
