"""Regresiones del mando de pista. No abren USB ni SSH."""
import contextlib
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

from pista import run_round
from pista_uvm import Session, StraightTrial, measured_geometry, practice


def reading(side,color,conf=4):
    return f"TCS {side} C=471 R=181 G=173 B=111 -> {color} (conf {conf})"


class Port:
    def __init__(self, moving):
        self.commands = []
        self.responses = []
        self.moving = moving

    def write(self, data):
        cmd = data.decode().strip()
        self.commands.append(cmd)
        if cmd == "t":
            self.responses = [reading("IZQ","azul"),reading("DER","azul")]
        elif cmd.startswith("m "):
            self.responses = list(self.moving)
        elif cmd == "estado":
            self.responses = ["# Garra: SLOT3 canal B"]
        elif cmd == "p":
            self.responses = ["# PARADO"]
        else:
            self.responses = []

    def readline(self):
        return ((self.responses.pop(0)+"\n").encode() if self.responses else b"")


class PracticeTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.s = Session(Path(folder.name))
        self.enterContext(contextlib.redirect_stdout(io.StringIO()))

    def test_no_motion_without_margin_after_restarting_or_changing_claw(self):
        with self.assertRaises(ValueError):
            self.s.command("w 150")
        self.s.command("margen 80 25 12 2")
        self.s.command("w 200")
        self.assertEqual(self.s.free,73)
        self.s.command("cerrar 150")
        with self.assertRaises(ValueError):
            self.s.command("s 100")
        events = [json.loads(l) for l in self.s.journal.read_text(encoding="utf8").splitlines()]
        self.assertEqual([r["dato"] for r in events if r["evento"]=="TX" and r["dato"].startswith("m ")],["m 80 80 200"])

    def test_ronda_directa_usa_boton_y_cierra_aunque_se_aborte(self):
        for aborted in (False, True):
            with self.subTest(aborted=aborted), tempfile.TemporaryDirectory() as folder:
                with patch.object(Session, "command", return_value=False if aborted else None) as command:
                    self.assertEqual(practice(Path(folder), True, ronda=True), int(aborted))
                command.assert_called_once_with("ronda boton")
                journal = (Path(folder) / "bitacora.jsonl").read_text(encoding="utf-8")
                self.assertEqual(json.loads(journal)["evento"], "fin")

    def test_lanzador_copia_solo_su_sesion_si_la_ronda_aborta(self):
        folder = self.s.folder / "ronda"
        command = [sys.executable, "-c", "print('SESION RONDA 20261129-220000-123456'); raise SystemExit(1)"]
        with patch("pista.backup") as backup:
            self.assertEqual(run_round(command, "pi", folder, None), 1)
        backup.assert_called_once_with("pi", "20261129-220000-123456", folder)
        self.assertIn("SESION RONDA", (folder / "consola.txt").read_text(encoding="utf-8"))

    def test_invalid_or_insufficient_budget(self):
        for cmd in ("margen nan 20 10 1","margen 10 20 10 1","margen 50 0 10 1","w 999"):
            with self.assertRaises(ValueError):
                self.s.command(cmd)
        self.s.command("margen 15 20 10 1")
        with self.assertRaises(ValueError):
            self.s.command("w 200")

    def test_measured_geometry(self):
        camera = dict(ancho=640,alto=360)
        self.assertEqual(measured_geometry(["314","340:50","278:100","220:150"],camera)["cx_garra"],314)
        for invalid in (["640","340:50","278:100","220:150"],["310","220:50","278:100","340:150"]):
            with self.assertRaises(ValueError):
                measured_geometry(invalid,camera)

    def test_floor_stops_and_latches(self):
        for sample in (reading("DER","negro"),reading("IZQ","blanco"),reading("IZQ","azul",1.8),
                       "TCS DER ERROR",reading("DER","azul")+" SATURADO"):
            with self.subTest(sample=sample):
                self.s.port = Port([sample])
                now = iter(i*.01 for i in range(5000))
                with patch("pista_uvm.time.monotonic",side_effect=lambda:next(now)):
                    self.s.command("margen 80 20 10 1")
                    self.s.command("w 250")
                commands = self.s.port.commands
                self.assertEqual(commands[commands.index("m 80 80 250")+1],"p")
                self.assertEqual(self.s.free,0)

    def test_ronda_termina_lectura_previa_con_ambos_tcs(self):
        self.s.port = Port([])
        lines = [reading("IZQ", "blanco"), reading("IZQ", "blanco"),
                 reading("DER", "blanco"), reading("DER", "negro")]
        self.s.port.readline = Mock(side_effect=[line.encode() for line in lines])
        received = self.s.send("t", .34, floor_pair=True)
        self.assertEqual(received, lines[:3])
        self.assertEqual(self.s.port.readline.call_count, 3)

    def test_loss_of_tcs_stream(self):
        self.s.port = Port([])
        now = iter(i*.01 for i in range(5000))
        with patch("pista_uvm.time.monotonic",side_effect=lambda:next(now)):
            self.s.command("margen 80 20 10 1")
            self.s.command("w 750")
        self.assertEqual(self.s.free,0)

    def test_auto_propagates_stop_instead_of_advancing_to_next_phase(self):
        self.s.port = Port([reading("DER", "negro")])
        now = iter(i * .01 for i in range(5000))
        with patch("pista_uvm.time.monotonic", side_effect=lambda: next(now)):
            self.s.command("margen 80 20 10 1")
            with self.assertRaisesRegex(ValueError, "negro"):
                self.s.drive("m 80 80 200", 200, ("azul",))
        self.assertEqual(self.s.free, 0)
        self.assertEqual(self.s.port.commands[-1], "p")


class StraightTrialTests(unittest.TestCase):
    def setUp(self):
        self.session = Mock(spec=Session)
        self.session.free, self.session.reserve = 80, 10
        self.session.speed, self.session.coast = 20, 1
        self.session.camera.return_value = b"{}"
        self.trial = StraightTrial(self.session, "amarillo torre 150 12 65 260 5 7 1450 680 60 60 5".split())

    @staticmethod
    def state(left, right):
        return [f"# Encoders: izq={left} der={right}", "# Garra: SLOT3 canal B  sentido=1  abrir pwm=150"]

    def setup_run(self, final_right=80, target_floor="amarillo"):
        initial = [reading(side, "blanco") for side in ("IZQ", "DER")] * 2
        target = [reading(side, target_floor) for side in ("IZQ", "DER")] * 2
        self.session.stream.side_effect = [initial, initial, target]
        self.session.send.side_effect = [self.state(0, 0), [], ["# PARADO"], self.state(20, 20), [], ["# PARADO"]]
        self.session.drive.side_effect = [self.state(20, 20), self.state(50, 50), self.state(80, final_right)]
        self.trial.near_piece = Mock(side_effect=[False, True])

    def test_cycle_waits_for_both_wheels_and_target_floor(self):
        self.setup_run()
        self.trial.run()
        commands = [entry.args[0] for entry in self.session.send.call_args_list]
        self.assertEqual(commands, ["estado", "gm -150 1450", "p", "estado", "gm 150 680", "p"])
        self.assertEqual(self.session.drive.call_count, 3)

    def test_release_blocked_by_wrong_floor_or_one_lagging_wheel(self):
        for right, color in ((80, "blanco"), (65, "amarillo")):
            with self.subTest(right=right, color=color):
                self.session.reset_mock()
                self.setup_run(final_right=right, target_floor=color)
                with self.assertRaises(ValueError):
                    self.trial.run()
                self.assertNotIn("gm 150 680", [entry.args[0] for entry in self.session.send.call_args_list])

    def test_camera_and_echo_must_agree_before_closing(self):
        detection = {"tipo": "vision", "found": 1, "modo": "TORRE_REC", "color": "TORRE_REC",
                     "ex": 2, "ey": 265, "confianza": 80}
        items = [dict(detection, t_epoch=t) for t in (1.1, 1.2)]
        self.session.camera.return_value = json.dumps({"items": items})
        for echo, expected in (("6.0", True), ("9.0", None)):
            self.session.send.return_value = [f"# Ultrasonico (P7): {echo} cm"]
            with patch("pista_uvm.time.time", side_effect=[1, 2, 2]):
                if expected is None:
                    with self.assertRaisesRegex(ValueError, "distancia de cierre"):
                        self.trial.near_piece()
                else:
                    self.assertTrue(self.trial.near_piece())


if __name__ == "__main__":
    unittest.main()
