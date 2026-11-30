"""Pruebas de validación de competencia UVM 2026 (prioridades 1–4 + imágenes reales)."""
import json
import math
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np

from pista_uvm import Session
import ronda_autonoma
from ronda_uvm import ButtonStop, ENTRY_DEPTH_CM, PIECES, Round, View, _wrap_deg

ROOT = Path(__file__).resolve().parents[1]
SESION_REAL = ROOT / "sesiones/pista-oficial/ronda-20261130-033444-953502/20261130-033458-453075"
PI_CFG = json.loads((SESION_REAL / "vision-antes.json").read_bytes()) if (SESION_REAL / "vision-antes.json").exists() else json.loads((ROOT / "vision/config.json").read_bytes())

BGR = dict(blanco=(230, 230, 230), rojo=(20, 20, 225), azul=(180, 60, 25),
           amarillo=(20, 210, 220), verde=(55, 180, 40), negro=(10, 10, 10))


def make_seam_frame(color, side="center", *, border_box=None, piece=None, piece_y=228):
    """Genera un cuadro 640×360 con unión blanco/color realista y opcionalmente marco o pieza."""
    frame = np.full((360, 640, 3), BGR["blanco"], np.uint8)
    if side == "center":
        frame[0:105, 120:520] = BGR[color]
    elif side == "left":
        frame[0:160, 0:220] = BGR[color]
    elif side == "right":
        frame[0:160, 420:640] = BGR[color]
    if border_box is not None:
        x0, y0, x1, y1 = border_box
        cv2.rectangle(frame, (x0, y0), (x1, y1), BGR["negro"], -1)
    if piece is not None:
        cv2.rectangle(frame, (265, piece_y), (375, min(359, piece_y + 92)), BGR[piece], -1)
        cv2.ellipse(frame, (320, piece_y + 18), (44, 14), 0, 0, 360, (190, 190, 190), 2)
        cv2.line(frame, (275, min(354, piece_y + 72)), (365, min(354, piece_y + 72)), (70, 70, 70), 3)
    return frame


class CompetenciaTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.s = Session(Path(self.tmp.name), Mock())
        self.s.log = Mock()
        self.r = Round(self.s)
        self.r.cfg = PI_CFG
        self.r.deadline = time.monotonic() + 300
        self.r.open_ms = self.r.close_ms = 80
        self.r.lookahead = 15

    # ---- Prioridad 1: Autonomía, botón y paro enclavado ----

    def test_megapi_sketch_contiene_enclavamiento_y_primitivas(self):
        ino = (ROOT / "uvm/megapi/prueba_componentes/prueba_componentes.ino").read_text(encoding="utf-8")
        self.assertIn("#define EE_MAGIC   0x5A17", ino)
        self.assertIn("#define EE_VERSION 1", ino)
        self.assertIn("bool paroEnclavado = false;", ino)
        self.assertIn("void activarParoEnclavado()", ino)
        self.assertIn("void girarPorEncoder(", ino)
        self.assertIn("void moverRectoEncoder(", ino)
        self.assertIn('!strcmp(cmd, "ba")', ino)
        self.assertIn('!strcmp(cmd, "ge")', ino)
        self.assertIn('!strcmp(cmd, "me")', ino)
        self.assertIn("# PARO ENCLAVADO", ino)

    def test_wait_button_con_enclavamiento_hw_arma_e_inicia(self):
        self.r.hw_latch = True
        self.s.send = Mock(side_effect=[
            ["# PARADO"],
            ["# BOTON ARMADO"],
        ])
        self.s.drain_serial = Mock(side_effect=[[], ["# BOTON INICIO"]])
        with patch("ronda_uvm.time.sleep"):
            self.r.wait_button(timeout=5.0)
        cmds = [c.args[0] for c in self.s.send.call_args_list]
        self.assertEqual(cmds, ["p", "ba"])

    def test_paro_enclavado_detiene_giro_cierre_y_traslado(self):
        # 1. Durante un giro por encoder (ge): MegaPi devuelve # PARO BOTON -> ButtonStop inmediato.
        self.r.hw_primitives = True
        self.r.hw_latch = True
        self.s.stop_drive = Mock()
        self.s.send = Mock(return_value=["# PARO BOTON", "# PARADO", "# GIRO PARADO real=14.2 enc_i=-45.0 enc_d=45.0 ms=310"])
        with self.assertRaises(ButtonStop):
            self.r.turn_by_encoders(90.0)

        # 2. Durante un cierre de garra (gc): MegaPi devuelve # PARO ENCLAVADO -> ButtonStop inmediato.
        self.s.send = Mock(return_value=["# PARO ENCLAVADO"])
        with self.assertRaises(ButtonStop):
            self.r.jaw("gc", 960)

        # 3. Durante conducción fluida: drain_serial trae # PARO BOTON -> ButtonStop inmediato.
        self.s.motor_stream = Mock()
        self.s.drain_serial = Mock(return_value=["# PARO BOTON"])
        with self.assertRaises(ButtonStop):
            self.r.drive_fluid(110, 0)

    def test_ronda_autonoma_sin_pc_ni_margen_ciclo_completo_y_paro(self):
        # Valida el ejecutor autónomo en proceso único (frame_provider local, sin HTTP, sin margen).
        fake_frame = make_seam_frame("azul", "center")

        class FakePort:
            def __init__(self):
                self.cmds = []
                self.q = []
                self.is_open = True

            def write(self, data):
                cmd = data.decode().strip()
                self.cmds.append(cmd)
                if cmd == "estado":
                    self.q = [
                        "# Encoders: izq=0.0 der=0.0",
                        "# Giroscopio: OK rumbo=0.0 errores=0",
                        "# Boton (pin 4): suelto",
                        "# Paro enclavado: NO  modo=ESPERA",
                        "# Garra: SLOT3 canal B  sentido=1  abrir pwm=255 ms=80  cerrar pwm=255 ms=80  sujetar pwm=70",
                    ]
                elif cmd == "p":
                    self.q = ["# PARADO"]
                elif cmd == "ba":
                    self.q = ["# BOTON ARMADO"]
                elif cmd == "cal":
                    self.q = ["# ATIME=0xF6"]
                else:
                    self.q = []

            def readline(self):
                return (self.q.pop(0) + "\n").encode() if self.q else b""

        outer = self

        class StopImmediatelyRound(Round):
            def wait_button(self, timeout=None):
                self.s.log("ronda botón", "LISTO PARA PULSAR")

            def run(self):
                # Verifica que view() usa frame_provider directo (sin HTTP) y sin margen manual.
                v = self.view()
                outer.assertEqual(v.frame.shape, (360, 640, 3))
                outer.assertEqual(self.s.free, 0.0)
                raise ButtonStop("Parada por segunda pulsación.")

        port = FakePort()
        outcome = ronda_autonoma.run_cycle(
            port, PI_CFG, json.dumps(PI_CFG).encode(),
            lambda timeout=1.8: fake_frame,
            Path(self.tmp.name),
            use_gyro=False,
            wait_timeout=5.0,
            round_cls=StopImmediatelyRound,
        )
        self.assertEqual(outcome, "button_stop")
        self.assertEqual(port.cmds[-1], "p")

    # ---- Prioridad 2 & 4: Imágenes reales (uniones blanco/color + marco lejano/lateral) ----

    def test_imagenes_reales_detectan_entradas_y_excluyen_piezas_garra_y_exterior(self):
        cases = [
            (
                ROOT / "sesiones/pista-oficial/ronda-20261130-020905-039335/20261130-020914-912241/ronda-ultima-vista.jpg",
                True,
                {"rojo", "azul"},
                False,  # marco lejano/lateral arriba-izq NO bloquea trayectoria
                True,
            ),
            (
                ROOT / "sesiones/pista-oficial/recuperado/sesiones/20261129-222513-339560/ronda-ultima-vista.jpg",
                True,
                set(),  # pieza azul en mordazas + pieza amarilla suelta -> NINGUNA es entrada
                False,
                False,
            ),
            (
                ROOT / "sesiones/pista-oficial/recuperado/sesiones/20261129-225545-986177/ronda-ultima-vista.jpg",
                False,
                {"verde"},  # unión blanco/verde real; pieza amarilla recortada en esquina excluida
                False,
                False,
            ),
            (
                SESION_REAL / "entrega-azul-1.jpg",
                False,
                set(),  # dentro de azul + piso beige exterior tras marco negro -> cero falsas entradas verdes
                False,  # marco en esquina superior izquierda NO bloquea
                True,
            ),
            (
                ROOT / "sesiones/pista-oficial/ronda-20261130-031754-227282/20261130-031807-672003/ronda-ultima-vista.jpg",
                True,
                {"verde"},
                False,  # marco lateral izquierdo NO bloquea
                True,
            ),
        ]
        for path, carrying, expected_colors, expected_blocking, expected_any in cases:
            if not path.exists():
                continue
            with self.subTest(img=path.name, parent=path.parent.name):
                img = cv2.imread(str(path))
                v = View(img, PI_CFG)
                found_colors = {e["color"] for e in v.detect_entrances(carrying=carrying)}
                self.assertEqual(found_colors, expected_colors)
                self.assertEqual(v.edge, expected_blocking)
                self.assertEqual(v.edge_any, expected_any)

        # Además, en la foto con pieza azul en mordazas, zone_target("azul", carrying=True) debe ser None.
        held_blue_path = ROOT / "sesiones/pista-oficial/recuperado/sesiones/20261129-222513-339560/ronda-ultima-vista.jpg"
        if held_blue_path.exists():
            v_hb = View(cv2.imread(str(held_blue_path)), PI_CFG)
            self.assertIsNone(v_hb.zone_target("azul", carrying=True))

    def test_orientacion_barre_por_encoders_y_cambia_de_punto_si_solo_ve_blanco(self):
        # Simula arranque en un punto donde 360° solo ve blanco -> cambia de punto -> halla entradas.
        r = Round(self.s, use_gyro=False)
        r.cfg = PI_CFG
        r.deadline = time.monotonic() + 300
        r.lookahead = 15
        self.s.floor = {"IZQ": "blanco", "DER": "blanco"}
        self.s.drain_serial = Mock(return_value=[])
        self.s.stop_drive = Mock()

        white_v = View(np.full((360, 640, 3), BGR["blanco"], np.uint8), PI_CFG)
        blue_v = View(make_seam_frame("azul", "center"), PI_CFG)
        red_v = View(make_seam_frame("rojo", "center"), PI_CFG)

        def fake_view():
            # En el primer punto (y < 28 cm) solo se ve blanco; al reubicarse (y >= 28 cm) aparecen azul y rojo.
            if r.y < 28.0:
                return white_v
            ang = r.angle % 360.0
            if 20 <= ang <= 120:
                return blue_v
            if 170 <= ang <= 260:
                return red_v
            return white_v

        def fake_drive(base, steer, watchdog_ms=480):
            if base > 0:
                r.x += 12.0 * math.sin(math.radians(r.angle))
                r.y += 12.0 * math.cos(math.radians(r.angle))
                return 12.0
            if steer != 0:
                r.angle += 35.0 if steer > 0 else -35.0
            return 0.0

        r.view = fake_view
        r.drive_fluid = fake_drive
        with patch("ronda_uvm.time.sleep"):
            r.orient_before_pickup(white_v, ("blanco", "blanco"))

        self.assertGreaterEqual(r.y, 28.0)  # Cambió de punto al ver solo blanco
        self.assertIn("azul", r.best_landmarks)
        self.assertIn("rojo", r.best_landmarks)
        # Guarda color, dirección y pose de observación; sin distancia fuera de tabla calibrada.
        self.assertGreaterEqual(r.best_landmarks["azul"]["obs_y"], 28.0)
        self.assertIsNone(r.best_landmarks["azul"]["dist_cm"])  # y_bot ~ 105 < 192 (fuera de tabla)

    def test_triangulacion_desde_dos_puntos_calcula_coordenada_entrada(self):
        # Triángulo azul en (100, 100): observado desde (0, 0) a 45° y desde (100, 0) a 0°.
        v_center = View(make_seam_frame("azul", "center"), PI_CFG)
        self.r.x, self.r.y, self.r.angle = 0.0, 0.0, 45.0
        self.r.record_entrances(v_center, carrying=False)
        self.assertIsNone(self.r.best_landmarks["azul"]["est_x"])

        self.r.x, self.r.y, self.r.angle = 100.0, 0.0, 0.0
        self.r.record_entrances(v_center, carrying=False)
        ref = self.r.best_landmarks["azul"]
        self.assertIsNotNone(ref["est_x"])
        self.assertAlmostEqual(ref["est_x"], 100.0, delta=6.0)
        self.assertAlmostEqual(ref["est_y"], 100.0, delta=6.0)

    # ---- Prioridad 3: Entrega dirigida desde 2 orientaciones distintas (una SIN giroscopio) ----

    def test_entrega_dirigida_dos_orientaciones_una_sin_gyro_y_reutiliza_referencias(self):
        """Simula pista 2D completa: orientación -> recogida -> entrega dirigida -> 2.ª entrega."""
        for start_heading, use_gyro in ((0.0, True), (135.0, False)):
            with self.subTest(start_heading=start_heading, use_gyro=use_gyro):
                # Geometría de la pista: rombo blanco centrado en (0, 0) con 4 triángulos a ~110 cm.
                triangles = {
                    "azul": (95.0, 95.0),       # NE (+45°)
                    "amarillo": (95.0, -95.0),  # SE (+135°)
                    "verde": (-95.0, -95.0),    # SO (-135°)
                    "rojo": (-95.0, 95.0),      # NO (-45°)
                }
                # Robot empieza cerca de un vértice (dentro del blanco, con espacio al frente).
                rad0 = math.radians(start_heading)
                rx, ry = -45.0 * math.sin(rad0), -45.0 * math.cos(rad0)
                rang = start_heading
                # Dos piezas azules sobre el blanco (la 2.ª reutiliza la referencia TCS aprendida).
                pieces = [{"color": "azul", "x": 0.0, "y": 0.0}, {"color": "azul", "x": 15.0, "y": -15.0}]
                carrying_piece = None
                evasions = 0

                s = Session(Path(self.tmp.name), Mock())
                s.log = Mock()
                s.hw_primitives_supported = False
                r = Round(s, use_gyro=use_gyro)
                r.cfg = PI_CFG
                r.deadline = time.monotonic() + 300
                r.open_ms = r.close_ms = 50
                r.lookahead = 15

                def floor_at(x, y):
                    # Rombo blanco: |x| + |y| <= 120 cm
                    if abs(x) + abs(y) <= 120.0:
                        return "blanco"
                    if x >= 0 and y >= 0:
                        return "azul"
                    if x >= 0 and y < 0:
                        return "amarillo"
                    if x < 0 and y < 0:
                        return "verde"
                    return "rojo"

                def synth_view():
                    nonlocal carrying_piece
                    fl = floor_at(rx, ry)
                    frame = np.full((360, 640, 3), BGR[fl], np.uint8)
                    # Si está dentro de un triángulo y mira hacia el centro (0,0), ve el blanco al frente.
                    if fl != "blanco":
                        brg_home = math.degrees(math.atan2(-rx, -ry))
                        diff_home = _wrap_deg(brg_home - rang)
                        if abs(diff_home) <= 50.0:
                            cx = int(round(320 + diff_home * 6.0))
                            frame[0:200, max(0, cx - 220):min(640, cx + 220)] = BGR["blanco"]
                    # Dibujar entradas de triángulos visibles dentro del FOV (±32°) cuando estamos sobre blanco.
                    if fl == "blanco":
                        for cname, (tx, ty) in triangles.items():
                            brg = math.degrees(math.atan2(tx - rx, ty - ry))
                            diff = _wrap_deg(brg - rang)
                            if abs(diff) <= 30.0:
                                cx = int(round(320 + diff * 9.5))
                                x0, x1 = max(0, cx - 140), min(640, cx + 140)
                                frame[0:105, x0:x1] = BGR[cname]
                    # Dibujar piezas sueltas visibles sobre blanco.
                    if carrying_piece is None and fl == "blanco":
                        for p in pieces:
                            dist = math.hypot(p["x"] - rx, p["y"] - ry)
                            brg = math.degrees(math.atan2(p["x"] - rx, p["y"] - ry))
                            diff = _wrap_deg(brg - rang)
                            if 3.0 <= dist <= 140.0 and abs(diff) <= 28.0:
                                cx = int(round(320 + diff * 9.5))
                                # Curva calibrada realista sobre el blanco (por debajo de la banda del triángulo [0:105])
                                y_bot = int(np.clip(355 - dist * 1.5, 185, 355))
                                h = 64
                                w = 60
                                x0, y0 = max(6, cx - w // 2), max(6, y_bot - h)
                                cv2.rectangle(frame, (x0, y0), (min(634, x0 + w), min(358, y0 + h)), BGR[p["color"]], -1)
                                cv2.ellipse(frame, (cx, y0 + 14), (24, 10), 0, 0, 360, (190, 190, 190), 2)
                                cv2.line(frame, (x0 + 4, min(355, y0 + 48)), (min(630, x0 + w - 4), min(355, y0 + 48)), (70, 70, 70), 3)
                    # Si llevamos carga, dibujarla entre mordazas.
                    if carrying_piece is not None:
                        cv2.rectangle(frame, (265, 235), (375, 345), BGR[carrying_piece], -1)
                        cv2.ellipse(frame, (320, 252), (42, 14), 0, 0, 360, (190, 190, 190), 2)
                        cv2.line(frame, (275, 320), (365, 320), (70, 70, 70), 3)
                    return View(frame, PI_CFG)

                def update_tcs():
                    fl = floor_at(rx, ry)
                    s.floor = {"IZQ": fl, "DER": fl}
                    return (fl, fl)

                def fake_drive_fluid(base, steer, watchdog_ms=480):
                    nonlocal rx, ry, rang
                    if base == 0:
                        d_ang = math.copysign(min(30.0, max(12.0, abs(steer) * 0.32)), steer)
                        rang += d_ang
                        r.angle += d_ang
                        update_tcs()
                        return 0.0
                    d_ang = steer * 0.22
                    rang += d_ang
                    r.angle += d_ang
                    step_cm = 10.0 if base > 0 else -10.0
                    rx += step_cm * math.sin(math.radians(rang))
                    ry += step_cm * math.cos(math.radians(rang))
                    r.x += step_cm * math.sin(math.radians(r.angle))
                    r.y += step_cm * math.cos(math.radians(r.angle))
                    update_tcs()
                    return abs(step_cm)

                def fake_jaw(cmd, ms):
                    nonlocal carrying_piece
                    if cmd == "gc":
                        # Toma la pieza más cercana
                        nearest = min(pieces, key=lambda p: math.hypot(p["x"] - rx, p["y"] - ry))
                        carrying_piece = nearest["color"]
                        pieces.remove(nearest)
                        r.jaw_closed = True
                        s.holding = True
                    elif cmd == "ga":
                        carrying_piece = None
                        r.jaw_closed = False
                        s.holding = False

                def fake_release_fluid(color):
                    nonlocal rx, ry, rang
                    fake_jaw("ga", 50)
                    r.templates = None
                    r.holding_color = None
                    r.counts[color] += 1
                    # Retirarse hacia el centro blanco
                    rx -= 16.0 * math.sin(math.radians(rang))
                    ry -= 16.0 * math.cos(math.radians(rang))
                    r.x -= 16.0 * math.sin(math.radians(r.angle))
                    r.y -= 16.0 * math.cos(math.radians(r.angle))
                    rang += 160.0
                    r.angle += 160.0
                    update_tcs()

                def fake_evade(view=None, **kw):
                    nonlocal evasions
                    evasions += 1

                s.send = Mock(return_value=[
                    "# Encoders: izq=0.0 der=0.0",
                    f"# Giroscopio: {'OK rumbo=0.0 errores=0' if use_gyro else 'NO'}",
                    "# Garra: SLOT3 abrir pwm=255 ms=50 cerrar pwm=255 ms=50",
                ])
                s.drain_serial = Mock(return_value=[])
                s.stop_drive = Mock()
                s.set_tcs_stream = Mock(return_value=[])
                s.query_state_live = Mock(return_value=["# Encoders: izq=0.0 der=0.0"])
                r.view = synth_view
                r.floor = update_tcs
                r.drive_fluid = fake_drive_fluid
                r.jaw = fake_jaw
                r.release_fluid = fake_release_fluid
                r.evade_border = fake_evade
                r.echo_optional = Mock(return_value=4.5)

                # Ejecutar hasta completar las 2 entregas (con tope de pasos).
                step_count = 0
                orig_view = r.view

                def bounded_view():
                    nonlocal step_count
                    step_count += 1
                    if r.counts["azul"] >= 2:
                        raise StopIteration("dos_entregas_ok")
                    if step_count > 260:
                        raise AssertionError(f"Demasiados pasos ({step_count}), counts={r.counts}, landmarks={r.best_landmarks}")
                    return orig_view()

                r.view = bounded_view
                with patch("ronda_uvm.time.sleep"):
                    with self.assertRaisesRegex(StopIteration, "dos_entregas_ok"):
                        r.run()

                self.assertEqual(r.counts["azul"], 2)
                self.assertEqual(evasions, 0)
                self.assertEqual(r.best_landmarks["azul"]["source"], "tcs")
                if not use_gyro:
                    self.assertFalse(r.gyro_ok)
                    self.assertIn("G:OFF", r.sensor_summary())

    # ---- Prioridad 4: Marco lejano/lateral + escalado evasión + P7 lejano ----

    def test_marco_lejano_o_lateral_corrige_rumbo_sin_evadir_y_bloqueante_si_evade(self):
        # 1. Marco lateral izquierdo (esquina superior izquierda) -> NO bloquea, da sesgo a la derecha (+).
        v_lat = View(make_seam_frame("azul", "right", border_box=(14, 10, 115, 78)), PI_CFG)
        self.assertEqual(v_lat.edge_level, "far_or_lateral")
        self.assertFalse(v_lat.edge)
        self.assertTrue(v_lat.edge_any)
        self.assertEqual(v_lat.edge_side, -1)
        self.assertGreater(v_lat.edge_steer_bias, 0.0)

        # 2. Marco lejano arriba (y_bot = 85 < 130) -> NO bloquea trayectoria próxima.
        v_far = View(make_seam_frame("azul", "center", border_box=(180, 10, 460, 75)), PI_CFG)
        self.assertEqual(v_far.edge_level, "far_or_lateral")
        self.assertFalse(v_far.edge)

        # 3. Marco cruzando la trayectoria próxima (y_bot = 175, centro) -> BLOQUEANTE.
        v_blk = View(make_seam_frame("azul", "center", border_box=(140, 150, 500, 175)), PI_CFG)
        self.assertEqual(v_blk.edge_level, "blocking")
        self.assertTrue(v_blk.edge)

        # 4. Evasiones consecutivas escalan el giro (65° -> 115° -> 150°) y registran su origen.
        self.s.stop_drive = Mock()
        self.s.motor_stream = Mock()
        self.s.drain_serial = Mock(return_value=[])
        self.s.query_state_live = Mock(return_value=["# Encoders: izq=0.0 der=0.0"])
        self.s.set_tcs_stream = Mock(return_value=[])
        with patch("ronda_uvm.time.sleep"):
            self.r.evade_border(v_blk, reason="visual_bloqueo")
            self.r.evade_border(v_blk, reason="tcs", tcs_side="IZQ")
            self.r.evade_border(v_blk, reason="visual_bloqueo")
        ev_logs = [c.args[1] for c in self.s.log.call_args_list if c.args[0] == "ronda evasión"]
        self.assertEqual([e["racha"] for e in ev_logs], [1, 2, 3])
        self.assertEqual([abs(e["giro_deg"]) for e in ev_logs], [65.0, 115.0, 150.0])
        self.assertEqual([e["origen"] for e in ev_logs], ["visual_bloqueo", "tcs", "visual_bloqueo"])
        self.assertEqual(ev_logs[1]["lado_tcs"], "IZQ")

    def test_discrepancia_p7_lejano_cierra_si_estable_en_mordazas_o_cambia_angulo(self):
        # Caso A: reproduce el fallo real del 30 nov (pieza verde profunda bottom=356, P7=47.7 cm).
        deep_frame = make_seam_frame("azul", side="none", piece="verde", piece_y=264)
        v_deep = View(deep_frame, PI_CFG)
        self.assertTrue(v_deep.objects)
        obj = v_deep.objects[0]
        self.assertGreaterEqual(obj[2] + obj[4], 325)

        self.r.view = Mock(return_value=v_deep)
        self.r.echo_optional = Mock(return_value=47.7)
        self.r.jaw = Mock()
        self.s.floor = {"IZQ": "blanco", "DER": "blanco"}
        self.s.drain_serial = Mock(return_value=[])
        with patch("ronda_uvm.time.sleep"):
            self.r.final_approach(obj, v_deep, distance=47.7)
        # Cerró sobre la pieza confirmada establemente en mordazas sin rechazar 55 veces.
        self.r.jaw.assert_called_once_with("gc", 80)
        self.assertEqual(self.r.holding_color, "verde")

        # Caso B: pieza ambigua (no profunda en mordazas) con P7=47.7 cm -> rechaza, cambia ángulo y descarta tras 2 fallos.
        r2 = Round(self.s)
        r2.cfg = PI_CFG
        r2.deadline = time.monotonic() + 300
        r2.open_ms = r2.close_ms = 80
        far_frame = make_seam_frame("azul", side="none", piece="verde", piece_y=210)
        v_far = View(far_frame, PI_CFG)
        r2.view = Mock(return_value=v_far)
        r2.echo_optional = Mock(return_value=47.7)
        r2.jaw = Mock()
        with patch("ronda_uvm.time.sleep"):
            with self.assertRaisesRegex(ValueError, "eco lejano"):
                r2.final_approach(v_far.objects[0], v_far, distance=47.7)
        r2.jaw.assert_not_called()
        # Registrar dos fallos en la misma zona activa cooldown espacial para no repetir 55 veces.
        r2._record_capture_failure("verde")
        self.assertFalse(r2._is_skipped_pose("verde"))
        r2._record_capture_failure("verde")
        self.assertTrue(r2._is_skipped_pose("verde"))

    def test_orden_fijo_infiere_las_4_esquinas_desde_vertice_con_una_o_dos_vistas(self):
        # Vértice verde/amarillo mirando hacia el centro: verde a -135°, amarillo a +135°.
        self.r.x, self.r.y = 0.0, 0.0
        self.r.angle = -135.0
        self.r.record_entrances(View(make_seam_frame("verde", "center"), PI_CFG))
        # Con una sola referencia (verde en -135°) ya estima rojo (-45°), azul (+45°), amarillo (+135°).
        brg_rojo, mode_r = self.r.target_bearing_for("rojo")
        brg_azul, mode_a = self.r.target_bearing_for("azul")
        brg_amar, mode_y = self.r.target_bearing_for("amarillo")
        self.assertEqual((mode_r, mode_a, mode_y), ("layout_inferred",) * 3)
        self.assertAlmostEqual(brg_rojo, -45.0, delta=4.0)
        self.assertAlmostEqual(brg_azul, 45.0, delta=4.0)
        self.assertAlmostEqual(brg_amar, 135.0, delta=4.0)

        # Al sumar la segunda referencia real (amarillo en +135°), amarillo pasa a 'bearing' y
        # rojo/azul siguen apuntando exactamente a -45° y +45°.
        self.r.angle = 135.0
        self.r.record_entrances(View(make_seam_frame("amarillo", "center"), PI_CFG))
        self.assertEqual(self.r.target_bearing_for("amarillo")[1], "bearing")
        self.assertAlmostEqual(self.r.target_bearing_for("rojo")[0], -45.0, delta=4.0)
        self.assertAlmostEqual(self.r.target_bearing_for("azul")[0], 45.0, delta=4.0)

    def test_arranque_dentro_de_triangulo_registra_salida_e_infiere_las_4_esquinas(self):
        # Robot arranca dentro de VERDE y sale hacia el blanco con rumbo 0° (sin giroscopio).
        r = Round(self.s, use_gyro=False)
        r.cfg = PI_CFG
        r.deadline = time.monotonic() + 300
        r.lookahead = 15
        self.s.drain_serial = Mock(return_value=[])
        self.s.stop_drive = Mock()
        v_white = View(np.full((360, 640, 3), BGR["blanco"], np.uint8), PI_CFG)
        self.s.floor = {"IZQ": "verde", "DER": "verde"}

        def fake_drive(base, steer, watchdog_ms=480):
            if base > 0:
                r.y += 15.0
                # Al avanzar 15 cm cruza de verde a blanco.
                self.s.floor = {"IZQ": "blanco", "DER": "blanco"}
                return 15.0
            if steer != 0:
                r.angle += 35.0 if steer > 0 else -35.0
            return 0.0

        r.view = Mock(return_value=v_white)
        r.drive_fluid = fake_drive
        with patch("ronda_uvm.time.sleep"):
            r.orient_before_pickup(v_white, ("verde", "verde"))

        self.assertEqual(r.best_landmarks["verde"]["source"], "exit")
        # Saliendo de verde con rumbo 0°: verde atrás (180°), azul al frente (0°), rojo izquierda (-90°), amarillo derecha (+90°).
        self.assertAlmostEqual(abs(r.target_bearing_for("verde")[0]), 180.0, delta=5.0)
        self.assertAlmostEqual(r.target_bearing_for("azul")[0], 0.0, delta=5.0)
        self.assertAlmostEqual(r.target_bearing_for("rojo")[0], -90.0, delta=5.0)
        self.assertAlmostEqual(r.target_bearing_for("amarillo")[0], 90.0, delta=5.0)


if __name__ == "__main__":
    unittest.main()
