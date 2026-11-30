"""Simulación de sensores, visión próxima y contabilidad. No abre el USB."""
import contextlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import io
import json
import math
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import cv2
import numpy as np

from pista_uvm import Session
from ronda_uvm import PIECES, Round, View, motor_pwms
from test_pista_uvm import Port, reading

ROOT = Path(__file__).resolve().parents[1]
CFG = json.loads((ROOT/"vision/config.json").read_bytes())
CFG["colores"] = {"ROJO":[[0,100,50,12,255,255]], "AZUL":[[95,100,30,125,255,255]],
                  "VERDE":[[45,80,30,90,255,255]], "AMARILLO":[[15,100,80,38,255,255]]}
BGR = dict(blanco=(230,230,230), rojo=(20,20,225), azul=(180,60,25),
           amarillo=(20,210,220), verde=(55,180,40))

def scene(floor="blanco", piece=None, y=228):
    frame = np.full((360,640,3),BGR[floor],np.uint8)
    if piece:
        cv2.rectangle(frame,(295,y),(345,y+54),BGR[piece],-1)
        cv2.ellipse(frame,(320,y+12),(24,11),0,0,360,(190,190,190),2)
        cv2.line(frame,(297,y+45),(343,y+45),(90,90,90),3)
    return View(frame, CFG)


class RondaTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.s = Session(Path(self.tmp.name),Mock())
        self.s.log = Mock()
        self.r = Round(self.s)
        self.r.deadline = time.monotonic()+300
        self.r.open_ms = self.r.close_ms = 80
        self.r.angle = 0
        self.r.lookahead = 15

    def test_boton_exige_soltar_pulsar_y_soltar(self):
        events = ["PULSADO","suelto","PULSADO","suelto"]
        self.s.send = Mock(side_effect=[["# PARADO"]]+[["# Boton (pin 4): "+v] for v in events])
        with patch("ronda_uvm.time.sleep"):
            self.r.wait_button()
        self.assertEqual(self.s.send.call_count,5)

    def test_rumbo_continua_con_gyro_intermitente_y_recuperado(self):
        r = self.r
        r.wheels, r.last_gyro, r.errors = (0,0), -.24, 0
        states = [
            # Recta real (29 nov): dL=26.4, dR=20.5, gyro +1.86 (+2.10 CCW => -2.10 horario), dErr=8.
            ["# Encoders: izq=26.4 der=20.5","# Giroscopio: OK rumbo=1.86 errores=8"],
            # Giro horario ('d' -> m -80 80) sin gyro: respaldo por encoders.
            ["# Encoders: izq=-5.9 der=47.9","# Giroscopio: NO"],
            # Giro horario ('d') con gyro reapareciendo tras ausencia: usa encoders sin salto.
            ["# Encoders: izq=-38.2 der=75.3","# Giroscopio: OK rumbo=-120.0 errores=8"],
            # Giro horario ('d') con gyro sano (dErr=4 <= 20, -7.5° gyro => +7.5° horario).
            ["# Encoders: izq=-70.5 der=102.7","# Giroscopio: OK rumbo=-127.5 errores=12"],
            # Giro horario ('d') con ráfaga excesiva de errores (dErr=30 > 25): vuelve a encoders.
            ["# Encoders: izq=-102.8 der=130.1","# Giroscopio: OK rumbo=-135.0 errores=42"],
        ]
        self.s.drive = Mock(side_effect=states)
        for action in ("w","d","d","d","d"):
            r.pulse(action,scene())
        # Verifica signo físico y trim 0.938 de motores: 'd' envía m -86 92 220.
        self.assertEqual(self.s.drive.call_args_list[1].args[0], "m -86 92 220")
        expected = -2.10 + (3 * 59.7 * 90 / 634) + 7.5
        self.assertAlmostEqual(r.angle, expected, places=3)
        self.assertEqual(r.state(states[1]),((-5.9,47.9),None,None))

    def test_carga_con_mascara_resiste_fondo_y_vecino_y_rechaza_color_erroneo(self):
        # Simula sombreado suave real sobre la pieza azul para activar máscara interior.
        base = scene(piece="azul")
        _, x, y, w, h = base.objects[0]
        gy, gx = np.mgrid[0:h, 0:w]
        shade = ((gy / h - .5) * 70 + (gx / w - .5) * 40).astype(np.int16)[..., None]
        frame = base.frame.copy()
        patch = np.clip(frame[y:y+h, x:x+w].astype(np.int16) + shade, 0, 255).astype(np.uint8)
        frame[y:y+h, x:x+w] = patch
        v0 = View(frame, CFG)
        _, x, y, w, h = v0.objects[0]
        raw_mask = (v0.map[y:y+h, x:x+w] == 5).astype(np.uint8) * 255
        mask = cv2.erode(raw_mask, np.ones((7,7), np.uint8))
        tmpl = (frame[y:y+h, x:x+w].copy(), mask)
        # Cambia el fondo a azul (triángulo destino) y añade pieza amarilla vecina detrás.
        dest = frame.copy()
        dest[v0.map == 1] = (180, 60, 25)
        cv2.rectangle(dest, (235, 170), (294, 235), BGR["amarillo"], -1)
        self.assertIsNotNone(View(dest, CFG).held(tmpl))
        # Rechaza piso azul vacío y pieza de otro color.
        self.assertIsNone(scene("azul").held(tmpl))
        self.assertIsNone(scene(piece="rojo").held(tmpl))

    def test_mapea_horizonte_con_carga_para_no_rebotar_en_zona_incorrecta(self):
        self.r.templates = np.zeros((20,20,3), np.uint8)
        v = Mock(edge=False, sectors=["blanco", "rojo", "blanco"])
        self.r.survey(("blanco","blanco"), v)
        self.assertEqual(self.r.ground.get((0,2)), "rojo")
        self.assertNotEqual(self.r.waypoint("azul"), (0,2))

    def test_gyro_ausente_no_oculta_encoder_detenido(self):
        self.r.wheels = (0,0)
        self.s.drive = Mock(return_value=["# Encoders: izq=0.0 der=20.0"])
        with self.assertRaisesRegex(ValueError,"Encoder"):
            self.r.pulse("w",scene())

    def test_relectura_de_fondo_solo_para_avance(self):
        first = [53.2, 224.9, 225.3]
        def readings(values):
            return [[f"# Ultrasonico (P7): {n} cm"] for n in values]
        self.s.send = Mock(side_effect=readings(first + [225, 225, 225]))
        self.assertEqual(self.r.echo(path=True), 53.2)
        # Lecturas discrepantes devuelven None en lugar de abortar la ronda.
        for values, path in ((first, False), (first + [5.9] * 3, True), ([5.9, 225, 225], True)):
            self.s.send = Mock(side_effect=readings(values))
            self.assertIsNone(self.r.echo(path=path))

    def test_aproximacion_final_desde_67_mm(self):
        v = scene(piece="azul")
        self.r.view = Mock(return_value=v)
        self.r.capture = Mock()
        self.s.motor_stream = Mock()
        self.s.stop_drive = Mock()
        self.s.drain_serial = Mock(return_value=[])
        # Acerca suavemente entre 6 y 16 cm (incluye 6.7 cm y 12.5 cm), rechaza estancado o >16 cm.
        cases = (
            ([6.7, 6.3, 5.9], True, 2),
            ([12.5, 9.2, 5.8], True, 2),
            ([6.7, 6.7], False, 1),
            ([18.9], False, 0),
        )
        with patch("ronda_uvm.time.sleep"):
            for echoes, ok, expected_moves in cases:
                self.r.capture.reset_mock()
                self.s.motor_stream.reset_mock()
                self.r.echo_optional = Mock(side_effect=echoes)
                if ok:
                    self.r.final_approach(v.objects[0], v)
                    self.r.capture.assert_called_once()
                    self.assertEqual(self.s.motor_stream.call_count, expected_moves)
                else:
                    with self.assertRaises(ValueError):
                        self.r.final_approach(v.objects[0], v)
                    self.r.capture.assert_not_called()

    def test_arranque_segun_vista_y_ambos_tcs(self):
        for name in PIECES:
            for pair in ((name, name), (name, "blanco"), ("blanco", name), ("blanco", "blanco"),
                         (name, PIECES[(PIECES.index(name) + 1) % 4])):
                with self.subTest(pair=pair):
                    self.s.send = Mock(return_value=["# Encoders: izq=0.0 der=0.0",
                        "# Giroscopio: OK rumbo=0.0 errores=0",
                        "# Garra: SLOT3 abrir pwm=255 ms=100 cerrar pwm=255 ms=100"])
                    self.s.floor = dict(zip(("IZQ", "DER"), pair))
                    self.r.floor = Mock(return_value=pair)
                    v = scene()
                    self.r.view = Mock(return_value=v)
                    self.r.echo = Mock(return_value=200)
                    self.r.drive_fluid = Mock(side_effect=ValueError("fin de escenario"))
                    with patch("ronda_uvm.VISION", ROOT / "vision"), self.assertRaisesRegex(ValueError, "fin de escenario"):
                        self.r.run()
                    base, steer = self.r.drive_fluid.call_args.args[:2]
                    self.assertGreater(base, 0)
                    self.assertAlmostEqual(steer, 0.0, delta=5.0)

    def test_marco_visual_bloquea_antes_del_primer_pulso(self):
        image = scene().frame
        cv2.line(image,(0,155),(639,130),(10,10,10),8)
        view = View(image,CFG)
        self.assertTrue(view.edge)
        self.s.drive = Mock()
        with self.assertRaisesRegex(ValueError,"Marco"):
            self.r.pulse("w",view)
        self.s.drive.assert_not_called()

    def test_pieza_centrada_oculta_horizonte_pero_hay_blanco_proximo(self):
        frame = scene().frame
        cv2.rectangle(frame, (267, 16), (371, 158), BGR["azul"], -1)
        view = View(frame, CFG)
        self.assertIsNone(view.sectors[1])
        self.assertEqual(view.ground_ahead(), "blanco")
        piece = view.objects[0]
        self.s.floor = {"IZQ": "blanco", "DER": "blanco"}
        self.r.wheels = (0, 0)
        self.s.drive = Mock(return_value=["# Encoders: izq=42.0 der=42.0"])
        self.r.pulse("w", view, ("blanco",), target=piece)
        self.s.drive.assert_called_once()
        self.s.drive.reset_mock()

        with self.assertRaisesRegex(ValueError, "Horizonte"):
            self.r.pulse("w", view, ("blanco",))
        blocked = frame.copy()
        blocked[245:277, 260:380] = BGR["rojo"]
        with self.assertRaisesRegex(ValueError, "Horizonte"):
            self.r.pulse("w", View(blocked, CFG), ("blanco",), target=piece)
        marked = frame.copy()
        cv2.line(marked, (12, 195), (627, 195), (10, 10, 10), 8)
        with self.assertRaisesRegex(ValueError, "Marco"):
            self.r.pulse("w", View(marked, CFG), ("blanco",), target=piece)
        self.s.floor["DER"] = "verde"
        with self.assertRaisesRegex(ValueError, "Horizonte"):
            self.r.pulse("w", view, ("blanco",), target=piece)
        self.s.drive.assert_not_called()

    def test_triangulo_verde_oscuro_no_dispara_falso_marco(self):
        image = scene().frame
        image[:120, :260] = (5, 58, 4)  # Verde saturado sombreado como en Corrida 2.
        view = View(image, CFG)
        self.assertFalse(view.edge)

    def test_alineacion_con_pieza_usa_giro_fino_sin_sobrepaso(self):
        # Reproduce el error lateral de +92..+105 px de la Corrida 3: debe usar giro fino (140 ms).
        self.r.wheels, self.r.last_gyro, self.r.errors = (0, 0), 0.0, 0
        self.s.drive = Mock(side_effect=[
            ["# Encoders: izq=-18.0 der=18.0", "# Giroscopio: OK rumbo=-4.5 errores=2"],
            ["# Encoders: izq=-30.0 der=30.0", "# Giroscopio: OK rumbo=-7.5 errores=3"],
        ])
        self.r.pulse("d", scene(), ("blanco",), fine=True, ms=140)
        self.r.pulse("d", scene(), ("blanco",), fine=True, ms=100)
        self.assertEqual(self.s.drive.call_args_list[0].args[0], "m -75 80 140")
        self.assertEqual(self.s.drive.call_args_list[1].args[0], "m -75 80 100")

    def test_no_confunde_otra_pieza_con_la_carga(self):
        a = scene(piece="azul")
        _,x,y,w,h = a.objects[0]
        template = a.frame[y:y+h,x:x+w]
        self.assertIsNone(scene(piece="rojo").held(template))

    def test_perfil_de_museo_solapado_conserva_colores_de_pista(self):
        cfg = json.loads((ROOT/"vision/config.json").read_bytes())
        cfg["colores_destino"]["VERDE"] = [[0,10,0,64,255,255]]
        for name in PIECES:
            v = View(scene(name).frame,cfg)
            self.assertEqual(v.sectors,[name]*3)

    def test_transicion_al_blanco_y_veto_al_negro(self):
        for dest in ("blanco","negro"):
            self.s.port = Port([reading("IZQ",dest),reading("DER",dest)])
            ticks = iter(i*.005 for i in range(5000))
            with patch("pista_uvm.time.monotonic",side_effect=lambda:next(ticks)):
                if dest=="negro":
                    with self.assertRaisesRegex(ValueError,"negro"):
                        self.s.drive("m 80 80 150",150,("azul","blanco"),round_guard=True,exiting=True)
                else:
                    self.s.drive("m 80 80 150",150,("azul","blanco"),round_guard=True,exiting=True)
                    self.assertEqual(set(self.s.floor.values()),{"blanco"})

    def test_eco_discrepante_o_lejano_no_cierra(self):
        v = scene(piece="azul")
        # Cuando P7 está sano pero mide lejos (>6 cm), NO cierra prematuramente.
        for series in ((18.9, 18.9, 18.9), (6.1, 6.1, 6.1)):
            self.s.send = Mock(side_effect=[[f"# Ultrasonico (P7): {d} cm"] for d in series])
            self.r.jaw = Mock()
            with self.assertRaises(ValueError):
                self.r.capture(v.objects[0], v)
            self.r.jaw.assert_not_called()
            self.assertEqual(sum(self.r.counts.values()), 0)

    def test_traslado_conserva_sujecion_y_negro_para_todo(self):
        for color in ("azul","negro"):
            self.s.port = Port([reading("IZQ",color),reading("DER",color)])
            self.s.holding = True
            ticks = iter(i*.005 for i in range(5000))
            with patch("pista_uvm.time.monotonic",side_effect=lambda:next(ticks)):
                if color=="negro":
                    with self.assertRaisesRegex(ValueError,"negro"):
                        self.s.drive("m 80 80 150",150,("azul",),round_guard=True)
                    self.assertEqual(self.s.port.commands[-1],"p")
                else:
                    self.s.drive("m 80 80 150",150,("azul",),round_guard=True)
                    self.assertNotIn("p",self.s.port.commands)
                    self.assertEqual(self.s.port.commands.count("m 0 0 20"),2)

    def test_carga_perdida_y_suelta_incorrecta(self):
        self.r.jaw = Mock()
        v = scene(piece="azul")
        self.r.view = Mock(side_effect=[scene()])
        self.r.echo_optional = Mock(return_value=5.9)
        self.s.drain_serial = Mock(return_value=[])
        with self.assertRaisesRegex(ValueError,"perdida"):
            self.r.capture(v.objects[0],v)
        self.r.floor = Mock(return_value=("rojo","azul"))
        with self.assertRaisesRegex(ValueError,"incorrecto"):
            self.r.release("azul")
        self.assertEqual(self.r.jaw.call_count,1)
        self.assertEqual(sum(self.r.counts.values()),0)

    def test_entregas_repetidas_y_retirada_sin_pieza(self):
        self.r.jaw = Mock()
        self.r.pulse = Mock()
        self.s.drain_serial = Mock(return_value=[])
        for name in (*PIECES, "azul", "rojo"):
            pick = scene(piece=name)
            inside = scene(name,name)
            deposited = scene(name,name,y=166)
            self.r.view = Mock(side_effect=[pick,inside,inside,inside,deposited,deposited])
            self.r.floor = Mock(return_value=(name,name))
            self.r.echo_optional = Mock(side_effect=[5.9, 5.9, 5.9])
            self.r.echo = Mock(side_effect=[19., 19.])
            self.r.trail = ["w","w"]
            self.r.capture(pick.objects[0],pick)
            self.r.release(name)
        self.assertEqual(self.r.counts,dict(amarillo=1,verde=1,rojo=2,azul=2))
        pick = scene(piece="azul")
        inside = scene("azul","azul")
        self.r.view = Mock(side_effect=[pick,inside,inside,inside,scene("azul")])
        self.r.floor = Mock(return_value=("azul","azul"))
        self.r.echo_optional = Mock(side_effect=[5.9, 5.9, 5.9])
        self.r.echo = Mock(side_effect=[20.])
        self.r.capture(pick.objects[0],pick)
        with self.assertRaisesRegex(ValueError,"sin verificar"):
            self.r.release("azul")
        self.assertEqual(self.r.counts["azul"],2)

    def test_termina_solo_al_cerrar_la_frontera(self):
        self.r.ground = {(0,0):"blanco",(1,0):"verde",(0,1):"azul",(-1,0):"rojo"}
        self.r.searched = {(0,0)}
        self.assertEqual(self.r.waypoint(),(0,-1))
        self.r.ground[(0,-1)] = "amarillo"
        self.assertIsNone(self.r.waypoint())
        self.assertEqual(self.r.waypoint("rojo"),(-1,0))

    def test_recorrido_hasta_parada_en_pista_vacia(self):
        # Planta discreta: giros de 90°, celdas de 15 cm, sensores relativos.
        # Solo el simulador conoce la distribución absoluta.
        def surface(x,y):
            if x < -1: return "rojo"
            if x > 1: return "verde"
            if y < -1: return "azul"
            if y > 1: return "amarillo"
            return "blanco"

        for start,heading in (((0,0),0),((2,0),90),((0,-2),180)):
            with self.subTest(start=start), patch("ronda_uvm.VISION",ROOT/"vision"):
                r = Round(self.s)
                pos = list(start)
                angle = heading
                steps = []
                frame = scene().frame
                def neighbor(a):
                    return (pos[0]+round(math.sin(math.radians(a))),
                            pos[1]+round(math.cos(math.radians(a))))
                def view():
                    sectors = [surface(*neighbor(angle + d)) for d in (-90, 0, 90)]
                    v = Mock(objects=[], edge=False, sectors=sectors, frame=frame, cx=320)
                    v.ground_ahead.return_value = sectors[1]
                    v.near_floor_color.return_value = sectors[1]
                    v.white_heading.return_value = (0.0, 1.0 if sectors[1] == "blanco" else 0.0)
                    return v
                def floor():
                    pair = (surface(*pos),) * 2
                    self.s.floor = dict(zip(("IZQ", "DER"), pair))
                    return pair
                def drive_fluid(base, steer, watchdog_ms=480):
                    nonlocal angle
                    steps.append((base, steer))
                    self.assertLess(len(steps), 150, "El recorrido entró en un ciclo")
                    if base > 0:
                        pos[:] = neighbor(angle)
                        r.x, r.y = [(n - o) * 15 for n, o in zip(pos, start)]
                        r.angle = angle
                        floor()
                        return 15.0
                    angle += 90 if steer >= 0 else -90
                    r.angle = angle
                    floor()
                    return 0.0
                self.s.send = Mock(return_value=["# Encoders: izq=0.0 der=0.0",
                    f"# Giroscopio: OK rumbo={heading}.0 errores=0",
                    "# Garra: SLOT3 abrir pwm=255 ms=100 cerrar pwm=255 ms=100"])
                r.view, r.floor, r.drive_fluid = view, floor, drive_fluid
                r.run()
                self.assertEqual(sum(r.counts.values()), 0)
                self.assertTrue(set(PIECES).issubset(r.ground.values()))

    def test_ultrasonico_sin_eco_no_aborta_y_captura_con_camara(self):
        # Reproduce la falla exacta del log: "# Ultrasonico (P7): SIN ECO"
        self.s.send = Mock(return_value=["# Ultrasonico (P7): SIN ECO"])
        for _ in range(3):
            self.assertIsNone(self.r.echo_optional(samples=1))
        self.assertFalse(self.r.ultra_ok)
        # Con P7 caído, la captura se realiza guiada solo por cámara.
        v = scene(piece="azul", y=228)  # bottom = 282 >= 270
        self.r.view = Mock(return_value=v)
        self.r.floor = Mock(return_value=("blanco", "blanco"))
        self.r.jaw = Mock()
        self.r.final_approach(v.objects[0], v)
        self.r.jaw.assert_called_once_with("gc", 80)
        self.assertIsNotNone(self.r.templates)
        # Cuando P7 vuelve a responder, se recupera automáticamente.
        self.r.ultra_retry_at = 0.0
        self.s.send = Mock(return_value=["# Ultrasonico (P7): 5.4 cm"])
        self.assertEqual(self.r.echo_optional(samples=1), 5.4)
        self.assertTrue(self.r.ultra_ok)

    def test_fallo_tcs_degrada_a_camara_y_reintenta_reinicio(self):
        # Falla repetida de ambos TCS no aborta; la cámara sigue determinando el piso.
        for _ in range(3):
            self.r.ingest_serial_lines(["TCS IZQ ERROR", "TCS DER C=900 R=1 G=1 B=1 -> blanco (conf 1.2)"])
        self.assertEqual(self.r.tcs_ok, {"IZQ": False, "DER": False})
        v_blue = scene(floor="azul", piece="azul")
        self.r.templates = np.zeros((20, 20, 3), np.uint8)
        self.assertEqual(self.r.effective_floor(v_blue), ("azul", "azul"))
        self.assertTrue(self.r.in_target_zone(("azul", "azul"), v_blue, "azul"))
        # La recuperación envía 'rt' y restaura los TCS si responden OK.
        self.r.tcs_retry_at = 0.0
        self.s.send = Mock(return_value=["# TCS IZQ: OK, ID=0x44", "# TCS DER: OK, ID=0x44"])
        self.r.maybe_recover_sensors(stopped=False)
        self.assertEqual(self.s.send.call_args.args[0], "rt")
        self.assertEqual(self.r.tcs_ok, {"IZQ": True, "DER": True})

    def test_fallo_gyro_respalda_con_encoders_y_reintenta_reinicio(self):
        self.r.wheels, self.r.last_gyro, self.r.errors = (0.0, 0.0), 0.0, 0
        for i in range(1, 4):
            self.r.update_odometry([f"# Encoders: izq={-20*i}.0 der={20*i}.0", "# Giroscopio: NO"], turning=True)
        self.assertFalse(self.r.gyro_ok)
        self.assertGreater(self.r.angle, 10.0)  # Estimado por encoders sin abortar.
        self.r.gyro_retry_at = 0.0
        self.s.send = Mock(return_value=["# Giroscopio: OK"])
        self.r.maybe_recover_sensors(stopped=False)
        self.assertEqual(self.s.send.call_args.args[0], "ryf")
        self.assertTrue(self.r.gyro_ok)

    def test_negro_en_tcs_activa_evasion_en_vez_de_abortar(self):
        self.r.ingest_serial_lines([reading("DER", "negro", conf=6.0)])
        self.assertTrue(self.r.border_hit)
        self.s.stop_drive = Mock()
        self.s.motor_stream = Mock()
        self.s.query_state_live = Mock(return_value=["# Encoders: izq=0.0 der=0.0"])
        self.s.set_tcs_stream = Mock()
        with patch("ronda_uvm.time.sleep"):
            self.r.evade_border(scene())
        self.assertFalse(self.r.border_hit)
        self.assertGreaterEqual(self.s.motor_stream.call_count, 2)  # retroceso + giro

    def test_conduccion_fluida_curva_suavemente_hacia_pieza_y_zona(self):
        # Trim 0.938 y signos físicos de motor_pwms
        l_fwd, r_fwd = motor_pwms(120, 0)
        self.assertEqual((l_fwd, r_fwd), (113, 120))
        l_right, r_right = motor_pwms(100, 30)  # Curva suave a la derecha: l < r, ambos > 0
        self.assertGreater(r_right, l_right)
        self.assertGreater(l_right, 0)
        l_piv_r, r_piv_r = motor_pwms(0, 92)    # Giro horario puro = (-86, 92)
        self.assertEqual((l_piv_r, r_piv_r), (-86, 92))
        # Detección de centroide de zona de color a la derecha
        frame = scene("blanco").frame
        frame[20:200, 380:620] = BGR["azul"]
        v = View(frame, CFG)
        zone = v.zone_target("azul")
        self.assertIsNotNone(zone)
        self.assertGreater(zone[0], v.cx)

    def test_jaw_closed_nunca_abre_garra_ya_abierta(self):
        self.s.send = Mock(return_value=["# PARADO"])
        self.assertFalse(self.r.jaw_closed)
        # Con la garra ya abierta, ga no envía nada al serial.
        self.r.jaw("ga", 1555)
        self.s.send.assert_not_called()
        self.assertFalse(self.r.jaw_closed)
        # Tras gc, jaw_closed pasa a True y ga sí abre exactamente una vez.
        self.r.jaw("gc", 960)
        self.assertTrue(self.r.jaw_closed)
        self.assertTrue(self.s.holding)
        self.r.jaw("ga", 1555)
        self.assertFalse(self.r.jaw_closed)
        self.assertFalse(self.s.holding)
        sent = [c.args[0] for c in self.s.send.call_args_list]
        self.assertEqual(sent, ["gc", "ga", "p"])
        # Un segundo ga consecutivo se ignora por completo.
        self.s.send.reset_mock()
        self.r.jaw("ga", 1555)
        self.s.send.assert_not_called()

    def test_captura_rapida_sin_floor_bloqueante_ni_lecturas_redundantes(self):
        v = scene(piece="rojo")
        self.r.view = Mock(return_value=v)
        self.r.floor = Mock(side_effect=AssertionError("floor() bloqueante no debe llamarse antes de gc"))
        self.s.drain_serial = Mock(return_value=[])
        self.s.floor = {"IZQ": "blanco", "DER": "blanco"}
        u_calls = []
        gc_at = None

        def fake_send(cmd, wait=.4, **kw):
            nonlocal gc_at
            if cmd == "u":
                u_calls.append(cmd)
                return ["# Ultrasonico (P7): 4.5 cm"]
            if cmd == "gc":
                gc_at = time.perf_counter()
                return []
            return ["# PARADO"]

        self.s.send = Mock(side_effect=fake_send)
        t0 = time.perf_counter()
        self.r.final_approach(v.objects[0], v)
        self.assertIsNotNone(gc_at)
        self.assertLess(gc_at - t0, 0.30)
        # 1 lectura en final_approach + 0 antes de gc + 1 opcional tras gc = 2 en total (nunca 9).
        self.assertLessEqual(len(u_calls), 2)
        self.assertTrue(self.r.jaw_closed)
        self.assertEqual(self.r.holding_color, "rojo")
        self.r.floor.assert_not_called()

    def test_traslado_por_color_en_mordazas_resiste_luz_y_rotacion(self):
        # Pieza roja desplazada, rotada y oscurecida dentro de la ROI entre mordazas sobre piso verde.
        frame = np.full((360, 640, 3), BGR["verde"], np.uint8)
        poly = np.array([[250, 235], [375, 220], [395, 345], [265, 355]], np.int32)
        cv2.fillConvexPoly(frame, poly, (12, 12, 145))  # rojo más oscuro por sombra
        v_held = View(frame, CFG)
        self.assertTrue(v_held.held_color("rojo"))
        self.assertFalse(v_held.held_color("azul"))
        # No debe invocar matchTemplate ni consultar P7 cuando el color en mordazas confirma carga.
        self.r.echo_optional = Mock(side_effect=AssertionError("No debe consultar P7 si el color ya confirma"))
        with patch("ronda_uvm.cv2.matchTemplate", side_effect=AssertionError("Prohibido matchTemplate en traslado")):
            self.assertTrue(self.r.transit_load_ok(v_held, "rojo"))
        # Si el color desaparece (p.ej. sombra extrema), P7 sano <= 7 cm rescata la sujeción.
        v_empty = scene("blanco")
        self.assertFalse(v_empty.held_color("rojo"))
        self.r.echo_optional = Mock(return_value=4.2)
        self.assertTrue(self.r.transit_load_ok(v_empty, "rojo"))
        # Si ni el color ni P7 confirman, informa pérdida real.
        self.r.echo_optional = Mock(return_value=24.0)
        self.assertFalse(self.r.transit_load_ok(v_empty, "rojo"))

    def test_tcs_reinicia_temporizador_tras_maniobras_y_resiste_reflejos(self):
        self.s.tcs_streaming = True
        self.s.floor = {"IZQ": "blanco", "DER": "blanco"}
        self.s.send = Mock(return_value=["# PARADO"])
        self.s.stop_drive = Mock()
        self.s.motor_stream = Mock()
        self.s.query_state_live = Mock(return_value=["# Encoders: izq=0.0 der=0.0"])
        self.s.set_tcs_stream = Mock(return_value=[])
        # Simula que tcs_seen_at quedó viejo (>2.5 s) antes de gc, ga y evade_border.
        old = time.monotonic() - 10.0
        self.r.tcs_seen_at = {"IZQ": old, "DER": old}
        self.r.jaw("gc", 960)
        self.assertEqual(self.r.effective_floor(scene()), ("blanco", "blanco"))
        self.assertEqual(self.r.tcs_ok, {"IZQ": True, "DER": True})
        self.r.tcs_seen_at = {"IZQ": old, "DER": old}
        self.r.jaw("ga", 1555)
        self.assertEqual(self.r.effective_floor(scene()), ("blanco", "blanco"))
        self.assertEqual(self.r.tcs_ok, {"IZQ": True, "DER": True})
        self.r.tcs_seen_at = {"IZQ": old, "DER": old}
        with patch("ronda_uvm.time.sleep"):
            self.r.evade_border(scene())
        self.assertEqual(self.r.effective_floor(scene()), ("blanco", "blanco"))
        self.assertEqual(self.r.tcs_ok, {"IZQ": True, "DER": True})
        # Reflejos puntuales (conf 1.5..2.0) no degradan el TCS ni disparan reinicio 'rt'.
        self.s.send.reset_mock()
        for conf in (1.6, 1.5, 1.8, 2.0, 1.7):
            self.r.ingest_serial_lines([reading("IZQ", "blanco", conf=conf)])
        self.assertEqual(self.r.tcs_ok, {"IZQ": True, "DER": True})
        self.r.tcs_retry_at = 0.0
        self.r.maybe_recover_sensors(stopped=False)
        self.s.send.assert_not_called()

    def test_view_mantiene_fov_completo_y_coord_640x360(self):
        # Rechaza resoluciones distintas a 640×360 (no recorta ni cambia resolución de captura).
        with self.assertRaises(ValueError):
            View(np.zeros((180, 320, 3), np.uint8), CFG)
        # Coloca piezas en los extremos izquierdo, derecho y centro para verificar 100% FOV.
        frame = np.full((360, 640, 3), BGR["blanco"], np.uint8)
        cv2.rectangle(frame, (24, 30), (84, 110), BGR["rojo"], -1)
        cv2.rectangle(frame, (550, 34), (610, 114), BGR["verde"], -1)
        cv2.rectangle(frame, (296, 228), (344, 282), BGR["azul"], -1)
        v = View(frame, CFG)
        self.assertEqual(v.frame.shape, (360, 640, 3))
        self.assertEqual(v.small_map.shape, (180, 320))
        by_color = {o[0]: o for o in v.objects}
        self.assertEqual(set(by_color), {"rojo", "verde", "azul"})
        self.assertAlmostEqual(by_color["rojo"][1], 24, delta=4)
        self.assertAlmostEqual(by_color["verde"][1], 550, delta=4)
        self.assertAlmostEqual(by_color["azul"][1] + by_color["azul"][3] / 2, 320, delta=4)
        # El monitor se actualiza como máximo 1 de cada 4 frames en hilo aparte.
        ok, raw_jpg = cv2.imencode(".jpg", frame)
        self.assertTrue(ok)
        raw_bytes = raw_jpg.tobytes()
        monitor = Mock(frame=None)
        r = Round(self.s, monitor=monitor)
        r.cfg = CFG
        self.s.camera = Mock(return_value=raw_bytes)
        orig_overlay = View.overlay
        overlay_calls = 0

        def counting_overlay(self_view, floor, sensors=None):
            nonlocal overlay_calls
            overlay_calls += 1
            return orig_overlay(self_view, floor, sensors)

        with patch.object(View, "overlay", counting_overlay):
            for _ in range(5):
                r.view()
            deadline = time.monotonic() + 2.0
            while monitor.frame is None and time.monotonic() < deadline:
                time.sleep(0.01)
            time.sleep(0.05)
        self.assertIsNotNone(monitor.frame)
        self.assertLessEqual(overlay_calls, 2)  # frames 0 y 4 de 5

    def test_session_http_keepalive_y_log_sin_fsync_por_linea(self):
        # 1. Verifica reutilización TCP (keep-alive) en Session.camera()
        accepts = 0

        class CountingServer(ThreadingHTTPServer):
            def get_request(self):
                nonlocal accepts
                accepts += 1
                return super().get_request()

        class KeepAliveHandler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def do_GET(self):
                body = b"\xff\xd8test\xff\xd9"
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Connection", "keep-alive")
                self.end_headers()
                self.wfile.write(body)

            def log_message(self, *args):
                pass

        srv = CountingServer(("127.0.0.1", 0), KeepAliveHandler)
        t = threading.Thread(target=srv.serve_forever, daemon=True)
        t.start()
        s = Session(Path(self.tmp.name))
        s.camera_port = srv.server_address[1]
        try:
            for _ in range(5):
                self.assertEqual(s.camera("raw", timeout=2), b"\xff\xd8test\xff\xd9")
            self.assertEqual(accepts, 1)
            # Simula servidor que cierra la conexión inesperadamente: debe reconectar sin fallar.
            s._http_conn.sock.close()
            self.assertEqual(s.camera("raw", timeout=2), b"\xff\xd8test\xff\xd9")
            self.assertEqual(accepts, 2)
        finally:
            s.close()
            srv.shutdown()
            srv.server_close()

        # 2. Verifica salida temprana de send("u") en modo ronda al recibir la línea P7
        s_u = Session(Path(self.tmp.name), Port([]))
        s_u.log = Mock()
        s_u.round_active = True
        s_u.port.readline = Mock(side_effect=[b"# Ultrasonico (P7): 5.1 cm\n", b"extra\n"])
        lines = s_u.send("u", .30)
        self.assertEqual(lines, ["# Ultrasonico (P7): 5.1 cm"])
        self.assertEqual(s_u.port.readline.call_count, 1)

        # 3. Verifica que Session.log() NO llama os.fsync() por línea y guarda todo al cierre
        s2 = Session(Path(self.tmp.name) / "logtest")
        s2.folder.mkdir()
        s2.round_active = True
        with contextlib.redirect_stdout(io.StringIO()), patch("pista_uvm.os.fsync") as fsync_mock:
            for i in range(25):
                s2.log("ronda observación", {"i": i})
            self.assertEqual(fsync_mock.call_count, 0)
            s2.close()
            self.assertEqual(fsync_mock.call_count, 1)
        lines = s2.journal.read_text(encoding="utf-8").splitlines()
        self.assertEqual(len(lines), 25)

    def test_benchmark_tiempo_por_frame_view_y_carga(self):
        frame = scene(piece="azul").frame
        # Calentamiento
        v = View(frame, CFG)
        self.assertTrue(self.r.transit_load_ok(v, "azul"))
        iterations = 30
        t0 = time.perf_counter()
        for _ in range(iterations):
            v = View(frame, CFG)
            ok = self.r.transit_load_ok(v, "azul")
            self.assertTrue(ok)
        avg_ms = (time.perf_counter() - t0) / iterations * 1000.0
        t1 = time.perf_counter()
        for _ in range(iterations):
            self.assertTrue(v.held_color("azul"))
        load_ms = (time.perf_counter() - t1) / iterations * 1000.0
        # Presupuesto holgado para CI/PC; garantiza <1 ms para chequeo de carga y View veloz.
        self.assertLess(load_ms, 1.0)
        self.assertLess(avg_ms, 25.0)

    def test_run_sin_ga_en_fallo_previo_y_sin_matchtemplate_en_traslado(self):
        # Escenario 1: falla antes de gc (eco lejano 19 cm) -> run() nunca debe enviar 'ga'.
        v_piece = scene(piece="rojo")
        sent_cmds = []

        def fake_send(cmd, wait=.4, **kw):
            sent_cmds.append(cmd)
            if cmd == "estado":
                return ["# Encoders: izq=0.0 der=0.0",
                        "# Giroscopio: OK rumbo=0.0 errores=0",
                        "# Garra: SLOT3 abrir pwm=255 ms=1555 cerrar pwm=255 ms=960"]
            if cmd == "u":
                return ["# Ultrasonico (P7): 19.0 cm"]
            return ["# PARADO"]

        self.s.send = Mock(side_effect=fake_send)
        self.s.floor = {"IZQ": "blanco", "DER": "blanco"}
        self.s.drain_serial = Mock(return_value=[])
        self.s.stop_drive = Mock()
        self.s.motor_stream = Mock()
        self.s.set_tcs_stream = Mock(return_value=[])
        self.r.floor = Mock(return_value=("blanco", "blanco"))
        views = iter([v_piece, v_piece])

        def next_view():
            try:
                return next(views)
            except StopIteration:
                raise ValueError("fin prueba")

        self.r.view = Mock(side_effect=next_view)
        with patch("ronda_uvm.VISION", ROOT / "vision"), patch("ronda_uvm.time.sleep"):
            with self.assertRaisesRegex(ValueError, "fin prueba"):
                self.r.run()
        self.assertNotIn("ga", sent_cmds)
        self.assertFalse(self.r.jaw_closed)

        # Escenario 2: captura + traslado con carga nunca llama cv2.matchTemplate.
        r3 = Round(self.s)
        r3.cfg = CFG
        sent_cmds.clear()

        def fake_send_ok(cmd, wait=.4, **kw):
            sent_cmds.append(cmd)
            if cmd == "estado":
                return ["# Encoders: izq=0.0 der=0.0",
                        "# Giroscopio: OK rumbo=0.0 errores=0",
                        "# Garra: SLOT3 abrir pwm=255 ms=1555 cerrar pwm=255 ms=960"]
            if cmd == "u":
                return ["# Ultrasonico (P7): 4.2 cm"]
            return ["# PARADO"]

        self.s.send = Mock(side_effect=fake_send_ok)
        r3.floor = Mock(return_value=("blanco", "blanco"))
        # Vista inicial, vista detección -> capture (post-gc view), vista traslado -> drive_fluid
        r3.view = Mock(side_effect=[v_piece, v_piece, v_piece, v_piece])
        r3.drive_fluid = Mock(side_effect=ValueError("traslado rapido ok"))
        with (patch("ronda_uvm.VISION", ROOT / "vision"),
              patch("ronda_uvm.time.sleep"),
              patch("ronda_uvm.cv2.matchTemplate", side_effect=AssertionError("Prohibido matchTemplate en traslado"))):
            with self.assertRaisesRegex(ValueError, "traslado rapido ok"):
                r3.run()
        self.assertIn("gc", sent_cmds)
        self.assertNotIn("ga", sent_cmds)
        self.assertTrue(r3.jaw_closed)
