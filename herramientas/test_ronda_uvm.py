"""Simulación de sensores, visión próxima y contabilidad. No abre el USB."""
import json
import math
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import cv2
import numpy as np

from pista_uvm import Session
from ronda_uvm import PIECES, Round, View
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
        r.wheels, r.last_gyro, r.errors = (0,0), .05, 0
        states = [
            ["# Encoders: izq=23.5 der=19.6","# Giroscopio: OK rumbo=1.52 errores=3"],
            ["# Encoders: izq=43.5 der=-0.4","# Giroscopio: NO"],
            ["# Encoders: izq=63.5 der=-20.4","# Giroscopio: OK rumbo=120.0 errores=3"],
            ["# Encoders: izq=83.5 der=-40.4","# Giroscopio: OK rumbo=126.0 errores=3"],
        ]
        self.s.drive = Mock(side_effect=states)
        for action in ("w","d","d","d"):
            r.pulse(action,scene())
        self.assertAlmostEqual(r.angle,(3.9+80)*90/634+6)
        self.assertEqual(r.state(states[1]),((43.5,-.4),None,None))

    def test_gyro_ausente_no_oculta_encoder_detenido(self):
        self.r.wheels = (0,0)
        self.s.drive = Mock(return_value=["# Encoders: izq=0.0 der=20.0"])
        with self.assertRaisesRegex(ValueError,"Encoder"):
            self.r.pulse("w",scene())

    def test_relectura_de_fondo_solo_para_avance(self):
        first = [53.2,224.9,225.3]
        def readings(values):
            return [[f"# Ultrasonico (P7): {n} cm"] for n in values]
        self.s.send = Mock(side_effect=readings(first+[225,225,225]))
        self.assertEqual(self.r.echo(path=True),53.2)
        for values,path in ((first,False),(first+[5.9]*3,True),([5.9,225,225],True)):
            self.s.send = Mock(side_effect=readings(values))
            with self.assertRaisesRegex(ValueError,"incompatibles"):
                self.r.echo(path=path)

    def test_aproximacion_final_desde_67_mm(self):
        v = scene(piece="azul")
        self.r.view = Mock(return_value=v)
        self.r.capture = Mock()
        self.r.pulse = Mock()
        for echoes, ok in (([6.7,6.3,5.9],True),([6.7,6.7],False),([18.9],False)):
            self.r.capture.reset_mock()
            self.r.echo = Mock(side_effect=echoes)
            if ok:
                self.r.final_approach(v.objects[0],v)
                self.r.capture.assert_called_once()
                self.assertEqual(self.r.pulse.call_count,2)
            else:
                with self.assertRaises(ValueError):
                    self.r.final_approach(v.objects[0],v)
                self.r.capture.assert_not_called()

    def test_arranque_segun_vista_y_ambos_tcs(self):
        for name in PIECES:
            for pair in ((name,name),(name,"blanco"),("blanco",name),("blanco","blanco"),
                         (name,PIECES[(PIECES.index(name)+1)%4])):
                with self.subTest(pair=pair):
                    self.s.send = Mock(return_value=["# Encoders: izq=0.0 der=0.0",
                        "# Giroscopio: OK rumbo=0.0 errores=0",
                        "# Garra: SLOT3 abrir pwm=255 ms=100 cerrar pwm=255 ms=100"])
                    self.s.floor = dict(zip(("IZQ","DER"),pair))
                    self.r.floor = Mock(return_value=pair)
                    v = scene()
                    self.r.view = Mock(return_value=v)
                    self.r.echo = Mock(return_value=200)
                    self.r.pulse = Mock(side_effect=ValueError("fin de escenario"))
                    with patch("ronda_uvm.VISION",ROOT/"vision"), self.assertRaisesRegex(ValueError,"fin de escenario"):
                        self.r.run()
                    self.assertEqual(self.r.pulse.call_args.args[0],"w")
                    self.assertEqual(self.r.pulse.call_args.kwargs.get("exiting",False),pair!=("blanco","blanco"))

    def test_marco_visual_bloquea_antes_del_primer_pulso(self):
        image = scene().frame
        cv2.line(image,(0,155),(639,130),(10,10,10),8)
        view = View(image,CFG)
        self.assertTrue(view.edge)
        self.s.drive = Mock()
        with self.assertRaisesRegex(ValueError,"Marco"):
            self.r.pulse("w",view)
        self.s.drive.assert_not_called()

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
        for series in ((5.9,18.9,170.),(18.9,18.9,18.9),(6.1,6.1,6.1)):
            self.s.send = Mock(side_effect=[[f"# Ultrasonico (P7): {d} cm"] for d in series])
            self.r.jaw = Mock()
            with self.assertRaises(ValueError):
                self.r.capture(v.objects[0],v)
            self.r.jaw.assert_not_called()
            self.assertEqual(sum(self.r.counts.values()),0)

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
        self.r.view = Mock(side_effect=[v,scene()])
        self.r.echo = Mock(return_value=5.9)
        self.r.floor = Mock(return_value=("blanco","blanco"))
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
        for name in (*PIECES, "azul", "rojo"):
            pick = scene(piece=name)
            inside = scene(name,name)
            deposited = scene(name,name,y=166)
            self.r.view = Mock(side_effect=[pick,pick,inside,inside,inside,deposited,deposited])
            self.r.floor = Mock(side_effect=[("blanco","blanco"),(name,name)])
            self.r.echo = Mock(side_effect=[5.9]*4+[19.,19.])
            self.r.trail = ["w","w"]
            self.r.capture(pick.objects[0],pick)
            self.r.release(name)
        self.assertEqual(self.r.counts,dict(amarillo=1,verde=1,rojo=2,azul=2))
        pick = scene(piece="azul")
        inside = scene("azul","azul")
        self.r.view = Mock(side_effect=[pick,pick,inside,inside,inside,scene("azul")])
        self.r.floor = Mock(side_effect=[("blanco","blanco"),("azul","azul")])
        self.r.echo = Mock(side_effect=[5.9]*4+[20.])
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
                    sectors = [surface(*neighbor(angle+d)) for d in (-90,0,90)]
                    v = Mock(objects=[],edge=False,sectors=sectors,frame=frame)
                    v.ground_ahead.return_value = sectors[1]
                    return v
                def floor():
                    pair = (surface(*pos),)*2
                    self.s.floor = dict(zip(("IZQ","DER"),pair))
                    return pair
                def pulse(action,v,allowed=("blanco",*PIECES),exiting=False):
                    nonlocal angle
                    steps.append(action)
                    self.assertLess(len(steps),150,"El recorrido entró en un ciclo")
                    if action=="w":
                        pos[:] = neighbor(angle)
                        self.assertIn(surface(*pos),allowed)
                        r.x,r.y = [(n-o)*15 for n,o in zip(pos,start)]
                    else:
                        angle += 90 if action=="d" else -90
                    r.angle = angle
                    floor()
                self.s.send = Mock(return_value=["# Encoders: izq=0.0 der=0.0",
                    f"# Giroscopio: OK rumbo={heading}.0 errores=0",
                    "# Garra: SLOT3 abrir pwm=255 ms=100 cerrar pwm=255 ms=100"])
                r.view,r.floor,r.pulse,r.echo = view,floor,pulse,lambda **_:100.
                r.run()
                self.assertEqual(sum(r.counts.values()),0)
                self.assertTrue(set(PIECES).issubset(r.ground.values()))
