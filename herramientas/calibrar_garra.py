#!/usr/bin/env python3
"""
Interfaz web en tiempo real para calibrar la garra de la MegaPi (prueba_componentes.ino).

Uso en la Raspberry Pi (recomendado, accediendo desde el navegador de la PC):
    python3 herramientas/calibrar_garra.py
    -> abre http://clc-wro-rm.local:8082

Uso en PC (si la MegaPi esta conectada directo por USB):
    python herramientas/calibrar_garra.py --puerto COM3
    -> abre http://localhost:8082

Modo simulacion sin hardware:
    python herramientas/calibrar_garra.py --demo
"""

import argparse
from collections import deque
import json
import os
from pathlib import Path
import re
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None


RE_GARRA = re.compile(
    r"#\s*Garra:\s*SLOT3\s+canal\s+([AB])\s+"
    r"sentido=([+-]?\d+)\s+"
    r"abrir\s+pwm=(\d+)\s+ms=(\d+)\s+"
    r"cerrar\s+pwm=(\d+)\s+ms=(\d+)\s+"
    r"sujetar\s+pwm=(\d+)"
)


def detectar_puerto():
    candidatos = [
        "/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0",
        "/dev/ttyUSB0",
        "/dev/ttyUSB1",
        "/dev/ttyACM0",
    ]
    for ruta in candidatos:
        if os.path.exists(ruta):
            return ruta
    if serial is not None:
        puertos = list(serial.tools.list_ports.comports())
        for p in puertos:
            desc = (p.description or "").lower()
            if "ch340" in desc or "usb-serial" in desc or "arduino" in desc or "megapi" in desc:
                return p.device
        if puertos:
            return puertos[0].device
    return None


class ControladorGarra:
    def __init__(self, puerto=None, baudios=115200, demo=False):
        self.puerto_nombre = puerto
        self.baudios = baudios
        self.demo = demo
        self.ser = None
        self.lock = threading.Lock()
        self.logs = deque(maxlen=200)
        self.conectado = False
        self.estado_motor = "QUIETA"
        self.ultimo_error = ""
        self.params = {
            "canal": "B",
            "sentido": 1,
            "pwmAbrir": 150,
            "msAbrir": 2015,
            "pwmCerrar": 150,
            "msCerrar": 800,
            "pwmSujetar": 60,
        }
        # Estado para movimiento continuo (hold-to-move)
        self._hold_activo = False
        self._hold_dir = 0          # +1 abrir, -1 cerrar
        self._hold_pwm = 150
        self._hold_inicio = 0.0
        self._hold_thread = None

    def _log(self, tipo, texto):
        self.logs.append({
            "t": time.strftime("%H:%M:%S"),
            "tipo": tipo,
            "msg": texto,
        })

    def conectar(self):
        if self.demo:
            self.conectado = True
            self.puerto_nombre = "DEMO"
            self._log("SYS", "Modo DEMO activo (sin puerto serial real)")
            return True

        if serial is None:
            self.ultimo_error = "pyserial no esta instalado (pip install pyserial)"
            self._log("ERR", self.ultimo_error)
            return False

        puerto = self.puerto_nombre or detectar_puerto()
        if not puerto:
            self.ultimo_error = "No se detecto ningun puerto serial de MegaPi"
            self._log("ERR", self.ultimo_error)
            return False

        try:
            self.ser = serial.Serial(puerto, self.baudios, timeout=0.15)
            self.puerto_nombre = puerto
            self._log("SYS", f"Conectado a {puerto} @ {self.baudios}. Esperando reinicio de MegaPi...")
            time.sleep(2.5)
            self.ser.reset_input_buffer()
            self.conectado = True
            self.ultimo_error = ""
            self.enviar("estado", esperar=0.6)
            return True
        except Exception as e:
            self.ultimo_error = f"Error abriendo {puerto}: {e}"
            self._log("ERR", self.ultimo_error)
            self.conectado = False
            return False

    def cerrar(self):
        self.paro_emergencia()
        with self.lock:
            if self.ser is not None:
                try:
                    self.ser.close()
                except Exception:
                    pass
                self.ser = None
            self.conectado = False

    def _parsear_linea(self, linea):
        m = RE_GARRA.search(linea)
        if m:
            self.params["canal"] = m.group(1)
            self.params["sentido"] = int(m.group(2))
            self.params["pwmAbrir"] = int(m.group(3))
            self.params["msAbrir"] = int(m.group(4))
            self.params["pwmCerrar"] = int(m.group(5))
            self.params["msCerrar"] = int(m.group(6))
            self.params["pwmSujetar"] = int(m.group(7))

    def _simular_demo(self, cmd):
        partes = cmd.strip().split()
        if not partes:
            return ["# PARADO"]
        c = partes[0]
        if c == "p":
            self.estado_motor = "QUIETA"
            return ["# PARADO"]
        if c == "gs":
            self.estado_motor = "QUIETA"
            return []
        if c == "ga":
            self.estado_motor = f"ABRIENDO ({self.params['msAbrir']} ms)"
            return []
        if c == "gc":
            self.estado_motor = f"CERRANDO ({self.params['msCerrar']} ms)"
            return []
        if c == "gp" and len(partes) >= 4:
            self.params["pwmAbrir"] = max(0, min(255, int(partes[1])))
            self.params["pwmCerrar"] = max(0, min(255, int(partes[2])))
            self.params["pwmSujetar"] = max(0, min(255, int(partes[3])))
        elif c == "gt" and len(partes) >= 3:
            self.params["msAbrir"] = max(0, min(3000, int(partes[1])))
            self.params["msCerrar"] = max(0, min(3000, int(partes[2])))
        elif c == "ginv":
            self.params["sentido"] = -self.params["sentido"]
        elif c == "gport" and len(partes) >= 2:
            self.params["canal"] = "B" if partes[1].lower() == "b" else "A"
        elif c == "guardar":
            return ["# Guardado en EEPROM (DEMO)"]
        elif c == "gm" and len(partes) >= 3:
            pwm = int(partes[1])
            ms = int(partes[2])
            self.estado_motor = f"MANUAL pwm={pwm} ({ms} ms)"
            return []
        p = self.params
        return [
            f"# Garra: SLOT3 canal {p['canal']}  sentido={p['sentido']}  "
            f"abrir pwm={p['pwmAbrir']} ms={p['msAbrir']}  "
            f"cerrar pwm={p['pwmCerrar']} ms={p['msCerrar']}  "
            f"sujetar pwm={p['pwmSujetar']}"
        ]

    def enviar(self, cmd, esperar=0.25, silencioso=False):
        cmd = cmd.strip()
        if not silencioso:
            self._log("TX", cmd)

        with self.lock:
            if self.demo:
                lineas = self._simular_demo(cmd)
                for l in lineas:
                    self._parsear_linea(l)
                    if not silencioso:
                        self._log("RX", l)
                return lineas

            if not self.conectado or self.ser is None:
                self._log("ERR", "No conectado a MegaPi")
                return []

            try:
                self.ser.write((cmd + "\n").encode("ascii", errors="ignore"))
                self.ser.flush()
            except Exception as e:
                self.ultimo_error = str(e)
                self._log("ERR", f"Fallo TX: {e}")
                return []

            lineas = []
            if esperar > 0:
                fin = time.monotonic() + esperar
                while time.monotonic() < fin:
                    try:
                        raw = self.ser.readline()
                    except Exception as e:
                        self._log("ERR", f"Fallo RX: {e}")
                        break
                    if raw:
                        texto = raw.decode("utf-8", errors="replace").strip()
                        if texto:
                            lineas.append(texto)
                            self._parsear_linea(texto)
                            if not silencioso:
                                self._log("RX", texto)
            return lineas

    def iniciar_hold(self, direccion, pwm):
        """Mantiene la garra moviendose hasta que se llame detener_hold()."""
        self.detener_hold(enviar_stop=False)
        pwm = max(0, min(255, int(pwm)))
        direccion = 1 if int(direccion) >= 0 else -1
        pwm_real = pwm * self.params["sentido"] * direccion

        self._hold_activo = True
        self._hold_dir = direccion
        self._hold_pwm = pwm_real
        self._hold_inicio = time.monotonic()
        self.estado_motor = "ABRIENDO (LIVE)" if direccion > 0 else "CERRANDO (LIVE)"
        self._log("TX", f"LIVE {'ABRIR' if direccion > 0 else 'CERRAR'} pwm={pwm_real}")

        def _bucle():
            while self._hold_activo:
                # Pulso de 450 ms renovado cada 180 ms para movimiento suave
                # y con seguridad automatica si se pierde la conexion.
                self.enviar(f"gm {self._hold_pwm} 450", esperar=0.0, silencioso=True)
                for _ in range(9):
                    if not self._hold_activo:
                        break
                    time.sleep(0.02)

        self._hold_thread = threading.Thread(target=_bucle, daemon=True)
        self._hold_thread.start()

    def detener_hold(self, enviar_stop=True):
        duracion_ms = 0
        estaba_activo = self._hold_activo
        self._hold_activo = False
        if estaba_activo and self._hold_inicio > 0:
            duracion_ms = int(round((time.monotonic() - self._hold_inicio) * 1000))
        if self._hold_thread is not None and self._hold_thread.is_alive():
            self._hold_thread.join(timeout=0.3)
        self._hold_thread = None
        if enviar_stop:
            self.enviar("gs", esperar=0.05, silencioso=not estaba_activo)
            self.estado_motor = "QUIETA"
            if estaba_activo:
                self._log("SYS", f"Detenido tras {duracion_ms} ms")
        return duracion_ms

    def pulso(self, direccion, pwm, ms):
        self.detener_hold(enviar_stop=False)
        pwm = max(0, min(255, int(pwm)))
        ms = max(0, min(3000, int(ms)))
        direccion = 1 if int(direccion) >= 0 else -1
        pwm_real = pwm * self.params["sentido"] * direccion
        self.estado_motor = f"PULSO {'ABRIR' if direccion > 0 else 'CERRAR'} {ms}ms"
        self.enviar(f"gm {pwm_real} {ms}", esperar=0.05)
        return {"pwm_enviado": pwm_real, "ms": ms}

    def paro_emergencia(self):
        self._hold_activo = False
        self.estado_motor = "PARO DE EMERGENCIA"
        self.enviar("p", esperar=0.15)
        self.enviar("gs", esperar=0.05, silencioso=True)
        self.estado_motor = "QUIETA"

    def estado_json(self):
        return {
            "conectado": self.conectado,
            "puerto": self.puerto_nombre,
            "demo": self.demo,
            "estado_motor": self.estado_motor,
            "hold_activo": self._hold_activo,
            "error": self.ultimo_error,
            "params": dict(self.params),
            "logs": list(self.logs)[-60:],
        }


HTML_PAGINA = r"""<!DOCTYPE html>
<html lang="es">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Calibrador de Garra - WRO / UVM 2026</title>
<style>
  :root {
    --bg: #0f1218;
    --panel: #171c26;
    --border: #2a3244;
    --text: #e8edf5;
    --muted: #93a1b7;
    --accent: #3b82f6;
    --green: #16a34a;
    --amber: #d97706;
    --red: #dc2626;
    --red-bright: #ef4444;
  }
  * { box-sizing: border-box; }
  body {
    margin: 0;
    padding: 16px;
    background: var(--bg);
    color: var(--text);
    font-family: system-ui, -apple-system, Segoe UI, Roboto, sans-serif;
  }
  .wrap { max-width: 1120px; margin: 0 auto; display: flex; flex-direction: column; gap: 14px; }
  header {
    display: flex; flex-wrap: wrap; align-items: center; justify-content: space-between;
    gap: 12px; background: var(--panel); border: 1px solid var(--border);
    border-radius: 12px; padding: 12px 16px;
  }
  .title { font-size: 18px; font-weight: 700; }
  .badge {
    display: inline-block; padding: 4px 10px; border-radius: 999px;
    font-size: 12px; font-weight: 600; background: #263043; color: var(--muted);
  }
  .badge.ok { background: #143622; color: #4ade80; }
  .badge.err { background: #3f1619; color: #f87171; }
  .estop {
    width: 100%;
    padding: 18px;
    font-size: 20px;
    font-weight: 800;
    letter-spacing: 0.06em;
    color: #fff;
    background: linear-gradient(180deg, var(--red-bright), var(--red));
    border: 2px solid #fca5a5;
    border-radius: 12px;
    cursor: pointer;
    box-shadow: 0 6px 20px rgba(220, 38, 38, 0.35);
    user-select: none;
  }
  .estop:active { transform: scale(0.99); }
  .grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(330px, 1fr)); gap: 14px; }
  .card {
    background: var(--panel); border: 1px solid var(--border);
    border-radius: 12px; padding: 16px; display: flex; flex-direction: column; gap: 12px;
  }
  .card h2 { margin: 0; font-size: 15px; color: #cbd5e1; text-transform: uppercase; letter-spacing: 0.05em; }
  .hold-row { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; }
  .btn {
    padding: 11px 14px; border: 0; border-radius: 8px; font-size: 14px; font-weight: 600;
    color: #fff; background: var(--accent); cursor: pointer; user-select: none;
    touch-action: none;
  }
  .btn:hover { filter: brightness(1.08); }
  .btn:active { transform: scale(0.98); }
  .btn.big { padding: 22px 12px; font-size: 16px; }
  .btn.open { background: #0284c7; }
  .btn.close { background: #d97706; }
  .btn.green { background: var(--green); }
  .btn.sec { background: #334155; }
  .btn.warn { background: #b45309; }
  .btn.active-hold { outline: 3px solid #fde047; filter: brightness(1.2); }
  .meter {
    display: grid; grid-template-columns: 1fr 1fr; gap: 8px;
    background: #0c0f15; border: 1px solid var(--border); border-radius: 8px; padding: 10px;
    font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
  }
  .meter .lbl { font-size: 11px; color: var(--muted); }
  .meter .num { font-size: 22px; font-weight: 700; color: #38bdf8; }
  .row { display: flex; flex-wrap: wrap; gap: 8px; align-items: center; }
  .field { display: grid; grid-template-columns: 130px 1fr 78px; gap: 8px; align-items: center; font-size: 13px; }
  input[type=range] { width: 100%; }
  input[type=number], input[type=text], select {
    background: #0c0f15; color: var(--text); border: 1px solid var(--border);
    border-radius: 6px; padding: 6px 8px; font-size: 13px; width: 100%;
  }
  .pulses { display: grid; grid-template-columns: repeat(5, 1fr); gap: 6px; }
  .pulses .btn { padding: 8px 4px; font-size: 12px; }
  #log {
    background: #0a0c10; border: 1px solid var(--border); border-radius: 8px;
    padding: 10px; height: 220px; overflow-y: auto;
    font-family: ui-monospace, SFMono-Regular, Menlo, monospace; font-size: 12px; line-height: 1.45;
  }
  .l-TX { color: #60a5fa; }
  .l-RX { color: #4ade80; }
  .l-SYS { color: #facc15; }
  .l-ERR { color: #f87171; }
  .hint { font-size: 12px; color: var(--muted); }
  #cam-box img { width: 100%; border-radius: 8px; border: 1px solid var(--border); background: #000; }
</style>
</head>
<body>
<div class="wrap">
  <header>
    <div>
      <div class="title">Calibrador de Garra en Tiempo Real</div>
      <div class="hint">Atajos: <b>Espacio / Esc</b> = Paro de emergencia &middot; Mantener <b>A / &larr;</b> = Abrir &middot; Mantener <b>D / &rarr;</b> = Cerrar</div>
    </div>
    <div class="row">
      <span id="b-conn" class="badge">Conectando...</span>
      <span id="b-motor" class="badge">QUIETA</span>
      <button class="btn sec" onclick="leerEstado()">Leer MegaPi</button>
    </div>
  </header>

  <button class="estop" onclick="paroEmergencia()">&#9888; PARO DE EMERGENCIA (ESPACIO / ESC) &#9888;</button>

  <div class="grid">
    <!-- CONTROL EN TIEMPO REAL -->
    <div class="card">
      <h2>1. Control Manual en Tiempo Real</h2>
      <div class="field">
        <label>PWM manual</label>
        <input id="pwm-manual-r" type="range" min="30" max="255" value="150" oninput="syncManualPwm(this.value)">
        <input id="pwm-manual" type="number" min="0" max="255" value="150" oninput="syncManualPwm(this.value)">
      </div>

      <div class="hold-row">
        <button id="btn-hold-open" class="btn big open"
          onpointerdown="startHold(1, event)" onpointerup="stopHold()" onpointerleave="stopHold()" onpointercancel="stopHold()">
          &#8592; MANTENER<br>ABRIR
        </button>
        <button id="btn-hold-close" class="btn big close"
          onpointerdown="startHold(-1, event)" onpointerup="stopHold()" onpointerleave="stopHold()" onpointercancel="stopHold()">
          MANTENER &#8594;<br>CERRAR
        </button>
      </div>

      <div class="meter">
        <div>
          <div class="lbl">ULTIMO TRAMO</div>
          <div class="num" id="m-last">0 ms</div>
        </div>
        <div>
          <div class="lbl">ACUMULADO NETO (+abrir / -cerrar)</div>
          <div class="num" id="m-acc">0 ms</div>
        </div>
      </div>

      <div class="row">
        <button class="btn sec" onclick="resetMeter()">Poner a 0</button>
        <button class="btn open" onclick="copiarAcumulado('abrir')">Usar |acum| &rarr; msAbrir</button>
        <button class="btn close" onclick="copiarAcumulado('cerrar')">Usar |acum| &rarr; msCerrar</button>
      </div>

      <div class="hint">Pulsos finos (ABRIR):</div>
      <div class="pulses">
        <button class="btn open" onclick="enviarPulso(1, 50)">+50</button>
        <button class="btn open" onclick="enviarPulso(1, 100)">+100</button>
        <button class="btn open" onclick="enviarPulso(1, 200)">+200</button>
        <button class="btn open" onclick="enviarPulso(1, 500)">+500</button>
        <button class="btn open" onclick="enviarPulso(1, 1000)">+1000</button>
      </div>

      <div class="hint">Pulsos finos (CERRAR):</div>
      <div class="pulses">
        <button class="btn close" onclick="enviarPulso(-1, 50)">-50</button>
        <button class="btn close" onclick="enviarPulso(-1, 100)">-100</button>
        <button class="btn close" onclick="enviarPulso(-1, 200)">-200</button>
        <button class="btn close" onclick="enviarPulso(-1, 500)">-500</button>
        <button class="btn close" onclick="enviarPulso(-1, 1000)">-1000</button>
      </div>

      <div class="row">
        <input id="pulso-custom" type="number" min="10" max="3000" value="300" style="width:100px">
        <span class="hint">ms</span>
        <button class="btn open" onclick="enviarPulso(1, +document.getElementById('pulso-custom').value)">Pulso Abrir</button>
        <button class="btn close" onclick="enviarPulso(-1, +document.getElementById('pulso-custom').value)">Pulso Cerrar</button>
      </div>
    </div>

    <!-- PARAMETROS MEGAPI -->
    <div class="card">
      <h2>2. Todos los Parametros (MegaPi)</h2>

      <div class="field">
        <label>PWM Abrir (0-255)</label>
        <input id="r-pwmAbrir" type="range" min="0" max="255" value="150" oninput="syncParam('pwmAbrir', this.value)">
        <input id="n-pwmAbrir" type="number" min="0" max="255" value="150" oninput="syncParam('pwmAbrir', this.value)">
      </div>
      <div class="field">
        <label>PWM Cerrar (0-255)</label>
        <input id="r-pwmCerrar" type="range" min="0" max="255" value="150" oninput="syncParam('pwmCerrar', this.value)">
        <input id="n-pwmCerrar" type="number" min="0" max="255" value="150" oninput="syncParam('pwmCerrar', this.value)">
      </div>
      <div class="field">
        <label>PWM Sujetar (0-255)</label>
        <input id="r-pwmSujetar" type="range" min="0" max="255" value="60" oninput="syncParam('pwmSujetar', this.value)">
        <input id="n-pwmSujetar" type="number" min="0" max="255" value="60" oninput="syncParam('pwmSujetar', this.value)">
      </div>
      <div class="field">
        <label>ms Abrir (0-3000)</label>
        <input id="r-msAbrir" type="range" min="0" max="3000" step="5" value="2015" oninput="syncParam('msAbrir', this.value)">
        <input id="n-msAbrir" type="number" min="0" max="3000" value="2015" oninput="syncParam('msAbrir', this.value)">
      </div>
      <div class="field">
        <label>ms Cerrar (0-3000)</label>
        <input id="r-msCerrar" type="range" min="0" max="3000" step="5" value="800" oninput="syncParam('msCerrar', this.value)">
        <input id="n-msCerrar" type="number" min="0" max="3000" value="800" oninput="syncParam('msCerrar', this.value)">
      </div>

      <div class="row">
        <span class="hint">Canal SLOT3:</span>
        <select id="sel-canal" style="width:90px" onchange="cambiarCanal(this.value)">
          <option value="B">Canal B</option>
          <option value="A">Canal A</option>
        </select>
        <span class="hint">Sentido: <b id="lbl-sentido">+1</b></span>
        <button class="btn sec" onclick="invertirSentido()">Invertir (ginv)</button>
      </div>

      <div class="row">
        <button class="btn" onclick="aplicarParams()">Aplicar a MegaPi (gp + gt)</button>
        <button class="btn green" onclick="guardarEeprom()">Guardar en EEPROM</button>
      </div>

      <div class="hint">Pruebas con los parametros actuales:</div>
      <div class="row">
        <button class="btn open" onclick="cmdSimple('ga')">Probar Abrir (ga)</button>
        <button class="btn close" onclick="cmdSimple('gc')">Probar Cerrar + Sujetar (gc)</button>
        <button class="btn sec" onclick="cmdSimple('gs')">Soltar motor (gs)</button>
      </div>
    </div>
  </div>

  <!-- CONSOLA Y CAMARA OPCIONAL -->
  <div class="grid">
    <div class="card">
      <h2>3. Consola Serial MegaPi</h2>
      <div id="log"></div>
      <div class="row">
        <input id="raw-cmd" type="text" placeholder="Comando manual (ej: estado, gm 120 300, guardar)" style="flex:1"
          onkeydown="if(event.key==='Enter') enviarRaw()">
        <button class="btn sec" onclick="enviarRaw()">Enviar</button>
      </div>
    </div>

    <div class="card">
      <h2>4. Camara del Robot (Opcional)</h2>
      <div class="row">
        <input id="cam-url" type="text" value="" style="flex:1" placeholder="http://clc-wro-rm.local:8080/stream">
        <button class="btn sec" onclick="toggleCam()">Mostrar / Ocultar</button>
      </div>
      <div id="cam-box" style="display:none">
        <img id="cam-img" alt="Stream del robot">
      </div>
      <div class="hint">Si <code>wro-vision.service</code> esta detenido para liberar <code>/dev/ttyUSB0</code>, el stream del puerto 8080 no estara activo.</div>
    </div>
  </div>
</div>

<script>
let holdActive = false;
let holdDir = 0;
let holdStartClient = 0;
let holdTimer = null;
let accMs = 0;
let lastMs = 0;
let paramsEditando = false;

document.getElementById('cam-url').value = `http://${location.hostname || 'clc-wro-rm.local'}:8080/stream`;

async function api(path, body = null) {
  const opts = body ? { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) } : {};
  const r = await fetch(path, opts);
  return await r.json();
}

function syncManualPwm(v) {
  document.getElementById('pwm-manual-r').value = v;
  document.getElementById('pwm-manual').value = v;
}

function syncParam(name, v) {
  paramsEditando = true;
  document.getElementById('r-' + name).value = v;
  document.getElementById('n-' + name).value = v;
}

function updateMeter(last, acc) {
  document.getElementById('m-last').textContent = `${last} ms`;
  document.getElementById('m-acc').textContent = `${acc >= 0 ? '+' : ''}${acc} ms`;
}

function resetMeter() {
  lastMs = 0;
  accMs = 0;
  updateMeter(lastMs, accMs);
}

function copiarAcumulado(destino) {
  const val = Math.min(3000, Math.abs(accMs));
  if (destino === 'abrir') syncParam('msAbrir', val);
  else syncParam('msCerrar', val);
}

async function startHold(dir, ev) {
  if (ev) ev.preventDefault();
  if (holdActive) return;
  holdActive = true;
  holdDir = dir;
  holdStartClient = performance.now();
  const pwm = +document.getElementById('pwm-manual').value || 150;
  document.getElementById(dir > 0 ? 'btn-hold-open' : 'btn-hold-close').classList.add('active-hold');
  holdTimer = setInterval(() => {
    const dt = Math.round(performance.now() - holdStartClient);
    updateMeter(dt, accMs + dir * dt);
  }, 40);
  await api('/api/hold/start', { dir, pwm });
}

async function stopHold() {
  if (!holdActive) return;
  holdActive = false;
  clearInterval(holdTimer);
  document.getElementById('btn-hold-open').classList.remove('active-hold');
  document.getElementById('btn-hold-close').classList.remove('active-hold');
  const res = await api('/api/hold/stop', {});
  const dt = res.duracion_ms || Math.round(performance.now() - holdStartClient);
  lastMs = dt;
  accMs += holdDir * dt;
  updateMeter(lastMs, accMs);
  refrescar();
}

async function enviarPulso(dir, ms) {
  const pwm = +document.getElementById('pwm-manual').value || 150;
  await api('/api/pulso', { dir, pwm, ms });
  lastMs = ms;
  accMs += dir * ms;
  updateMeter(lastMs, accMs);
  refrescar();
}

async function paroEmergencia() {
  if (holdActive) {
    holdActive = false;
    clearInterval(holdTimer);
    document.getElementById('btn-hold-open').classList.remove('active-hold');
    document.getElementById('btn-hold-close').classList.remove('active-hold');
  }
  await api('/api/estop', {});
  refrescar();
}

async function aplicarParams() {
  const body = {
    pwmAbrir: +document.getElementById('n-pwmAbrir').value,
    pwmCerrar: +document.getElementById('n-pwmCerrar').value,
    pwmSujetar: +document.getElementById('n-pwmSujetar').value,
    msAbrir: +document.getElementById('n-msAbrir').value,
    msCerrar: +document.getElementById('n-msCerrar').value,
  };
  await api('/api/params', body);
  paramsEditando = false;
  refrescar();
}

async function guardarEeprom() {
  await aplicarParams();
  await api('/api/cmd', { cmd: 'guardar', esperar: 0.5 });
  refrescar();
}

async function invertirSentido() {
  await api('/api/cmd', { cmd: 'ginv', esperar: 0.3 });
  paramsEditando = false;
  refrescar();
}

async function cambiarCanal(canal) {
  await api('/api/cmd', { cmd: 'gport ' + canal.toLowerCase(), esperar: 0.3 });
  paramsEditando = false;
  refrescar();
}

async function cmdSimple(cmd) {
  await api('/api/cmd', { cmd, esperar: 0.25 });
  refrescar();
}

async function leerEstado() {
  paramsEditando = false;
  await api('/api/cmd', { cmd: 'estado', esperar: 0.5 });
  refrescar();
}

async function enviarRaw() {
  const inp = document.getElementById('raw-cmd');
  const cmd = inp.value.trim();
  if (!cmd) return;
  inp.value = '';
  await api('/api/cmd', { cmd, esperar: 0.4 });
  refrescar();
}

function toggleCam() {
  const box = document.getElementById('cam-box');
  const img = document.getElementById('cam-img');
  if (box.style.display === 'none') {
    img.src = document.getElementById('cam-url').value;
    box.style.display = 'block';
  } else {
    img.src = '';
    box.style.display = 'none';
  }
}

async function refrescar() {
  try {
    const st = await api('/api/estado');
    const bConn = document.getElementById('b-conn');
    bConn.textContent = st.conectado ? `Conectado: ${st.puerto}` : `Desconectado (${st.error || 'sin puerto'})`;
    bConn.className = 'badge ' + (st.conectado ? 'ok' : 'err');
    document.getElementById('b-motor').textContent = st.estado_motor;

    if (!paramsEditando && st.params) {
      for (const k of ['pwmAbrir', 'pwmCerrar', 'pwmSujetar', 'msAbrir', 'msCerrar']) {
        document.getElementById('r-' + k).value = st.params[k];
        document.getElementById('n-' + k).value = st.params[k];
      }
      document.getElementById('sel-canal').value = st.params.canal;
      document.getElementById('lbl-sentido').textContent = st.params.sentido > 0 ? '+1' : '-1';
    }

    const logEl = document.getElementById('log');
    logEl.innerHTML = st.logs.map(l =>
      `<div class="l-${l.tipo}">[${l.t}] <b>${l.tipo}</b> ${l.msg.replace(/</g, '&lt;')}</div>`
    ).join('');
    logEl.scrollTop = logEl.scrollHeight;
  } catch (e) {}
}

window.addEventListener('keydown', (e) => {
  if (document.activeElement && ['INPUT', 'TEXTAREA', 'SELECT'].includes(document.activeElement.tagName)) {
    if (e.key === 'Escape') paroEmergencia();
    return;
  }
  if (e.code === 'Space' || e.key === 'Escape') {
    e.preventDefault();
    paroEmergencia();
  } else if (!e.repeat && (e.key === 'a' || e.key === 'A' || e.key === 'ArrowLeft')) {
    startHold(1, e);
  } else if (!e.repeat && (e.key === 'd' || e.key === 'D' || e.key === 'ArrowRight')) {
    startHold(-1, e);
  }
});

window.addEventListener('keyup', (e) => {
  if (['a', 'A', 'ArrowLeft', 'd', 'D', 'ArrowRight'].includes(e.key)) {
    stopHold();
  }
});

window.addEventListener('blur', () => { if (holdActive) stopHold(); });

refrescar();
setInterval(refrescar, 1000);
</script>
</body>
</html>
"""


def crear_handler(ctrl: ControladorGarra):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format, *args):
            pass

        def _json(self, data, code=200):
            raw = json.dumps(data, ensure_ascii=False).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def _leer_body(self):
            n = int(self.headers.get("Content-Length", "0"))
            if n <= 0:
                return {}
            return json.loads(self.rfile.read(n).decode("utf-8"))

        def do_GET(self):
            path = urlparse(self.path).path
            if path in ("/", "/index.html"):
                raw = HTML_PAGINA.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(raw)))
                self.end_headers()
                self.wfile.write(raw)
            elif path == "/api/estado":
                self._json(ctrl.estado_json())
            else:
                self.send_error(404)

        def do_POST(self):
            path = urlparse(self.path).path
            try:
                body = self._leer_body()
            except Exception as e:
                self._json({"ok": False, "error": str(e)}, code=400)
                return

            if path == "/api/estop":
                ctrl.paro_emergencia()
                self._json({"ok": True})
            elif path == "/api/hold/start":
                ctrl.iniciar_hold(body.get("dir", 1), body.get("pwm", 150))
                self._json({"ok": True})
            elif path == "/api/hold/stop":
                dur = ctrl.detener_hold(enviar_stop=True)
                self._json({"ok": True, "duracion_ms": dur})
            elif path == "/api/pulso":
                info = ctrl.pulso(body.get("dir", 1), body.get("pwm", 150), body.get("ms", 100))
                self._json({"ok": True, **info})
            elif path == "/api/params":
                gp = f"gp {int(body['pwmAbrir'])} {int(body['pwmCerrar'])} {int(body['pwmSujetar'])}"
                gt = f"gt {int(body['msAbrir'])} {int(body['msCerrar'])}"
                ctrl.enviar(gp, esperar=0.25)
                ctrl.enviar(gt, esperar=0.25)
                self._json({"ok": True, "params": ctrl.params})
            elif path == "/api/cmd":
                lineas = ctrl.enviar(str(body.get("cmd", "")), esperar=float(body.get("esperar", 0.3)))
                self._json({"ok": True, "lineas": lineas})
            else:
                self.send_error(404)

    return Handler


def main():
    ap = argparse.ArgumentParser(description="Interfaz web en tiempo real para calibrar la garra MegaPi.")
    ap.add_argument("--puerto", "-p", default=None, help="Puerto serial (ej. /dev/ttyUSB0 o COM3). Auto si se omite.")
    ap.add_argument("--baudios", "-b", type=int, default=115200, help="Velocidad serial (default 115200).")
    ap.add_argument("--host", default="0.0.0.0", help="IP de escucha (default 0.0.0.0).")
    ap.add_argument("--port", type=int, default=8082, help="Puerto HTTP (default 8082).")
    ap.add_argument("--demo", action="store_true", help="Modo simulacion sin MegaPi conectada.")
    args = ap.parse_args()

    ctrl = ControladorGarra(puerto=args.puerto, baudios=args.baudios, demo=args.demo)
    ctrl.conectar()

    server = ThreadingHTTPServer((args.host, args.port), crear_handler(ctrl))
    print(f"[OK] Calibrador de garra listo en http://localhost:{args.port} (y en http://clc-wro-rm.local:{args.port} si corre en la Pi)")
    print("     Ctrl+C para salir.")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n[+] Deteniendo y parando garra...")
    finally:
        ctrl.cerrar()
        server.server_close()


if __name__ == "__main__":
    main()
