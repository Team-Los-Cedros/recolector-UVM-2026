"""Consola de práctica UVM. Ejecutar en la Pi, o usar --demo en la PC."""
import argparse
from contextlib import ExitStack
from datetime import datetime
import http.client
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
from pathlib import Path
import re
import shutil
import signal
import statistics
import subprocess
import sys
import tempfile
import threading
import time

VISION = Path("/home/pi/WRO-RM-2026/vision")
COLORS = "blanco amarillo verde rojo azul negro".split()
HELP = """
Lecturas: estado | piso | eco | cal | cero (encoders)
Medición: marca = iniciar tramo | medir = ver grados de cada rueda desde la marca.
Con marca activa, cada pulso w/s/a/d informa la medida acumulada.
Calibrar: c COLOR [i|d] | gt MS_ABRIR MS_CERRAR | gp PWM_ABRIR PWM_CERRAR PWM_SUJETAR
          tg 1|4|16|60 | tt MS | guardar (EEPROM)
Borde: margen LIBRE_CM VELOCIDAD_MAX_CM_S RESERVA_CM INERCIA_CM (medidos)
Control: w/s/a/d [ms] = adelante/atrás/izquierda/derecha a PWM 80
         abrir/cerrar [ms] = pulso a PWM 150 | p = parar todo | Enter = parar
Autonomía: auto COLOR pieza|torre PULSO_MS EX_MAX CONF_MIN EY_CIERRE
                ECO_MIN_CM ECO_MAX_CM CIERRE_MS SUELTA_MS META_IZQ META_DER TOL_GRADOS
           ronda = búsqueda y reparto a bordo | ronda boton = esperar botón físico
Cámara: ver COLOR|torre | muestra | foto | geometria CX Y1:MM1 Y2:MM2 Y3:MM3 ... (cerca a lejos)
Registro: nota TEXTO | ayuda | fin
"""

def parse_floor_line(line):
    """Analiza una línea TCS sin abortar. Devuelve (side, color, conf, ok, border, reason) o None."""
    if not line.startswith("TCS "):
        return None
    side_m = re.match(r"TCS (IZQ|DER)\b", line)
    side = side_m[1] if side_m else "?"
    if "SATURADO" in line:
        return side, None, 0.0, False, False, f"{side} saturado"
    match = re.fullmatch(r"TCS (IZQ|DER) C=\d+ .* -> (\w+) \(conf ([\d.]+)\)", line)
    if not match:
        return side, None, 0.0, False, False, "Lectura de piso inválida: " + line
    side, color, conf = match.groups()
    conf_val = float(conf)
    if color not in COLORS or conf_val <= 2:
        return side, None, conf_val, False, False, f"{side} {color} confianza {conf}"
    if color == "negro":
        return side, "negro", conf_val, True, True, f"{side} negro confianza {conf}"
    return side, color, conf_val, True, False, ""


def floor_color(line):
    match = re.fullmatch(r"TCS (IZQ|DER) C=\d+ .* -> (\w+) \(conf ([\d.]+)\)", line)
    if not match:
        raise ValueError("Lectura de piso inválida: " + line)
    side, color, conf = match.groups()
    if color not in COLORS or color == "negro" or float(conf) <= 2:
        raise ValueError(f"{side} {color} confianza {conf}")
    return side, color


def check_restart(lines):
    if any("prueba de componentes" in line or "# LISTO." in line for line in lines):
        raise RuntimeError("La MegaPi se reinició durante la prueba.")


def durable(path, data):
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as f:
        temp = Path(f.name)
        try:
            f.write(data)
            f.flush()
            os.fsync(f.fileno())
        except BaseException:
            f.close()
            temp.unlink(missing_ok=True)
            raise
    if path.exists():
        os.chmod(temp, path.stat().st_mode & 0o777)
    os.replace(temp, path)
    if os.name == "posix":
        directory = os.open(path.parent, os.O_RDONLY)
        try:
            os.fsync(directory)
        finally:
            os.close(directory)


class RoundMonitor(ThreadingHTTPServer):
    """Sirve la última imagen analizada en la ronda desde el túnel SSH."""
    frame = None

    def __init__(self):
        super().__init__(("127.0.0.1", 8082), RoundMonitorHandler)


class RoundMonitorHandler(BaseHTTPRequestHandler):
    PAGE = """<!doctype html>
<html lang="es"><meta charset="utf-8"><title>Visión de ronda UVM</title>
<style>body{margin:2rem;background:#141414;color:#eee;font:1rem system-ui}
img{display:block;width:min(100%,960px);height:auto;background:#252525}</style>
<h1>Visión de ronda UVM</h1>
<p id="status">Esperando la primera observación…</p>
<img id="frame" width="640" height="360" alt="Cámara del robot con detecciones">
<script>
const frame = document.getElementById('frame');
const statusLine = document.getElementById('status');
async function refresh() {
  try {
    const response = await fetch('/frame.jpg', {cache:'no-store'});
    if (response.ok) {
      const next = URL.createObjectURL(await response.blob());
      if (frame.src) URL.revokeObjectURL(frame.src);
      frame.src = next;
      statusLine.textContent = 'Última observación de la ronda. Recuadro amarillo: primera candidata.';
    } else {
      statusLine.textContent = 'Esperando la primera observación…';
    }
  } catch {
    statusLine.textContent = 'Conexión con la ronda cerrada.';
  }
  setTimeout(refresh, 300);
}
refresh();
</script></html>""".encode()

    def do_GET(self):
        if self.path == "/":
            body, content_type = self.PAGE, "text/html; charset=utf-8"
        elif self.path == "/frame.jpg":
            body, content_type = self.server.frame, "image/jpeg"
            if body is None:
                self.send_response(204)
                self.end_headers()
                return
        else:
            self.send_error(404)
            return
        self.send_response(200)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def log_message(self, format, *args):
        pass


class Session:
    def __init__(self, folder, port=None):
        self.folder = folder
        self.port = port
        self.start = time.monotonic()
        self.floor = {}
        self.free = 0.0
        self.encoder_origin = None
        self.speed = self.reserve = self.coast = 0.0
        self.journal = folder / "bitacora.jsonl"
        self.autonomous = False
        self.holding = False
        self.round_active = False
        self.tcs_streaming = False
        self.monitor = None
        self.frame_provider = None
        self.hw_latch_supported = False
        self.hw_primitives_supported = False
        self.use_gyro = True
        self.camera_host = "127.0.0.1"
        self.camera_port = 8080
        self._log_fp = None
        self._log_pending = 0
        self._log_last_flush = self.start
        self._http_conn = None

    def flush_log(self, *, sync=False, close=False):
        if self._log_fp is not None and not self._log_fp.closed:
            try:
                self._log_fp.flush()
                if sync:
                    os.fsync(self._log_fp.fileno())
            finally:
                if close:
                    self._log_fp.close()
                    self._log_fp = None
            self._log_pending = 0
            self._log_last_flush = time.monotonic()

    def close(self):
        self.flush_log(sync=True, close=True)
        if self._http_conn is not None:
            try:
                self._http_conn.close()
            except OSError:
                pass
            self._http_conn = None

    def log(self, event, value):
        now = time.monotonic()
        record = {"hora": datetime.now().astimezone().isoformat(timespec="milliseconds"),
                  "seg": round(now - self.start, 3), "evento": event, "dato": value}
        line = json.dumps(record, ensure_ascii=False) + "\n"
        if self.round_active:
            if self._log_fp is None or self._log_fp.closed:
                self._log_fp = self.journal.open("a", encoding="utf-8", buffering=8192)
                self._log_pending = 0
                self._log_last_flush = now
            self._log_fp.write(line)
            self._log_pending += 1
            if self._log_pending >= 20 or now - self._log_last_flush >= 1.0:
                self._log_fp.flush()
                self._log_pending = 0
                self._log_last_flush = now
        else:
            if self._log_fp is not None and not self._log_fp.closed:
                self._log_fp.write(line)
                self.flush_log(sync=False, close=True)
            else:
                with self.journal.open("a", encoding="utf-8") as f:
                    f.write(line)
        print(f"[{record['seg']:.1f}s] {event} > {value}", flush=True)

    def send(self, cmd, wait=.4, *, floor_pair=False):
        self.log("TX", cmd)
        if cmd == "p":
            self.tcs_streaming = False
        elif cmd == "t":
            self.tcs_streaming = not self.tcs_streaming
        if self.port is None:
            return []
        self.port.write((cmd + "\n").encode())
        end = time.monotonic() + wait
        lines = []
        sides = set()
        while time.monotonic() < end:
            line = self.port.readline().decode(errors="replace").strip()
            if line:
                lines.append(line)
                if line.startswith("# Paro enclavado:"):
                    self.hw_latch_supported = True
                    self.hw_primitives_supported = True
                if floor_pair and line.startswith(("TCS IZQ ", "TCS DER ")):
                    sides.add(line[4:7])
                    if len(sides) == 2:
                        break
                if self.round_active and ((cmd == "p" and line == "# PARADO")
                                          or (cmd == "estado" and line.startswith("# Garra: SLOT3"))
                                          or (cmd == "u" and line.startswith("# Ultrasonico (P7):"))
                                          or (cmd == "ba" and line in ("# BOTON ARMADO", "# BOTON ESPERA SOLTAR"))
                                          or (cmd == "bd" and line in ("# BOTON DESARMADO", "# PARO ENCLAVADO"))
                                          or (cmd.startswith("ge ") and (line.startswith("# GIRO ") or line == "# PARO ENCLAVADO"))
                                          or (cmd.startswith("me ") and (line.startswith("# RECTO ") or line == "# PARO ENCLAVADO"))
                                          or line in ("# PARO BOTON", "# PARO ENCLAVADO")):
                    break
        self.log("RX", "\n".join(lines))
        if self.autonomous:
            check_restart(lines)
        return lines

    def stream(self, cmd):
        if self.holding and cmd == "t":
            try:
                return self.send("t", .52)
            finally:
                self.send("t", .16)
        stopped = self.send("p")
        if self.autonomous and "# PARADO" not in stopped:
            raise RuntimeError("La MegaPi no confirmó la parada antes de leer sensores.")
        try:
            return self.send(cmd, .52 if self.round_active and cmd == "t" else 1.65)
        finally:
            stopped = self.send("p")
            if self.autonomous and "# PARADO" not in stopped:
                raise RuntimeError("La MegaPi no confirmó la parada tras leer sensores.")

    def drive(self, command, ms, allowed=None, *, round_guard=False, exiting=False):
        cost = self.speed * ms / 1000 + self.coast
        if not round_guard and self.free - cost <= self.reserve:
            raise ValueError("Pulso bloqueado por margen. Mide de nuevo o acorta el pulso.")
        hold = round_guard and self.holding
        stopped = self.send("m 0 0 20" if hold else "p")
        floor = self.floor.copy()
        seen = set()
        def observe(line):
            if allowed is not None:
                check_restart([line])
            if line.startswith("TCS "):
                try:
                    side, color = floor_color(line)
                except ValueError as exc:
                    return str(exc)
                if allowed is not None and color not in allowed:
                    return f"{side} detectó {color} fuera del tramo previsto"
                if not exiting and color == "blanco" and floor.get(side) in COLORS[1:5]:
                    return f"{side} pasó de zona de color a blanco"
                seen.add(side)
                floor[side] = color
            return ""
        try:
            if allowed is not None and not hold and "# PARADO" not in stopped:
                raise RuntimeError("La MegaPi no confirmó la parada inicial.")
            initial = self.send("t", .34, floor_pair=True) if round_guard else self.send("t", .55)
            for line in initial:
                reason = observe(line)
                if reason:
                    raise ValueError(reason)
            if self.port and len(seen) != 2:
                raise ValueError("Faltan lecturas de ambos TCS.")
            if not round_guard:
                self.free -= cost
                self.log("margen restante cm", round(self.free,2))
            self.log("TX", command)
            if self.port:
                self.port.write((command+"\n").encode())
                deadline = time.monotonic() + ms/1000 + .16
                samples = []
                last = dict.fromkeys(seen,time.monotonic())
                during = set()
                while time.monotonic() < deadline:
                    line = self.port.readline().decode(errors="replace").strip()
                    if any(time.monotonic()-t > .32 for t in last.values()):
                        self.port.write(b"p\n")
                        self.free = 0
                        self.log("freno","se perdio el flujo TCS")
                        if allowed is not None:
                            raise ValueError("Se perdió el flujo TCS durante el pulso.")
                        break
                    if line:
                        for side in seen:
                            if line.startswith("TCS "+side+" "):
                                last[side] = time.monotonic()
                                during.add(side)
                        samples.append(line)
                        reason = observe(line)
                        if reason:
                            self.port.write(b"p\n")
                            self.log("freno",reason)
                            self.free = 0
                            if allowed is not None:
                                raise ValueError(reason)
                            break
                self.floor = floor
                self.log("piso en movimiento",samples)
                if allowed is not None and during != seen:
                    raise ValueError("Faltó una lectura TCS durante el pulso o su parada.")
        except BaseException:
            self.free = 0
            hold = False
            raise
        finally:
            if hold:
                self.send("m 0 0 20", .08)
                self.send("t", .16)
            else:
                if self.port and not round_guard:
                    self.port.write(b"p\n")
                stopped = self.send("p")
        if allowed is not None and not hold and "# PARADO" not in stopped:
            raise RuntimeError("La MegaPi no confirmó la parada del pulso.")
        state = self.send("estado")
        if self.port and not any("# Garra: SLOT3" in line for line in state):
            raise RuntimeError("Sin estado de la MegaPi después del pulso.")
        return state

    def set_tcs_stream(self, enabled):
        want = bool(enabled)
        if self.tcs_streaming == want:
            return []
        return self.send("t", .18 if want else .08, floor_pair=want)

    def motor_stream(self, left, right, ms):
        """Actualiza PWM de ruedas con watchdog sin detener entre fotogramas."""
        cmd = f"m {int(left)} {int(right)} {int(ms)}"
        if self.port is not None:
            self.port.write((cmd + "\n").encode())
        return cmd

    def stop_drive(self):
        """Detiene la tracción conservando la fuerza de sujeción de la garra si hay carga."""
        if self.holding:
            return self.send("m 0 0 20", .08)
        return self.send("p", .25)

    def drain_serial(self, max_lines=32):
        """Lee líneas ya disponibles del puerto serial sin bloquear el lazo de cámara."""
        if self.port is None:
            return []
        lines = []
        waiting = getattr(self.port, "in_waiting", None)
        if isinstance(waiting, int):
            while self.port.in_waiting > 0 and len(lines) < max_lines:
                raw = self.port.readline()
                if not isinstance(raw, (bytes, bytearray)) or not raw:
                    break
                line = raw.decode(errors="replace").strip()
                if line:
                    lines.append(line)
        else:
            for _ in range(max_lines):
                raw = self.port.readline()
                if not isinstance(raw, (bytes, bytearray)) or not raw:
                    break
                line = raw.decode(errors="replace").strip()
                if line:
                    lines.append(line)
        if lines and self.autonomous:
            check_restart(lines)
        return lines

    def query_state_live(self, wait=.22):
        """Consulta encoders/giroscopio/garra sin detener las ruedas."""
        return self.send("estado", wait)

    def camera(self, url, timeout=5):
        path = "/" + url.lstrip("/")
        last_exc = None
        for attempt in range(2):
            try:
                if self._http_conn is None:
                    self._http_conn = http.client.HTTPConnection(
                        self.camera_host, self.camera_port, timeout=timeout)
                else:
                    self._http_conn.timeout = timeout
                    if self._http_conn.sock is not None:
                        self._http_conn.sock.settimeout(timeout)
                self._http_conn.request("GET", path, headers={"Connection": "keep-alive"})
                resp = self._http_conn.getresponse()
                data = resp.read()
                if resp.status >= 400:
                    raise OSError(f"HTTP {resp.status} en {path}")
                return data
            except (http.client.HTTPException, OSError) as exc:
                last_exc = exc
                if self._http_conn is not None:
                    try:
                        self._http_conn.close()
                    except OSError:
                        pass
                    self._http_conn = None
                if attempt == 1:
                    if isinstance(exc, OSError):
                        raise
                    raise OSError(f"Error HTTP en {path}: {exc}") from exc
        raise OSError(str(last_exc))

    def measure_encoders(self, state, *, mark=False):
        try:
            left, right = StraightTrial.encoders(state)
        except RuntimeError as exc:
            raise ValueError("Sin lectura de ambos encoders. Reintenta con el robot conectado.") from exc
        if mark:
            self.encoder_origin = (left, right)
        left -= self.encoder_origin[0]
        right -= self.encoder_origin[1]
        self.log("tramo encoder", {"izq_grados": round(left, 2), "der_grados": round(right, 2)})

    def command(self, line):
        self.log("operador", line)
        args = line.lower().split() or ["p"]
        cmd, values = args[0], args[1:]
        if cmd == "nota" and values:
            return
        if cmd == "ayuda":
            print(HELP)
        elif cmd in ("marca", "medir") and not values:
            if cmd == "medir" and self.encoder_origin is None:
                raise ValueError("Escribe marca al inicio del tramo.")
            self.measure_encoders(self.send("estado"), mark=cmd == "marca")
        elif cmd == "margen" and len(values) == 4:
            free, speed, reserve, coast = map(float, values)
            if not all(math.isfinite(v) and v > 0 for v in (free,speed,reserve,coast)) or free <= reserve:
                raise ValueError("Usa cuatro medidas positivas y libre mayor que reserva.")
            self.floor.clear()
            self.free, self.speed, self.reserve, self.coast = free,speed,reserve,coast
        elif cmd in ("auto", "ronda"):
            if cmd == "ronda":
                if not set(values).issubset({"boton", "sin_gyro"}):
                    raise ValueError("Usa ronda, ronda boton o ronda boton sin_gyro.")
                from ronda_uvm import ButtonStop, Round
                use_gyro = self.use_gyro and ("sin_gyro" not in values)
                trial = Round(self, self.monitor, use_gyro=use_gyro)
            else:
                ButtonStop = ()
                trial = StraightTrial(self, values)
            if self.port is None:
                self.log(cmd + " demo", "Parámetros válidos. El ciclo simulado se prueba con unittest.")
            else:
                self.autonomous = True
                self.round_active = cmd == "ronda"
                abort = None
                stopped_by_button = False
                try:
                    if cmd == "ronda" and "boton" in values:
                        trial.wait_button()
                    trial.run()
                except ButtonStop as exc:
                    stopped_by_button = True
                    abort = str(exc)
                except (ValueError, OSError, RuntimeError, KeyError) as exc:
                    abort = str(exc)
                finally:
                    self.holding = False
                    self.round_active = False
                    self.autonomous = False
                    self.free = 0
                    self.flush_log(sync=True, close=True)
                    if "# PARADO" not in self.send("p"):
                        raise RuntimeError("Parada sin confirmación. Comprueba el robot físicamente.")
                if stopped_by_button:
                    self.log("ronda parada botón", abort)
                    return True
                if abort is not None:
                    self.log(cmd + " abortado", abort)
                    return False
        elif cmd in ("w","s","a","d","abrir","cerrar") and len(values) <= 1:
            ms = number(values[0] if values else 150, 20, 750)
            movement = {"w":"m 80 80", "s":"m -80 -80", "a":"m 80 -80",
                        "d":"m -80 80", "abrir":"gm 150", "cerrar":"gm -150"}
            pulse = f"{movement[cmd]} {ms}"
            if cmd in ("abrir","cerrar"):
                if self.free <= self.reserve:
                    raise ValueError("Mide el margen con la garra en su máxima extensión antes del pulso.")
                self.send(pulse, ms/1000 + .12)
                self.free = 0  # Cambió el contorno físico de las mordazas.
                self.send("estado")
            else:
                state = self.drive(pulse, ms)
                if self.encoder_origin is not None:
                    self.measure_encoders(state)
        elif cmd == "eco" and not values:
            lines = self.stream("uv")
            cm = [float(m[1]) for s in lines if (m := re.search(r"P7\): ([\d.]+) cm", s))]
            misses = sum("SIN ECO" in s or "FUERA DE RANGO" in s for s in lines)
            self.log("eco", f"{len(cm)} válidos, {misses} sin eco/fuera de rango" +
                     (f", min/mediana/max cm {min(cm)}/{statistics.median(cm)}/{max(cm)}" if cm else ""))
        elif cmd == "piso" and not values:
            self.stream("t")
        elif cmd in ("cal","estado","p","cero") and not values:
            if cmd == "cero":
                self.encoder_origin = None
            self.send("er" if cmd == "cero" else cmd)
        elif cmd == "guardar" and not values:
            result = self.send("guardar", 1)
            if self.port and "# Guardado en EEPROM" not in result:
                raise RuntimeError("Sin confirmación de EEPROM. Revisar antes de continuar.")
            self.send("cal")
            self.send("estado")
        elif cmd == "c" and len(values) in (1,2) and values[0] in COLORS and (
                len(values) == 1 or values[1] in ("i","d")):
            self.send(" ".join(args), 2.5)
        elif cmd in ("gt","gp","tt","tg"):
            limits = {"gt":[(1,3000)]*2, "gp":[(0,255)]*3, "tt":[(3,614)], "tg":[(1,60)]}
            if len(values) != len(limits[cmd]) or (cmd == "tg" and values[0] not in ("1","4","16","60")):
                raise ValueError("Parámetros incorrectos. Escribe ayuda.")
            for value, bounds in zip(values, limits[cmd]):
                number(value, *bounds)
            self.send(" ".join(args), 1)
        elif cmd == "ver" and len(values) == 1 and values[0] in (*COLORS[1:5], "torre"):
            if self.port:
                mode = "TORRE_REC" if values[0] == "torre" else "ARTEFACTO&c=" + values[0].upper()
                self.log("vision", self.camera("modo?m=" + mode).decode())
        elif cmd == "muestra" and not values:
            if self.port:
                items = json.loads(self.camera("telemetria?ultimos=20"))["items"]
                recent = [r for r in items if r.get("tipo")=="vision" and 0 <= time.time()-r["t_epoch"] < 2]
                if not recent:
                    raise ValueError("Sin detección reciente. Abre el stream y repite.")
                self.log("detección",recent[-1])
        elif cmd == "foto" and not values:
            if self.port:
                data = self.camera("raw")
                if not (data.startswith(b"\xff\xd8") and data.endswith(b"\xff\xd9")):
                    raise ValueError("Sin fotograma completo. Abre el stream y repite.")
                photo = self.folder / (datetime.now().strftime("%H%M%S-%f")+".jpg")
                durable(photo, data)
                self.log("foto", photo.name)
        elif cmd == "geometria":
            path = VISION / "config.json" if self.port else self.folder / "config-demo.json"
            cfg = json.loads(path.read_text(encoding="utf8"))
            geometry = measured_geometry(values, cfg["camara"])
            cfg["geometria"].update(geometry)
            data = json.dumps(cfg, indent=2, ensure_ascii=False).encode()
            durable(self.folder / ("geometria-"+datetime.now().strftime("%H%M%S-%f")+".json"), data)
            durable(path, data)
            self.log("geometria guardada", geometry)
            print("Se aplicará al reiniciar visión. Termina con fin y vuelve a entrar.")
        else:
            raise ValueError("Orden inválida. Escribe ayuda.")


class StraightTrial:
    """Ciclo de una pieza en un tramo recto medido, con la garra ya abierta."""

    def __init__(self, session, values):
        if len(values) != 13 or values[0] not in COLORS[1:5] or values[1] not in ("pieza", "torre"):
            raise ValueError("Revisa los parámetros de auto en ayuda.")
        (self.color, kind, ms, ex, conf, ey, eco_min, eco_max, close, release,
         left, right, tolerance) = values
        if kind == "torre" and self.color != "amarillo":
            raise ValueError("TORRE_REC es el detector de la torre amarilla.")
        self.session = session
        self.mode = "TORRE_REC" if kind == "torre" else "ARTEFACTO"
        self.vision_color = self.mode if kind == "torre" else self.color.upper()
        self.ms = number(ms, 40, 250)
        self.ex = number(ex, 1, 200)
        self.conf = number(conf, 1, 100)
        self.ey = number(ey, 1, 2160)
        self.close = number(close, 20, 3000)
        self.release = number(release, 20, 3000)
        self.eco_min, self.eco_max = float(eco_min), float(eco_max)
        self.target = float(left), float(right)
        self.tol = float(tolerance)
        if not (3 <= self.eco_min < self.eco_max <= 400
                and all(0 < self.tol < goal <= 10000 for goal in self.target)):
            raise ValueError("Usa un rango de eco medido y metas positivas mayores que la tolerancia.")
        self.eco_max = min(self.eco_max, 6.0)
        if self.eco_min > self.eco_max:
            raise ValueError("La ventana de cierre requiere ecos de 6 cm o menos.")

    @staticmethod
    def encoders(lines):
        for line in lines:
            match = re.fullmatch(r"# Encoders: izq=(-?[\d.]+) der=(-?[\d.]+)", line)
            if match:
                return tuple(map(float, match.groups()))
        raise RuntimeError("Falta el estado de ambos encoders.")

    def floor(self, allowed):
        samples = {"IZQ": [], "DER": []}
        for line in self.session.stream("t"):
            if line.startswith("TCS "):
                side, color = floor_color(line)
                if color not in allowed:
                    raise ValueError(f"{side} detectó {color}. Se esperaba: {', '.join(allowed)}.")
                samples[side].append(color)
        if any(len(colors) < 2 for colors in samples.values()):
            raise ValueError("Faltan lecturas repetidas de ambos TCS.")

    def near_piece(self):
        s = self.session
        after = time.time()
        limit = time.monotonic() + 3
        while time.monotonic() < limit:
            items = json.loads(s.camera("telemetria?ultimos=20", timeout=1))["items"]
            recent = [item for item in items if item.get("tipo") == "vision"
                      and after < item["t_epoch"] <= time.time()]
            if len(recent) >= 2:
                break
            time.sleep(.08)
        else:
            raise ValueError("Faltan muestras nuevas de la cámara.")
        detections = recent[-2:]
        s.log("auto cámara", detections)
        if any(d["modo"] != self.mode or d["color"] != self.vision_color or not d["found"]
               or abs(d["ex"]) > self.ex or d["confianza"] < self.conf for d in detections):
            raise ValueError("Pieza ausente, desalineada o con confianza insuficiente.")
        echoes = []
        for _ in range(2):
            lines = s.send("u", .15)
            match = next((m for line in lines
                          if (m := re.fullmatch(r"# Ultrasonico \(P7\): ([\d.]+) cm", line))), None)
            if match is None:
                raise ValueError("Eco inválido de la pieza.")
            echoes.append(float(match[1]))
        by_camera = [d["ey"] >= self.ey for d in detections]
        by_echo = [self.eco_min <= echo <= self.eco_max for echo in echoes]
        if all(by_camera + by_echo):
            return True
        if not any(by_camera) and all(self.eco_max < echo <= 400 for echo in echoes):
            return False
        raise ValueError("Cámara y eco no confirman juntos la distancia de cierre.")

    def advance(self, before, allowed):
        if time.monotonic() >= self.deadline:
            raise ValueError("Tiempo máximo de la prueba alcanzado.")
        state = self.session.drive(f"m 80 80 {self.ms}", self.ms, allowed)
        after = self.encoders(state)
        if any(new <= old for old, new in zip(before, after)):
            raise ValueError("Una rueda no avanzó según su encoder.")
        return after

    def claw(self, pwm, ms):
        s = self.session
        if s.free <= s.reserve or time.monotonic() >= self.deadline:
            raise ValueError("Garra bloqueada por margen o tiempo de prueba.")
        # El margen inicial debe cubrir todo el barrido de la garra y la pieza.
        s.send(f"gm {pwm} {ms}", ms / 1000 + .15)
        if "# PARADO" not in s.send("p"):
            raise RuntimeError("La MegaPi no confirmó la parada de la garra.")

    def run(self):
        s = self.session
        if s.free <= s.reserve + s.speed * self.ms / 1000 + s.coast:
            raise ValueError("Registra un margen medido para toda la prueba antes de arrancar.")
        self.deadline = time.monotonic() + 90
        s.log("auto fase", "preparación")
        state = s.send("estado", .55)
        orientation = next((m for line in state if (m := re.search(r"^# Garra: SLOT3 .* sentido=(-?1)\s", line))), None)
        if orientation is None:
            raise RuntimeError("Falta el sentido de la garra en el estado de MegaPi.")
        pwm_open = 150 * int(orientation[1])
        position = self.encoders(state)
        s.log("auto visión", json.loads(s.camera(f"modo?m={self.mode}&c={self.vision_color}", timeout=1)))
        self.floor(("blanco",))
        s.log("auto fase", "aproximación")
        while not self.near_piece():
            position = self.advance(position, ("blanco",))
        self.floor(("blanco",))
        s.log("auto fase", "cierre")
        self.claw(-pwm_open, self.close)
        origin = position = self.encoders(s.send("estado"))

        s.log("auto fase", "traslado")
        while True:
            errors = [goal - (current - start) for goal, current, start in zip(self.target, position, origin)]
            if all(abs(error) <= self.tol for error in errors):
                break
            if any(error <= self.tol for error in errors):
                raise ValueError("Las ruedas no llegaron juntas a sus metas. Ajusta la recta o reduce el pulso.")
            position = self.advance(position, ("blanco", self.color))
        self.floor((self.color,))
        s.log("auto fase", "suelta")
        self.claw(pwm_open, self.release)
        s.log("auto resultado", "Suelta ejecutada. Verifica que la pieza quedó de pie y dentro del triángulo.")


def number(value, low, high):
    n = int(value)
    if not low <= n <= high:
        raise ValueError(f"Valor fuera de {low}..{high}")
    return n


def measured_geometry(values, camera):
    if len(values) < 4:
        raise ValueError("Indica centro X y al menos tres pares Y:mm de cerca a lejos.")
    cx = number(values[0], 0, camera["ancho"]-1)
    points = []
    for pair in values[1:]:
        y, mm = pair.split(":")
        point = [number(y, 0, camera["alto"]-1), number(mm, 1, 4000)]
        if points and (point[0] >= points[-1][0] or point[1] <= points[-1][1]):
            raise ValueError("De cerca a lejos, Y debe bajar y mm aumentar.")
        points.append(point)
    return {"cx_garra": cx, "tabla_distancia": points}


def stop_process(proc):
    if proc.poll() is None:
        proc.terminate()
        try:
            proc.wait(6)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()


def practice(folder, demo, *, ronda=False, use_gyro=True):
    s = Session(folder)
    s.use_gyro = bool(use_gyro)
    with ExitStack() as stack:
        stack.callback(s.close)
        if demo:
            durable(folder/"config-demo.json", b'{"camara":{"ancho":640,"alto":360},"geometria":{}}')
            print("DEMO: registra órdenes. Las lecturas y fotos requieren el robot.")
        else:
            import serial
            import fcntl
            lock = stack.enter_context((folder.parent/".control.lock").open("a"))
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            cfg_path = VISION/"config.json"
            config = cfg_path.read_bytes()
            durable(folder/"vision-antes.json", config)
            device = json.loads(config)["serial"]["puerto"]
            if not Path(device).exists():
                device = "/dev/ttyUSB0"
            if not Path(device).exists():
                raise RuntimeError("MegaPi USB ausente")
            for svc in ("uvm-ronda", "wro-vision"):
                active = subprocess.run(["systemctl","is-active","--quiet",svc]).returncode == 0
                if active:
                    stack.callback(subprocess.run, ["sudo","-n","systemctl","start",svc], check=True)
                    subprocess.run(["sudo","-n","systemctl","stop",svc], check=True)
            if ronda:
                s.log("respaldo", "Ronda rápida: se guardan las lecturas de estado y cal.")
            elif shutil.which("avrdude"):
                backup = folder/"eeprom-antes.hex"
                try:
                    read = subprocess.run(["avrdude","-p","m2560","-c","wiring","-P",device,"-b","115200",
                                       "-D","-U","eeprom:r:"+str(backup)+":i"], timeout=30)
                    success = read.returncode == 0
                except subprocess.TimeoutExpired:
                    success = False
                if not success or not backup.is_file() or not backup.read_bytes().strip().endswith(b":00000001FF"):
                    backup.unlink(missing_ok=True)
                    s.log("aviso","Sin copia binaria EEPROM. Revisar cal y estado antes de guardar.")
            else:
                s.log("aviso","avrdude ausente. Respaldo de EEPROM disponible solo como lecturas cal y estado.")
            s.port = stack.enter_context(serial.Serial(device,115200,timeout=.07,write_timeout=1,exclusive=True))
            time.sleep(3.5)
            s.port.reset_input_buffer()
            if not any("# Garra: SLOT3" in line for line in s.send("estado",1)):
                raise RuntimeError("El USB no confirmó el menú UVM. Comprueba el sketch.")
            stack.callback(s.port.write, b"p\n")
            s.send("p")
            s.send("cal",1)
            print("RESPALDO INICIAL", folder.name, flush=True)
            out = stack.enter_context((folder/"vision.log").open("w"))
            run_cfg = json.loads(config)
            run_cfg.setdefault("telemetria", {}).update(habilitado=True, guardar_archivo=True,
                                                        directorio_logs=str(folder.resolve()))
            run_path = folder/"vision-practica.json"
            durable(run_path,json.dumps(run_cfg).encode())
            camera = subprocess.Popen([sys.executable,"vision_server.py","--sin-serial","--web","--config",str(run_path)],
                                      cwd=VISION, stdout=out,stderr=out)
            stack.callback(stop_process,camera)
            # Importar OpenCV en frío puede tardar varios segundos en la Pi.
            limit = time.monotonic() + 45
            while time.monotonic() < limit:
                if camera.poll() is not None:
                    raise RuntimeError("Visión terminó durante el arranque. Revisa vision.log.")
                try:
                    frame = s.camera("raw", timeout=3)
                    if frame.startswith(b"\xff\xd8") and frame.endswith(b"\xff\xd9"):
                        break
                except OSError:
                    pass
                time.sleep(.25)
            else:
                raise RuntimeError("Visión no entregó un fotograma durante el arranque. Revisa vision.log.")
            s.log("visión lista", "Primer fotograma recibido antes de habilitar la consola.")
            stack.callback(lambda: durable(folder/"vision-despues.json",cfg_path.read_bytes()))
        if ronda:
            if not demo:
                try:
                    s.monitor = stack.enter_context(RoundMonitor())
                except OSError as exc:
                    s.log("aviso", f"Monitor de ronda no disponible: {exc}")
                if s.monitor:
                    threading.Thread(target=s.monitor.serve_forever, daemon=True).start()
                    stack.callback(s.monitor.shutdown)
                    s.log("monitor", "Visión de ronda lista en http://127.0.0.1:18081/")
            completed = s.command("ronda boton")
            s.log("fin","sesión cerrada")
            return int(completed is False)
        print(HELP)
        while True:
            print("pista > ", flush=True)
            try:
                line = input().strip()
            except EOFError:
                break
            if line.lower() == "fin":
                break
            try:
                s.command(line)
            except ValueError as exc:
                s.log("aviso",str(exc))
            except OSError as exc:
                if line.split()[:1] not in (["foto"], ["ver"], ["muestra"]):
                    raise
                s.log("aviso de cámara", str(exc))
        s.send("p")
        s.log("fin","sesión cerrada")


def main():
    args = argparse.ArgumentParser()
    args.add_argument("--demo",action="store_true")
    args.add_argument("--destino",type=Path)
    args.add_argument("--ronda",action="store_true",help="Ejecutar una ronda con el botón físico y salir")
    args.add_argument("--sin-gyro",action="store_true",help="Deshabilitar giroscopio y usar solo encoders")
    options = args.parse_args()
    root = options.destino or (Path.cwd()/"sesiones/demo" if options.demo else Path.home()/"pista-uvm/sesiones")
    folder = root / datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    folder.mkdir(parents=True)
    print("Sesión:", folder, flush=True)
    if options.ronda and not options.demo:
        print("SESION RONDA", folder.name, flush=True)
    def interrupted(signum, frame):
        raise KeyboardInterrupt
    for name in ("SIGTERM","SIGHUP"):
        if hasattr(signal,name):
            signal.signal(getattr(signal,name),interrupted)
    if options.ronda and not options.demo:
        # El lanzador mantiene stdin abierto mientras supervisa la ronda.
        def wait_for_disconnect():
            os.read(sys.stdin.fileno(), 1)
            os.kill(os.getpid(), signal.SIGTERM)

        threading.Thread(target=wait_for_disconnect, daemon=True).start()
    try:
        return practice(folder,options.demo,ronda=options.ronda,use_gyro=not options.sin_gyro)
    except KeyboardInterrupt:
        print("Sesión interrumpida.", flush=True)
        return 130


if __name__ == "__main__":
    sys.exit(main())
