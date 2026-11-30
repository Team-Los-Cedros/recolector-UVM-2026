"""Ronda UVM en la Pi: conducción fluida guiada por cámara y tolerancia a fallos de sensores."""
import json
import math
import re
import threading
import time
from collections import deque

import cv2
import numpy as np

from pista_uvm import COLORS, VISION, StraightTrial, floor_color, parse_floor_line

PIECES = tuple(COLORS[1:5])
SURFACE = ("blanco", *PIECES)
_SURFACE_IDX = {name: i + 1 for i, name in enumerate(SURFACE)}
_HUE_BOUNDS = {
    "rojo": ((0, 12), (160, 179)),
    "amarillo": ((12, 42),),
    "verde": ((42, 90),),
    "azul": ((91, 148),),
}
_MORPH_KERNEL_SMALL = np.ones((3, 3), np.uint8)
_ERODE_KERNEL = np.ones((7, 7), np.uint8)
WHITE = 1
MONITOR_EVERY = 4

# Calibración física verificada en chasis UVM (SLOT1 izq ~6% más rápido que SLOT2 der).
# Convención física: m +l +r avanza; m -l +r gira horario (+steer/derecha); m +l -r antihorario.
TRIM_IZQ = 0.938
PWM_MAX = 140
WATCHDOG_MS = 480


def motor_pwms(base, steer):
    """Convierte (avance lineal, giro horario +) a PWM (izq, der) compensados."""
    raw_l = base - steer
    raw_r = base + steer
    peak = max(abs(raw_l), abs(raw_r), 1.0)
    if peak > PWM_MAX:
        scale = PWM_MAX / peak
        raw_l *= scale
        raw_r *= scale
    l = round(raw_l * TRIM_IZQ)
    r = round(raw_r)
    return max(-PWM_MAX, min(PWM_MAX, l)), max(-PWM_MAX, min(PWM_MAX, r))


def labels(frame, config, *, hsv=None):
    if hsv is None:
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    sat = hsv[:, :, 1]
    value = hsv[:, :, 2]
    out = np.zeros(sat.shape, np.uint8)
    out[(sat < 82) & (value > 80)] = WHITE
    # Los perfiles de museo instalados se solapan (incluso verde H=0..64).
    # Para la pista, cada máscara necesita además un tono cromático compatible.
    for name in ("rojo", "amarillo", "azul", "verde"):
        mask = None
        ranges = config["colores"][name.upper()]
        floor_ranges = config.get("colores_destino", {}).get(name.upper(), [])
        for r in (*ranges, *floor_ranges):
            sl = max(int(r[1]), 65)
            vl = max(int(r[2]), 20)
            sh = int(r[4])
            vh = int(r[5])
            if sl > sh or vl > vh:
                continue
            r_hmin, r_hmax = int(r[0]), int(r[3])
            for h_min, h_max in _HUE_BOUNDS[name]:
                hl = max(r_hmin, h_min)
                hh = min(r_hmax, h_max)
                if hl > hh:
                    continue
                m = cv2.inRange(hsv, (hl, sl, vl), (hh, sh, vh))
                mask = m if mask is None else cv2.bitwise_or(mask, m)
        if mask is not None:
            out[mask != 0] = _SURFACE_IDX[name]
    return out


class View:
    """Observación de suelo por sectores, centroides de zona y siluetas compactas sobre blanco.

    Conserva el cuadro completo de 640×360 (100% FOV) y procesa internamente a 320×180
    devolviendo todas las coordenadas escaladas ×2 al espacio 640×360.
    """
    def __init__(self, frame, cfg):
        if frame.shape[:2] != (360, 640):
            raise ValueError("La geometría de mordazas requiere imagen de 640 × 360.")
        self.frame = frame
        self.cfg = cfg
        small = cv2.resize(frame, (320, 180), interpolation=cv2.INTER_AREA)
        small_hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
        self.small_map = labels(small, cfg, hsv=small_hsv)
        self._map = None
        h, w = self.small_map.shape
        self.cx = cfg["geometria"]["cx_garra"]
        cx_s = self.cx / 2.0
        self.objects = []
        for name in PIECES:
            idx = _SURFACE_IDX[name]
            mask = (self.small_map == idx).astype(np.uint8)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, _MORPH_KERNEL_SMALL)
            for c in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]:
                x, y, bw, bh = cv2.boundingRect(c)
                if not (12 <= bw <= 103 and 12 <= bh <= 108 and .44 < bw / bh < 2.0):
                    continue
                if x < 1 or x + bw >= w - 1 or y < 1 or cv2.contourArea(c) < .34 * bw * bh:
                    continue
                # Excluye chasis y mordazas en la franja inferior.
                if (y + bh) * 2 > 223 and not (236 < (x + bw / 2) * 2 < 394):
                    continue
                context = self.small_map[max(0, y - 4):min(h, y + bh + 4), max(0, x - 4):min(w, x + bw + 4)]
                ring = context.size - bw * bh
                inside = self.small_map[y:y + bh, x:x + bw]
                white_ring = ring and (np.count_nonzero(context == WHITE) - np.count_nonzero(inside == WHITE)) / ring >= .52
                # Entre las mordazas el chasis oculta el suelo junto a la base.
                qbh = max(1, bh // 4)
                at_jaws = (abs(x + bw / 2 - cx_s) <= 12 and y + bh >= 125
                           and y >= 5 and x >= 5 and x + bw + 5 <= w
                           and np.mean(self.small_map[y - 5:y, x:x + bw] == WHITE) >= .80
                           and np.mean(self.small_map[y:y + qbh, x - 4:x] == WHITE) >= .75
                           and np.mean(self.small_map[y:y + qbh, x + bw:x + bw + 4] == WHITE) >= .75)
                if white_ring or at_jaws:
                    self.objects.append((name, x * 2, y * 2, bw * 2, bh * 2))
        self.objects.sort(key=lambda o: o[2] + o[4], reverse=True)
        # La franja termina antes de los dedos y excluye zonas cromáticas saturadas.
        # En HSV de OpenCV, V (canal 2) es exactamente max(B, G, R).
        band_hsv = small_hsv[:111, 6:314]
        dark = ((band_hsv[:, :, 2] < 65) & (band_hsv[:, :, 1] < 85)
                & (self.small_map[:111, 6:314] == 0)).astype(np.uint8)
        self.edge = any(
            (cv2.boundingRect(c)[2] > 32 and cv2.boundingRect(c)[3] >= 3)
            or (cv2.boundingRect(c)[3] > 42 and cv2.boundingRect(c)[2] >= 3)
            for c in cv2.findContours(dark, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]
        )
        self.sectors = []
        for x in (15, 115, 215):
            tile = self.small_map[9:65, x:x + 90]
            counts = np.bincount(tile.ravel(), minlength=6)
            i = int(np.argmax(counts))
            self.sectors.append(SURFACE[i - 1] if i and counts[i] > .64 * tile.size else None)

    @property
    def map(self):
        if self._map is None:
            self._map = cv2.resize(self.small_map, (640, 360), interpolation=cv2.INTER_NEAREST)
        return self._map

    def ground_ahead(self):
        # Ventana central entre las mordazas (~150 mm delante; [245:277, 260:380] en 640×360).
        tile = self.small_map[122:139, 130:190]
        counts = np.bincount(tile.ravel(), minlength=6)
        idx = int(np.argmax(counts))
        return SURFACE[idx - 1] if idx and counts[idx] > .75 * tile.size else None

    def near_floor_color(self, carrying=False):
        """Estima el color del piso próximo usando solo cámara (incluso llevando pieza)."""
        if not carrying:
            return self.ground_ahead()
        left = self.small_map[110:134, 52:103]
        right = self.small_map[110:134, 217:268]
        both = np.concatenate((left.ravel(), right.ravel()))
        counts = np.bincount(both, minlength=6)
        idx = int(np.argmax(counts))
        if idx and counts[idx] > .62 * both.size:
            return SURFACE[idx - 1]
        return None

    def zone_target(self, color):
        """Centroide horizontal (cx, cobertura, y_inferior) de una zona de color en vista."""
        idx = _SURFACE_IDX[color]
        band = self.small_map[9:110, 6:314]
        ys, xs = np.where(band == idx)
        if xs.size < 450:
            return None
        return float(xs.mean()) * 2.0 + 12.0, float(xs.size) / float(band.size), int(ys.max()) * 2 + 18

    def white_heading(self):
        """Devuelve (error_px respecto a cx_garra, proporción_blanco) en la banda frontal."""
        band = self.small_map[20:105, 6:314]
        _, xs = np.where(band == WHITE)
        ratio = float(xs.size) / float(band.size)
        if xs.size < 100:
            return 0.0, ratio
        return float(xs.mean()) * 2.0 + 12.0 - self.cx, ratio

    def held_color(self, color, min_ratio=0.05):
        """Verificación rápida (<1 ms) de presencia del color capturado en la ROI entre mordazas."""
        idx = _SURFACE_IDX.get(color)
        if idx is None:
            return False
        # ROI [190:355, 220:420] en 640×360 -> [95:178, 110:210] en 320×180.
        roi = self.small_map[95:178, 110:210]
        return (np.count_nonzero(roi == idx) / roi.size) >= min_ratio

    def overlay(self, floor, sensors=None):
        image = self.frame.copy()
        status = (0, 0, 255) if self.edge else (0, 230, 160)
        cv2.rectangle(image, (12, 18), (627, 221), status, 1)
        cv2.rectangle(image, (260, 245), (379, 276), (255, 210, 0), 1)
        cv2.line(image, (self.cx, 140), (self.cx, 354), (255, 255, 255), 1)
        for i, (name, x, y, w, h) in enumerate(self.objects):
            color = (0, 255, 255) if i == 0 else (255, 255, 255)
            error = round(x + w / 2 - self.cx)
            cv2.rectangle(image, (x, y), (x + w, y + h), color, 2)
            cv2.putText(image, f"{name} {error:+d}px", (x, max(36, y - 4)),
                        cv2.FONT_HERSHEY_SIMPLEX, .48, color, 1, cv2.LINE_AA)
        cv2.rectangle(image, (0, 0), (639, 22), (14, 14, 14), -1)
        sectors = " / ".join(color or "?" for color in self.sectors)
        edge = "MARCO" if self.edge else "marco libre"
        hud_top = f"{sectors}  |  {edge}"
        if sensors:
            hud_top += f"  |  {sensors}"
        cv2.putText(image, hud_top, (8, 16),
                    cv2.FONT_HERSHEY_SIMPLEX, .44, status, 1, cv2.LINE_AA)
        cv2.rectangle(image, (0, 336), (639, 359), (14, 14, 14), -1)
        near = self.ground_ahead() or "?"
        cv2.putText(image, f"Piso proximo: {near}   TCS: {floor.get('IZQ', '?')} / {floor.get('DER', '?')}",
                    (8, 352), cv2.FONT_HERSHEY_SIMPLEX, .46, (240, 240, 240), 1, cv2.LINE_AA)
        return image

    def held(self, template):
        """Localiza textura de la pieza incluso sobre un triángulo del mismo tono."""
        return self.match(template, self.frame[115:, 185:450], 185, 115, scales=(.85, 1., 1.15))

    @staticmethod
    def match(template, roi, ox, oy, scales=(.45, .55, .7, .85, 1., 1.15)):
        mask = None
        if isinstance(template, tuple):
            template, mask = template
        best = None
        small = cv2.resize(roi, None, fx=.5, fy=.5, interpolation=cv2.INTER_AREA)
        for scale in scales:
            t = cv2.resize(template, None, fx=scale / 2, fy=scale / 2, interpolation=cv2.INTER_AREA)
            m = None if mask is None else cv2.resize(mask, None, fx=scale / 2, fy=scale / 2, interpolation=cv2.INTER_NEAREST)
            h, w = t.shape[:2]
            if h > small.shape[0] or w > small.shape[1]:
                continue
            if m is not None and np.count_nonzero(m) < 25:
                continue
            score = cv2.matchTemplate(small, t, cv2.TM_CCOEFF_NORMED, mask=m)
            if m is not None:
                score = np.where(np.isfinite(score) & (score <= 1.001), score, -1.0)
            _, quality, _, (x, y) = cv2.minMaxLoc(score)
            if not math.isfinite(quality):
                continue
            threshold = .72 if m is not None else .76
            if quality >= threshold and (best is None or quality > best[0]):
                patch = small[y:y + h, x:x + w]
                if m is not None:
                    sel = m > 0
                    diff = float(np.abs(patch[sel].astype(np.float32) - t[sel].astype(np.float32)).mean(axis=0).max())
                else:
                    diff = float(cv2.absdiff(patch, t).mean(axis=(0, 1)).max())
                if diff <= 50:
                    best = quality, 2 * x + ox, 2 * y + oy, 2 * w, 2 * h
        return best

    def deposited(self, template, color, old_base):
        match = self.match(template, self.frame[:, 90:550], 90, 0)
        if not match:
            return False
        _, x, y, w, h = match
        if y + h > old_base - 15:
            return False
        return self.surrounded(color, x, y, w, h)

    def surrounded(self, color, x, y, w, h):
        if min(x, y) < 10 or x + w + 10 >= 640 or y + h + 10 >= 360:
            return False
        target = SURFACE.index(color) + 1
        for strip in (self.map[y - 9:y, x:x + w], self.map[y + h:y + h + 9, x:x + w],
                      self.map[y:y + h, x - 9:x], self.map[y:y + h, x + w:x + w + 9]):
            if np.mean(strip == target) < .82:
                return False
        return True


class Round:
    def __init__(self, session, monitor=None):
        self.s = session
        self.monitor = monitor
        self.cfg = None
        self.counts = dict.fromkeys(PIECES, 0)
        self.x = self.y = 0.0
        self.angle = 0.0
        self.wheels = (0.0, 0.0)
        self.trail = []
        self.last_gyro = self.errors = None
        self.visits = {}
        self.templates = None
        self.holding_color = None
        self.jaw_closed = False
        self.ground = {}
        self.searched = set()
        # Salud y recuperación automática de sensores auxiliares
        self.ultra_ok = True
        self.ultra_fails = 0
        self.ultra_retry_at = 0.0
        self.tcs_ok = {"IZQ": True, "DER": True}
        self.tcs_fails = {"IZQ": 0, "DER": 0}
        self.tcs_glare = {"IZQ": 0, "DER": 0}
        self.tcs_seen_at = {"IZQ": 0.0, "DER": 0.0}
        self.tcs_retry_at = 0.0
        self.gyro_ok = True
        self.gyro_fails = 0
        self.gyro_retry_at = 0.0
        self.border_hit = False
        self.last_state_at = 0.0
        self.load_misses = 0
        self.in_zone_steps = 0
        # Actualización throttled y asíncrona del monitor JPEG
        self._monitor_seq = 0
        self._monitor_lock = threading.Lock()
        self._monitor_event = threading.Event()
        self._monitor_pending = None
        self._monitor_thread = None

    def sensor_summary(self):
        tcs_n = sum(self.tcs_ok.values())
        p7 = "P7:OK" if self.ultra_ok else "P7:OFF"
        gy = "G:OK" if self.gyro_ok else "G:ENC"
        return f"TCS:{tcs_n}/2 {p7} {gy}"

    def cell(self, ahead=0):
        heading = math.radians(self.angle)
        return (round((self.x + ahead * math.sin(heading)) / 15),
                round((self.y + ahead * math.cos(heading)) / 15))

    def survey(self, floor, view):
        if floor[0] == floor[1]:
            self.ground[self.cell()] = floor[0]
        if self.templates is None:
            ahead = view.ground_ahead()
            if ahead and not view.edge:
                key = self.cell(self.lookahead)
                self.ground[key] = ahead
            if floor == ("blanco", "blanco") and not view.objects:
                self.searched.add(self.cell())
        elif not view.edge:
            for sector, offset in zip(view.sectors, (-35, 0, 35)):
                if sector in PIECES:
                    heading = math.radians(self.angle + offset)
                    key = (round((self.x + 24 * math.sin(heading)) / 15),
                           round((self.y + 24 * math.cos(heading)) / 15))
                    if self.ground.get(key) != "blanco":
                        self.ground[key] = sector

    def waypoint(self, color=None):
        """BFS por blanco conocido hasta la frontera más cercana o el destino."""
        here = self.cell()
        seen = {here}
        queue = deque([(here, None)])
        frontier = None
        while queue:
            cell, first = queue.popleft()
            if first and color and self.ground.get(cell) == color:
                return first
            for dx, dy in ((0, 1), (1, 0), (0, -1), (-1, 0)):
                nxt = (cell[0] + dx, cell[1] + dy)
                if nxt in seen:
                    continue
                seen.add(nxt)
                step = first or nxt
                surface = self.ground.get(nxt)
                if frontier is None and (surface is None or
                        (surface == "blanco" and nxt not in self.searched)):
                    frontier = step
                if surface == "blanco" or (color and surface == color):
                    queue.append((nxt, step))
        return frontier

    def heading_error(self, point):
        bearing = math.degrees(math.atan2(15 * point[0] - self.x, 15 * point[1] - self.y))
        return (bearing - self.angle + 180) % 360 - 180

    def steer(self, point):
        error = self.heading_error(point)
        return ("d" if error > 0 else "a") if abs(error) > 12 else "w"

    def _monitor_worker(self):
        while True:
            self._monitor_event.wait()
            self._monitor_event.clear()
            with self._monitor_lock:
                job = self._monitor_pending
                self._monitor_pending = None
            if job is None:
                continue
            view, floor, sensors = job
            try:
                image = view.overlay(floor, sensors)
                ok, jpeg = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 75])
                if ok and self.monitor is not None:
                    self.monitor.frame = jpeg.tobytes()
            except Exception:
                pass

    def _schedule_monitor(self, view, *, force=False):
        if not self.monitor:
            return
        seq = self._monitor_seq
        self._monitor_seq += 1
        if not force and (seq % MONITOR_EVERY) != 0:
            return
        with self._monitor_lock:
            self._monitor_pending = (view, dict(self.s.floor), self.sensor_summary())
        if self._monitor_thread is None or not self._monitor_thread.is_alive():
            self._monitor_thread = threading.Thread(target=self._monitor_worker, daemon=True)
            self._monitor_thread.start()
        self._monitor_event.set()

    def view(self):
        last_exc = None
        for attempt in range(3):
            try:
                raw = self.s.camera("raw", timeout=1.8)
                if not raw.startswith(b"\xff\xd8") or not raw.endswith(b"\xff\xd9"):
                    raise ValueError("Fotograma incompleto.")
                frame = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_COLOR)
                if frame is None:
                    raise ValueError("Fotograma inválido.")
                break
            except (ValueError, OSError) as exc:
                last_exc = exc
                if attempt == 0:
                    self.s.stop_drive()
                time.sleep(.06)
        else:
            raise last_exc
        if self.cfg is None:
            self.cfg = json.loads((VISION / "config.json").read_bytes())
        view = View(frame, self.cfg)
        self._schedule_monitor(view)
        return view

    # ---- Salud y lectura tolerante a fallos de sensores ----

    def _reset_tcs_timers(self, now=None):
        """Reinicia tcs_seen_at tras maniobras bloqueantes para evitar falsos 'sin flujo'."""
        ts = time.monotonic() if now is None else now
        for side in ("IZQ", "DER"):
            if self.tcs_ok[side]:
                self.tcs_seen_at[side] = ts

    def _enable_tcs_stream(self):
        lines = self.s.set_tcs_stream(True)
        if isinstance(lines, (list, tuple)) and lines:
            self.ingest_serial_lines(lines)
        self._reset_tcs_timers()

    def ingest_serial_lines(self, lines):
        """Procesa líneas TCS en segundo plano sin abortar por sensores dañados."""
        now = time.monotonic()
        for line in lines:
            parsed = parse_floor_line(line)
            if parsed is None:
                continue
            side, color, conf_val, ok, border, reason = parsed
            if side not in ("IZQ", "DER"):
                continue
            if border:
                self.border_hit = True
                self.tcs_ok[side] = True
                self.tcs_fails[side] = 0
                self.tcs_glare[side] = 0
                self.tcs_seen_at[side] = now
                self.s.log("ronda borde", reason)
            elif ok:
                was_down = not self.tcs_ok[side]
                self.s.floor[side] = color
                self.tcs_ok[side] = True
                self.tcs_fails[side] = 0
                self.tcs_glare[side] = 0
                self.tcs_seen_at[side] = now
                if was_down:
                    self.s.log("ronda sensor", f"TCS {side} recuperado ({color}).")
            elif conf_val >= 1.4:
                # Reflejo/sombra puntual con confianza moderada (1.4..2.0): el sensor sigue vivo;
                # no dispara degradación inmediata ni reinicios 'rt' innecesarios.
                self.tcs_seen_at[side] = now
                self.tcs_fails[side] = 0
                self.tcs_glare[side] += 1
                if self.tcs_ok[side] and self.tcs_glare[side] >= 12:
                    self.tcs_ok[side] = False
                    self.s.log("ronda sensor", f"TCS {side} degradado ({reason}); respaldo con cámara.")
            else:
                self.tcs_fails[side] += 1
                if self.tcs_ok[side] and self.tcs_fails[side] >= 3:
                    self.tcs_ok[side] = False
                    self.s.log("ronda sensor", f"TCS {side} degradado ({reason}); respaldo con cámara.")

    def effective_floor(self, view):
        """Combina TCS sanos y cámara para nunca depender de un sensor caído."""
        now = time.monotonic()
        carrying = self.templates is not None
        healthy = {}
        for side in ("IZQ", "DER"):
            # Si hay flujo TCS activo y lleva > 2.5 s sin entregar muestra, marcar degradado.
            if (self.s.tcs_streaming and self.tcs_ok[side]
                    and self.tcs_seen_at[side] > 0 and now - self.tcs_seen_at[side] > 2.5):
                self.tcs_ok[side] = False
                self.s.log("ronda sensor", f"TCS {side} sin flujo; respaldo con cámara.")
            if self.tcs_ok[side] and side in self.s.floor:
                healthy[side] = self.s.floor[side]
        if len(healthy) == 2:
            return healthy["IZQ"], healthy["DER"]
        cam = view.near_floor_color(carrying=carrying) or view.sectors[1]
        if len(healthy) == 1:
            only = next(iter(healthy.values()))
            other = cam if cam is not None else only
            return (healthy.get("IZQ", other), healthy.get("DER", other))
        fallback = cam or "blanco"
        return fallback, fallback

    def floor(self):
        """Lectura de piso best-effort. Si un TCS falla, degrada sin abortar."""
        samples = {"IZQ": [], "DER": []}
        lines = self.s.stream("t")
        self.ingest_serial_lines(lines)
        for line in lines:
            parsed = parse_floor_line(line)
            if parsed is None:
                continue
            side, color, _, ok, border, _ = parsed
            if ok and not border and side in samples:
                samples[side].append(color)
        for side, vals in samples.items():
            if len(vals) >= 1:
                self.s.floor[side] = vals[-1]
                self.tcs_ok[side] = True
                self.tcs_fails[side] = 0
                self.tcs_seen_at[side] = time.monotonic()
            else:
                self.tcs_ok[side] = False
                self.s.log("ronda sensor", f"TCS {side} sin lectura estable; modo cámara.")
        if all(side in self.s.floor and self.tcs_ok[side] for side in ("IZQ", "DER")):
            return self.s.floor["IZQ"], self.s.floor["DER"]
        if any(self.tcs_ok.values()):
            good = next(self.s.floor[s] for s in ("IZQ", "DER") if self.tcs_ok[s] and s in self.s.floor)
            return self.s.floor.get("IZQ", good), self.s.floor.get("DER", good)
        return ("blanco", "blanco")

    def maybe_recover_sensors(self, stopped=False):
        """Intenta reiniciar en segundo plano cualquier sensor degradado."""
        now = time.monotonic()
        if not all(self.tcs_ok.values()) and now >= self.tcs_retry_at:
            self.tcs_retry_at = now + 10.0
            self.s.log("ronda recuperacion", "Reintentando inicializar TCS (rt).")
            was_streaming = self.s.tcs_streaming
            lines = self.s.send("rt", .12)
            self.ingest_serial_lines(lines)
            if any("OK" in line for line in lines):
                for side in ("IZQ", "DER"):
                    if any(f"TCS {side}: OK" in line for line in lines):
                        self.tcs_ok[side] = True
                        self.tcs_fails[side] = 0
                        self.tcs_glare[side] = 0
                        self.tcs_seen_at[side] = time.monotonic()
            if was_streaming and not self.s.tcs_streaming:
                self._enable_tcs_stream()
            else:
                self._reset_tcs_timers()
        if not self.gyro_ok and now >= self.gyro_retry_at:
            self.gyro_retry_at = now + 10.0
            cmd = "ry" if stopped else "ryf"
            self.s.log("ronda recuperacion", f"Reintentando inicializar giroscopio ({cmd}).")
            lines = self.s.send(cmd, .85 if stopped else .10)
            self._reset_tcs_timers()
            if any("# Giroscopio: OK" in line for line in lines):
                self.gyro_ok = True
                self.gyro_fails = 0
                self.last_gyro = None  # Reancla referencia en la siguiente lectura de estado.

    def echo_optional(self, *, samples=1, path=False):
        """Consulta P7 sin abortar jamás. Devuelve cm o None si P7 está sin eco/degradado."""
        now = time.monotonic()
        if not self.ultra_ok and now < self.ultra_retry_at:
            return None
        cm = []
        for _ in range(samples):
            lines = self.s.send("u", .12)
            self.ingest_serial_lines(lines)
            m = [re.fullmatch(r"# Ultrasonico \(P7\): ([\d.]+) cm", v) for v in lines]
            valid = [float(v[1]) for v in m if v and 3 <= float(v[1]) <= 400]
            if len(valid) == 1:
                cm.append(valid[0])
        if not cm:
            self.ultra_fails += 1
            if self.ultra_ok and self.ultra_fails >= 3:
                self.ultra_ok = False
                self.ultra_retry_at = now + 8.0
                self.s.log("ronda sensor", "Ultrasónico P7 sin eco; continuando con cámara.")
            elif not self.ultra_ok:
                self.ultra_retry_at = now + 8.0
            return None
        was_down = not self.ultra_ok
        self.ultra_ok = True
        self.ultra_fails = 0
        if was_down:
            self.s.log("ronda sensor", f"Ultrasónico P7 recuperado ({cm[-1]:.1f} cm).")
        if len(cm) >= 2 and max(cm) - min(cm) > max(1.5, min(cm) * .15):
            if path and min(cm) > 25:
                return min(cm)
            return None
        return max(cm)

    def echo(self, *, path=False):
        """Lectura de P7 compatible: devuelve cm o None si no hay eco válido (no aborta)."""
        cm = []
        for _ in range(3):
            lines = self.s.send("u", .12)
            self.ingest_serial_lines(lines)
            m = [re.fullmatch(r"# Ultrasonico \(P7\): ([\d.]+) cm", v) for v in lines]
            valid = [float(v[1]) for v in m if v and 3 <= float(v[1]) <= 400]
            if len(valid) != 1:
                self.ultra_fails += 1
                if self.ultra_ok and self.ultra_fails >= 3:
                    self.ultra_ok = False
                    self.ultra_retry_at = time.monotonic() + 8.0
                    self.s.log("ronda sensor", "Ultrasónico P7 ausente; continuando con cámara.")
                return None
            cm.extend(valid)
        self.ultra_ok = True
        self.ultra_fails = 0
        if max(cm) - min(cm) > max(1., min(cm) * .1):
            if path and min(cm) > 25:
                self.s.log("ronda P7", "Ecos lejanos dispersos; repitiendo en reposo.")
                repeated = self.echo()
                if repeated is not None and repeated > 25:
                    return min(min(cm), repeated)
            return None
        return max(cm)

    def state(self, lines):
        wheels = StraightTrial.encoders(lines)
        for line in lines:
            m = re.fullmatch(r"# Giroscopio: OK\s+rumbo=(-?[\d.]+)\s+errores=(\d+)", line)
            if m:
                return wheels, float(m[1]), int(m[2])
        return wheels, None, None

    def update_odometry(self, lines, *, turning=False):
        """Actualiza (x, y, angle) desde encoders y giroscopio con respaldo automático."""
        self.ingest_serial_lines(lines)
        try:
            wheels, angle, errors = self.state(lines)
        except RuntimeError:
            return 0.0
        delta = [n - o for n, o in zip(wheels, self.wheels)]
        if any(not math.isfinite(d) or abs(d) > 1200 for d in delta):
            self.wheels = wheels
            return 0.0
        wheel_turn = (delta[1] - delta[0]) * 90 / 634
        turn = wheel_turn
        source = "encoders"
        gyro_good = (angle is not None and self.last_gyro is not None
                     and errors is not None and self.errors is not None
                     and 0 <= errors - self.errors <= 25)
        if gyro_good:
            measured = -((angle - self.last_gyro + 180) % 360 - 180)
            if abs(measured - wheel_turn) <= 10:
                turn = measured
                source = "giroscopio"
                self.gyro_ok = True
                self.gyro_fails = 0
            else:
                self.gyro_fails += 1
        elif angle is None or (errors is not None and self.errors is not None and errors - self.errors > 25):
            self.gyro_fails += 1
            if self.gyro_ok and self.gyro_fails >= 3:
                self.gyro_ok = False
                self.s.log("ronda sensor", "Giroscopio degradado; usando encoders mientras se recupera.")
        self.last_gyro, self.errors = angle, errors
        distance = sum(delta) / (2 * 18.5)
        self.x += distance * math.sin(math.radians(self.angle + turn / 2))
        self.y += distance * math.cos(math.radians(self.angle + turn / 2))
        self.wheels, self.angle = wheels, self.angle + turn
        self.s.log("ronda odometría", {"x": round(self.x, 1), "y": round(self.y, 1),
                                       "ang": round(self.angle, 1), "fuente": source})
        return abs(distance)

    def wait_button(self):
        if "# PARADO" not in self.s.send("p"):
            raise ValueError("La MegaPi no confirmó la parada para esperar el botón.")
        ready = pressed = False
        deadline = time.monotonic() + 120
        while time.monotonic() < deadline:
            state = self.s.send("estado")
            buttons = [line for line in state if line.startswith("# Boton (pin 4): ")]
            if buttons == ["# Boton (pin 4): suelto"]:
                if pressed:
                    self.s.log("ronda botón", "Pulsación y liberación confirmadas.")
                    return
                if not ready:
                    ready = True
                    if self.monitor:
                        try:
                            self.view()
                        except (ValueError, OSError) as exc:
                            self.s.log("monitor", f"Vista inicial pendiente: {exc}")
                    self.s.log("ronda botón", "LISTO PARA PULSAR")
            elif buttons == ["# Boton (pin 4): PULSADO"]:
                pressed = ready
            else:
                raise ValueError("Falta lectura del botón físico.")
            time.sleep(.15)
        raise ValueError("Terminó la espera del botón.")

    # ---- Conducción continua fluida (sin frenar entre fotogramas) ----

    def drive_fluid(self, base, steer, watchdog_ms=WATCHDOG_MS):
        """Actualiza motores de forma continua y drena TCS/odometría sin detener el robot."""
        self.check_time()
        l, r = motor_pwms(base, steer)
        self.s.motor_stream(l, r, watchdog_ms)
        self.ingest_serial_lines(self.s.drain_serial())
        if self.border_hit:
            self.s.stop_drive()
            return 0.0
        now = time.monotonic()
        moved = 0.0
        if now - self.last_state_at >= 0.45:
            self.last_state_at = now
            lines = self.s.query_state_live(.16)
            moved = self.update_odometry(lines, turning=(base == 0))
        return moved

    def evade_border(self, view=None):
        """Evasión segura del marco negro sin abortar la ronda."""
        self.s.stop_drive()
        self.border_hit = False
        self.s.log("ronda evasión", "Retrocediendo y girando para alejarse del marco negro.")
        l_rev, r_rev = motor_pwms(-85, 0)
        self.s.motor_stream(l_rev, r_rev, 340)
        time.sleep(.34)
        self.s.stop_drive()
        # Girar hacia el lado con blanco si la vista lo indica, si no giro horario.
        turn_dir = -1 if (view is not None and view.sectors[0] == "blanco" and view.sectors[2] != "blanco") else 1
        l_turn, r_turn = motor_pwms(0, 92 * turn_dir)
        self.s.motor_stream(l_turn, r_turn, 620)
        time.sleep(.62)
        self.s.stop_drive()
        self.update_odometry(self.s.query_state_live(.22), turning=True)
        self.last_state_at = time.monotonic()
        self._enable_tcs_stream()

    # ---- Pulso discreto (compatibilidad y maniobras finas de cierre) ----

    def pulse(self, action, view, allowed=SURFACE, exiting=False, fine=False, ms=None, target=None):
        self.check_time()
        if action == "s":
            if not self.trail or self.trail[-1] != "w":
                raise ValueError("Retroceso fuera del tramo recién recorrido.")
        elif view.edge:
            raise ValueError("Marco negro detectado por la cámara en el barrido próximo.")
        elif action == "w" and view.sectors[1] not in allowed:
            if not (target is not None and self.templates is None and allowed == ("blanco",)
                    and view.sectors[1] is None and target in view.objects
                    and abs(target[1] + target[3] / 2 - view.cx) <= 24
                    and view.ground_ahead() == "blanco"
                    and self.effective_floor(view) == ("blanco", "blanco")):
                raise ValueError("Horizonte incierto y sin confirmación de blanco próximo.")
            self.s.log("ronda aproximación", "Pieza centrada sobre blanco; horizonte parcialmente cubierto.")
        if self.templates is not None:
            self.check_load(view)
        if fine:
            speeds = {"w": (75, 80), "s": (-75, -80), "a": (75, -80), "d": (-75, 80)}
            ms = ms or 140
        else:
            speeds = {"w": (90, 96), "s": (-80, -85), "a": (86, -92), "d": (-86, 92)}
            ms = ms or {"w": 240, "s": 200, "a": 220, "d": 220}[action]
        l, r = speeds[action]
        lines = self.s.drive(f"m {l} {r} {ms}", ms, allowed, round_guard=True, exiting=exiting)
        wheels, angle, errors = self.state(lines)
        delta = [n - o for n, o in zip(wheels, self.wheels)]
        max_deg = max(100, ms * .7)
        if any(not math.isfinite(d) or abs(d) > max_deg or d * pwm <= 0 for d, pwm in zip(delta, (l, r))):
            raise ValueError("Encoder inmóvil, contrario al mando o salto excesivo en el pulso.")
        wheel_turn = (delta[1] - delta[0]) * 90 / 634
        turning = action in ("a", "d")
        if not turning and abs(wheel_turn) > 12:
            raise ValueError("Los encoders indican una desviación excesiva en recta.")
        turn = wheel_turn
        source = "encoders"
        if (angle is not None and self.last_gyro is not None
                and errors is not None and self.errors is not None
                and 0 <= errors - self.errors <= 25):
            measured = -((angle - self.last_gyro + 180) % 360 - 180)
            if (abs(measured - wheel_turn) <= 8
                    and (not turning or (measured * wheel_turn > 0 and abs(measured) > .2))
                    and (turning or abs(measured) <= 15)):
                turn = measured
                source = "giroscopio"
        self.last_gyro, self.errors = angle, errors
        self.s.log("ronda fuente rumbo", {"sensor": source, "giro grados": round(turn, 2),
                                          "errores gyro": errors})
        distance = sum(delta) / (2 * 18.5)
        self.x += distance * math.sin(math.radians(self.angle + turn / 2))
        self.y += distance * math.cos(math.radians(self.angle + turn / 2))
        self.wheels, self.angle = wheels, self.angle + turn
        if action == "s":
            self.trail.pop()
        else:
            self.trail.append(action)
        self.s.log("ronda odometría", [round(self.x, 1), round(self.y, 1), self.angle])

    def check_time(self):
        if time.monotonic() >= self.deadline:
            raise ValueError("Cinco minutos cumplidos. Cobertura pendiente.")

    def check_load(self, view):
        """Verifica sujeción priorizando cámara; P7 solo descarta si está sano y mide > 7 cm."""
        match = view.held(self.templates)
        if not match or abs(match[1] + match[3] / 2 - view.cx) > 45 or match[2] + match[4] < 250:
            raise ValueError("Pieza perdida o sujeción sin confirmar.")
        if self.ultra_ok:
            dist = self.echo_optional(samples=1)
            if dist is not None and dist > 7.0:
                raise ValueError("Pieza perdida o sujeción sin confirmar.")
        return match[2] + match[4]

    def transit_load_ok(self, view, color):
        """Verificación rápida (<1 ms) en traslado: color en ROI entre mordazas (+ P7 opcional si sano)."""
        if view.held_color(color):
            return True
        if self.ultra_ok:
            dist = self.echo_optional(samples=1)
            if dist is not None and dist <= 7.0:
                return True
        return False

    def jaw(self, command, ms):
        self.check_time()
        if command == "ga" and not self.jaw_closed:
            self.s.holding = False
            return
        self.s.send(command, ms / 1000 + .12)
        self.s.holding = command == "gc"
        self.jaw_closed = self.s.holding
        self._reset_tcs_timers()
        if not self.s.holding and "# PARADO" not in self.s.send("p"):
            raise ValueError("Sin confirmación de parada de garra.")

    def final_approach(self, obj, view, distance=None):
        """Aproximación final rápida antes del cierre; acerca suavemente si 6 < P7 <= 16 cm."""
        if distance is None and self.ultra_ok:
            distance = self.echo_optional(samples=1)
        if distance is None:
            # Modo cámara-solo: avanzar fino si la base aún no llega a 270 px.
            for _ in range(2):
                if obj[2] + obj[4] >= 270:
                    break
                l_f, r_f = motor_pwms(74, 0)
                self.s.motor_stream(l_f, r_f, 120)
                time.sleep(.12)
                self.s.stop_drive()
                self._reset_tcs_timers()
                view = self.view()
                candidates = [o for o in view.objects if o[0] == obj[0]
                              and abs(o[1] + o[3] / 2 - view.cx) <= 26
                              and o[2] + o[4] >= 250]
                if not candidates:
                    raise ValueError("Pieza perdida durante la aproximación final.")
                obj = candidates[0]
            self.capture(obj, view, distance=None)
            return
        if distance > 16.0:
            raise ValueError("Pieza en las mordazas pero eco lejano.")
        for _ in range(6):
            if distance <= 6.0:
                break
            err = obj[1] + obj[3] / 2 - view.cx
            steer = max(-22.0, min(22.0, err * 0.35))
            ms = 170 if distance > 10.0 else 115
            l_f, r_f = motor_pwms(74, steer)
            self.s.motor_stream(l_f, r_f, ms)
            time.sleep(ms / 1000.0)
            self.s.stop_drive()
            self.ingest_serial_lines(self.s.drain_serial())
            self._reset_tcs_timers()
            if self.border_hit:
                raise ValueError("Borde negro detectado durante la aproximación final.")
            view = self.view()
            candidates = [o for o in view.objects if o[0] == obj[0]
                          and abs(o[1] + o[3] / 2 - view.cx) <= 30
                          and o[2] + o[4] >= 250]
            if not candidates:
                raise ValueError("Pieza perdida durante la aproximación final.")
            obj = candidates[0]
            new_distance = self.echo_optional(samples=1)
            if new_distance is None:
                distance = None
                break
            if new_distance >= distance:
                raise ValueError("El eco no disminuyó durante la aproximación final.")
            distance = new_distance
        if distance is not None and distance > 6.0:
            raise ValueError("Pieza aún fuera de la distancia de cierre.")
        self.capture(obj, view, distance=distance)

    def capture(self, obj, view, distance=None):
        """Cierre rápido (<0.3 s): sin floor() bloqueante ni lecturas redundantes de P7."""
        color, x, y, w, h = obj
        dist = distance if distance is not None else (self.echo_optional(samples=1) if self.ultra_ok else None)
        if abs(x + w / 2 - view.cx) > 28 or y + h < 250 or (dist is not None and dist > 6.0):
            raise ValueError("Cierre sin coincidencia entre las mordazas y P7.")
        self.ingest_serial_lines(self.s.drain_serial())
        floor = self.effective_floor(view)
        if floor != ("blanco", "blanco") and view.ground_ahead() != "blanco":
            raise ValueError("Captura fuera del blanco.")
        crop = view.frame[y:y + h, x:x + w]
        crop_map = labels(crop, view.cfg)
        color_mask = (crop_map == _SURFACE_IDX[color]).astype(np.uint8)
        tx, ty, tw, th = cv2.boundingRect(color_mask)
        if tw >= 20 and th >= 20:
            template = crop[ty:ty + th, tx:tx + tw].copy()
            raw_mask = color_mask[ty:ty + th, tx:tx + tw] * 255
        else:
            template = crop.copy()
            raw_mask = color_mask * 255
        if template.std(axis=(0, 1)).max() < 10:
            raise ValueError("Pieza sin textura suficiente para verificar sujeción.")
        eroded = cv2.erode(raw_mask, _ERODE_KERNEL)
        use_mask = (np.count_nonzero(eroded) >= 200
                    and float(template[eroded > 0].std(axis=0).max()) >= 6)
        self.jaw("gc", self.close_ms)
        self.jaw_closed = True
        self.templates = (template, eroded) if use_mask else template
        self.holding_color = color
        after = self.view()
        if not after.held_color(color):
            raise ValueError("Pieza perdida o sujeción sin confirmar.")
        if self.ultra_ok:
            post_dist = self.echo_optional(samples=1)
            if post_dist is not None and post_dist > 7.0:
                raise ValueError("Pieza perdida o sujeción sin confirmar.")

    def in_target_zone(self, floor, view, color):
        """Determina si el robot está dentro del triángulo destino, incluso sin TCS."""
        if all(self.tcs_ok.values()):
            return floor == (color, color)
        if any(self.tcs_ok.values()):
            healthy_match = any(self.tcs_ok[s] and self.s.floor.get(s) == color for s in ("IZQ", "DER"))
            return healthy_match and (view.sectors[1] == color or view.near_floor_color(carrying=True) == color)
        return view.near_floor_color(carrying=True) == color and view.sectors[1] == color

    def ready_to_release(self, view, color):
        if view.edge or view.sectors[1] != color or self.trail[-2:] != ["w", "w"]:
            return False
        match = view.held(self.templates)
        if not match:
            return False
        _, x, y, w, h = match
        strip = view.map[max(0, y - 12):y, max(0, x - 10):x + w + 10]
        return bool(strip.size) and float(np.mean(strip == SURFACE.index(color) + 1)) >= .9

    def release(self, color):
        if all(self.tcs_ok.values()) and self.floor() != (color, color):
            raise ValueError("Color de entrega incorrecto.")
        before = self.view()
        base = self.check_load(before)
        if before.edge or before.sectors[1] != color or self.trail[-2:] != ["w", "w"]:
            raise ValueError("Suelta sin espacio confirmado para pieza y retirada.")
        _, x, y, w, h = before.held(self.templates)
        strip = before.map[max(0, y - 12):y, max(0, x - 10):x + w + 10]
        if not strip.size or np.mean(strip == SURFACE.index(color) + 1) < .9:
            raise ValueError("La zona no cubre el espacio de suelta.")
        self.jaw("ga", self.open_ms)
        self.jaw_closed = False
        template, self.templates, self.holding_color = self.templates, None, None
        prev_trail = len(self.trail)
        for _ in range(2):
            self.pulse("s", self.view(), ("blanco", color), exiting=True)
        verified = 0
        extra = 0
        while verified < 2:
            after = self.view()
            dist = self.echo()
            echo_clear = dist is None or dist > 6
            if echo_clear and after.deposited(template, color, base):
                verified += 1
                continue
            if (verified == 0 and extra < 6 and len(self.trail) < prev_trail
                    and self.trail and self.trail[-1] == "w"):
                prev_trail = len(self.trail)
                self.pulse("s", after, ("blanco", color), exiting=True)
                extra += 1
                continue
            raise ValueError("Suelta sin verificar. Revisar la pieza en el video.")
        path = self.s.folder / f"entrega-{color}-{self.counts[color] + 1}.jpg"
        if not cv2.imwrite(str(path), after.frame):
            raise OSError("No se pudo guardar la foto de la suelta.")
        self.counts[color] += 1
        self.s.log("ronda entrega por sensores", dict(self.counts))
        while (self.s.floor and set(self.s.floor.values()) != {"blanco"}
               and self.trail and self.trail[-1] == "w"):
            self.pulse("s", self.view(), ("blanco", color), exiting=True)

    def release_fluid(self, color):
        """Suelta fluida en zona destino con verificación tolerante a fallos (nunca aborta)."""
        before = self.view()
        match = before.held(self.templates)
        base = (match[2] + match[4]) if match else 280
        self.jaw("ga", self.open_ms)
        self.jaw_closed = False
        template, self.templates, self.holding_color = self.templates, None, None
        # Retroceso continuo suave para liberar la pieza de pie.
        l_rev, r_rev = motor_pwms(-82, 0)
        self.s.motor_stream(l_rev, r_rev, 480)
        time.sleep(.48)
        self.s.stop_drive()
        self.update_odometry(self.s.query_state_live(.20))
        verified = 0
        after = before
        for attempt in range(3):
            after = self.view()
            dist = self.echo_optional(samples=1)
            echo_clear = dist is None or dist > 6
            if echo_clear and after.deposited(template, color, base):
                verified += 1
                if verified >= 2:
                    break
            elif attempt == 0:
                self.s.motor_stream(l_rev, r_rev, 240)
                time.sleep(.25)
                self.s.stop_drive()
        if verified >= 1:
            path = self.s.folder / f"entrega-{color}-{self.counts[color] + 1}.jpg"
            cv2.imwrite(str(path), after.frame)
            self.counts[color] += 1
            self.s.log("ronda entrega por sensores", dict(self.counts))
        else:
            self.s.log("ronda aviso", f"Suelta de {color} ejecutada sin confirmación visual completa; continuando.")
        # Girar ~150° para volver a buscar hacia el centro blanco.
        l_turn, r_turn = motor_pwms(0, 94)
        self.s.motor_stream(l_turn, r_turn, 760)
        time.sleep(.76)
        self.s.stop_drive()
        self.update_odometry(self.s.query_state_live(.22), turning=True)
        self.last_state_at = time.monotonic()
        self._enable_tcs_stream()

    def explore(self, v, desired):
        choices = []
        for i, (offset, action) in enumerate(((-35, "a"), (0, "w"), (35, "d"))):
            if v.sectors[i] not in desired:
                continue
            angle = math.radians(self.angle + offset)
            key = (round((self.x + 18 * math.sin(angle)) / 10), round((self.y + 18 * math.cos(angle)) / 10))
            choices.append((self.visits.get(key, 0), abs(offset), i, key, action))
        if not choices:
            return "d"
        _, _, _, key, action = min(choices)
        self.visits[key] = self.visits.get(key, 0) + 1
        return action

    def run(self):
        if self.cfg is None:
            self.cfg = json.loads((VISION / "config.json").read_bytes())
        table = sorted(self.cfg["geometria"]["tabla_distancia"])
        self.lookahead = float(np.interp(262, *zip(*table))) / 10
        self.deadline = time.monotonic() + 300
        state = self.s.send("estado")
        self.wheels, self.last_gyro, self.errors = self.state(state)
        self.gyro_ok = self.last_gyro is not None
        self.angle = -self.last_gyro if self.last_gyro is not None else 0.0
        jaw = next((re.search(r"abrir pwm=\d+ ms=(\d+)\s+cerrar pwm=\d+ ms=(\d+)", line)
                    for line in state if line.startswith("# Garra: SLOT3")), None)
        if not jaw:
            raise ValueError("Faltan los tiempos de garra de la EEPROM.")
        self.open_ms, self.close_ms = map(int, jaw.groups())
        floor = self.floor()
        v = self.view()
        self.s.log("ronda salida", {"piso": floor, "vista izquierda/centro/derecha": v.sectors,
                                    "rumbo relativo": self.angle, "sensores": self.sensor_summary()})
        self._enable_tcs_stream()
        self.last_state_at = time.monotonic()
        color = None
        travelled = 0.0
        exit_angle = None
        try:
            while True:
                self.check_time()
                self.ingest_serial_lines(self.s.drain_serial())
                if self.border_hit:
                    self.evade_border(v)
                    continue
                v = self.view()
                self.maybe_recover_sensors(stopped=False)
                floor = self.effective_floor(v)
                self.survey(floor, v)
                self.s.log("ronda observación", {"piso": floor, "sectores": v.sectors,
                           "objetos": v.objects, "marco": v.edge, "carga": color,
                           "sensores": self.sensor_summary()})

                # ---- 1. CON CARGA: navegar fluido al triángulo del color ----
                if self.templates is not None:
                    if self.transit_load_ok(v, color):
                        self.load_misses = 0
                    else:
                        self.load_misses += 1
                        if self.load_misses >= 3:
                            self.s.stop_drive()
                            self.s.log("ronda aviso", f"Pieza {color} perdida en traslado; reabriendo garra.")
                            if self.jaw_closed:
                                self.jaw("ga", self.open_ms)
                            self.templates = None
                            self.holding_color = None
                            color = None
                            self.load_misses = 0
                            self.in_zone_steps = 0
                            self._enable_tcs_stream()
                            continue

                    if self.in_target_zone(floor, v, color):
                        if not v.edge and v.sectors[1] == color and self.in_zone_steps < 2:
                            self.drive_fluid(75, 0, watchdog_ms=260)
                            self.in_zone_steps += 1
                            continue
                        self.s.stop_drive()
                        self.release_fluid(color)
                        color = None
                        self.in_zone_steps = 0
                        self.maybe_recover_sensors(stopped=True)
                        continue

                    if v.edge:
                        self.evade_border(v)
                        continue

                    zone = v.zone_target(color)
                    if zone is not None:
                        zone_cx, cov, _ = zone
                        err = zone_cx - v.cx
                        steer = max(-65.0, min(65.0, err * 0.38))
                        # Esquive fluido de piezas vecinas en la trayectoria.
                        blockers = [o for o in v.objects
                                    if (o[2] + o[4] < 250 or o[0] != color or abs(o[1] + o[3] / 2 - v.cx) > 45)
                                    and o[2] + o[4] >= 165 and 160 <= o[1] + o[3] / 2 <= 480]
                        if blockers:
                            obs = blockers[0]
                            steer += 52.0 if obs[1] + obs[3] / 2 <= v.cx else -52.0
                        base = 88 if (cov > 0.35 or abs(err) > 90) else 118
                        travelled += self.drive_fluid(base, steer)
                    else:
                        point = self.waypoint(color)
                        if point is not None:
                            ang_err = self.heading_error(point)
                            if abs(ang_err) <= 30 and v.sectors[1] in ("blanco", color):
                                travelled += self.drive_fluid(112, max(-48.0, min(48.0, ang_err * 1.4)))
                            else:
                                self.drive_fluid(0, math.copysign(90.0, ang_err))
                        elif v.sectors[1] == "blanco":
                            w_err, _ = v.white_heading()
                            travelled += self.drive_fluid(110, max(-40.0, min(40.0, w_err * 0.25)))
                        else:
                            self.drive_fluid(0, 92.0)

                # ---- 2. SIN CARGA FUERA DEL BLANCO: salir suavemente hacia el blanco ----
                elif floor != ("blanco", "blanco"):
                    if exit_angle is None:
                        exit_angle = self.angle
                    w_err, w_ratio = v.white_heading()
                    if v.sectors[1] == "blanco" or w_ratio >= 0.28:
                        travelled += self.drive_fluid(108, max(-55.0, min(55.0, w_err * 0.35)))
                    elif "blanco" in v.sectors:
                        turn_sign = -1.0 if v.sectors[0] == "blanco" else 1.0
                        self.drive_fluid(0, 90.0 * turn_sign)
                    elif abs(self.angle - exit_angle) >= 350:
                        self.evade_border(v)
                        exit_angle = self.angle
                    else:
                        self.drive_fluid(0, 92.0)

                # ---- 3. PIEZA DETECTADA SOBRE BLANCO: persecución visual fluida ----
                elif v.objects:
                    exit_angle = None
                    obj = v.objects[0]
                    name, x, y, w, h = obj
                    err = x + w / 2 - v.cx
                    bottom = y + h
                    close_by_cam = abs(err) <= 24 and bottom >= 265
                    p7_dist = None
                    close_by_p7 = False
                    if not close_by_cam and abs(err) <= 24 and bottom >= 250 and self.ultra_ok:
                        p7_dist = self.echo_optional(samples=1)
                        close_by_p7 = p7_dist is not None and p7_dist <= 6.5
                    if close_by_cam or close_by_p7:
                        self.s.stop_drive()
                        try:
                            self.final_approach(obj, v, distance=p7_dist)
                            color = name
                            self.load_misses = 0
                            self.in_zone_steps = 0
                            self.s.log("ronda carga", color)
                        except ValueError as exc:
                            self.s.log("ronda aviso", f"Captura fallida ({exc}); reintentando.")
                            self.templates = None
                            self.holding_color = None
                            if self.jaw_closed:
                                try:
                                    self.jaw("ga", self.open_ms)
                                except ValueError:
                                    pass
                            l_rev, r_rev = motor_pwms(-80, 0)
                            self.s.motor_stream(l_rev, r_rev, 240)
                            time.sleep(.25)
                            self.s.stop_drive()
                        self.maybe_recover_sensors(stopped=True)
                        self._enable_tcs_stream()
                    else:
                        if v.edge and bottom < 220:
                            self.evade_border(v)
                            continue
                        if abs(err) > 135:
                            steer = math.copysign(max(78.0, min(100.0, abs(err) * 0.45)), err)
                            self.drive_fluid(0, steer)
                        else:
                            if bottom < 170:
                                base = 122.0
                            elif bottom < 230:
                                base = 122.0 - (bottom - 170) * (42.0 / 60.0)
                            else:
                                base = 76.0
                            if abs(err) > 65:
                                base = max(68.0, base - 20.0)
                            steer = max(-58.0, min(58.0, err * 0.40))
                            travelled += self.drive_fluid(base, steer)

                # ---- 4. EXPLORACIÓN FLUIDA EN BLANCO ----
                else:
                    exit_angle = None
                    if v.edge:
                        self.evade_border(v)
                        continue
                    if travelled < 18 and v.sectors[1] == "blanco":
                        travelled += self.drive_fluid(118, 0)
                        continue
                    point = self.waypoint()
                    if point is None and set(PIECES).issubset(self.ground.values()):
                        self.s.stop_drive()
                        self.s.log("ronda fin", "Área blanca cartografiada recorrida sin candidatos pendientes.")
                        return
                    if point is not None:
                        ang_err = self.heading_error(point)
                        if abs(ang_err) <= 28 and v.sectors[1] == "blanco":
                            travelled += self.drive_fluid(118, max(-45.0, min(45.0, ang_err * 1.4)))
                        elif abs(ang_err) > 28:
                            self.drive_fluid(0, math.copysign(90.0, ang_err))
                        else:
                            w_err, w_ratio = v.white_heading()
                            if w_ratio >= 0.25:
                                travelled += self.drive_fluid(88, max(-58.0, min(58.0, w_err * 0.38)))
                            else:
                                self.drive_fluid(0, 92.0)
                    elif v.sectors[1] == "blanco":
                        w_err, _ = v.white_heading()
                        travelled += self.drive_fluid(115, max(-40.0, min(40.0, w_err * 0.25)))
                    else:
                        turn_sign = -1.0 if v.sectors[0] == "blanco" else 1.0
                        self.drive_fluid(0, 92.0 * turn_sign)
        except (ValueError, RuntimeError, OSError):
            self.s.stop_drive()
            cv2.imwrite(str(self.s.folder / "ronda-ultima-vista.jpg"), v.frame)
            raise
        finally:
            self.s.log("ronda balance por sensores", dict(self.counts))
