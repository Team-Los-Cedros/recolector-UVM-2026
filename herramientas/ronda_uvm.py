"""Ronda UVM en la Pi. Las coordenadas de búsqueda son relativas al arranque."""
import math
import re
import time
from collections import deque
import json

import cv2
import numpy as np

from pista_uvm import COLORS, VISION, StraightTrial, floor_color

PIECES = tuple(COLORS[1:5])
SURFACE = ("blanco", *PIECES)
WHITE = 1
# El negro de los TCS siempre es veto. La imagen anticipa el marco delante.
def labels(frame, config):
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    hue, sat, value = cv2.split(hsv)
    out = np.zeros(hue.shape, np.uint8)
    out[(sat < 82) & (value > 80)] = WHITE
    # Los perfiles de museo instalados se solapan (incluso verde H=0..64).
    # Para la pista, cada máscara necesita además un tono cromático compatible.
    for name in ("rojo", "amarillo", "azul", "verde"):
        mask = np.zeros_like(hue)
        ranges = config["colores"][name.upper()]
        floor_ranges = config.get("colores_destino",{}).get(name.upper(),[])
        for r in (*ranges,*floor_ranges):
            mask |= cv2.inRange(hsv, tuple(r[:3]), tuple(r[3:]))
        if name == "rojo":
            mask[(hue > 12) & (hue < 160)] = 0
        else:
            low, high = {"amarillo":(12,42), "verde":(42,90), "azul":(91,148)}[name]
            mask[(hue < low) | (hue > high)] = 0
        mask[(sat < 65) | (value < 20)] = 0
        out[mask != 0] = SURFACE.index(name) + 1
    return out


class View:
    """Observación de suelo por sectores y siluetas compactas rodeadas de blanco."""
    def __init__(self, frame, cfg):
        self.frame = frame
        self.map = labels(frame, cfg)
        h, w = self.map.shape
        if (h, w) != (360, 640):
            raise ValueError("La geometría de mordazas requiere imagen de 640 × 360.")
        self.cx = cfg["geometria"]["cx_garra"]
        self.objects = []
        for name in PIECES:
            mask = (self.map == SURFACE.index(name)+1).astype(np.uint8)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5,5),np.uint8))
            for c in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]:
                x, y, bw, bh = cv2.boundingRect(c)
                if not (24 <= bw <= 205 and 24 <= bh <= 215 and .44 < bw/bh < 2.0):
                    continue
                if x < 2 or x+bw >= w-1 or y < 2 or cv2.contourArea(c) < .34*bw*bh:
                    continue
                # Excluye chasis y mordazas en la franja inferior.
                if y+bh > 223 and not (236 < x+bw/2 < 394):
                    continue
                context = self.map[max(0,y-8):min(h,y+bh+8), max(0,x-8):min(w,x+bw+8)]
                ring = context.size-bw*bh
                inside = self.map[y:y+bh,x:x+bw]
                white_ring = ring and ((context == WHITE).sum()-(inside == WHITE).sum())/ring >= .52
                # Entre las mordazas el chasis oculta el suelo junto a la base.
                # Exigir blanco por encima y a ambos lados de la parte superior.
                at_jaws = (abs(x+bw/2-self.cx) <= 20 and y+bh >= 255
                           and y >= 10 and x >= 10 and x+bw+10 <= w
                           and np.mean(self.map[y-10:y,x:x+bw] == WHITE) >= .85
                           and np.mean(self.map[y:y+bh//4,x-8:x] == WHITE) >= .8
                           and np.mean(self.map[y:y+bh//4,x+bw:x+bw+8] == WHITE) >= .8)
                if white_ring or at_jaws:
                    self.objects.append((name, x, y, bw, bh))
        self.objects.sort(key=lambda o: o[2]+o[4], reverse=True)
        # La franja termina antes de los dedos y cubre el ancho visible del paso.
        # Excluye zonas cromáticas saturadas (verde/azul/rojo) para no confundir un
        # triángulo sombreado con el marco negro.
        band = frame[:222, 12:628]
        band_hsv = cv2.cvtColor(band, cv2.COLOR_BGR2HSV)
        dark = ((np.max(band, axis=2) < 65) & (band_hsv[:, :, 1] < 85)
                & (self.map[:222, 12:628] == 0)).astype(np.uint8)
        self.edge = any(
            (cv2.boundingRect(c)[2] > 65 and cv2.boundingRect(c)[3] >= 5)
            or (cv2.boundingRect(c)[3] > 85 and cv2.boundingRect(c)[2] >= 5)
            for c in cv2.findContours(dark, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]
        )
        self.sectors = []
        for x in (30, 230, 430):
            tile = self.map[18:130, x:x+180]
            counts = np.bincount(tile.ravel(), minlength=6)
            i = int(np.argmax(counts))
            self.sectors.append(SURFACE[i-1] if i and counts[i] > .64*tile.size else None)

    def ground_ahead(self):
        # La fila 262 tiene una referencia de 150 mm en la tabla de la Pi.
        # Esta ventana central entre las mordazas también ve el piso próximo.
        tile = self.map[245:277, 260:380]
        counts = np.bincount(tile.ravel(), minlength=6)
        idx = int(np.argmax(counts))
        return SURFACE[idx-1] if idx and counts[idx] > .75*tile.size else None

    def held(self, template):
        """Localiza textura de la pieza incluso sobre un triángulo del mismo tono."""
        return self.match(template, self.frame[115:, 185:450], 185, 115, scales=(.85, 1., 1.15))

    @staticmethod
    def match(template, roi, ox, oy, scales=(.45, .55, .7, .85, 1., 1.15)):
        mask = None
        if isinstance(template, tuple):
            template, mask = template
        best = None
        small = cv2.resize(roi,None,fx=.5,fy=.5,interpolation=cv2.INTER_AREA)
        for scale in scales:
            t = cv2.resize(template, None, fx=scale/2, fy=scale/2, interpolation=cv2.INTER_AREA)
            m = None if mask is None else cv2.resize(mask, None, fx=scale/2, fy=scale/2, interpolation=cv2.INTER_NEAREST)
            h, w = t.shape[:2]
            if h > small.shape[0] or w > small.shape[1]:
                continue
            if m is not None and np.count_nonzero(m) < 25:
                continue
            score = cv2.matchTemplate(small, t, cv2.TM_CCOEFF_NORMED, mask=m)
            if m is not None:
                score = np.where(np.isfinite(score) & (score <= 1.001), score, -1.0)
            _, quality, _, (x,y) = cv2.minMaxLoc(score)
            if not math.isfinite(quality):
                continue
            threshold = .72 if m is not None else .76
            if quality >= threshold and (best is None or quality > best[0]):
                patch = small[y:y+h,x:x+w]
                if m is not None:
                    sel = m > 0
                    diff = float(np.abs(patch[sel].astype(np.float32)-t[sel].astype(np.float32)).mean(axis=0).max())
                else:
                    diff = float(cv2.absdiff(patch,t).mean(axis=(0,1)).max())
                if diff <= 50:
                    best = quality, 2*x+ox, 2*y+oy, 2*w, 2*h
        return best

    def deposited(self, template, color, old_base):
        match = self.match(template, self.frame[:, 90:550], 90, 0)
        if not match:
            return False
        _, x,y,w,h = match
        if y+h > old_base-15:
            return False
        return self.surrounded(color,x,y,w,h)

    def surrounded(self, color, x, y, w, h):
        if min(x,y) < 10 or x+w+10 >= 640 or y+h+10 >= 360:
            return False
        target = SURFACE.index(color)+1
        # Las cuatro bandas alrededor de la silueta deben estar dentro de la zona.
        for strip in (self.map[y-9:y,x:x+w], self.map[y+h:y+h+9,x:x+w],
                      self.map[y:y+h,x-9:x], self.map[y:y+h,x+w:x+w+9]):
            if np.mean(strip == target) < .82:
                return False
        return True


class Round:
    def __init__(self, session):
        self.s = session
        self.counts = dict.fromkeys(PIECES, 0)
        self.x = self.y = 0.
        self.trail = []
        self.last_gyro = self.errors = None
        self.visits = {}
        self.templates = None
        self.ground = {}
        self.searched = set()

    def cell(self, ahead=0):
        heading = math.radians(self.angle)
        return (round((self.x+ahead*math.sin(heading))/15),
                round((self.y+ahead*math.cos(heading))/15))

    def survey(self, floor, view):
        if floor[0] == floor[1]:
            self.ground[self.cell()] = floor[0]
        if self.templates is None:
            ahead = view.ground_ahead()
            if ahead and not view.edge:
                key = self.cell(self.lookahead)
                self.ground[key] = ahead
            if floor == ("blanco","blanco") and not view.objects:
                self.searched.add(self.cell())
        elif not view.edge:
            # Con carga, la ventana próxima queda ocupada por la pieza;
            # los sectores superiores siguen mapeando zonas de color del horizonte.
            for sector, offset in zip(view.sectors, (-35, 0, 35)):
                if sector in PIECES:
                    heading = math.radians(self.angle + offset)
                    key = (round((self.x + 24*math.sin(heading))/15),
                           round((self.y + 24*math.cos(heading))/15))
                    if self.ground.get(key) != "blanco":
                        self.ground[key] = sector

    def waypoint(self, color=None):
        """BFS por blanco conocido hasta la frontera más cercana o el destino."""
        here = self.cell()
        seen = {here}
        queue = deque([(here,None)])
        frontier = None
        while queue:
            cell, first = queue.popleft()
            if first and color and self.ground.get(cell)==color:
                return first
            for dx,dy in ((0,1),(1,0),(0,-1),(-1,0)):
                nxt = (cell[0]+dx,cell[1]+dy)
                if nxt in seen:
                    continue
                seen.add(nxt)
                step = first or nxt
                surface = self.ground.get(nxt)
                if frontier is None and (surface is None or
                        (surface=="blanco" and nxt not in self.searched)):
                    frontier = step
                if surface == "blanco" or (color and surface==color):
                    queue.append((nxt,step))
        return frontier

    def steer(self, point):
        bearing = math.degrees(math.atan2(15*point[0]-self.x,15*point[1]-self.y))
        error = (bearing-self.angle+180)%360-180
        return ("d" if error>0 else "a") if abs(error)>12 else "w"

    def view(self):
        # El servidor espera hasta 2,5 s antes de devolver una foto en caché.
        raw = self.s.camera("raw", timeout=1.8)
        if not raw.startswith(b"\xff\xd8") or not raw.endswith(b"\xff\xd9"):
            raise ValueError("Fotograma incompleto.")
        frame = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            raise ValueError("Fotograma inválido.")
        return View(frame, self.cfg)

    def floor(self):
        samples = {"IZQ": [], "DER": []}
        for line in self.s.stream("t"):
            if line.startswith("TCS "):
                side, name = floor_color(line)
                samples[side].append(name)
        if any(len(v)<2 or len(set(v[-2:])) != 1 for v in samples.values()):
            raise ValueError("Piso inestable o incompleto.")
        result = tuple(v[-1] for v in samples.values())
        self.s.floor = dict(zip(samples, result))
        return result

    def echo(self, *, path=False):
        cm = []
        for _ in range(3):
            lines = self.s.send("u", .14)
            m = [re.fullmatch(r"# Ultrasonico \(P7\): ([\d.]+) cm", v) for v in lines]
            valid = [float(v[1]) for v in m if v]
            if len(valid) != 1 or not 3 <= valid[0] <= 400:
                raise ValueError("Eco P7 ausente o inválido.")
            cm.extend(valid)
        if max(cm)-min(cm) > max(1., min(cm)*.1):
            if path and min(cm)>25:
                self.s.log("ronda P7", "Ecos lejanos dispersos; repitiendo en reposo.")
                repeated = self.echo()
                if repeated > 25:
                    return min(min(cm), repeated)
            raise ValueError("Ecos P7 incompatibles.")
        return max(cm)

    def state(self, lines):
        wheels = StraightTrial.encoders(lines)
        for line in lines:
            m = re.fullmatch(r"# Giroscopio: OK\s+rumbo=(-?[\d.]+)\s+errores=(\d+)", line)
            if m:
                return wheels, float(m[1]), int(m[2])
        return wheels, None, None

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
                    self.s.log("ronda botón", "LISTO PARA PULSAR")
            elif buttons == ["# Boton (pin 4): PULSADO"]:
                pressed = ready
            else:
                raise ValueError("Falta lectura del botón físico.")
            time.sleep(.15)
        raise ValueError("Terminó la espera del botón.")

    def pulse(self, action, view, allowed=SURFACE, exiting=False, fine=False, ms=None):
        self.check_time()
        if action == "s":
            if not self.trail or self.trail[-1] != "w":
                raise ValueError("Retroceso fuera del tramo recién recorrido.")
        elif view.edge or (action=="w" and view.sectors[1] not in allowed):
            raise ValueError("Marco u horizonte de piso incierto en el barrido próximo.")
        if self.templates is not None:
            self.check_load(view)
        # Verificado en pista UVM (21 y 29 nov) y prueba_wwl8_opt (TRIM_MOTOR_IZQ=0.938):
        # SLOT1 (izq) gira ~6% más rápido; m -l r gira horario (+d) y m l -r antihorario (-a).
        if fine:
            speeds = {"w": (75,80), "s": (-75,-80), "a": (75,-80), "d": (-75,80)}
            ms = ms or 140
        else:
            speeds = {"w": (90,96), "s": (-80,-85), "a": (86,-92), "d": (-86,92)}
            ms = ms or {"w": 240, "s": 200, "a": 220, "d": 220}[action]
        l,r = speeds[action]
        lines = self.s.drive(f"m {l} {r} {ms}", ms, allowed, round_guard=True, exiting=exiting)
        wheels, angle, errors = self.state(lines)
        delta = [n-o for n,o in zip(wheels,self.wheels)]
        max_deg = max(100, ms * .7)
        if any(not math.isfinite(d) or abs(d)>max_deg or d*pwm<=0 for d,pwm in zip(delta,(l,r))):
            raise ValueError("Encoder inmóvil, contrario al mando o salto excesivo en el pulso.")
        # Ensayo de 90° horario del chasis UVM: izq=-317° / der=+317° (delta[1]-delta[0]=+634°).
        wheel_turn = (delta[1]-delta[0])*90/634
        turning = action in ("a","d")
        if not turning and abs(wheel_turn)>12:
            raise ValueError("Los encoders indican una desviación excesiva en recta.")
        turn = wheel_turn
        source = "encoders"
        if (angle is not None and self.last_gyro is not None
                and errors is not None and self.errors is not None
                and 0 <= errors - self.errors <= 25):
            # MPU6050 en el chasis: +rumbo = antihorario, -rumbo = horario (+angle).
            measured = -((angle-self.last_gyro+180)%360-180)
            if (abs(measured-wheel_turn)<=8
                    and (not turning or (measured*wheel_turn>0 and abs(measured)>.2))
                    and (turning or abs(measured)<=15)):
                turn = measured
                source = "giroscopio"
        self.last_gyro, self.errors = angle, errors
        self.s.log("ronda fuente rumbo", {"sensor":source, "giro grados":round(turn,2),
                                         "errores gyro":errors})
        distance = sum(delta)/(2*18.5)
        self.x += distance*math.sin(math.radians(self.angle+turn/2))
        self.y += distance*math.cos(math.radians(self.angle+turn/2))
        self.wheels, self.angle = wheels, self.angle+turn
        if action == "s":
            self.trail.pop()
        else:
            self.trail.append(action)
        self.s.log("ronda odometría", [round(self.x,1), round(self.y,1), self.angle])

    def check_time(self):
        if time.monotonic() >= self.deadline:
            raise ValueError("Cinco minutos cumplidos. Cobertura pendiente.")

    def check_load(self, view):
        match = view.held(self.templates)
        if not match or abs(match[1]+match[3]/2-view.cx)>40 or match[2]+match[4]<255 or self.echo()>6:
            raise ValueError("Pieza perdida o sujeción sin confirmar.")
        return match[2]+match[4]

    def jaw(self, command, ms):
        self.check_time()
        self.s.send(command, ms/1000+.12)
        self.s.holding = command == "gc"
        if not self.s.holding and "# PARADO" not in self.s.send("p"):
            raise ValueError("Sin confirmación de parada de garra.")

    def final_approach(self, obj, view):
        # P7 debe coincidir con la misma pieza centrada en cada parada.
        distance = self.echo()
        for _ in range(3):
            if distance <= 6:
                break
            if distance > 8:
                raise ValueError("Pieza en las mordazas pero eco lejano.")
            self.pulse("w", view, ("blanco",), fine=True)
            view = self.view()
            candidates = [o for o in view.objects if o[0] == obj[0]
                          and abs(o[1]+o[3]/2-view.cx) <= 20
                          and o[2]+o[4] >= 255
                          and max(abs(a-b) for a,b in zip(o[1:],obj[1:])) <= 25]
            if len(candidates) != 1:
                raise ValueError("Pieza perdida durante la aproximación final.")
            obj = candidates[0]
            new_distance = self.echo()
            if new_distance >= distance:
                raise ValueError("El eco no disminuyó durante la aproximación final.")
            distance = new_distance
        if distance > 6:
            raise ValueError("Pieza aún fuera de la distancia de cierre.")
        self.capture(obj,view)

    def capture(self, obj, view):
        color,x,y,w,h = obj
        if abs(x+w/2-view.cx)>20 or y+h < 255 or self.echo()>6:
            raise ValueError("Cierre sin coincidencia entre las mordazas y P7.")
        if self.floor() != ("blanco","blanco"):
            raise ValueError("Captura fuera del blanco.")
        fresh = self.view()
        if not any(o[0]==color and max(abs(a-b) for a,b in zip(o[1:],obj[1:]))<=6
                   for o in fresh.objects) or self.echo()>6:
            raise ValueError("La pieza cambió antes del cierre.")
        template = fresh.frame[y:y+h,x:x+w].copy()
        if template.std(axis=(0,1)).max() < 10:
            raise ValueError("Pieza sin textura suficiente para verificar sujeción.")
        raw_mask = (fresh.map[y:y+h,x:x+w] == SURFACE.index(color)+1).astype(np.uint8) * 255
        eroded = cv2.erode(raw_mask, np.ones((7,7), np.uint8))
        use_mask = (np.count_nonzero(eroded) >= 200
                    and float(template[eroded > 0].std(axis=0).max()) >= 6)
        self.jaw("gc",self.close_ms)
        self.templates = (template, eroded) if use_mask else template
        self.check_load(self.view())

    def ready_to_release(self, view, color):
        if view.edge or view.sectors[1] != color or self.trail[-2:] != ["w","w"]:
            return False
        match = view.held(self.templates)
        if not match:
            return False
        _, x,y,w,h = match
        strip = view.map[max(0,y-12):y,max(0,x-10):x+w+10]
        return bool(strip.size) and float(np.mean(strip == SURFACE.index(color)+1)) >= .9

    def release(self, color):
        if self.floor() != (color,color):
            raise ValueError("Color de entrega incorrecto.")
        before = self.view()
        base = self.check_load(before)
        if before.edge or before.sectors[1] != color or self.trail[-2:] != ["w","w"]:
            raise ValueError("Suelta sin espacio confirmado para pieza y retirada.")
        _, x,y,w,h = before.held(self.templates)
        # Las mordazas pueden tapar los laterales de la base. La franja
        # delante de la pieza debe estar íntegramente sobre el destino.
        strip = before.map[max(0,y-12):y,max(0,x-10):x+w+10]
        if not strip.size or np.mean(strip == SURFACE.index(color)+1) < .9:
            raise ValueError("La zona no cubre el espacio de suelta.")
        self.jaw("ga", self.open_ms)
        template, self.templates = self.templates, None
        prev_trail = len(self.trail)
        for _ in range(2):
            self.pulse("s",self.view(),("blanco",color),exiting=True)
        verified = 0
        extra = 0
        while verified < 2:
            after = self.view()
            if self.echo() > 6 and after.deposited(template,color,base):
                verified += 1
                continue
            if (verified == 0 and extra < 6 and len(self.trail) < prev_trail
                    and self.trail and self.trail[-1] == "w"):
                prev_trail = len(self.trail)
                self.pulse("s",after,("blanco",color),exiting=True)
                extra += 1
                continue
            raise ValueError("Suelta sin verificar. Revisar la pieza en el video.")
        path = self.s.folder/f"entrega-{color}-{self.counts[color]+1}.jpg"
        if not cv2.imwrite(str(path), after.frame):
            raise OSError("No se pudo guardar la foto de la suelta.")
        self.counts[color] += 1
        self.s.log("ronda entrega por sensores", dict(self.counts))
        while (self.s.floor and set(self.s.floor.values()) != {"blanco"}
               and self.trail and self.trail[-1] == "w"):
            self.pulse("s",self.view(),("blanco",color),exiting=True)

    def explore(self, v, desired):
        # Prioriza suelo transitable menos visitado en el mapa odométrico local.
        choices = []
        for i,(offset,action) in enumerate(((-35,"a"),(0,"w"),(35,"d"))):
            if v.sectors[i] not in desired:
                continue
            angle = math.radians(self.angle+offset)
            key = (round((self.x+18*math.sin(angle))/10),round((self.y+18*math.cos(angle))/10))
            choices.append((self.visits.get(key,0), abs(offset), i, key, action))
        if not choices:
            return "d"
        _,_,_,key,action = min(choices)
        self.visits[key] = self.visits.get(key,0)+1
        return action

    def run(self):
        self.cfg = json.loads((VISION/"config.json").read_bytes())
        table = sorted(self.cfg["geometria"]["tabla_distancia"])
        self.lookahead = float(np.interp(262,*zip(*table)))/10
        self.deadline = time.monotonic()+300
        state = self.s.send("estado")
        self.wheels,self.last_gyro,self.errors = self.state(state)
        self.angle = -self.last_gyro if self.last_gyro is not None else 0.
        jaw = next((re.search(r"abrir pwm=\d+ ms=(\d+)\s+cerrar pwm=\d+ ms=(\d+)",line)
                    for line in state if line.startswith("# Garra: SLOT3")),None)
        if not jaw:
            raise ValueError("Faltan los tiempos de garra de la EEPROM.")
        self.open_ms,self.close_ms = map(int,jaw.groups())
        floor = self.floor()
        v = self.view()
        self.s.log("ronda salida", {"piso":floor,"vista izquierda/centro/derecha":v.sectors,
                                   "rumbo relativo":self.angle})
        color = None
        # Se entra de frente cuando los TCS están en el vértice. Evita el giro
        # inmediato de la cola junto al marco mientras hay blanco libre delante.
        travelled = 0.
        exit_angle = None
        try:
            while True:
                self.check_time()
                v = self.view()
                floor = tuple(self.s.floor[side] for side in ("IZQ","DER"))
                self.survey(floor,v)
                self.s.log("ronda observación", {"piso":floor,"sectores":v.sectors,
                           "objetos":v.objects,"marco":v.edge,"carga":color})
                if self.templates is not None:
                    if floor == (color,color):
                        if not self.ready_to_release(v, color) and not v.edge and v.sectors[1] == color:
                            self.pulse("w", v, ("blanco", color), fine=True)
                            continue
                        self.release(color)
                        color = None
                        continue
                    if color in v.sectors:
                        action = "w" if v.sectors[1]==color else ("a" if v.sectors[0]==color else "d")
                    else:
                        point = self.waypoint(color)
                        action = self.steer(point) if point else self.explore(v,("blanco",))
                        if action=="w" and v.sectors[1] not in ("blanco",color):
                            action = self.explore(v,("blanco",))
                    if action == "w":
                        blockers = [o for o in v.objects
                                    if (o[2]+o[4] < 255 or o[0] != color or abs(o[1]+o[3]/2-v.cx) > 40)
                                    and o[2]+o[4] >= 165 and 160 <= o[1]+o[3]/2 <= 480]
                        if blockers:
                            obs = blockers[0]
                            action = "d" if obs[1]+obs[3]/2 <= v.cx else "a"
                    self.pulse(action,v,("blanco",color))
                elif floor != ("blanco","blanco"):
                    if exit_angle is None:
                        exit_angle = self.angle
                    if "blanco" in v.sectors:
                        action = ("w" if v.sectors[1]=="blanco" else
                                  "a" if v.sectors[0]=="blanco" else "d")
                    elif abs(self.angle-exit_angle) >= 350:
                        raise ValueError("Una vuelta sin localizar la salida al blanco.")
                    else:
                        action = "d"
                    self.pulse(action,v,exiting=True)
                elif v.objects:
                    exit_angle = None
                    obj = v.objects[0]
                    name,x,y,w,h = obj
                    error = x+w/2-v.cx
                    if abs(error)<=20 and y+h>=255:
                        self.final_approach(obj,v)
                        color = name
                        self.s.log("ronda carga",color)
                    else:
                        action = ("d" if error>0 else "a") if abs(error)>20 else "w"
                        if action=="w" and self.echo(path=True)<=6:
                            raise ValueError("Obstáculo próximo sin entrada confirmada.")
                        if action in ("a", "d"):
                            turn_ms = 100 if abs(error) <= 75 else (140 if abs(error) <= 165 else None)
                            self.pulse(action, v, ("blanco",), fine=(turn_ms is not None), ms=turn_ms)
                        else:
                            self.pulse(action, v, ("blanco",), fine=(y+h >= 195))
                else:
                    exit_angle = None
                    if travelled < 12 and v.sectors[1]=="blanco":
                        action = "w"
                    else:
                        point = self.waypoint()
                        if point is None and set(PIECES).issubset(self.ground.values()):
                            self.s.log("ronda fin", "Área blanca cartografiada recorrida sin candidatos pendientes.")
                            return
                        action = self.steer(point) if point else self.explore(v,("blanco",))
                        if action=="w" and v.sectors[1]!="blanco":
                            action = self.explore(v,("blanco",))
                    if action=="w" and self.echo(path=True)<=6:
                        raise ValueError("Obstáculo próximo en búsqueda.")
                    old = (self.x,self.y)
                    self.pulse(action,v,("blanco",))
                    travelled += math.hypot(self.x-old[0],self.y-old[1])
        except (ValueError, RuntimeError, OSError):
            cv2.imwrite(str(self.s.folder/"ronda-ultima-vista.jpg"), v.frame)
            raise
        finally:
            self.s.log("ronda balance por sensores",dict(self.counts))
