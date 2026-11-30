#!/usr/bin/env python3
"""Ejecutor autónomo de competencia UVM en la Raspberry Pi (sin PC, red ni cámara externa).

Un solo proceso posee de forma exclusiva el puerto serie de la MegaPi (/dev/ttyUSB0)
y la cámara frontal USB (/dev/video0), reutilizando la calibración instalada en
/home/pi/WRO-RM-2026/vision/config.json.

Ciclo de operación:
  1. Espera a que aparezcan MegaPi y cámara USB al encender con batería.
  2. Arma el botón del pin 4 en la MegaPi (`ba`) y espera primera pulsación + liberación.
  3. Ejecuta la ronda completa sin márgenes manuales.
  4. Si se pulsa el botón del pin 4 en cualquier instante (giro, cierre o traslado),
     la MegaPi detiene ruedas y garra y enclava la parada; este proceso registra la
     detención y vuelve a quedar listo para una nueva salida deliberada.
"""
import argparse
from contextlib import ExitStack
from datetime import datetime
import glob
import json
import os
from pathlib import Path
import signal
import sys
import time

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from pista_uvm import Session, VISION, durable
from ronda_uvm import ButtonStop, Round


class LocalCamera:
    """Propietario único en proceso de la cámara frontal usando vision_core.Camara."""

    def __init__(self, cfg_cam, vision_dir=VISION):
        self.cfg_cam = cfg_cam
        self.vision_dir = Path(vision_dir)
        self._cam = None
        self._lock = None

    def open(self):
        vdir = str(self.vision_dir)
        if vdir not in sys.path:
            sys.path.insert(0, vdir)
        from vision_core import Camara, GestorExclusividadCamara

        self._lock = GestorExclusividadCamara(nombre_script="ronda_autonoma", gestionar_servicio=False)
        self._lock.adquirir()
        self._cam = Camara(self.cfg_cam)
        self._cam.abrir()
        deadline = time.monotonic() + 20.0
        while time.monotonic() < deadline:
            frame = self.grab_frame(timeout=1.0)
            if frame is not None:
                return self
            time.sleep(0.1)
        raise RuntimeError("La cámara frontal no entregó fotogramas durante el arranque.")

    def grab_frame(self, timeout=1.8):
        if self._cam is None:
            raise OSError("Cámara local no inicializada.")
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            frame = self._cam.leer()
            if frame is not None:
                return frame
            time.sleep(0.02)
        raise OSError("Timeout esperando fotograma de la cámara frontal.")

    def close(self):
        if self._cam is not None:
            try:
                self._cam.cerrar()
            except Exception:
                pass
            self._cam = None
        if self._lock is not None:
            try:
                self._lock.liberar()
            except Exception:
                pass
            self._lock = None


def resolve_serial_port(cfg):
    candidates = []
    cfg_port = cfg.get("serial", {}).get("puerto")
    if cfg_port:
        candidates.append(cfg_port)
    pattern = cfg.get("serial", {}).get("patron_by_id")
    if pattern:
        candidates.extend(sorted(glob.glob(pattern)))
    candidates.extend(("/dev/ttyUSB0", "/dev/ttyUSB1"))
    for path in candidates:
        if path and Path(path).exists():
            return path
    return None


def wait_for_serial_port(cfg, *, stop_flag, poll_s=1.0):
    logged = False
    while not stop_flag():
        dev = resolve_serial_port(cfg)
        if dev is not None:
            return dev
        if not logged:
            print("[autonoma] Esperando MegaPi en USB serial...", flush=True)
            logged = True
        time.sleep(poll_s)
    raise KeyboardInterrupt


def open_megapi(device):
    import serial

    port = serial.Serial(device, 115200, timeout=0.07, write_timeout=1.0, exclusive=True)
    # Abrir USB reinicia el ATmega2560; esperar arranque y drenar banner.
    time.sleep(3.5)
    port.reset_input_buffer()
    return port


def run_cycle(port, cfg, cfg_bytes, frame_provider, root_dir, *, use_gyro=True,
              wait_timeout=None, round_cls=Round):
    """Ejecuta un ciclo completo: esperar botón -> ronda -> parada limpia."""
    folder = root_dir / ("autonoma-" + datetime.now().strftime("%Y%m%d-%H%M%S-%f"))
    folder.mkdir(parents=True, exist_ok=True)
    durable(folder / "vision-antes.json", cfg_bytes)

    s = Session(folder, port)
    s.frame_provider = frame_provider
    s.use_gyro = bool(use_gyro)
    try:
        st = s.send("estado", 1.0)
        if not any("# Garra: SLOT3" in line for line in st):
            raise RuntimeError("La MegaPi no confirmó el menú UVM.")
        s.send("p", 0.4)
        s.send("cal", 0.8)
        s.autonomous = True
        s.round_active = True
        trial = round_cls(s, monitor=None, use_gyro=use_gyro)
        trial.cfg = cfg
        trial.wait_button(timeout=wait_timeout)
        trial.run()
        s.log("ronda estado", "completada")
        return "ok"
    except ButtonStop as exc:
        s.log("ronda parada botón", str(exc))
        return "button_stop"
    except (ValueError, RuntimeError, OSError, KeyError) as exc:
        s.log("ronda abortado", str(exc))
        return "error"
    finally:
        s.holding = False
        s.round_active = False
        s.autonomous = False
        s.free = 0
        try:
            s.send("p", 0.4)
        except Exception:
            pass
        s.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=VISION / "config.json",
                        help="Ruta al config.json de visión instalado en la Pi")
    parser.add_argument("--sesiones", type=Path, default=Path.home() / "pista-uvm/sesiones",
                        help="Directorio donde guardar las bitácoras de cada ronda")
    parser.add_argument("--sin-gyro", action="store_true",
                        help="Deshabilitar giroscopio y usar solo encoders")
    parser.add_argument("--una-vez", action="store_true",
                        help="Ejecutar un solo ciclo botón->ronda y terminar")
    args = parser.parse_args()

    stop_requested = False

    def handle_signal(signum, frame):
        nonlocal stop_requested
        stop_requested = True
        raise KeyboardInterrupt

    for sig_name in ("SIGTERM", "SIGINT", "SIGHUP"):
        if hasattr(signal, sig_name):
            signal.signal(getattr(signal, sig_name), handle_signal)

    sin_gyro_flag = Path.home() / "pista-uvm/SIN_GYRO"
    use_gyro = not (args.sin_gyro or os.environ.get("UVM_SIN_GYRO") == "1" or sin_gyro_flag.exists())
    args.sesiones.mkdir(parents=True, exist_ok=True)

    cfg_bytes = args.config.read_bytes()
    cfg = json.loads(cfg_bytes)

    with ExitStack() as stack:
        try:
            import fcntl
            lock_fp = stack.enter_context((args.sesiones.parent / ".control.lock").open("a"))
            fcntl.flock(lock_fp, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except ImportError:
            pass

        cam = LocalCamera(cfg["camara"], vision_dir=args.config.parent)
        while not stop_requested:
            try:
                cam.open()
                break
            except Exception as exc:
                print(f"[autonoma] Reintentando cámara frontal: {exc}", flush=True)
                cam.close()
                time.sleep(1.5)
        stack.callback(cam.close)
        print("[autonoma] Cámara frontal lista (propietario único).", flush=True)

        port = None
        try:
            while not stop_requested:
                if port is None or not getattr(port, "is_open", True):
                    device = wait_for_serial_port(cfg, stop_flag=lambda: stop_requested)
                    try:
                        port = open_megapi(device)
                        print(f"[autonoma] MegaPi lista en {device}.", flush=True)
                    except Exception as exc:
                        print(f"[autonoma] Error abriendo {device}: {exc}", flush=True)
                        port = None
                        time.sleep(1.5)
                        continue
                # Permite alternar modo sin giroscopio entre rondas con archivo bandera.
                cycle_gyro = use_gyro and not sin_gyro_flag.exists()
                outcome = run_cycle(
                    port, cfg, cfg_bytes, cam.grab_frame, args.sesiones,
                    use_gyro=cycle_gyro, wait_timeout=None,
                )
                print(f"[autonoma] Ciclo terminado: {outcome}", flush=True)
                if args.una_vez:
                    return 0 if outcome in ("ok", "button_stop") else 1
                if outcome == "error" and not getattr(port, "is_open", True):
                    try:
                        port.close()
                    except Exception:
                        pass
                    port = None
                time.sleep(0.5)
        except KeyboardInterrupt:
            print("[autonoma] Detenido por señal del sistema.", flush=True)
        finally:
            if port is not None:
                try:
                    port.write(b"p\n")
                    port.flush()
                    port.close()
                except Exception:
                    pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
