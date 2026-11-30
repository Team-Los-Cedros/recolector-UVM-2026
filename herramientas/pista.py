"""Lanzador Windows para la práctica. Requiere Python y OpenSSH en la PC."""
import argparse
from datetime import datetime
import os
import re
from pathlib import Path
import shutil
import subprocess
import sys

from grabar_sesion import detener_proceso_ffmpeg

HERE = Path(__file__).resolve().parent
BASE = HERE.parent / "sesiones" / "pista-oficial"
SSH_OPTIONS = ["-o","BatchMode=yes","-o","ConnectTimeout=8",
               "-o","ServerAliveInterval=5","-o","ServerAliveCountMax=2"]
NEW_PROCESS_GROUP = getattr(subprocess, "CREATE_NEW_PROCESS_GROUP", 0)


def backup(host, session=None, target=BASE / "recuperado"):
    target.mkdir(parents=True, exist_ok=True)
    source = host+":pista-uvm/sesiones"
    if session:
        source += "/" + session
    subprocess.run(["scp",*SSH_OPTIONS,"-r",source,str(target)],check=True)
    print("Copia de la Pi:",target)


def record_round(folder, device):
    video = folder / "camara_externa.mp4"
    diagnostic = folder / "ffmpeg.log"
    with diagnostic.open("wb") as log:
        try:
            ffmpeg = shutil.which("ffmpeg")
            if ffmpeg is None:
                try:
                    from imageio_ffmpeg import get_ffmpeg_exe
                except ImportError:
                    raise FileNotFoundError("FFmpeg no está en el PATH y falta imageio-ffmpeg") from None
                ffmpeg = get_ffmpeg_exe()
            return subprocess.Popen(
                [ffmpeg, "-f", "dshow", "-i", f"video={device}", "-an", "-c:v",
                 "libx264", "-preset", "ultrafast", "-pix_fmt", "yuv420p", str(video)],
                stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=log,
                creationflags=NEW_PROCESS_GROUP,
            )
        except (OSError, RuntimeError) as exc:
            print(f"Video externo no disponible ({exc}). La bitácora sigue activa.", flush=True)
            return None


def run_round(ssh, host, folder, device):
    folder.mkdir(parents=True)
    session = None
    recorder = record_round(folder, device) if device else None
    print("Pista despejada, garra abierta y operador junto al interruptor.", flush=True)
    print("Cuando aparezca LISTO PARA PULSAR, mantén el botón un segundo y suéltalo.", flush=True)
    print("Registro en esta PC:", folder, flush=True)
    print("Visión de ronda: http://127.0.0.1:18081/ (abre al estar LISTO PARA PULSAR)", flush=True)
    try:
        with (folder / "consola.txt").open("xb") as log, subprocess.Popen(
            ssh, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            creationflags=NEW_PROCESS_GROUP,
        ) as proc:
            try:
                for data in proc.stdout:
                    log.write(data)
                    log.flush()
                    message = data.decode("utf-8", "replace").rstrip()
                    print(message, flush=True)
                    ready = re.fullmatch(r"SESION RONDA ([0-9-]+)", message)
                    if ready:
                        session = ready[1]
                    if recorder and recorder.poll() is not None:
                        print("La grabación externa terminó antes de tiempo. Revisa ffmpeg.log.", flush=True)
                        recorder.stdin.close()
                        recorder = None
            except BaseException:
                proc.stdin.close()
                try:
                    proc.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    proc.kill()
                raise
            status = proc.wait()
    finally:
        if recorder:
            if recorder.poll() is None:
                detener_proceso_ffmpeg(recorder, "Cámara externa")
            else:
                print("La grabación externa terminó antes de tiempo. Revisa ffmpeg.log.", flush=True)
            recorder.stdin.close()
        if session:
            try:
                backup(host, session, folder)
            except (OSError, subprocess.CalledProcessError) as exc:
                print(f"No se pudo copiar la sesión {session}: {exc}. Usa PISTA.cmd recuperar.",
                      file=sys.stderr)
                status = 1
    return status


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("modo",nargs="?",choices=["robot","ronda","demo","recuperar"],default="robot")
    parser.add_argument("--host", help="Alias SSH o pi@IP (por defecto: pi)")
    video = parser.add_mutually_exclusive_group()
    video.add_argument("--camara", default=os.environ.get("WRO_CAMARA_EXTERNA", "1080P Web Camera"),
                       help="Nombre DirectShow de la cámara externa en modo ronda")
    video.add_argument("--sin-video", action="store_true", help="Ronda sin grabación externa")
    parser.add_argument("--sin-gyro", action="store_true", help="Ejecutar ronda solo con encoders (sin giroscopio)")
    args = parser.parse_args()
    if args.host and args.host.startswith("-"):
        parser.error("Host no válido")
    host = args.host or "pi"
    script = HERE / "pista_uvm.py"
    if args.modo == "demo":
        return subprocess.call([sys.executable,str(script),"--demo","--destino",str(BASE/"demo")])
    if args.modo == "recuperar":
        backup(host)
        return 0
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    bundle = f"pista-uvm/control-{stamp}"
    remote = bundle + "/pista_uvm.py"
    prepare = f"mkdir -p {bundle} && python3 -c 'import serial'"
    print("Conectando con", host, "...", flush=True)
    try:
        subprocess.run(["ssh",*SSH_OPTIONS,host,prepare], check=True)
    except subprocess.CalledProcessError as exc:
        if args.host or args.modo != "ronda" or exc.returncode != 255:
            raise
        host = "pi@clc-wro-rm.local"
        print("Probando conexión directa con", host, "...", flush=True)
        subprocess.run(["ssh",*SSH_OPTIONS,host,prepare], check=True)
    subprocess.run(["scp",*SSH_OPTIONS,str(script),str(HERE/"ronda_uvm.py"),host+":"+bundle+"/"], check=True)
    command = ["ssh","-T",*SSH_OPTIONS,"-L","127.0.0.1:18080:127.0.0.1:8080",
               host,"python3 -u "+remote]
    if args.modo == "ronda":
        command[1:1] = ["-L", "127.0.0.1:18081:127.0.0.1:8082"]
        command[-1] += " --ronda" + (" --sin-gyro" if args.sin_gyro else "")
        return run_round(command, host, BASE / ("ronda-" + stamp),
                         None if args.sin_video else args.camara)
    BASE.mkdir(parents=True, exist_ok=True)
    transcript = BASE / ("consola-"+stamp+".txt")
    print("Registro en esta PC:",transcript, flush=True)
    print("Video en http://127.0.0.1:18080/stream (mientras dure esta consola)",flush=True)
    with transcript.open("xb") as log:
        # Sin pseudo-terminal: el robot recibe una orden por línea y EOF al cerrar.
        with subprocess.Popen(command,stdout=subprocess.PIPE) as proc:
            try:
                for data in proc.stdout:
                    log.write(data)
                    log.flush()
                    os.fsync(log.fileno())
                    message = data.decode("utf-8","replace").rstrip()
                    print(message,flush=True)
                    ready = re.fullmatch(r"RESPALDO INICIAL ([0-9-]+)",message)
                    if ready:
                        target = BASE / "antes" / stamp
                        target.mkdir(parents=True)
                        subprocess.run(["scp",*SSH_OPTIONS,"-r",host+":pista-uvm/sesiones/"+ready[1],
                                        str(target)],check=True)
            except BaseException:
                proc.terminate()
                raise
            status = proc.wait()
    backup(host)
    return status


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError,subprocess.CalledProcessError,KeyboardInterrupt) as exc:
        print("Sesión interrumpida.",exc,"Al reconectar: python herramientas/pista.py recuperar",file=sys.stderr)
        sys.exit(1)
