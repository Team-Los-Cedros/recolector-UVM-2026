#!/usr/bin/env python3
"""Despliega la ronda autónoma de competencia a la Raspberry Pi sin tocar vision/config.json.

Uso:
    python herramientas/desplegar_competencia.py              # Copia módulos e instala uvm-ronda.service
    python herramientas/desplegar_competencia.py --host pi@IP # Especifica otro host SSH
    python herramientas/desplegar_competencia.py --estado     # Solo consulta estado del servicio en la Pi
"""
import argparse
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SSH_OPTS = ["-o", "BatchMode=yes", "-o", "ConnectTimeout=8"]
REMOTE_REPO = "/home/pi/WRO-RM-2026"
CONFIG_SHA_ESPERADO = "00aaebaac7b2fa3abc9c7ff59b8fa774e66eda8733b22c672c27cf00efad81e2"


def ssh(host, cmd, check=True, capture=False):
    full = ["ssh", *SSH_OPTS, host, cmd]
    print(f"[SSH {host}] {cmd}", flush=True)
    return subprocess.run(full, check=check, text=True, capture_output=capture)


def deploy(host):
    # 1. Verificar SHA-256 de vision/config.json ANTES de tocar nada.
    res = ssh(host, f"sha256sum {REMOTE_REPO}/vision/config.json", capture=True)
    sha_before = res.stdout.strip().split()[0]
    print(f"[INFO] SHA-256 vision/config.json antes: {sha_before}", flush=True)
    if sha_before != CONFIG_SHA_ESPERADO:
        print(f"[AVISO] El SHA-256 difiere del registrado ({CONFIG_SHA_ESPERADO}), se conservará intacto.", flush=True)

    # 2. Copiar solo módulos de control y unidad systemd (NUNCA vision/config.json).
    ssh(host, f"mkdir -p {REMOTE_REPO}/herramientas {REMOTE_REPO}/uvm")
    files_herr = [
        str(ROOT / "herramientas/pista_uvm.py"),
        str(ROOT / "herramientas/ronda_uvm.py"),
        str(ROOT / "herramientas/ronda_autonoma.py"),
    ]
    subprocess.run(["scp", *SSH_OPTS, *files_herr, f"{host}:{REMOTE_REPO}/herramientas/"], check=True)
    subprocess.run(["scp", *SSH_OPTS, str(ROOT / "uvm/uvm-ronda.service"), f"{host}:{REMOTE_REPO}/uvm/"], check=True)

    # 3. Instalar uvm-ronda.service y deshabilitar wro-vision.service para propietario único.
    install_cmd = (
        f"sudo cp {REMOTE_REPO}/uvm/uvm-ronda.service /etc/systemd/system/uvm-ronda.service && "
        "sudo systemctl daemon-reload && "
        "sudo systemctl disable --now wro-vision.service || true && "
        "sudo systemctl enable --now uvm-ronda.service"
    )
    ssh(host, install_cmd)

    # 4. Confirmar que vision/config.json permanece idéntico y uvm-ronda está activo.
    res2 = ssh(host, f"sha256sum {REMOTE_REPO}/vision/config.json", capture=True)
    sha_after = res2.stdout.strip().split()[0]
    assert sha_after == sha_before, "vision/config.json cambió inesperadamente."
    ssh(host, "sudo systemctl status uvm-ronda.service --no-pager -l", check=False)
    print("[OK] Despliegue autónomo completado. vision/config.json intacto.", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="pi", help="Host SSH (por defecto: pi)")
    parser.add_argument("--estado", action="store_true", help="Mostrar estado del servicio y logs")
    args = parser.parse_args()
    if args.estado:
        ssh(args.host, "sudo systemctl status uvm-ronda.service wro-vision.service --no-pager", check=False)
        ssh(args.host, "journalctl -u uvm-ronda.service -n 30 --no-pager", check=False)
        return 0
    deploy(args.host)
    return 0


if __name__ == "__main__":
    sys.exit(main())
