"""Descarga y verifica los archivos grandes de la copia reproducible."""
import hashlib
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory


RAIZ = Path(__file__).resolve().parents[1]
REPOSITORIO = 'eealanoca/diseno-de-un-manipulador-movil-autonomo-para-inspeccion-radiologica-civil'
VERSION = 'v1.0.0'


def sha256(ruta):
    with ruta.open('rb') as archivo:
        return hashlib.file_digest(archivo, 'sha256').hexdigest()


def main():
    for linea in (RAIZ/'SHA256_ARCHIVOS_GRANDES').read_text().splitlines():
        huella, ruta = linea.split('  ', 1)
        destino = RAIZ/ruta
        if destino.exists():
            if sha256(destino) != huella:
                raise SystemExit(f'La huella del archivo existente no coincide: {ruta}')
            print(f'Verificado: {ruta}', flush=True)
            continue

        destino.parent.mkdir(parents=True, exist_ok=True)
        with TemporaryDirectory(prefix='.descarga_', dir=destino.parent) as temporal:
            subprocess.run([
                'gh', 'release', 'download', VERSION, '--repo', REPOSITORIO,
                '--pattern', destino.name, '--dir', temporal,
            ], check=True)
            descargado = Path(temporal)/destino.name
            if sha256(descargado) != huella:
                raise SystemExit(f'La huella del archivo descargado no coincide: {ruta}')
            os.link(descargado, destino)
        print(f'Descargado y verificado: {ruta}', flush=True)


if __name__ == '__main__':
    main()
