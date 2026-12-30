"""Loading fighters: one .onnx model file, or a local sparring folder with controller.py."""
import hashlib
import json
import shutil
from dataclasses import dataclass
from pathlib import Path

MAX_MODEL = 50 * 1024 * 1024


class EntryError(Exception):
    """The fighter cannot be used; the message says which file and why."""


@dataclass
class Entry:
    name: str
    sha256: str
    folder: Path      # private copy that is run; the original is never run or changed
    source: str
    kind: str         # "model" or "python"


def load_entry(source, workdir, name=None):
    source, folder = Path(source).expanduser(), Path(workdir)
    if not source.exists():
        raise EntryError(f"{source}: there is no such file")
    if source.is_dir():
        if not (source / "controller.py").is_file():
            raise EntryError(f"{source}: this is a folder without controller.py. A fighter is one .onnx file")
        manifest = json.loads((source / "manifest.json").read_text())
        shutil.copytree(source, folder, ignore=shutil.ignore_patterns("__pycache__"))
        h = hashlib.sha256()
        for f in sorted(p for p in folder.rglob("*") if p.is_file()):
            for part in (f.relative_to(folder).as_posix().encode(), f.read_bytes()):
                h.update(len(part).to_bytes(8, "little") + part)
        return Entry(clean_name(name or manifest["name"]), h.hexdigest(), folder, str(source), "python")
    if not source.is_file():
        raise EntryError(f"{source}: this is not a normal file")
    size = source.stat().st_size
    if size > MAX_MODEL:
        raise EntryError(f"{source}: {size / 2**20:.0f} MB is too large, the limit is {MAX_MODEL >> 20} MB")
    if size == 0:
        raise EntryError(f"{source}: the file is empty")
    data = source.read_bytes()
    if data[:4] == b"PK\x03\x04":
        raise EntryError(f"{source}: this is a ZIP (or a .pt file). Send the .onnx file itself")
    folder.mkdir(parents=True)
    (folder / "model.onnx").write_bytes(data)
    return Entry(clean_name(name or source.stem), hashlib.sha256(data).hexdigest(), folder, str(source), "model")


def clean_name(name):
    name = "".join(c if c.isprintable() else " " for c in str(name)).strip()[:24]
    return name or "Unnamed"
