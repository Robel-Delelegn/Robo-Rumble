"""Loading entries: a folder or ZIP.

Submitted entries hold a model: manifest.json and model.onnx, nothing else.
Local sparring robots hold Python code: manifest.json and controller.py. They cannot be submitted."""
import hashlib
import json
import stat
import zipfile
import zlib
from dataclasses import dataclass
from pathlib import Path, PurePosixPath

MAX_FILES = 200
MAX_BYTES = 100 * 1024 * 1024
MAX_MODEL = 50 * 1024 * 1024
MODEL_FILES = ("manifest.json", "model.onnx")


class EntryError(Exception):
    """The entry cannot be used; the message says why."""


@dataclass
class Entry:
    name: str
    author: str
    sha256: str
    folder: Path      # private copy that the controller runs from
    source: str
    kind: str         # "model" or "python"


def _safe_name(name):
    if "\\" in name or "\0" in name or ":" in name:
        raise EntryError(f"unsafe file name in entry: {name!r}")
    p = PurePosixPath(name)
    if p.is_absolute() or ".." in p.parts or not p.parts:
        raise EntryError(f"unsafe path in entry: {name!r}")
    return p


def _skip(p):
    return "__pycache__" in p.parts or "__MACOSX" in p.parts or p.name == ".DS_Store" or p.suffix == ".pyc"


def _read_zip(path):
    files, total = {}, 0
    try:
        with zipfile.ZipFile(path) as z:
            infos = z.infolist()
            if len(infos) > 2 * MAX_FILES:
                raise EntryError(f"more than {MAX_FILES} files")
            for info in infos:
                p = _safe_name(info.filename)
                kind = stat.S_IFMT(info.external_attr >> 16)
                if kind not in (0, stat.S_IFREG, stat.S_IFDIR):
                    raise EntryError(f"links and special files are not allowed: {info.filename!r}")
                if info.compress_type not in (zipfile.ZIP_STORED, zipfile.ZIP_DEFLATED):
                    raise EntryError("use a normal ZIP (deflate compression)")
                if info.is_dir() or _skip(p):
                    continue
                # Count real bytes; the size written in the ZIP may be a lie.
                with z.open(info) as f:
                    blob = f.read(MAX_BYTES - total + 1)
                total += len(blob)
                if total > MAX_BYTES:
                    raise EntryError("entry is larger than 100 MB unpacked")
                if p in files:
                    raise EntryError(f"file appears twice: {info.filename!r}")
                files[p] = blob
    except (zipfile.BadZipFile, RuntimeError, NotImplementedError, EOFError, zlib.error, ValueError) as e:
        raise EntryError(f"not a readable ZIP: {e}") from None
    # Allow the usual case where the ZIP holds one folder with everything in it.
    if files and PurePosixPath("manifest.json") not in files:
        tops = {p.parts[0] for p in files}
        if len(tops) == 1 and all(len(p.parts) > 1 for p in files):
            files = {PurePosixPath(*p.parts[1:]): b for p, b in files.items()}
    return files


def _read_folder(path):
    files, total = {}, 0
    for f in sorted(path.rglob("*")):
        rel = PurePosixPath(f.relative_to(path).as_posix())
        if _skip(rel):
            continue
        if f.is_symlink():
            raise EntryError(f"links are not allowed: {rel}")
        if f.is_dir():
            continue
        if not f.is_file():
            raise EntryError(f"special files are not allowed: {rel}")
        total += f.stat().st_size
        if total > MAX_BYTES or len(files) >= MAX_FILES:
            raise EntryError("entry has more than 200 files or 100 MB")
        files[rel] = f.read_bytes()
    return files


def digest(files):
    """SHA-256 over sorted paths and contents, so a folder and its ZIP hash the same."""
    h = hashlib.sha256()
    for p in sorted(files, key=str):
        for part in (str(p).encode(), files[p]):
            h.update(len(part).to_bytes(8, "little") + part)
    return h.hexdigest()


def standard_name():
    from . import standard
    return standard.latest()[0]


def _text(manifest, key, default=None):
    v = manifest.get(key, default)
    if not isinstance(v, str) or not v.strip() or len(v) > 40 or not v.isprintable():
        raise EntryError(f"manifest.json needs a {key!r} of 1 to 40 printable characters")
    return v.strip()


def load_entry(source, workdir, models_only=False):
    """Read, check and copy an entry into workdir. The original is never run or changed."""
    source = Path(source).expanduser()
    if source.is_dir():
        files = _read_folder(source)
    elif source.is_file():
        files = _read_zip(source)
    else:
        raise EntryError(f"{source} does not exist")
    if len(files) > MAX_FILES:
        raise EntryError(f"more than {MAX_FILES} files")
    kind = "python" if PurePosixPath("controller.py") in files and not models_only else "model"
    for needed in MODEL_FILES if kind == "model" else ("manifest.json", "controller.py"):
        if PurePosixPath(needed) not in files:
            raise EntryError(f"{needed} is missing")
    if kind == "model":
        extra = sorted(str(p) for p in files if str(p) not in MODEL_FILES)
        if extra:
            raise EntryError(f"only manifest.json and model.onnx are allowed, but there is also {extra[0][:80]!r}")
        if len(files[PurePosixPath("model.onnx")]) > MAX_MODEL:
            raise EntryError(f"model.onnx is larger than {MAX_MODEL >> 20} MB")
    try:
        manifest = json.loads(files[PurePosixPath("manifest.json")])
    except (ValueError, RecursionError):
        raise EntryError("manifest.json is not valid JSON") from None
    if not isinstance(manifest, dict):
        raise EntryError("manifest.json must be a JSON object")
    if kind == "model":
        name, author = _text(manifest, "robot"), _text(manifest, "competitor")
        if _text(manifest, "standard") != standard_name():
            raise EntryError(f'manifest.json says "standard": {manifest["standard"]!r}, but this competition '
                             f"uses {standard_name()!r}")
    else:
        name, author = _text(manifest, "name"), _text(manifest, "author", "unknown")
    folder = Path(workdir)
    folder.mkdir(parents=True)
    try:
        for p, blob in files.items():
            target = folder / p
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes(blob)
    except OSError as e:
        raise EntryError(f"cannot unpack entry: {e}") from None
    return Entry(name, author, digest(files), folder, str(source), kind)
