"""Loading entries: a folder or a ZIP with robot.yaml, the competitor's program and its files."""
import hashlib
import math
import re
import shutil
import stat
import unicodedata
import zipfile
from dataclasses import dataclass
from pathlib import Path, PurePosixPath

import yaml

MAX_ZIP, MAX_UNPACKED, MAX_FILES, MAX_YAML = 300 << 20, 1000 << 20, 2000, 4096
YAML = "robot.yaml"
# field: (required, most characters, meaning)
FIELDS = dict(
    standard=(True, 16, "the version of the standard the entry was made for"),
    robot_name=(True, 24, "the name of your robot, shown in the match"),
    competitor=(True, 32, "your name or nickname, shown in the match"),
    program=(True, 200, "the file that starts your ROS 2 node, for example main.py. A .py file is started with Python, "
                        "any other file is run directly"),
    team=(False, 32, "your team, shown next to the competitor"),
    color=(False, 7, 'the colour of your robot and score, as "#rrggbb" in quotes'),
    description=(False, 200, "one or two sentences about the robot"),
)
RED, BLUE = "#c8210f", "#0f4fc8"      # used when an entry names no colour
ALIKE = 0.20                          # colours closer than this (in OKLab) are hard to tell apart
SKIP = ("__pycache__", ".git", ".venv", "__MACOSX", ".DS_Store")


class EntryError(Exception):
    """The entry cannot be used; the message says which file and why."""


@dataclass
class Entry:
    fields: dict      # robot.yaml
    folder: Path      # private copy that is run; the original is never run or changed
    sha256: str
    source: str
    size: int         # bytes, unpacked

    @property
    def name(self):
        return self.fields["robot_name"]

    @property
    def program(self):
        return self.folder / self.fields["program"]


def clean_text(field, text, most):
    """Plain printable text of any language. Refuses what could break the screen or hide something."""
    text = unicodedata.normalize("NFC", text).strip()
    if not text:
        raise EntryError(f"{field} is empty")
    if len(text) > most:
        raise EntryError(f"{field} has {len(text)} characters, the limit is {most}")
    marks = 0
    for c in text:
        kind = unicodedata.category(c)
        marks = marks + 1 if kind[0] == "M" else 0
        if (kind[0] == "C" or kind in ("Zl", "Zp") or marks > 2 or c in "\u115f\u1160\u3164\uffa0\u2800"
                or (kind == "Zs" and c != " ")):
            raise EntryError(f"{field} contains a character that cannot be shown (U+{ord(c):04X})")
    if not any(unicodedata.category(c)[0] in "LNPS" for c in text):
        raise EntryError(f"{field} contains nothing that can be shown")
    return text


def read_yaml(data):
    """robot.yaml -> dict of texts. Only simple `field: value` lines are accepted."""
    if len(data) > MAX_YAML:
        raise EntryError(f"{YAML} is larger than {MAX_YAML} bytes")
    try:
        text = data.decode("utf-8-sig")
    except UnicodeDecodeError:
        raise EntryError(f"{YAML} is not saved as UTF-8 text") from None
    try:
        for t in yaml.scan(text, Loader=yaml.SafeLoader):
            if isinstance(t, (yaml.AliasToken, yaml.AnchorToken, yaml.TagToken, yaml.DirectiveToken)):
                raise EntryError(f"{YAML}: only simple 'field: value' lines are allowed "
                                 f"(line {t.start_mark.line + 1}: put the value in quotes)")
        tree = yaml.compose(text, Loader=yaml.SafeLoader)
    except yaml.YAMLError as e:
        where = getattr(e, "problem_mark", None)
        raise EntryError(f"{YAML} cannot be read{f' (line {where.line + 1})' if where else ''}: "
                         f"{getattr(e, 'problem', None) or 'not valid YAML'}") from None
    if not isinstance(tree, yaml.MappingNode):
        raise EntryError(f"{YAML} must consist of 'field: value' lines")
    out = {}
    for key, value in tree.value:
        if not isinstance(key, yaml.ScalarNode) or not isinstance(value, yaml.ScalarNode):
            raise EntryError(f"{YAML}: only simple 'field: value' lines are allowed (line {key.start_mark.line + 1})")
        name = key.value
        if name not in FIELDS:
            raise EntryError(f"{YAML}: unknown field {name[:40]!r}. Allowed: {', '.join(FIELDS)}")
        if name in out:
            raise EntryError(f"{YAML}: {name} appears twice")
        out[name] = value.value
    if "color" in out and not out["color"].strip():
        raise EntryError(f'{YAML}: color is empty. Put it in quotes, color: "#c8210f", because # starts a comment')
    for name, (required, most, _) in FIELDS.items():
        if name in out and (required or out[name].strip()):
            out[name] = clean_text(f"{YAML}: {name}", out[name], most)
        elif required:
            raise EntryError(f"{YAML}: {name} is missing")
        else:
            out.pop(name, None)
    if "color" in out:
        if not re.fullmatch(r"#[0-9a-fA-F]{6}", out["color"]):
            raise EntryError(f'{YAML}: color must look like "#c8210f"')
        out["color"] = out["color"].lower()
    program = PurePosixPath(out["program"])
    if program.is_absolute() or ".." in program.parts or "\\" in out["program"]:
        raise EntryError(f"{YAML}: program must be a file inside your folder")
    return out


def _unpack(source, folder):
    if source.stat().st_size > MAX_ZIP:
        raise EntryError(f"larger than {MAX_ZIP >> 20} MB")
    try:
        z = zipfile.ZipFile(source)
    except zipfile.BadZipFile:
        raise EntryError("this is not a ZIP file, or it is damaged. Send ZIPs as a document, not as a photo") from None
    with z:
        items = [i for i in z.infolist() if not i.is_dir() and not set(PurePosixPath(i.filename).parts) & set(SKIP)]
        if len(items) > MAX_FILES or sum(i.file_size for i in items) > MAX_UNPACKED:
            raise EntryError(f"more than {MAX_FILES} files or {MAX_UNPACKED >> 20} MB unpacked")
        paths = [PurePosixPath(i.filename) for i in items]
        for i, p in zip(items, paths):
            mode = i.external_attr >> 16
            if p.is_absolute() or ".." in p.parts or "\\" in i.filename or (mode and stat.S_IFMT(mode) not in (0, stat.S_IFREG)):
                raise EntryError(f"the ZIP contains a path or link that is not allowed: {i.filename[:80]!r}")
            if i.flag_bits & 1:
                raise EntryError("the ZIP has a password")
        # A ZIP made by right-clicking a folder has everything inside that folder.
        if paths and PurePosixPath(YAML) not in paths and len({p.parts[0] for p in paths}) == 1:
            paths = [PurePosixPath(*p.parts[1:]) for p in paths]
        if len(set(paths)) != len(paths):
            raise EntryError("the ZIP contains the same file twice")
        left = MAX_UNPACKED
        for i, p in zip(items, paths):
            target = folder / p
            try:
                target.parent.mkdir(parents=True, exist_ok=True)
                with z.open(i) as a, open(target, "wb") as b:
                    while part := a.read(1 << 20):
                        left -= len(part)
                        if left < 0:
                            raise EntryError(f"more than {MAX_UNPACKED >> 20} MB unpacked")
                        b.write(part)
            except (OSError, zipfile.BadZipFile, NotImplementedError, RuntimeError, EOFError) as e:
                raise EntryError(f"{str(p)[:80]!r} cannot be unpacked: {e}") from None
            if (i.external_attr >> 16) & 0o100:
                target.chmod(0o755)


def _files(folder):
    return sorted(p for p in folder.rglob("*") if p.is_file() and not set(p.relative_to(folder).parts) & set(SKIP))


def _copy(source, folder):
    files = _files(source)
    if len(files) > MAX_FILES or sum(f.stat().st_size for f in files) > MAX_UNPACKED:
        raise EntryError(f"more than {MAX_FILES} files or {MAX_UNPACKED >> 20} MB")
    for f in files:
        target = folder / f.relative_to(source)
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy(f, target)


def load_entry(source, workdir, standard=None):
    """Copy or unpack an entry into workdir and check it. standard: the versions it may be made for, the current one first."""
    source, folder = Path(source).expanduser(), Path(workdir)
    try:
        if not source.exists():
            raise EntryError("there is no such file or folder")
        folder.mkdir(parents=True)
        (_copy if source.is_dir() else _unpack)(source, folder)
        if not (folder / YAML).is_file():
            raise EntryError(f"there is no {YAML} at the top level")
        if (folder / YAML).stat().st_size > MAX_YAML:
            raise EntryError(f"{YAML} is larger than {MAX_YAML} bytes")
        fields = read_yaml((folder / YAML).read_bytes())
        if not (folder / fields["program"]).is_file():
            raise EntryError(f"{YAML} names the program {fields['program']!r}, but that file is missing")
        if not fields["program"].endswith(".py") and not (folder / fields["program"]).stat().st_mode & 0o100:
            raise EntryError(f"{fields['program']} is not marked as a program (chmod +x)")
        if standard and fields["standard"] not in standard:
            raise EntryError(f"made for standard {fields['standard']!r}, but this is {standard[0]!r}. "
                             f"Test it with this version, then change {YAML}")
    except EntryError as e:
        raise EntryError(f"{source}: {e}") from None
    h, size = hashlib.sha256(), 0
    for f in _files(folder):
        data = f.read_bytes()
        size += len(data)
        for part in (f.relative_to(folder).as_posix().encode(), data):
            h.update(len(part).to_bytes(8, "little") + part)
    return Entry(fields, folder, h.hexdigest(), str(source), size)


def pack(folder, target):
    """Write the folder as a ZIP."""
    folder = Path(folder)
    with zipfile.ZipFile(target, "x", zipfile.ZIP_DEFLATED) as z:
        for f in _files(folder):
            z.write(f, f.relative_to(folder).as_posix())


# --- telling two entries apart on the screen

def _linear(color):
    v = [int(color[i:i + 2], 16) / 255 for i in (1, 3, 5)]
    return [c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4 for c in v]


def _lab(color):
    r, g, b = _linear(color)
    l, m, s = (math.cbrt(x) for x in (0.4122 * r + 0.5363 * g + 0.0515 * b, 0.2119 * r + 0.6807 * g + 0.1074 * b,
                                      0.0883 * r + 0.2817 * g + 0.6300 * b))
    return (0.2105 * l + 0.7936 * m - 0.0041 * s, 1.9780 * l - 2.4286 * m + 0.4506 * s, 0.0259 * l + 0.7828 * m - 0.8087 * s)


def color_word(color):
    """The nearest everyday word for a colour."""
    words = dict(red="#c81e14", orange="#e8790c", yellow="#e6c81e", green="#2a9a3c", turquoise="#1fb5ad", blue="#0f4fc8",
                 purple="#7a2fc0", pink="#e85aa8", brown="#7a4a22", black="#111111", grey="#808080", white="#f5f5f5")
    return min(words, key=lambda w: math.dist(_lab(words[w]), _lab(color)))


def bright(color):
    """The same colour, light enough to read on the dark scoreboard."""
    v = [int(color[i:i + 2], 16) for i in (1, 3, 5)]
    while _lab("#%02x%02x%02x" % tuple(v))[0] < 0.70:
        v = [c + max(1, round((255 - c) * 0.08)) if c < 255 else 255 for c in v]
    return "#%02x%02x%02x" % tuple(v)


def labels(a, b):
    """How the two entries are shown: name, competitor, team, colour. Always different from each other."""
    out = []
    for e, default in ((a, RED), (b, BLUE)):
        f = e.fields
        out.append(dict(name=f["robot_name"], competitor=f["competitor"], team=f.get("team", ""),
                        description=f.get("description", ""), color=f.get("color", default)))
    if out[0]["name"].casefold() == out[1]["name"].casefold():
        for x, letter in zip(out, "AB"):
            x["name"] += f" ({letter})"
    if math.dist(_lab(out[0]["color"]), _lab(out[1]["color"])) < ALIKE:      # the first keeps its colour
        out[1]["color"] = max((RED, BLUE, "#e0a800"), key=lambda c: math.dist(_lab(out[0]["color"]), _lab(c)))
    for x in out:
        x["text_color"], x["color_word"] = bright(x["color"]), color_word(x["color"])
    return out
