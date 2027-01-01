"""robot.yaml, folders, ZIPs, names and colours. No ROS 2 needed."""
import zipfile

import pytest

from helpers import EXAMPLES, YAML, make
from engine import entry, standard
from engine.entry import EntryError, labels, load_entry, pack, read_yaml

GOOD = YAML.format(name="Shovel")


def load(source, tmp_path):
    return load_entry(source, tmp_path / "loaded", standard.accepted())


def test_a_folder_and_its_zip_are_the_same_entry(tmp_path):
    folder = make(tmp_path / "e")
    (folder / "models").mkdir()
    (folder / "models/a.bin").write_bytes(b"123")
    (folder / "__pycache__").mkdir()
    (folder / "__pycache__/x.pyc").write_bytes(b"x")
    pack(folder, tmp_path / "e.zip")
    a, b = load_entry(folder, tmp_path / "1"), load_entry(tmp_path / "e.zip", tmp_path / "2")
    assert a.sha256 == b.sha256 and a.name == "Test" and a.folder != folder and a.program.is_file()
    assert (b.folder / "models/a.bin").read_bytes() == b"123" and not (b.folder / "__pycache__").exists()


def test_a_zip_with_one_outer_folder_works_and_programs_stay_executable(tmp_path):
    folder = make(tmp_path / "e", yaml=GOOD.replace("main.py", "robot"))
    (folder / "robot").write_text("#!/bin/sh\n")
    with pytest.raises(EntryError, match="not marked as a program"):
        load(folder, tmp_path)
    (folder / "robot").chmod(0o755)
    with zipfile.ZipFile(tmp_path / "e.zip", "w") as z:
        for f in folder.iterdir():
            z.write(f, f"My robot/{f.name}")
    assert load_entry(tmp_path / "e.zip", tmp_path / "2").program.stat().st_mode & 0o100


@pytest.mark.parametrize("name", ["../x", "/etc/x", "a/../../x", "a\\x"])
def test_paths_that_leave_the_folder_are_refused(tmp_path, name):
    with zipfile.ZipFile(tmp_path / "e.zip", "w") as z:
        z.writestr("robot.yaml", GOOD), z.writestr("main.py", ""), z.writestr(name, "x")
    with pytest.raises(EntryError, match="not allowed"):
        load(tmp_path / "e.zip", tmp_path)


def test_links_and_too_large_zips_are_refused(tmp_path, monkeypatch):
    with zipfile.ZipFile(tmp_path / "l.zip", "w") as z:
        z.writestr("robot.yaml", GOOD), z.writestr("main.py", "")
        link = zipfile.ZipInfo("link")
        link.external_attr = 0o120777 << 16
        z.writestr(link, "/etc/passwd")
    with pytest.raises(EntryError, match="link"):
        load_entry(tmp_path / "l.zip", tmp_path / "1")
    monkeypatch.setattr(entry, "MAX_UNPACKED", 1 << 20)
    with zipfile.ZipFile(tmp_path / "b.zip", "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("robot.yaml", GOOD), z.writestr("main.py", "x" * (2 << 20))
    with pytest.raises(EntryError, match="unpacked"):
        load_entry(tmp_path / "b.zip", tmp_path / "2")
    (tmp_path / "c.zip").write_bytes(b"PK\x03\x04 broken")
    with pytest.raises(EntryError, match="not a ZIP|damaged"):
        load_entry(tmp_path / "c.zip", tmp_path / "3")


@pytest.mark.parametrize("text, message", [
    (GOOD + "extra: 1\n", "unknown field"),
    (GOOD + "robot_name: B\n", "twice"),
    (GOOD.replace("competitor: Player A\n", ""), "competitor is missing"),
    (GOOD.replace("Shovel", "S" * 25), "limit is 24"),
    (GOOD.replace("Shovel", '"a\\nb"'), "cannot be shown"),
    (GOOD.replace("Shovel", '"a\\u202Eb"'), "cannot be shown"),
    (GOOD.replace("Shovel", '"\\u3164"'), "cannot be shown"),
    (GOOD.replace("Shovel", '" "'), "empty"),
    (GOOD.replace("Shovel", "[a, b]"), "simple"),
    (GOOD.replace("Shovel", "&a b"), "quotes"),
    (GOOD.replace("Shovel", "!!python/object:os.system x"), "quotes"),
    (GOOD + "color: #ff0000\n", "in quotes"),
    (GOOD + 'color: "red"\n', "must look like"),
    (GOOD.replace("main.py", "../main.py"), "inside your folder"),
    ("just text", "field: value"), ("a: b: c", "cannot be read"), ("x" * 5000, "larger than"),
])
def test_bad_yaml_gets_a_clear_message(text, message):
    with pytest.raises(EntryError, match=message):
        read_yaml(text.encode())


def test_names_in_other_alphabets_and_numbers_work():
    fields = read_yaml((GOOD.replace("Shovel", "ሮቦት ñ 3") + 'color: "#FF0000"\nteam: 007\n').encode())
    assert fields["robot_name"] == "ሮቦት ñ 3" and fields["color"] == "#ff0000" and fields["team"] == "007"


def test_missing_parts_and_other_versions_are_named(tmp_path):
    (tmp_path / "empty").mkdir()
    for source, message in ((tmp_path / "none", "no such file"), (tmp_path / "empty", "no robot.yaml"),
                            (make(tmp_path / "p", yaml=GOOD.replace("main.py", "x.py")), "that file is missing"),
                            (make(tmp_path / "v", yaml=GOOD.replace("v1", "rc1")), "made for standard 'rc1'")):
        with pytest.raises(EntryError, match=message):
            load_entry(source, tmp_path / f"out_{source.name}", standard.accepted())


def test_entries_made_for_rc2_still_fit(tmp_path):
    assert load(make(tmp_path / "old", yaml=GOOD.replace("v1", "rc2")), tmp_path).name == "Shovel"


def test_same_names_and_colours_can_be_told_apart(tmp_path):
    def shown(a, b, n):
        made = []
        for k, color in enumerate((a, b)):
            folder = make(tmp_path / f"{n}{k}", yaml=GOOD + (f'color: "{color}"\n' if color else ""))
            made.append(load_entry(folder, tmp_path / f"{n}{k}x"))
        return labels(*made)
    x, y = shown("#c8210f", "#cc2010", 0)
    assert (x["name"], y["name"]) == ("Shovel (A)", "Shovel (B)") and x["color"] == "#c8210f" and y["color"] == entry.BLUE
    x, y = shown("#00aa00", "#aa00aa", 1)
    assert (x["color"], y["color"]) == ("#00aa00", "#aa00aa")
    x, y = shown(None, None, 2)
    assert (x["color"], y["color"]) == (entry.RED, entry.BLUE)
    assert entry.bright("#000000") != "#000000" and entry.bright("#ffffff") == "#ffffff"


@pytest.mark.parametrize("name", ["starter", "model", "classic", "cpp"])
def test_the_examples_name_the_current_standard(name):
    assert read_yaml((EXAMPLES / name / "robot.yaml").read_bytes())["standard"] == standard.latest()[0]
