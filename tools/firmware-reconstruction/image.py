"""Pinned firmware inputs and sparse, word-addressed Intel HEX images."""

import csv
import hashlib
import json
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parent


def sha256(data):
    return hashlib.sha256(data).hexdigest()


def translator_hash():
    sources = ("analysis.py", "c28x.py")
    material = b"".join(
        name.encode("ascii") + b"\0" + (ROOT / name).read_bytes() + b"\0"
        for name in sources
    )
    return sha256(material)


def word_image(data, byte_order):
    """Load TI HEX with addresses in C28x words and lengths in octets."""
    if byte_order not in ("big", "little"):
        raise ValueError(f"unsupported word byte order {byte_order!r}")
    words = {}
    base = 0
    finished = False
    for line_number, line in enumerate(data.decode("ascii").splitlines(), 1):
        if finished or not re.fullmatch(r":(?:[0-9a-fA-F]{2}){5,}", line):
            raise ValueError(f"invalid HEX record at line {line_number}")
        record = bytes.fromhex(line[1:])
        size, high, low, kind = record[:4]
        payload = record[4:-1]
        if size != len(payload) or sum(record) & 0xFF:
            raise ValueError(f"invalid HEX length or checksum at line {line_number}")
        address = (high << 8) | low
        if kind == 4 and address == 0 and size == 2:
            base = int.from_bytes(payload, "big") << 16
        elif kind == 1 and address == 0 and not size:
            finished = True
        elif (
            kind == 0
            and size
            and size % 2 == 0
            and address + size // 2 <= 0x10000
            and base + address + size // 2 <= 0x400000
        ):
            for offset in range(0, size, 2):
                word_address = base + address + offset // 2
                if word_address in words:
                    raise ValueError(f"overlapping HEX data at {word_address:#08x}")
                words[word_address] = int.from_bytes(
                    payload[offset : offset + 2], byte_order
                )
        else:
            raise ValueError(f"unsupported HEX record at line {line_number}")
    if not finished or not words:
        raise ValueError("HEX requires both data and an end-of-file record")
    return words


def spans(addresses):
    """Return half-open runs from any collection of word addresses."""
    runs = []
    for address in sorted(addresses):
        if runs and runs[-1][1] == address:
            runs[-1][1] += 1
        else:
            runs.append([address, address + 1])
    return runs


def parse_symbols(raw):
    return [
        {"name": row[0].strip(), "parameter_id": int(row[1], 16)}
        for row in csv.reader(raw.decode("ascii").splitlines(), skipinitialspace=True)
        if row and row[0].strip() and not row[0].lstrip().startswith("#")
    ]


def load_target(name, artifacts):
    path = Path(name)
    if path.suffix != ".json":
        if not re.fullmatch(r"[A-Za-z0-9_-]+", name):
            raise ValueError("use a target ID or the path to a JSON manifest")
        path = ROOT / "targets" / f"{name}.json"
    manifest = json.loads(path.read_text())
    if manifest["schema"] != 1:
        raise ValueError("unsupported target manifest schema")
    if not re.fullmatch(r"[A-Za-z0-9_-]+", manifest["id"]):
        raise ValueError("invalid target ID")
    actual = translator_hash()
    if actual != manifest["translator_sha256"]:
        raise ValueError(f"translator hash mismatch for {manifest['id']}: {actual}")

    def pinned(key, root):
        spec = manifest[key]
        file = root / spec["file"]
        data = file.read_bytes()
        if sha256(data) != spec["sha256"]:
            raise ValueError(f"SHA-256 mismatch for {key} at {file}")
        return data

    raw_image = pinned("firmware", artifacts)
    words = word_image(raw_image, manifest["word_byte_order"])
    symbols = parse_symbols(pinned("symbols", artifacts))
    pinned("dbc", path.parent)
    if len(words) != manifest["image_words"]:
        raise ValueError(
            f"{len(words)} image words differ from the pinned target count"
        )
    return manifest, words, symbols
