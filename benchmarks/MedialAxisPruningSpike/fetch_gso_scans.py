#!/usr/bin/env python3
"""Fetch a reproducible seeded Google Scanned Objects (CC-BY 4.0) subset outside the repo.

Usage:
    python3 fetch_gso_scans.py --out-dir <out-dir> --count 30 --seed 20261217 --min-faces 4000 --max-faces 30000
"""
import argparse
import csv
import io
import json
import os
from pathlib import Path
import random
import time
import urllib.error
import urllib.parse
import urllib.request
import zipfile

CATALOG_URL = "https://fuel.gazebosim.org/1.0/GoogleResearch/models?page={page}&per_page=100"
MODEL_ZIP_URL = "https://fuel.gazebosim.org/1.0/GoogleResearch/models/{name}/tip/{name}.zip"
USER_AGENT = "geometry3Sharp-benchmark"
MAX_ZIP_BYTES = 50 * 1024 * 1024
MAX_OBJ_BYTES = 50 * 1024 * 1024


class _PermanentDownloadError(RuntimeError):
    pass


def validate_model_name(name: object) -> str:
    if not isinstance(name, str) or not (1 <= len(name) <= 200):
        raise ValueError(f"Unsafe or malformed GSO model name: {name!r}")
    if not all(ord(c) >= 32 and ord(c) != 127 for c in name):
        raise ValueError(f"Control characters in GSO model name: {name!r}")
    if name in (".", "..") or name.startswith(".") or ".." in name:
        raise ValueError(f"Dot-traversal in GSO model name: {name!r}")
    if any(ch in name for ch in ("/", "\\", ":")):
        raise ValueError(f"Path separator or drive marker in GSO model name: {name!r}")
    if Path(name).name != name or len(Path(name).parts) != 1:
        raise ValueError(f"Non-single-component GSO model name: {name!r}")
    return name


def safe_mesh_path(mesh_dir: Path, name: object) -> Path:
    safe_name = validate_model_name(name)
    resolved_dir = mesh_dir.resolve()
    dest = (resolved_dir / f"{safe_name}.obj").resolve()
    if dest.parent != resolved_dir:
        raise ValueError(f"Resolved GSO mesh path escapes target directory: {safe_name!r}")
    return dest


def fetch_bytes(url: str, max_bytes: int) -> bytes:
    for attempt in range(5):
        try:
            req = urllib.request.Request(url, headers={"User-Agent": USER_AGENT})
            with urllib.request.urlopen(req, timeout=120) as resp:
                buf = bytearray()
                while chunk := resp.read(1 << 16):
                    buf.extend(chunk)
                    if len(buf) > max_bytes:
                        raise _PermanentDownloadError(f"Download exceeded {max_bytes} bytes: {url}")
                return bytes(buf)
        except _PermanentDownloadError:
            raise
        except urllib.error.HTTPError as ex:
            if 400 <= ex.code < 500 and ex.code != 429:
                raise
            if attempt == 4:
                raise
            time.sleep(2 ** attempt * 1.5)
        except Exception:
            if attempt == 4:
                raise
            time.sleep(2 ** attempt * 1.5)
    return b""


def list_catalog_names() -> list[str]:
    names = []
    page = 1
    while True:
        raw = fetch_bytes(CATALOG_URL.format(page=page), MAX_ZIP_BYTES)
        data = json.loads(raw.decode("utf-8"))
        if not data:
            break
        for entry in data:
            name = entry.get("name")
            if name is not None:
                names.append(validate_model_name(name))
        if len(data) < 100:
            break
        page += 1
    return sorted(set(names))


def safe_extract_obj(zip_bytes: bytes) -> tuple[bytes, int] | None:
    with zipfile.ZipFile(io.BytesIO(zip_bytes)) as zf:
        infos = [
            info for info in zf.infolist()
            if info.filename.lower().endswith(".obj")
            and not info.is_dir()
            and not info.filename.startswith("/")
            and ".." not in Path(info.filename).parts
        ]
        if not infos:
            return None
        preferred = [info for info in infos if info.filename == "meshes/model.obj"]
        target = preferred[0] if preferred else infos[0]
        if target.file_size > MAX_OBJ_BYTES:
            return None
        with zf.open(target, "r") as fh:
            obj_bytes = fh.read(MAX_OBJ_BYTES + 1)
        if len(obj_bytes) > MAX_OBJ_BYTES:
            return None
    faces = 0
    for line in obj_bytes.splitlines():
        if line.startswith(b"f "):
            faces += 1
    return obj_bytes, faces


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--out-dir", type=Path, required=True)
    parser.add_argument("--count", type=int, default=30)
    parser.add_argument("--seed", type=int, default=20261217)
    parser.add_argument("--min-faces", type=int, default=4000)
    parser.add_argument("--max-faces", type=int, default=30000)
    args = parser.parse_args()

    out_dir = args.out_dir.resolve()
    meta_dir = out_dir / "metadata"
    mesh_dir = out_dir / "meshes"
    meta_dir.mkdir(parents=True, exist_ok=True)
    mesh_dir.mkdir(parents=True, exist_ok=True)

    manifest = meta_dir / "selection.csv"
    if manifest.exists():
        with open(manifest, encoding="utf-8") as fh:
            rows = list(csv.DictReader(fh))
        if (
            len(rows) == args.count
            and all(
                args.min_faces <= int(r["obj_faces"]) <= args.max_faces
                and (p := safe_mesh_path(mesh_dir, r["model_id"])).exists()
                and p.stat().st_size > 0
                for r in rows
            )
        ):
            print(f"Reusing existing {len(rows)} GSO scans in {mesh_dir}")
            return 0

    names = list_catalog_names()
    if not names:
        raise RuntimeError("Empty GSO catalog returned from Gazebo Fuel API")
    rng = random.Random(args.seed)
    rng.shuffle(names)

    selected = []
    probed = 0
    for name in names:
        if len(selected) >= args.count:
            break
        probed += 1
        qname = urllib.parse.quote(name, safe="")
        zurl = MODEL_ZIP_URL.format(name=qname)
        try:
            zbytes = fetch_bytes(zurl, MAX_ZIP_BYTES)
            extracted = safe_extract_obj(zbytes)
        except Exception as ex:
            print(f"  WARN skipping {name}: {ex}")
            continue
        if extracted is None:
            continue
        obj_bytes, faces = extracted
        if not (args.min_faces <= faces <= args.max_faces):
            continue

        dest = safe_mesh_path(mesh_dir, name)
        tmp = dest.with_suffix(".obj.part")
        tmp.write_bytes(obj_bytes)
        os.replace(tmp, dest)
        selected.append((name, faces, len(zbytes)))
        print(f"  [{len(selected):2d}/{args.count}] {name} (faces={faces}, zip={len(zbytes) // 1024} KB)")

    if len(selected) < args.count:
        raise RuntimeError(f"Only {len(selected)} matching GSO OBJ scans found after probing {probed}/{len(names)} models, requested {args.count}")

    selected.sort(key=lambda row: row[0])
    tmp_manifest = manifest.with_suffix(".csv.part")
    with open(tmp_manifest, "w", encoding="utf-8", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["model_id", "obj_faces", "zip_bytes"])
        w.writerows(selected)
    os.replace(tmp_manifest, manifest)

    print(f"Fetched {len(selected)} GSO real-scan OBJs (probed {probed}) into {mesh_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
