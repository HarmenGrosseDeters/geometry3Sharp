#!/usr/bin/env python3
"""Fetch specific permissive Objaverse .glb models from demos/PrintPrep/data/web_random_order.csv
(strictly rejecting reserved positions 2800-2999 and non-CC-BY/CC0 rows) and decode embedded
PBR images into raw RGBA8 files under --data-dir outside the repository.
"""
import argparse
import base64
import csv
import io
import json
import os
import struct
import sys
import urllib.request
from PIL import Image

BASE_URL = "https://huggingface.co/datasets/allenai/objaverse/resolve/main/"
MAX_FILE_BYTES = 80 * 1024 * 1024
MAX_TEX_DIM = 2048


def parse_glb(data):
    if len(data) < 20:
        raise ValueError("GLB too short")
    magic, version, length = struct.unpack_from("<III", data, 0)
    if magic != 0x46546C67 or version != 2:
        raise ValueError(f"Bad GLB header magic={magic:x} version={version}")
    pos = 12
    jbytes = None
    bbytes = None
    end = min(length, len(data))
    while pos + 8 <= end:
        clen, ctype = struct.unpack_from("<II", data, pos)
        pos += 8
        if pos + clen > end:
            raise ValueError("GLB chunk past EOF")
        if ctype == 0x4E4F534A and jbytes is None:
            jbytes = data[pos:pos + clen]
        elif ctype == 0x004E4942 and bbytes is None:
            bbytes = data[pos:pos + clen]
        pos += clen
    if jbytes is None:
        raise ValueError("Missing JSON chunk")
    return json.loads(jbytes.decode("utf-8")), bbytes


def decode_image_bytes(root, bbytes, img_idx):
    images = root.get("images") or []
    im = images[img_idx]
    if "bufferView" in im:
        bv = root["bufferViews"][im["bufferView"]]
        off = bv.get("byteOffset", 0)
        length = bv["byteLength"]
        return bbytes[off:off + length], "bufferView", im.get("mimeType", "")
    uri = im.get("uri", "")
    if uri.startswith("data:"):
        header, payload = uri.split(",", 1)
        mime = header[5:].split(";")[0] if ";" in header else ""
        return base64.b64decode(payload), "dataUri", mime
    return None, f"external:{uri}", ""


def extract_model(idx, rec, glb_path, data_dir):
    with open(glb_path, "rb") as f:
        data = f.read()
    root, bbytes = parse_glb(data)
    mdir = os.path.join(data_dir, "extracted", rec["file_id"])
    os.makedirs(mdir, exist_ok=True)

    textures = root.get("textures") or []
    samplers = root.get("samplers") or []
    materials = root.get("materials") or []
    img_cache = {}

    def load_tex_info(ti):
        if not isinstance(ti, dict) or "index" not in ti:
            return None, 0, 10497, 10497, False, [0.0, 0.0], [1.0, 1.0], 0.0
        tc = int(ti.get("texCoord", 0))
        tidx = int(ti["index"])
        wrap_s, wrap_t = 10497, 10497
        img_meta = None
        if 0 <= tidx < len(textures):
            tex = textures[tidx]
            if "sampler" in tex and 0 <= tex["sampler"] < len(samplers):
                sp = samplers[tex["sampler"]]
                wrap_s = int(sp.get("wrapS", 10497))
                wrap_t = int(sp.get("wrapT", 10497))
            if "source" in tex:
                img_idx = int(tex["source"])
                if img_idx in img_cache:
                    img_meta = img_cache[img_idx]
                else:
                    raw, src, mime = decode_image_bytes(root, bbytes, img_idx)
                    if raw is not None:
                        try:
                            pil = Image.open(io.BytesIO(raw)).convert("RGBA")
                            ow, oh = pil.size
                            resized = False
                            if ow > MAX_TEX_DIM or oh > MAX_TEX_DIM:
                                pil.thumbnail((MAX_TEX_DIM, MAX_TEX_DIM), Image.Resampling.LANCZOS)
                                resized = True
                            w, h = pil.size
                            fname = f"img_{img_idx}.rgba"
                            with open(os.path.join(mdir, fname), "wb") as wf:
                                wf.write(pil.tobytes())
                            img_meta = {
                                "index": img_idx, "file": fname,
                                "width": w, "height": h,
                                "origWidth": ow, "origHeight": oh,
                                "resized": resized, "storage": src, "mimeType": mime
                            }
                        except Exception as e:
                            print(f"  WARN [{idx}] img {img_idx}: {e}")
                    img_cache[img_idx] = img_meta
        has_tx = False
        tx_off, tx_scale, tx_rot = [0.0, 0.0], [1.0, 1.0], 0.0
        ktt = (ti.get("extensions") or {}).get("KHR_texture_transform")
        if isinstance(ktt, dict):
            has_tx = True
            tx_off = [float(x) for x in ktt.get("offset", [0.0, 0.0])]
            tx_scale = [float(x) for x in ktt.get("scale", [1.0, 1.0])]
            tx_rot = float(ktt.get("rotation", 0.0))
            if "texCoord" in ktt:
                tc = int(ktt["texCoord"])
        return img_meta, tc, wrap_s, wrap_t, has_tx, tx_off, tx_scale, tx_rot

    mat_metas = []
    for mi, m in enumerate(materials):
        pbr = m.get("pbrMetallicRoughness") or {}
        bc_img, bc_tc, bc_ws, bc_wt, bc_hx, bc_off, bc_sc, bc_rot = load_tex_info(pbr.get("baseColorTexture"))
        mr_img, mr_tc, mr_ws, mr_wt, _, _, _, _ = load_tex_info(pbr.get("metallicRoughnessTexture"))
        em_img, em_tc, em_ws, em_wt, _, _, _, _ = load_tex_info(m.get("emissiveTexture"))
        nm_img, nm_tc, nm_ws, nm_wt, _, _, _, _ = load_tex_info(m.get("normalTexture"))
        mat_metas.append({
            "index": mi,
            "name": m.get("name", ""),
            "baseColorFactor": [float(x) for x in pbr.get("baseColorFactor", [1.0, 1.0, 1.0, 1.0])],
            "metallicFactor": float(pbr.get("metallicFactor", 1.0)),
            "roughnessFactor": float(pbr.get("roughnessFactor", 1.0)),
            "emissiveFactor": [float(x) for x in m.get("emissiveFactor", [0.0, 0.0, 0.0])],
            "baseColorImage": bc_img,
            "metallicRoughnessImage": mr_img,
            "emissiveImage": em_img,
            "normalImage": nm_img,
            "texCoord": bc_tc,
            "wrapS": bc_ws,
            "wrapT": bc_wt,
            "mrWrapS": mr_ws,
            "mrWrapT": mr_wt,
            "emWrapS": em_ws,
            "emWrapT": em_wt,
            "alphaMode": m.get("alphaMode", "OPAQUE"),
            "alphaCutoff": float(m.get("alphaCutoff", 0.5)),
            "doubleSided": bool(m.get("doubleSided", False)),
            "hasTexTransform": bc_hx,
            "txOffset": bc_off,
            "txScale": bc_sc,
            "txRotation": bc_rot,
        })

    # Count expected image/texture refs
    tex_refs = set()
    for m in materials:
        pbr = m.get("pbrMetallicRoughness") or {}
        for ti in (pbr.get("baseColorTexture"), pbr.get("metallicRoughnessTexture"),
                   m.get("normalTexture"), m.get("occlusionTexture"), m.get("emissiveTexture")):
            if isinstance(ti, dict) and "index" in ti:
                tex_refs.add(ti["index"])

    meta = {
        "id": rec["file_id"],
        "idx": idx,
        "stratum": rec["stratum"],
        "glbFile": os.path.abspath(glb_path),
        "images_count": len(root.get("images") or []),
        "tex_refs": len(tex_refs),
        "materials": mat_metas,
        "images": [v for v in img_cache.values() if v is not None],
    }
    with open(os.path.join(mdir, "meta.json"), "w", encoding="utf-8") as wf:
        json.dump(meta, wf, indent=2)
    return meta


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", default=os.path.join("demos", "PrintPrep", "data", "web_random_order.csv"))
    ap.add_argument("--data-dir", required=True)
    ap.add_argument("--indices", default="")
    ap.add_argument("--scan-from", type=int, default=-1)
    ap.add_argument("--want", type=int, default=0)
    ap.add_argument("--append-manifest", action="store_true")
    args = ap.parse_args()

    models_dir = os.path.join(args.data_dir, "models")
    os.makedirs(models_dir, exist_ok=True)
    with open(args.csv, newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))

    manifest_path = os.path.join(args.data_dir, "manifest.json")
    selected = []
    if args.append_manifest and os.path.exists(manifest_path):
        selected = json.load(open(manifest_path, encoding="utf-8")).get("selected", [])
    existing_ids = {s["id"] for s in selected}

    if args.indices:
        indices = [int(x.strip()) for x in args.indices.split(",") if x.strip()]
    elif args.scan_from >= 0 and args.want > 0:
        indices = list(range(args.scan_from, len(rows)))
    else:
        sys.exit("Pass --indices or --scan-from + --want")

    added = 0
    for idx in indices:
        if args.want > 0 and added >= args.want:
            break
        if 2800 <= idx <= 2999:
            raise SystemExit(f"Refusing reserved index {idx}")
        if idx < 0 or idx >= len(rows):
            break
        rec = rows[idx]
        if rec["file_id"] in existing_ids:
            continue
        if rec["stratum"] not in ("web-by", "web-cc0"):
            print(f"[{idx}] SKIP license={rec['stratum']}")
            continue
        out_path = os.path.join(models_dir, f"{idx:04d}_{rec['file_id']}.glb")
        if not os.path.exists(out_path):
            url = BASE_URL + rec["path"]
            req = urllib.request.Request(url, headers={"User-Agent": "g3-tex-bench"})
            try:
                with urllib.request.urlopen(req, timeout=60) as resp:
                    cl = resp.headers.get("Content-Length")
                    if cl and int(cl) > MAX_FILE_BYTES:
                        print(f"[{idx}] SKIP too_large {int(cl)/1e6:.1f}MB")
                        continue
                    data = resp.read(MAX_FILE_BYTES + 1)
                    if len(data) > MAX_FILE_BYTES:
                        print(f"[{idx}] SKIP too_large_stream")
                        continue
            except Exception as e:
                print(f"[{idx}] SKIP download error: {e}")
                continue
            with open(out_path, "wb") as wf:
                wf.write(data)

        # Quick filter when scanning for additional textured models
        with open(out_path, "rb") as rf:
            data = rf.read()
        try:
            root, _ = parse_glb(data)
        except Exception as e:
            print(f"[{idx}] SKIP bad glb: {e}")
            if not args.indices:
                os.remove(out_path)
            continue
        exts_req = root.get("extensionsRequired") or []
        if any(e in ("KHR_draco_mesh_compression", "EXT_meshopt_compression", "KHR_meshopt_compression") for e in exts_req):
            print(f"[{idx}] SKIP unsupported_ext={exts_req}")
            if not args.indices:
                os.remove(out_path)
            continue
        mats = root.get("materials") or []
        has_bc = any(isinstance((m.get("pbrMetallicRoughness") or {}).get("baseColorTexture"), dict) for m in mats)
        if not args.indices and (not has_bc or not (root.get("images") or [])):
            os.remove(out_path)
            continue

        meta = extract_model(idx, rec, out_path, args.data_dir)
        entry = {
            "idx": idx,
            "id": rec["file_id"],
            "stratum": rec["stratum"],
            "file": os.path.basename(out_path),
            "file_size": len(data),
            "images": meta["images_count"],
            "tex_refs": meta["tex_refs"],
            "materials": len(meta["materials"]),
            "has_mr": any(m["metallicRoughnessImage"] is not None for m in meta["materials"]),
            "has_em": any(m["emissiveImage"] is not None for m in meta["materials"]),
            "has_nm": any(m["normalImage"] is not None for m in meta["materials"]),
        }
        selected.append(entry)
        existing_ids.add(rec["file_id"])
        added += 1
        print(f"[{idx:04d}] {rec['file_id'][:8]} KEEP: {len(data)/1e6:.2f}MB mats={entry['materials']} imgs={entry['images']} decoded={len(meta['images'])} mr={entry['has_mr']} em={entry['has_em']} nm={entry['has_nm']}")

    with open(manifest_path, "w", encoding="utf-8") as wf:
        json.dump({"selected": selected}, wf, indent=2)
    print(f"Manifest saved: {len(selected)} models")


if __name__ == "__main__":
    main()
