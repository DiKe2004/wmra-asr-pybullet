#!/usr/bin/env python3
"""Copy the final ASR dataset and row-level P02/P04 CSVs into a PRIVATE coded tree.
Standard library only. Never modify source files. Default is validation/dry run.
The speaker mapping JSON is private: do not commit it to a public repository.
"""
import argparse
import csv
import hashlib
import json
import re
import shutil
from collections import Counter, defaultdict
from pathlib import Path, PurePosixPath
from tempfile import mkdtemp

CONDITIONS = ("clean", "snr_20db", "snr_10db", "snr_5db")
P02 = "pengujian_02_asr_transcription.csv"
P04 = "pengujian_04_asr_parser_integration.csv"


def require(ok, msg):
    if not ok:
        raise ValueError(msg)


def read_csv(path):
    with path.open(encoding="utf-8-sig", newline="") as f:
        reader = csv.DictReader(f)
        fields = reader.fieldnames or []
        rows = list(reader)
    require(fields and len(fields) == len(set(fields)), f"Header CSV invalid: {path}")
    require(all(None not in r and all(v is not None for v in r.values()) for r in rows),
            f"Malformed CSV: {path}")
    return fields, rows


def write_csv(path, fields, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def digest(path):
    h = hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda: f.read(1024 * 1024), b""):
            h.update(block)
    return h.hexdigest()


def load_mapping(path):
    m = json.loads(path.read_text(encoding="utf-8"))
    require(isinstance(m, dict) and m, "Empty mapping")
    for old, val in m.items():
        require(old and isinstance(val, dict) and re.fullmatch(r"S\d{2}", val.get("speaker_id", ""))
                and re.fullmatch(r"S\d{2}(?:_[A-Z])?", val.get("prefix", ""))
                and val["prefix"].split("_")[0] == val["speaker_id"], "Invalid mapping entry")
    require(len({v["prefix"] for v in m.values()}) == len(m), "Duplicate prefixes")
    return m


def plan(metadata, audio_root, mapping):
    fields, rows = read_csv(metadata)
    required = {"audio_id", "base_audio_id", "speaker_id", "audio_condition", "wav_path"}
    require(required <= set(fields), "Use final metadata CSV, not legacy metadata")
    require(len(rows) == 1740, f"Expected 1740 rows; found {len(rows)}")
    require(len({r['audio_id'] for r in rows}) == len(rows), "Duplicate original audio_id")
    groups = defaultdict(list)
    for r in rows:
        groups[r["base_audio_id"]].append(r)
    require(len(groups) == 435, f"Expected 435 base IDs; found {len(groups)}")
    require(set(r["speaker_id"] for r in rows) == set(mapping), "Mapping does not match metadata labels")
    require(len({v['speaker_id'] for v in mapping.values()}) == 7, "Expected 7 distinct coded speakers")
    for base, group in groups.items():
        require(Counter(r["audio_condition"] for r in group) == Counter(CONDITIONS), f"Invalid condition pairing: {base}")
        require(len({r['speaker_id'] for r in group}) == 1, f"Inconsistent speaker: {base}")
        require(next(r for r in group if r['audio_condition']=='clean')['audio_id'] == base, f"Clean ID mismatch: {base}")
        for field in ("prompt_text", "command_class", "shape", "color", "prompt_variant", "repetition"):
            if field in fields:
                require(len({r[field] for r in group}) == 1, f"Paired {field} mismatch: {base}")
    index = defaultdict(list)
    for p in audio_root.rglob("*"):
        if p.is_file() and p.suffix.lower() == ".wav":
            index[p.name].append(p)
    items = {}
    new_ids, new_paths = set(), set()
    for row in rows:
        old, base, speaker, cond = (row[k] for k in ("audio_id", "base_audio_id", "speaker_id", "audio_condition"))
        require(base.startswith(speaker + "_") and (old == base or old.startswith(base + "__")), f"Unexpected ID format: {old}")
        code = mapping[speaker]
        new_base = code["prefix"] + base[len(speaker):]
        new_id = new_base + old[len(base):]
        old_name = PurePosixPath(row["wav_path"].replace("\\", "/")).name
        require(old_name == old + ".wav", f"Metadata filename mismatch: {old}")
        candidates = index[old_name]
        require(len(candidates) == 1, f"Expected exactly 1 WAV for {old_name}; found {len(candidates)}. Isolate final dataset from backups.")
        rel = Path("audio") / cond / code["speaker_id"] / (new_id + ".wav")
        require(new_id not in new_ids and str(rel) not in new_paths, f"Collision: {new_id}")
        new_ids.add(new_id); new_paths.add(str(rel))
        new = row.copy()
        new.update(audio_id=new_id, base_audio_id=new_base, speaker_id=code["speaker_id"], wav_path=rel.as_posix())
        # Historical notes may contain old labels or original folder names. Originals stay private.
        if "note" in new:
            new["note"] = "Pseudonymized copy of final ASR metadata; audio bytes unchanged."
        if "created_at" in new:
            new["created_at"] = ""  # minimize personal recording timestamps
        items[old] = (new, candidates[0], rel)
    return fields, items


def select_logs(root, filename, items):
    """Find one complete final CSV for each condition; reject ambiguous copies.
    Legacy/partial logs whose ID set does not exactly match final metadata are ignored.
    """
    expected = {c: {old for old, (r, _, _) in items.items() if r['audio_condition'] == c} for c in CONDITIONS}
    found = defaultdict(list)
    for path in sorted(root.rglob(filename)):
        fields, rows = read_csv(path)
        if not rows or not {'audio_id', 'audio_condition'} <= set(fields):
            continue
        conditions = {r['audio_condition'] for r in rows}
        if len(conditions) != 1:
            continue
        cond = next(iter(conditions))
        if cond in expected and len(rows) == len(expected[cond]) and {r['audio_id'] for r in rows} == expected[cond]:
            found[cond].append((path, fields, rows))
    for cond in CONDITIONS:
        require(len(found[cond]) == 1, f"{filename}: expected one exact final CSV for {cond}, found {len(found[cond])}; remove duplicate copies from INPUT selection or supply narrower log root")
    return {c: found[c][0] for c in CONDITIONS}


def rewrite_logs(logs, items, kind):
    out = {}
    for cond, (_, fields, rows) in logs.items():
        transformed = []
        for r in rows:
            old_id = r['audio_id']
            meta, _, rel = items[old_id]
            n = r.copy()
            n['audio_id'] = meta['audio_id']
            if 'speaker_id' in n:
                n['speaker_id'] = meta['speaker_id']
            if 'audio_path' in n:
                n['audio_path'] = rel.as_posix()
            if 'wav_path' in n:
                n['wav_path'] = rel.as_posix()
            if 'source_p02_csv' in n:
                n['source_p02_csv'] = f"logs/P02/{cond}/{P02}"
            # Do not edit transcripts, alignment, parser details or metrics.
            changed = {'audio_id','speaker_id','audio_path','wav_path','source_p02_csv'}
            require(all(n[k] == r[k] for k in fields if k not in changed), "Non-identity field changed")
            transformed.append(n)
        out[cond] = (fields, transformed)
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--metadata', type=Path, required=True)
    p.add_argument('--audio-root', type=Path, required=True)
    p.add_argument('--logs-root', type=Path, required=True)
    p.add_argument('--mapping', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--apply', action='store_true', help='Write new PRIVATE output; otherwise dry-run only')
    args = p.parse_args()
    for name in ('metadata','audio_root','logs_root','mapping','output'):
        setattr(args, name, getattr(args, name).resolve())
    require(args.audio_root.is_dir() and args.logs_root.is_dir(), 'Input roots must exist')
    require(not args.output.exists(), 'Output already exists; choose a new folder')
    for root in (args.audio_root, args.logs_root):
        require(args.output != root and root not in args.output.parents and args.output not in root.parents, 'Output must be separate from input roots')
    mapping = load_mapping(args.mapping)
    fields, items = plan(args.metadata, args.audio_root, mapping)
    p02 = rewrite_logs(select_logs(args.logs_root, P02, items), items, 'P02')
    p04 = rewrite_logs(select_logs(args.logs_root, P04, items), items, 'P04')
    # Check that corresponding P02/P04 observations agree on retained numeric fields.
    for cond in CONDITIONS:
        a = {r['audio_id']:r for r in p02[cond][1]}
        b = {r['audio_id']:r for r in p04[cond][1]}
        require(a.keys() == b.keys(), f'P02/P04 IDs mismatch: {cond}')
        for id_, r in a.items():
            for k in ('S','D','I','N','wer_percent'):
                if k in r and k in b[id_]:
                    require(abs(float(r[k])-float(b[id_][k])) < 1e-7, f'P02/P04 mismatch {k}: {id_}')
    counts = Counter(r['speaker_id'] for r, _, _ in items.values() if r['audio_condition']=='clean')
    # Scan remaining text for potential label mentions; flag, never alter evaluation content.
    pat = re.compile(r'(?<![A-Za-z0-9])(?:'+'|'.join(re.escape(k) for k in sorted(mapping,key=len,reverse=True))+r')(?![A-Za-z0-9])',re.I)
    residual = Counter()
    for r, _, _ in items.values():
        for k,v in r.items():
            if pat.search(v): residual['metadata:'+k] += 1
    for kind, logs in [('P02',p02),('P04',p04)]:
        for _, rows in logs.values():
            for r in rows:
                for k,v in r.items():
                    if pat.search(v): residual[kind+':'+k] += 1
    report = {'base_audio':435,'audio_rows':len(items),'speakers':dict(sorted(counts.items())),
              'conditions':dict(Counter(r['audio_condition'] for r,_,_ in items.values())),
              'P02_rows':sum(len(r) for _,r in p02.values()),'P04_rows':sum(len(r) for _,r in p04.values()),
              'residual_label_mentions_by_field':dict(residual), 'publication_status':'PRIVATE_ONLY; manual privacy review required',
              'audio_hashes_verified':False,'mode':'DRY_RUN'}
    print(json.dumps(report,indent=2,ensure_ascii=False))
    if not args.apply:
        print('Dry run complete: no output written. Use --apply only after reviewing counts.')
        return
    require(args.output.parent.is_dir(), 'Create the output parent directory first')
    stage = Path(mkdtemp(prefix='.asr_private_stage_',dir=args.output.parent))
    try:
        hashes = []
        for old, (r, src, rel) in items.items():
            dst = stage / rel
            dst.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(src,dst)
            h = digest(src)
            require(h == digest(dst), f'Audio checksum mismatch: {r["audio_id"]}')
            hashes.append({'audio_id':r['audio_id'],'wav_path':rel.as_posix(),'sha256':h})
        write_csv(stage/'metadata_asr_pseudonymized.csv',fields,[r for r,_,_ in items.values()])
        write_csv(stage/'audio_sha256.csv',['audio_id','wav_path','sha256'],hashes)
        for kind,name,logs in [('P02',P02,p02),('P04',P04,p04)]:
            for cond,(f,rows) in logs.items():
                write_csv(stage/'logs'/kind/cond/name,f,rows)
        report.update(audio_hashes_verified=True,mode='APPLY')
        (stage/'audit_report.json').write_text(json.dumps(report,indent=2,ensure_ascii=False)+'\n',encoding='utf-8')
        require(not args.output.exists(), 'Output appeared during run')
        stage.rename(args.output)
        print('PRIVATE copy completed. Original files untouched. Do not upload this output to a public folder.')
        print(json.dumps(report,indent=2,ensure_ascii=False))
    except BaseException:
        shutil.rmtree(stage,ignore_errors=True)
        raise


if __name__ == '__main__':
    main()
