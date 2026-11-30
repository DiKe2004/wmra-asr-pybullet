#!/usr/bin/env python3
"""Build a single-speaker candidate sample ZIP from the pseudonymized ASR archive.
Does not publish data, change input files, or imply consent. Python standard library only.
"""
import argparse
import collections
import csv
import hashlib
import io
import json
from pathlib import Path, PurePosixPath
import re
import struct
import wave
import zipfile

CONDITIONS = ('clean', 'snr_20db', 'snr_10db', 'snr_5db')
FIELDS = ('audio_id','base_audio_id','speaker_id','audio_condition','snr_db',
          'command_class','shape','color','prompt_variant','prompt_text',
          'repetition','sample_rate','channels','duration_sec','rms_dbfs','peak_dbfs','wav_path')

def require(ok, msg):
    if not ok:
        raise ValueError(msg)

def csv_bytes(rows, fields):
    s = io.StringIO(newline='')
    w = csv.DictWriter(s, fieldnames=fields, extrasaction='ignore')
    w.writeheader(); w.writerows(rows)
    return s.getvalue().encode('utf-8')

def read_csv(z, name):
    return list(csv.DictReader(io.StringIO(z.read(name).decode('utf-8-sig'))))

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--input', required=True, type=Path)
    p.add_argument('--output', required=True, type=Path)
    p.add_argument('--speaker', default='S03')
    p.add_argument('--all', action='store_true', help='Include all paired recordings of the selected speaker instead of one per prompt.')
    a = p.parse_args()
    require(re.fullmatch(r'S\d{2}',a.speaker), 'Use a coded speaker ID')
    require(a.input.resolve()!=a.output.resolve(), 'Input and output must differ')
    require(not a.output.exists(), 'Output already exists; choose a new file')
    with zipfile.ZipFile(a.input) as src:
        names=src.namelist()
        require(len(names)==len(set(names)), 'Duplicate ZIP member names')
        meta=[n for n in names if PurePosixPath(n).name=='metadata_asr_pseudonymized.csv']
        require(len(meta)==1, 'Expected exactly one pseudonymized metadata CSV')
        prefix=meta[0][:-len('metadata_asr_pseudonymized.csv')]
        full=read_csv(src, meta[0]); hashes=read_csv(src,prefix+'audio_sha256.csv')
        require(len(full)==len({r['audio_id'] for r in full}), 'Duplicate metadata audio IDs')
        require(len(hashes)==len({r['audio_id'] for r in hashes}), 'Duplicate manifest IDs')
        hmap={r['audio_id']:r for r in hashes}
        rows=[r for r in full if r['speaker_id']==a.speaker]
        groups=collections.defaultdict(list)
        for r in rows: groups[r['base_audio_id']].append(r)
        require(bool(groups),'No matching speaker')
        by_prompt=collections.defaultdict(list)
        for base, g in groups.items():
            require(len(g)==4 and {r['audio_condition'] for r in g}==set(CONDITIONS),f'Incomplete conditions: {base}')
            clean=next(r for r in g if r['audio_condition']=='clean')
            require(all(r['prompt_text']==clean['prompt_text'] and r['command_class']==clean['command_class'] and r['prompt_variant']==clean['prompt_variant'] for r in g), f'Inconsistent paired metadata: {base}')
            by_prompt[(clean['command_class'],clean['prompt_variant'],clean['prompt_text'])].append(clean)
        # Deterministic: choose smallest repetition, then lexicographic base ID.
        selected=set(groups) if a.all else {min(g,key=lambda r:(int(r['repetition']),r['base_audio_id']))['base_audio_id'] for g in by_prompt.values()}
        chosen=sorted((r for r in rows if r['base_audio_id'] in selected),key=lambda r:(CONDITIONS.index(r['audio_condition']),r['base_audio_id']))
        require(len(chosen)==4*len(selected),'Selected count mismatch')
        require(len({r['wav_path'] for r in chosen})==len(chosen),'Duplicate WAV paths')
        payload={}; manifest=[]; formats=collections.Counter()
        for r in chosen:
            path=PurePosixPath(r['wav_path']); aid=r['audio_id']
            require(not path.is_absolute() and '..' not in path.parts and path.parts[:3]==('audio',r['audio_condition'],a.speaker),f'Unexpected path: {path}')
            require(path.name==aid+'.wav' and aid.startswith(a.speaker+'_'),f'Invalid audio ID: {aid}')
            raw=src.read(prefix+str(path)); digest=hashlib.sha256(raw).hexdigest()
            require(hmap[aid]['sha256']==digest and hmap[aid]['wav_path']==str(path),f'Hash/path mismatch: {aid}')
            with wave.open(io.BytesIO(raw),'rb') as w:
                fmt=(w.getframerate(),w.getnchannels(),w.getsampwidth()*8,w.getcomptype())
                require(fmt==(16000,1,16,'NONE'),f'Unexpected WAV format: {aid}')
                require(int(r['sample_rate'])==w.getframerate() and int(r['channels'])==w.getnchannels(),f'Metadata format mismatch: {aid}')
                require(abs(float(r['duration_sec'])-w.getnframes()/w.getframerate())<0.001,f'Duration mismatch: {aid}')
                formats[str(fmt)]+=1
            chunks=[]; pos=12
            require(raw[:4]==b'RIFF' and raw[8:12]==b'WAVE',f'Unexpected container: {aid}')
            while pos+8<=len(raw):
                tag,size=struct.unpack_from('<4sI',raw,pos); chunks.append(tag);pos+=8+size+(size%2)
            require(pos==len(raw) and chunks==[b'fmt ',b'data'],f'Unexpected WAV chunks; review manually: {aid}')
            payload[str(path)]=raw
            manifest.append({'audio_id':aid,'wav_path':str(path),'sha256':digest})
        counts=dict(collections.Counter(r['audio_condition'] for r in chosen))
        report={'speaker':a.speaker,'selection':'all' if a.all else 'one per command class and prompt variant (lowest repetition, then base ID)','base_recordings':len(selected),'wav_files':len(chosen),'conditions':counts,'unique_command_classes':len({r['command_class'] for r in chosen}),'unique_prompt_texts':len({r['prompt_text'] for r in chosen}),'sha256_matches_source_manifest':len(manifest),'wav_format':'PCM 16000 Hz, mono, 16-bit','publication_status':'candidate; verify consent, audio content, and noise-source rights before publication'}
        readme=f'''# Dataset contoh ASR — {a.speaker}

Paket contoh untuk dokumentasi penelitian simulasi Wheelchair-Mounted Robotic Arm berbasis pengenalan suara. Dataset ini hanya mencakup penutur {a.speaker}, bukan dataset evaluasi lengkap.

## Isi
- {len(selected)} rekaman dasar dan {len(chosen)} file WAV dalam empat kondisi: clean, SNR 20 dB, SNR 10 dB, SNR 5 dB.
- {report['unique_command_classes']} kelas perintah dan {report['unique_prompt_texts']} teks perintah unik.
- Format audio: PCM WAV, 16 kHz, mono, 16-bit.
- metadata_public.csv: metadata teknis dan path relatif terhadap akar paket.
- audio_sha256.csv: checksum SHA-256 untuk memeriksa integritas file.
- audit_public_sample.json: ringkasan pemeriksaan teknis.

## Pemilihan
{ 'Seluruh rekaman berkode penutur tersebut.' if a.all else 'Satu rekaman dasar untuk setiap kombinasi kelas perintah dan variasi teks, dipilih berdasarkan nomor pengulangan terkecil, kemudian urutan ID. Ketiga versi derau dari rekaman dasar yang sama disertakan.' }
Isi WAV tidak diubah dari arsip pseudonimisasi. Metadata demografi, waktu perekaman, catatan internal, log pengujian, pemetaan identitas, dan formulir persetujuan tidak disertakan.

## Batasan dan status
Paket ini merupakan kandidat sampel publik, bukan keseluruhan dataset untuk mereplikasi angka P02 dan P04. Penggunaan atau distribusi publik menunggu persetujuan penutur, konfirmasi prosedur etika penelitian, serta pemeriksaan isi audio dan sumber derau. Pseudonimisasi bukan anonimisasi suara. Tidak ada lisensi distribusi atau penggunaan ulang yang ditetapkan oleh paket ini.
'''
        payload['metadata_public.csv']=csv_bytes(chosen,FIELDS)
        payload['audio_sha256.csv']=csv_bytes(manifest,('audio_id','wav_path','sha256'))
        payload['README.md']=readme.encode()
        payload['audit_public_sample.json']=(json.dumps(report,ensure_ascii=False,indent=2)+'\n').encode()
        a.output.parent.mkdir(parents=True,exist_ok=True)
        with zipfile.ZipFile(a.output,'x',compression=zipfile.ZIP_DEFLATED,compresslevel=6) as out:
            for path,data in sorted(payload.items()):out.writestr(path,data)
        with zipfile.ZipFile(a.output) as out:
            require(out.testzip() is None,'Output ZIP CRC error')
            require(set(out.namelist())==set(payload),'Output ZIP member mismatch')
            require(all(hashlib.sha256(out.read(m['wav_path'])).hexdigest()==m['sha256'] for m in manifest),'Output checksum mismatch')
        print(json.dumps(report,ensure_ascii=False,indent=2))

if __name__=='__main__':
    main()
