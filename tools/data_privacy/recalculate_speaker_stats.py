#!/usr/bin/env python3
"""Recalculate P02 corpus WER and P04 task-class success by pseudonymous speaker."""
import argparse, csv, io, zipfile
from collections import Counter
from pathlib import Path

CONDS = ('clean', 'snr_20db', 'snr_10db', 'snr_5db')
COUNTS = dict(zip((f'S{i:02}' for i in range(1,8)), (72,50,103,48,54,54,54)))

def require(ok, msg):
    if not ok: raise ValueError(msg)

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('zip_path', type=Path)
    ap.add_argument('--output',type=Path,default=Path('speaker_statistics'))
    args=ap.parse_args()
    results=[]
    with zipfile.ZipFile(args.zip_path) as z:
        def read(suffix):
            names=[n for n in z.namelist() if n.endswith('/'+suffix) or n==suffix]
            require(len(names)==1,f'Expected one file: {suffix}, got {len(names)}')
            with z.open(names[0]) as f: return list(csv.DictReader(io.TextIOWrapper(f,encoding='utf-8-sig',newline='')))
        meta=read('metadata_asr_pseudonymized.csv')
        m={r['audio_id']:r for r in meta}
        require(len(meta)==len(m)==1740,'Metadata row count or unique ID mismatch')
        base={r['base_audio_id'] for r in meta}
        require(len(base)==435,'Base count mismatch')
        require(all({r['audio_condition'] for r in meta if r['base_audio_id']==b}==set(CONDS) for b in base),'Incomplete condition pairing')
        for c in CONDS:
            a=read(f'logs/P02/{c}/pengujian_02_asr_transcription.csv')
            b=read(f'logs/P04/{c}/pengujian_04_asr_parser_integration.csv')
            p={r['audio_id']:r for r in a}; q={r['audio_id']:r for r in b}
            expected={k for k,v in m.items() if v['audio_condition']==c}
            require(len(a)==len(p)==len(b)==len(q)==435 and p.keys()==q.keys()==expected,f'{c}: ID mismatch')
            require(Counter(m[k]['speaker_id'] for k in p)==COUNTS,f'{c}: speaker count mismatch')
            for k in p:
                require(p[k]['speaker_id']==m[k]['speaker_id'],f'{c}: speaker mismatch')
                require(p[k]['audio_condition']==q[k]['audio_condition']==c,f'{c}: condition mismatch')
                require(all(int(p[k][f])==int(q[k][f]) for f in ('S','D','I','N')),f'{c}: P02/P04 alignment mismatch')
                require(p[k]['status']=='OK',f'{c}: P02 status not OK')
                require(q[k]['status_final'] in ('Berhasil','Gagal'),f'{c}: unexpected P04 status {q[k]["status_final"]}')
            for s in [*COUNTS,'TOTAL']:
                keys=[k for k in p if s=='TOTAL' or m[k]['speaker_id']==s]
                totals={f:sum(int(p[k][f]) for k in keys) for f in ('S','D','I','N')}
                ok=sum(q[k]['status_final']=='Berhasil' for k in keys)
                require(totals['N']>0,'Zero reference words')
                results.append(dict(audio_condition=c,speaker_id=s,recordings=len(keys),**totals,corpus_wer_percent=f'{100*(totals["S"]+totals["D"]+totals["I"])/totals["N"]:.6f}',p04_success=ok,p04_success_percent=f'{100*ok/len(keys):.6f}'))
    args.output.mkdir(parents=True,exist_ok=True)
    dest=args.output/'speaker_statistics_P02_P04.csv'
    with dest.open('x',encoding='utf-8',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(results[0]));w.writeheader();w.writerows(results)
    for row in results: print(row)
    print(f'PASS: {dest}')
if __name__=='__main__': main()
