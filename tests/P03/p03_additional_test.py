#!/usr/bin/env python3
"""Run 24 challenge cases plus 4 controls on the original P03 parser.
Usage: python p03_additional_test.py --parser /path/to/original_logger.py --out results
Use --parser parser_snapshot.py only for the reconstructed-source preview.
"""
import argparse, csv, json, importlib.util, hashlib
from pathlib import Path
from collections import Counter
CASES = [
('I01','tidak_lengkap','ambil silinder',''),
('I02','tidak_lengkap','ambil benda merah',''),
('I03','tidak_lengkap','ambil balok',''),
('I04','tidak_lengkap','ambil yang hijau',''),
('I05','tidak_lengkap','ambil',''),
('I06','tidak_lengkap','',''),
('A01','ambigu','ambil benda yang itu',''),
('A02','ambigu','ambil salah satu benda',''),
('A03','ambigu','ambil silinder atau balok merah',''),
('A04','ambigu','ambil balok biru atau kuning',''),
('A05','ambigu','ambil silinder merah atau balok biru',''),
('A06','ambigu','ambil prisma hijau atau silinder hijau',''),
('T01','salah_eja','ambil silnder merah','silinder_merah'),
('T02','salah_eja','ambil balok merha','balok_merah'),
('T03','salah_eja','ambil prisma segtga kuning','prisma_segitiga_kuning'),
('T04','salah_eja','ambil silinder biruu','silinder_biru'),
('T05','salah_eja','ambli balok hijau','balok_hijau'),
('T06','salah_eja','tolng ambil silinder kuning','silinder_kuning'),
('K01','kontradiktif','ambil silinder merah biru',''),
('K02','kontradiktif','ambil balok kuning hijau',''),
('K03','kontradiktif','ambil objek berbentuk silinder dan balok merah',''),
('K04','kontradiktif','ambil objek berbentuk prisma segitiga dan balok biru',''),
('K05','kontradiktif','ambil objek yang berbentuk balok sekaligus silinder hijau',''),
('K06','kontradiktif','ambil objek yang berwarna merah sekaligus kuning berbentuk silinder',''),
('C01','kontrol','ambil silinder merah','silinder_merah'),
('C02','kontrol','tolong ambil box biru','balok_biru'),
('C03','kontrol','ambil prisma segitiga kuning','prisma_segitiga_kuning'),
('C04','kontrol','ambil balok kotak hijau','balok_hijau'),
]

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--parser',type=Path,required=True)
    ap.add_argument('--out',type=Path,default=Path('p03_additional_results'))
    a=ap.parse_args(); a.out.mkdir(parents=True,exist_ok=True)
    spec=importlib.util.spec_from_file_location('p03_parser',a.parser)
    mod=importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
    rows=[]
    for cid,cat,txt,target in CASES:
        d=mod.parse_command_text(txt)
        valid=d['valid']; pred=d['command_class']; expected_valid=bool(target)
        passed=(valid==expected_valid and pred==target)
        if not expected_valid: outcome='correct_rejection' if passed else 'false_acceptance' if valid else 'unexpected_output'
        else: outcome='correct_target' if passed else 'safe_rejection' if not valid and not pred else 'wrong_target'
        rows.append(dict(id=cid,category=cat,input_text=txt,expected_valid=expected_valid,expected_class=target,
                         actual_valid=valid,actual_shape=d['shape'],actual_color=d['color'],actual_class=pred,
                         outcome=outcome,passed=passed,reason=d['reason'],
                         shape_matches=json.dumps(d['shape_matches'],ensure_ascii=False),color_matches=json.dumps(d['color_matches'],ensure_ascii=False)))
    with (a.out/'cases.csv').open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    cats={}
    for cat in dict.fromkeys(r['category'] for r in rows):
        rs=[r for r in rows if r['category']==cat]; cats[cat]={'n':len(rs),'passed':sum(r['passed'] for r in rs),'outcomes':dict(Counter(r['outcome'] for r in rs))}
    summary={'parser_file':a.parser.name,'sha256':hashlib.sha256(a.parser.read_bytes()).hexdigest(),'categories':cats}
    (a.out/'summary.json').write_text(json.dumps(summary,indent=2,ensure_ascii=False),encoding='utf-8')
    print(json.dumps(summary,indent=2,ensure_ascii=False))
if __name__=='__main__': main()
