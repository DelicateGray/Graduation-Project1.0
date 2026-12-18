"""Check the private highD input backup. Use --extract to prepare a separate reproduction directory."""
import argparse,hashlib,json,zipfile,sys
from pathlib import Path
root=Path(__file__).resolve().parents[1]
source=root/'MGS-Traj-HighD'
def main():
    if not __debug__:raise RuntimeError('Do not disable assertions')
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--extract',action='store_true',help='Materialize the exact CSV inputs and a new config in work/highd_reproduction. Does not train.')
    opt=p.parse_args()
    metadata=source/'runs/hd_causal_v1_s42/evidence/raw_sha256.json'
    files=json.loads(metadata.read_text('utf-8-sig'))
    assert set(files)=={f'{i:02d}_{kind}.csv' for kind in ('tracks','tracksMeta','recordingMeta') for i in range(1,61)}
    archive=root/'evidence/highd_source.zip'
    destination=root/'work/highd_reproduction'
    if opt.extract:
        import yaml
        if destination.exists():raise FileExistsError('Existing reproduction directory kept intact. Use a fresh copy for a new run: '+str(destination))
        assert root in destination.resolve().parents
        (destination/'highD/data').mkdir(parents=True)
    total=0
    with zipfile.ZipFile(archive) as z:
        assert len(z.namelist())==180 and set(z.namelist())=={'highD/'+k for k in files}
        for name,expected in files.items():
            data=z.read('highD/'+name)
            assert hashlib.sha256(data).hexdigest()==expected,name
            if opt.extract:
                with (destination/'highD/data'/name).open('xb') as h:h.write(data)
            total+=len(data)
    print('Verified 180 original CSV files against training SHA-256, bytes',total)
    if opt.extract:
        cfg=yaml.safe_load((source/'config_hd.yaml').read_text('utf-8-sig'))
        base='../work/highd_reproduction/'
        cfg['common'].update(raw_data_dir=base+'highD',data_dir=base+'run/cache',
                             log_dir=base+'run/logs',split_file=base+'run/evidence/split.json')
        with (destination/'config.yaml').open('x',encoding='utf8') as stream:
            yaml.safe_dump(cfg,stream,sort_keys=False,allow_unicode=True)
        print('New configuration',destination/'config.yaml')
if __name__=='__main__':main()

