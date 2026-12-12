"""Fetch the exact three SimReady packages pinned by the upstream tutorial."""
import argparse
import json
from pathlib import Path
from huggingface_hub import HfApi, hf_hub_download

REVISION = '9d4556bfe80868c1d27a7a7ba1c2774e63e8cedd'
PACKAGES = ('box_cardboard_a01', 'trashCan_office_black_a03', 'table_bedside_b01')

if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('--out', type=Path, required=True)
    args = p.parse_args()
    api = HfApi()
    names = []
    for package in PACKAGES:
        print('Listing pinned package:', package, flush=True)
        names.extend(item.path for item in api.list_repo_tree(
            'nvidia/simready-assets', path_in_repo=package, recursive=True,
            repo_type='dataset', revision=REVISION) if hasattr(item, 'size'))
    for index, filename in enumerate(names):
        print(f'Download {index+1}/{len(names)}: {filename}', flush=True)
        hf_hub_download(repo_id='nvidia/simready-assets', repo_type='dataset',
                        revision=REVISION, filename=filename, local_dir=args.out)
    files = [str(f.relative_to(args.out)) for f in args.out.rglob('*')
             if f.is_file() and '.cache' not in f.parts]
    if not all(any(f.startswith(name + '/') and f.endswith('.usd') for f in files)
               for name in PACKAGES):
        raise RuntimeError('An official USD package is missing; do not substitute geometry')
    (args.out / 'source-manifest.json').write_text(json.dumps(dict(
        repo='nvidia/simready-assets', revision=REVISION, packages=PACKAGES,
        files=files, path=str(args.out)), indent=2), encoding='utf-8')
    print('Official asset download complete:', len(files), 'files')
