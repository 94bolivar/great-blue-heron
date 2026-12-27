"""Build the WG-gated R33 template variants from prepared barrel problems."""
from argparse import ArgumentParser
from hashlib import sha256
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('--v2', action='store_true', help='also pin the strong fuse/WG admission portfolio')
    args = parser.parse_args()
    for up in ('X_NEG', 'X_POS', 'Y_NEG', 'Y_POS'):
        source = ROOT / f'joint-r33-barrel-{up}.json'
        problem = json.loads(source.read_bytes())
        if problem['guide']['up'] != up or not problem['field']['barrelFree']:
            raise ValueError(f'{source}: expected the R33 barrel-only template for {up}')
        problem['guide']['requireWgFan'] = True
        if args.v2:
            problem['guide']['admissionV2'] = True
        raw = json.dumps(problem, sort_keys=True, separators=(',', ':'), ensure_ascii=False,
                         allow_nan=False).encode('utf-8')
        variant = 'v2-' if args.v2 else ''
        output = ROOT / f'campaign-r33-{variant}{up}.json'
        temporary = output.with_suffix('.tmp')
        temporary.write_bytes(raw)
        temporary.replace(output)
        print(up, sha256(raw).hexdigest(), output, flush=True)


if __name__ == '__main__':
    main()
