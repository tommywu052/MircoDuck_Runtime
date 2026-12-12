"""Validate release files without importing hardware modules or issuing commands."""
import argparse
import ast
import hashlib
from html.parser import HTMLParser
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import tomllib

ROOT = Path(__file__).resolve().parents[1]


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


class Buttons(HTMLParser):
    def __init__(self):
        super().__init__()
        self.skills = []
        self.assets = []

    def handle_starttag(self, tag, attrs):
        attrs = dict(attrs)
        if tag == 'button' and 'data-skill' in attrs:
            self.skills.append(attrs['data-skill'])
        for attr in ('src', 'href'):
            url = attrs.get(attr, '')
            if url.startswith('/assets/'):
                self.assets.append(url.split('?', 1)[0][8:])


def check(write_manifest=False):
    failures = []
    if (ROOT / '.git').exists():
        files = subprocess.check_output(['git', 'ls-files', '--cached', '--others', '--exclude-standard'],
                                        cwd=ROOT, text=True).splitlines()
    else:
        files = []
        excluded = {'.git', '.venv', 'venv', '__pycache__', '.pytest_cache', 'target', 'node_modules'}
        for directory, folders, names in os.walk(ROOT):
            folders[:] = [x for x in folders if x not in excluded and not (
                Path(directory) == ROOT and x in {'build', 'output', 'models'})]
            files.extend((Path(directory) / x).relative_to(ROOT).as_posix() for x in names)
    files = sorted(set(files))
    # Exclude this scanner's patterns; matches report locations, never secret values.
    credential = re.compile(r'(?:gh[pousr]_[A-Za-z0-9]{30,}|github_pat_[A-Za-z0-9_]{40,}|'
                            r'sk-[A-Za-z0-9_-]{30,}|AKIA[0-9A-Z]{16}|'
                            r'-----BEGIN (?:RSA |EC |OPENSSH )?PRIVATE KEY-----)')
    policies = []
    for name in files:
        p = ROOT / name
        if not p.is_file():
            continue
        if p.suffix in ('.key', '.pem', '.p12', '.pfx') or p.name == '.env':
            failures.append(f'Private credential file must not be published: {name}')
        if p.stat().st_size >= 100 * 1024 * 1024:
            failures.append(f'GitHub oversized file: {name}')
        if p.suffix in ('.py', '.json', '.toml', '.rs', '.cpp', '.h', '.md', '.js', '.html', '.txt', '.env'):
            text = p.read_text(encoding='utf-8-sig')
            if name != 'scripts/validate_release.py' and credential.search(text):
                failures.append(f'Possible secret: {name}')
            try:
                if p.suffix == '.py':
                    ast.parse(text, filename=name)
                elif p.suffix == '.json':
                    parsed = json.loads(text)
                    if isinstance(parsed, dict) and parsed.get('AZURE_OPENAI_API_KEY'):
                        failures.append(f'Non-empty Azure key in JSON: {name}')
                elif p.suffix == '.toml':
                    parsed = tomllib.loads(text)
                    if p.name == 'Cargo.toml':
                        for group in ('dependencies', 'dev-dependencies', 'build-dependencies'):
                            for dependency in parsed.get(group, {}).values():
                                if isinstance(dependency, dict) and 'path' in dependency:
                                    if not (p.parent / dependency['path'] / 'Cargo.toml').is_file():
                                        failures.append(f'Missing Cargo path dependency in {name}: {dependency["path"]}')
                elif p.suffix == '.rs':
                    for include in re.findall(r'include_(?:str|bytes)!\(\s*"([^"]+)"', text):
                        if not (p.parent / include).is_file():
                            failures.append(f'Missing embedded Rust resource in {name}: {include}')
            except (SyntaxError, ValueError) as error:
                failures.append(f'Parse error: {name}: {error}')
        if p.suffix == '.onnx' or name.startswith('policies/') and p.suffix == '.json' and p.name != 'manifest.json':
            policies.append({'path': name, 'bytes': p.stat().st_size, 'sha256': digest(p)})
    parser = Buttons()
    parser.feed((ROOT / 'tools/radxa_media/assets/mobile.html').read_text(encoding='utf-8'))
    for name in parser.assets:
        if not (ROOT / 'tools/radxa_media/assets' / name).is_file():
            failures.append(f'Missing UI asset: {name}')
    for document in ('README.md', 'docs/INSTALL.zh-TW.md', 'docs/FEATURES.zh-TW.md'):
        source = ROOT / document
        links = re.findall(r'\]\(([^)]+)\)|(?:src|href)="([^"]+)"', source.read_text(encoding='utf-8'))
        for pair in links:
            link = next(x for x in pair if x).split('#', 1)[0]
            if link and not re.match(r'[a-zA-Z]+:', link) and not (source.parent / link).exists():
                failures.append(f'Missing documentation target in {document}: {link}')
    required = ['tools/radxa_media/assets/asr_retry.wav', 'policies/tumble.onnx', 'policies/march.onnx']
    required += ['policies/headstand/' + name for name in (
        'transition133.onnx', 'handstand_db_5000.onnx', 'roulade.onnx',
        'transition159-delta.onnx', 'crown159-delta.onnx')]
    required += ['policies/soma-r23/' + name for name in (
        'bundle.json', 'stand.onnx', 'bow/policy.onnx', 'bow/reference.json', 'step/policy.onnx', 'step/reference.json')]
    for name in required:
        if not (ROOT / name).is_file():
            failures.append(f'Missing runtime resource: {name}')
    for line in (ROOT / 'config/runtime.env.example').read_text(encoding='utf-8').splitlines():
        if '=/' in line and not line.startswith('#'):
            path = line.split('=', 1)[1]
            if path.startswith('/opt/microduck-runtime/policies/'):
                if not (ROOT / path.removeprefix('/opt/microduck-runtime/')).exists():
                    failures.append(f'Missing environment-configured policy: {path}')
    if parser.skills.count('headstand_capture') != 1:
        failures.append('Expected exactly one headstand_capture button')
    for removed in ('headstand_sustain', 'headstand_crown'):
        if removed in parser.skills:
            failures.append(f'Removed button still present: {removed}')
    expected = {
        'policies/hop/original.onnx': 'ddc7f7a0221b5c3e0cfa1d7cc392bba3e270a348b9cf21d66bef3cd7eff37bca',
        'policies/hop/c1.onnx': '056af887e4723b0321d816c81903d62338549d9f39064957153d9aa19fcd6e92',
        'policies/hop/c7.onnx': 'e12d5893340878ff654e4e127b690d834cf55d72a79158628001108b42b16b00',
        'policies/flamingo/settle.onnx': '9f7e3bcb30cff9b9e000fbe06d5d18e7fe1063d3017fb93cdf6335c34b0b7715',
        'policies/flamingo/joy.onnx': '783951c98a745a80994abad3dc18681916648c7012a51dc0fe34732edc3d48c4',
        'policies/soma-r23/step/policy.onnx': '30f2859544483a3851cd33f6f57c7e5409831822f39928ff2b350e5b66e41016',
    }
    for name, sha in expected.items():
        if not (ROOT / name).is_file() or digest(ROOT / name) != sha:
            failures.append(f'Controller model digest mismatch: {name}')
    seated_source = (ROOT / 'controller/robotd/src/omni_constants.rs').read_text(encoding='utf-8')
    for constant, filename in {'ACTOR': 'policy.onnx', 'TURN': 'turn.onnx',
                               'REVERSE': 'reverse.onnx', 'CYCLES': 'cycles.json'}.items():
        match = re.search(r'pub const ' + constant + r':&str="([0-9a-f]{64})"', seated_source)
        path = ROOT / 'policies/seated' / filename
        if not match or not path.is_file() or digest(path) != match[1]:
            failures.append(f'Seated model/coefficient digest mismatch: {filename}')
    config = tomllib.loads((ROOT / 'config/robotd.example.toml').read_text(encoding='utf-8'))
    for key, path in config['policy'].items():
        if isinstance(path, str) and path.startswith('/opt/microduck-runtime/'):
            if not (ROOT / path.removeprefix('/opt/microduck-runtime/')).is_file():
                failures.append(f'Missing configured policy: {key}')
    manifest = ROOT / 'policies/manifest.json'
    if write_manifest and not failures:
        manifest.write_text(json.dumps(policies, indent=2) + '\n', encoding='utf-8')
    elif manifest.exists() and json.loads(manifest.read_text(encoding='utf-8')) != policies:
        failures.append('Policy manifest is stale; use --write-manifest')
    elif not manifest.exists():
        failures.append('Policy manifest missing; use --write-manifest')
    if failures:
        print('\n'.join(failures))
        return 1
    print(f'PASS: {len(files)} files; {len(policies)} model/reference artifacts; UI buttons/assets; '
          'config/model hashes; syntax; credential-pattern scan')
    return 0


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--write-manifest', action='store_true')
    sys.exit(check(parser.parse_args().write_manifest))
