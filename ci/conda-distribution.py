# SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
# SPDX-License-Identifier: BSD-3-Clause
"""Store validated channels on existing releases and reconstruct Pages."""
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
import zipfile
import tomllib
from pathlib import Path

PLATFORMS = ('linux-64', 'linux-aarch64')
LATEST = re.compile(r'scn-conda-jazzy-latest-(\d+)-(\d+)\.zip')
OFFICIAL = re.compile(r'v\d+\.\d+\.\d+')


def run(*args):
    subprocess.run(args, check=True)


def output(*args):
    return subprocess.check_output(args, text=True).strip()


def api(endpoint):
    return json.loads(output('gh', 'api', endpoint))


def repo_endpoint():
    return 'repos/' + os.environ['GITHUB_REPOSITORY'] + '/releases'


def releases():
    pages = json.loads(output('gh', 'api', '--paginate', '--slurp', repo_endpoint() + '?per_page=100'))
    return [r for page in pages for r in page if not r['draft'] and not r['prerelease']]


def latest_release():
    return api(repo_endpoint() + '/latest')


def writable(r):
    if r.get('immutable'):
        raise ValueError('Release is immutable: ' + r['tag_name'])


def official_name(tag):
    return f'scn-conda-jazzy-{tag}.zip'


def ensure_absent(r, name):
    if any(a['name'] == name for a in r['assets']):
        raise ValueError('Official binary already exists: ' + name)


def inventory():
    """Discover tracked ROS packages opted into Pixi publication."""
    result = {}
    for path in output('git', 'ls-files', '-z').split('\0'):
        if Path(path).name != 'package.xml':
            continue
        manifest = Path(path).with_name('pixi.toml')
        if not manifest.is_file():
            continue
        config = tomllib.loads(manifest.read_text())
        if config.get('package', {}).get('publish') is not True:
            continue
        root = ET.parse(path).getroot()
        name = 'ros-jazzy-' + root.findtext('name').strip().replace('_', '-')
        version = root.findtext('version').strip()
        if name in result:
            raise ValueError(f'Duplicate package: {name}')
        result[name] = version
    if not result:
        raise ValueError('No publishable ROS packages found')
    return result


def package_info(path):
    with zipfile.ZipFile(path) as archive:
        member, = [n for n in archive.namelist() if n.startswith('info-') and n.endswith('.tar.zst')]
        data = subprocess.check_output(['tar', '--zstd', '-xOf', '-', 'info/index.json'], input=archive.read(member))
    return json.loads(data)


def validate(files, platform, expected, prefix):
    actual = {}
    for file in files:
        info = package_info(file)
        name, version, build = (info[k] for k in ('name', 'version', 'build'))
        if name in actual or expected.get(name) != version or info['subdir'] != platform:
            raise ValueError(f'Unexpected package: {file}')
        if not build.startswith(prefix) or file.name != f'{name}-{version}-{build}.conda':
            raise ValueError(f'Unexpected build: {file}')
        actual[name] = build
    if actual.keys() != expected.keys():
        raise ValueError(f'Package set mismatch: {platform}: {actual.keys()} vs {expected.keys()}')
    return actual


def build_prefix():
    return f"scn_dev_{os.environ['GITHUB_RUN_ID']}_{os.environ['GITHUB_RUN_ATTEMPT']}_"


def prepare():
    r = latest_release()
    writable(r)
    inventory()
    with open(os.environ['GITHUB_OUTPUT'], 'a') as f:
        print('tag=' + r['tag_name'], file=f)


def consumer():
    expected = inventory()
    platform = os.environ['PLATFORM']
    local = Path('conda-channel').resolve()
    builds = validate(sorted((local / platform).glob('*.conda')), platform, expected, build_prefix())
    workspace = tomllib.loads(Path('pixi.toml').read_text())['workspace']
    channels = [local.as_uri(), *workspace['channels']]
    lines = ['[workspace]', 'name = "scn-consumer"', 'channels = ' + json.dumps(channels),
             'platforms = ' + json.dumps([platform]), '[dependencies]']
    for name, version in sorted(expected.items()):
        spec = {'version': '==' + version, 'build': builds[name], 'channel': local.as_uri()}
        lines.append(f'{name} = {{ ' + ', '.join(f'{k} = {json.dumps(v)}' for k, v in spec.items()) + ' }')
    (Path(sys.argv[2]) / 'pixi.toml').write_text('\n'.join(lines) + '\n')


def index(channel):
    for platform in (*PLATFORMS, 'noarch'):
        (channel / platform).mkdir(parents=True, exist_ok=True)
    run('pixi', 'exec', '-c', 'conda-forge', '--spec', 'conda-index', 'python', '-m', 'conda_index', str(channel))
    for p in channel.rglob('.cache'):
        if p.is_dir():
            shutil.rmtree(p)


def asset_name():
    return f"scn-conda-jazzy-latest-{os.environ['GITHUB_RUN_ID']}-{os.environ['GITHUB_RUN_ATTEMPT']}.zip"


def assemble():
    channel = Path('channel')
    expected = inventory()
    builds = {}
    for platform in PLATFORMS:
        dest = channel / platform
        dest.mkdir(parents=True)
        files = sorted((Path('packages') / ('conda-' + platform)).glob('*.conda'))
        builds[platform] = validate(files, platform, expected, build_prefix())
        for file in files:
            shutil.copy2(file, dest)
    index(channel)
    metadata = {'sha': os.environ['GITHUB_SHA'], 'tag': os.environ['TAG'], 'mode': 'latest',
                'run_id': os.environ['GITHUB_RUN_ID'], 'run_attempt': os.environ['GITHUB_RUN_ATTEMPT'],
                'build_prefix': build_prefix(), 'packages': expected, 'builds': builds}
    (channel / 'build.json').write_text(json.dumps(metadata, indent=2) + '\n')
    Path('output').mkdir()
    with zipfile.ZipFile(Path('output') / asset_name(), 'w', zipfile.ZIP_DEFLATED) as archive:
        for file in sorted(channel.rglob('*')):
            if file.is_file():
                archive.write(file, file.relative_to(channel))


def store():
    name = asset_name()
    r = latest_release()
    writable(r)
    tag = r['tag_name']
    if tag != os.environ['TAG']:
        raise ValueError('Latest release changed during build; rerun')
    old = [(rel, a) for rel in releases() for a in rel['assets'] if LATEST.fullmatch(a['name'])]
    if any(rel.get('immutable') for rel, _ in old):
        raise ValueError('Cannot clean up latest on an immutable release')
    ensure_absent(r, name)
    run('gh', 'release', 'upload', tag, 'output/' + name)
    for rel, asset in old:
        run('gh', 'api', '-X', 'DELETE', repo_endpoint() + '/assets/' + str(asset['id']))


def restore(tag, name, dest):
    with tempfile.TemporaryDirectory() as tmp:
        run('gh', 'release', 'download', tag, '--pattern', name, '--dir', tmp)
        with zipfile.ZipFile(Path(tmp) / name) as archive:
            metadata = json.loads(archive.read('build.json'))
            expected = metadata['packages']
            if not expected:
                raise ValueError('Empty bundle inventory')
            for platform in PLATFORMS:
                members = [n for n in archive.namelist() if re.fullmatch(re.escape(platform) + r'/[^/]+\.conda', n)]
                files = []
                for member in members:
                    target = dest / member
                    target.parent.mkdir(parents=True, exist_ok=True)
                    if target.exists():
                        raise ValueError('Duplicate package: ' + str(target))
                    target.write_bytes(archive.read(member))
                    files.append(target)
                builds = validate(files, platform, expected, metadata['build_prefix'])
                if builds != metadata['builds'][platform]:
                    raise ValueError('Bundle build metadata mismatch')


def pages():
    root = Path('site/conda/jazzy')
    official, development = root / 'releases', root / 'latest'
    candidates = []
    marked = latest_release()['tag_name']

    print(f'Latest release: {marked}', flush=True)

    for r in releases():
        tag = r['tag_name']

        print(f'Release found: {tag}', flush=True)

        for asset in r['assets']:
            name = asset['name']

            print(f'  Asset found: {name!r}', flush=True)

            if OFFICIAL.fullmatch(tag) and name == official_name(tag):
                restore(tag, name, official)

            match = LATEST.fullmatch(name)

            if match:
                print('  Latest bundle matched', flush=True)
                candidates.append(
                    (tag == marked, int(match[1]), int(match[2]), tag, name)
                )

    if not candidates:
        raise RuntimeError('No latest Conda bundle found in releases')

    _, _, _, tag, name = max(candidates)

    print(f'Restoring {name} from {tag}', flush=True)

    restore(tag, name, development)

    for channel in (official, development):
        print(f'Indexing channel: {channel}', flush=True)

        for package in sorted(channel.rglob('*.conda')):
            print(f'  {package}', flush=True)

        index(channel)

if __name__ == '__main__':
    commands = {'prepare': prepare, 'assemble': assemble, 'store': store, 'pages': pages, 'consumer': consumer}
    commands[sys.argv[1]]()
