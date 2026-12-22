import subprocess, pathlib, json, re, shutil, hashlib, datetime, os

ROOT = pathlib.Path(__file__).resolve().parent
os.chdir(ROOT)
def git(*args, data=None):
    return subprocess.run(['git', *args], input=data, stdout=subprocess.PIPE, stderr=subprocess.PIPE, check=True).stdout
def digest(p):
    h = hashlib.sha256()
    with p.open('rb') as f:
        for block in iter(lambda: f.read(1024 * 1024), b''): h.update(block)
    return h.hexdigest()
refs = dict(line.split() for line in git('for-each-ref', '--format=%(refname) %(objectname)').decode().splitlines())
assert all(r.startswith(('refs/heads/', 'refs/remotes/')) for r in refs), 'Unexpected refs; inspect before proceeding'
assert b'Justinxixili/gujia-teleop' in git('remote', 'get-url', 'origin')
status = git('status', '--porcelain=v1', '-z')
paths = set(git('ls-files', '-m', '-o', '--exclude-standard', '-z').split(b'\0')) - {b''}
paths.update(set(git('diff', '--cached', '--name-only', '-z').split(b'\0')) - {b''})
settings = ROOT / '.claude/settings.json'
config = json.loads(settings.read_text(encoding='utf-8-sig')) if settings.exists() else {}
assert isinstance(config, dict)
assert isinstance(config.get('attribution', {}), dict)
backup = ROOT / ('history-backup-' + datetime.datetime.now().strftime('%Y%m%d-%H%M%S'))
backup.mkdir()
shutil.copytree(ROOT / '.git', backup / 'git-original')
git('bundle', 'create', str(backup / 'history.bundle'), '--all')
git('bundle', 'verify', str(backup / 'history.bundle'))
(backup / 'status-before.bin').write_bytes(status)
(backup / 'unstaged.patch').write_bytes(git('diff', '--binary'))
(backup / 'staged.patch').write_bytes(git('diff', '--cached', '--binary'))
hashes = {}
for raw in sorted(paths):
    rel = os.fsdecode(raw)
    src = ROOT / rel
    if src.is_file():
        dst = backup / 'worktree' / rel
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src, dst)
        hashes[rel] = digest(src)
        assert hashes[rel] == digest(dst)
if settings.exists():
    shutil.copy2(settings, backup / 'settings-original.json')
index_hash = digest(ROOT / '.git/index')
(backup / 'refs-before.json').write_text(json.dumps(refs, indent=2))
(backup / 'worktree-hashes.json').write_text(json.dumps(hashes, ensure_ascii=False, indent=2), encoding='utf-8')
print('Backup verified:', backup, flush=True)
commits = git('rev-list', '--reverse', '--topo-order', '--all').decode().splitlines()
mapping, changed = {}, []
pattern = re.compile(br'^[ \t]*Co-Authored-By:[ \t]*[^\r\n]*\bClaude\b[^\r\n]*(?:\r?\n|$)', re.I | re.M)
for old in commits:
    raw = git('cat-file', 'commit', old)
    header, msg = raw.split(b'\n\n', 1)
    assert b'gpgsig ' not in header and b'mergetag ' not in header, 'Signed commit requires inspection'
    newmsg = pattern.sub(b'', msg)
    if newmsg != msg: changed.append(old)
    newheader = b'\n'.join(b'parent ' + mapping[line[7:].decode()].encode() if line.startswith(b'parent ') else line for line in header.split(b'\n'))
    newraw = newheader + b'\n\n' + newmsg
    new = git('hash-object', '-t', 'commit', '-w', '--stdin', data=newraw).decode().strip()
    assert git('cat-file', 'commit', new) == newraw
    assert git('rev-parse', old + '^{tree}') == git('rev-parse', new + '^{tree}')
    mapping[old] = new
report = {'backup': str(backup), 'unique_commits_cleaned': len(changed), 'refs': {}, 'commit_mapping': mapping}
for ref, old in refs.items():
    history = set(git('rev-list', old).decode().splitlines())
    new = mapping[old]
    assert git('rev-list', '--count', old) == git('rev-list', '--count', new)
    assert git('rev-parse', old + '^{tree}') == git('rev-parse', new + '^{tree}')
    report['refs'][ref] = {'before': old, 'after': new, 'cleaned_commits': len(history.intersection(changed)), 'tree_identical': True}
assert all(digest(ROOT / rel) == h for rel, h in hashes.items())
assert digest(ROOT / '.git/index') == index_hash
commands = 'start\n' + ''.join(f'update {ref} {mapping[old]} {old}\n' for ref, old in refs.items()) + 'prepare\ncommit\n'
git('update-ref', '--stdin', data=commands.encode())
config.setdefault('attribution', {}).update({'commit': '', 'pr': ''})
settings.parent.mkdir(exist_ok=True)
settings.write_text(json.dumps(config, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
assert not pattern.search(git('log', '--all', '--format=%B'))
assert all(digest(ROOT / rel) == h for rel, h in hashes.items() if rel != '.claude/settings.json')
assert digest(ROOT / '.git/index') == index_hash
assert git('diff', '--binary') == (backup / 'unstaged.patch').read_bytes()
assert git('diff', '--cached', '--binary') == (backup / 'staged.patch').read_bytes()
git('fsck', '--full', '--no-reflogs')
report['verified'] = 'All commit trees and non-target metadata/messages preserved; index and pre-existing worktree changes preserved.'
(backup / 'report.json').write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf-8')
print(json.dumps({k: v for k, v in report.items() if k != 'commit_mapping'}, ensure_ascii=False, indent=2))
