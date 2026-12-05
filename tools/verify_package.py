"""Offline integrity checks for the distributable model and source package."""
from pathlib import Path
import hashlib, json, re, xml.etree.ElementTree as ET

root=Path(__file__).resolve().parents[1]
viewer=root/'viewer'
checked=0
for p in viewer.glob('*.urdf'):
    model=ET.parse(p).getroot()
    links={e.attrib['name'] for e in model.findall('link')}
    children=set()
    for joint in model.findall('joint'):
        parent=joint.find('parent').attrib['link'];child=joint.find('child').attrib['link']
        assert parent in links and child in links and child not in children,p
        children.add(child)
    assert len(links-children)==1,p
    for mesh in model.findall('.//mesh'):
        path=(p.parent/mesh.attrib['filename']).resolve()
        assert path.is_relative_to(viewer.resolve()) and path.is_file(),str(path)
        checked+=1
for p in (viewer/'urdf').glob('*.urdf'):
    for mesh in ET.parse(p).findall('.//mesh'):
        filename=mesh.attrib['filename']
        assert filename.startswith('package://exoskeleton_180_description/'),filename
        assert (viewer/filename.split('/',3)[3]).is_file(),filename
        checked+=1
for p in (viewer/'preview').glob('human_*_rig.json'):
    rig=json.loads(p.read_text(encoding='utf8'))
    assert (p.parent/rig['binary']).is_file(),p
native=root/'cad'/'native_180mm'
manifest=json.loads((native/'文件清单.json').read_text(encoding='utf8'))
for entry in manifest:
    path=native/entry['file']
    assert hashlib.sha256(path.read_bytes()).hexdigest()==entry['sha256'],path
cad=list((native/'SolidWorks_180mm').iterdir())
assert sum(p.suffix.lower()=='.sldasm' for p in cad)==4
assert sum(p.suffix.lower()=='.sldprt' for p in cad)==46
assert len(list((root/'cad'/'print_180mm').glob('*.stl')))==4
patterns=[re.compile(r'gh[pousr]_[A-Za-z0-9]{30,}'),re.compile(r'github_pat_[A-Za-z0-9_]{40,}'),re.compile(r'-----BEGIN (?:RSA |EC |OPENSSH )?PRIVATE KEY-----'),re.compile(r'AKIA[A-Z0-9]{16}')]
findings=[]
for path in root.rglob('*'):
    if not path.is_file() or '.git' in path.parts or '__pycache__' in path.parts or '.pytest_cache' in path.parts:continue
    if path.suffix.lower() not in {'.py','.js','.mjs','.json','.md','.txt','.env','.ps1','.cmd','.sh','.toml','.yml','.yaml'}:continue
    text=path.read_text(encoding='utf-8-sig',errors='replace')
    for pattern in patterns:
        if pattern.search(text):findings.append(path.relative_to(root).as_posix());break
assert not findings,{'possible_secrets_in_files':findings}
print(json.dumps({'urdf_mesh_references':checked,'native_assemblies':4,'native_parts':46,'print_stl_files':4,'native_manifest_verified':True,'known_secret_patterns_found':0},ensure_ascii=False))
