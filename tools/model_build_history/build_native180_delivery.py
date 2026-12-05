"""Create a self-contained native 180 mm variant from the verified 120 mm package."""
from pathlib import Path
import sys,json,shutil,hashlib
import numpy as np
ROOT=Path(__file__).parent
SRC=ROOT/'总装试戴_120mm_20261205'
SOURCE=SRC/'交付_双版本'/'120mm_原生总装'
OUT=ROOT/'180mm_原生装配体_20261205'
CAD=OUT/'SolidWorks_180mm'
WORK=ROOT/'tmp'/'native180_delivery'
PLAN=WORK/'plan.json'
TOP=CAD/'180mm_外骨骼佩戴总装.SLDASM'
RAIL=CAD/'180_01_电机导轨180mm_独立实体.SLDPRT'
STEP=ROOT/'打印文件_180mm_滑轨'/'校验与源实体'/'rail_180.step'
stage=sys.argv[1]

def write(name,value):
    (WORK/name).write_text(json.dumps(value,ensure_ascii=False,indent=2),encoding='utf8')

if stage=='prepare':
    assert not OUT.exists(), 'Refuse overwriting an existing delivery'
    OUT.mkdir();CAD.mkdir();WORK.mkdir(parents=True,exist_ok=True)
    manifest=json.loads((SOURCE.parent/'文件清单.json').read_text(encoding='utf8'))
    records=[r for r in manifest if r['file'].startswith('120mm_原生总装/')]
    assert len(records)==50
    mapping={};source_hashes={}
    for row in records:
        source=SOURCE.parent/row['file']
        digest=hashlib.sha256(source.read_bytes()).hexdigest();assert digest==row['sha256']
        source_hashes[str(source)]=digest
        if source.name=='120_120mm_佩戴装配_修正版.SLDASM':target=TOP
        elif '01_电机导轨120' in source.name:target=RAIL
        else:target=CAD/source.name.replace('120_','180_',1)
        mapping[str(source)]=str(target)
        if target!=RAIL:shutil.copy2(source,target)
    write('plan.json',{'mapping':mapping,'source_hashes':source_hashes,'top':str(TOP),'rail':str(RAIL)})
    print('Prepared 49 copied native files; exact 180 mm rail to be created.',flush=True)
    sys.exit(0)

plan=json.loads(PLAN.read_text(encoding='utf8'))
import pythoncom,win32com.client
from win32com.client import VARIANT
from solidworks_mcp.native_features import _com_value as v
from solidworks_mcp.safety import same_com_object
from solidworks_mcp.executor import _raw_save_as
pythoncom.CoInitialize()
t=pythoncom.LoadTypeLib(r'C:\Program Files\SOLIDWORKS Corp\SOLIDWORKS (2)\sldworks.tlb').GetLibAttr()
mod=win32com.client.gencache.EnsureModule(str(t[0]),t[1],t[3],t[4])
a=mod.ISldWorks(win32com.client.GetActiveObject('SldWorks.Application')._oleobj_)
ad=win32com.client.dynamic.DumbDispatch(a)
mu=mod.IMathUtility(v(a,'GetMathUtility')._oleobj_)
print('Attached SolidWorks',v(a,'RevisionNumber'),'stage',stage,flush=True)
def byref():return VARIANT(pythoncom.VT_BYREF|pythoncom.VT_I4,0)
def guard(m,path,allow_unsaved=False):
    assert same_com_object(v(a,'ActiveDoc'),m),'Active document changed'
    assert v(m,'GetPathName') in ([str(path),''] if allow_unsaved else [str(path)]),'Path changed'
def xf(M):
    M=np.asarray(M)
    return mu.CreateTransform(VARIANT(pythoncom.VT_ARRAY|pythoncom.VT_R8,M[:3,:3].T.ravel().tolist()+M[:3,3].tolist()+[1.,0.,0.,0.]))
def mat(c):
    values=np.array(v(c.Transform2,'ArrayData'));M=np.eye(4);M[:3,:3]=values[:9].reshape(3,3).T;M[:3,3]=values[9:12];return M
def activate(m):
    e=byref();ad.ActivateDoc3(v(m,'GetTitle'),False,0,e);assert same_com_object(v(a,'ActiveDoc'),m)
def opened(path,doctype,readonly=False):
    e,w=byref(),byref()
    existing=a.GetOpenDocumentByName(str(path))
    m0=existing if existing is not None else ad.OpenDoc6(str(path),doctype,3 if readonly else 1,'',e,w)
    assert m0 is not None,(str(path),e.value,w.value)
    m=mod.IModelDoc2(m0._oleobj_);activate(m);guard(m,path)
    return m,e.value,w.value
def components(m,top=True):
    return [mod.IComponent2(c._oleobj_) for c in (mod.IAssemblyDoc(m._oleobj_).GetComponents(top) or [])]
def exact_bounds(body):
    lower=[];upper=[]
    for axis in range(3):
        d=np.eye(3)[axis];hi=body.GetExtremePoint(*d);lo=body.GetExtremePoint(*(-d))
        assert hi[0] and lo[0]
        lower.append(lo[axis+1]);upper.append(hi[axis+1])
    return np.array([lower,upper])
def assert_source_unchanged():
    for p,digest in plan['source_hashes'].items():assert hashlib.sha256(Path(p).read_bytes()).hexdigest()==digest,p

if stage in ('rail','rail_resume','rail_commit'):
    assert not RAIL.exists()
    expected=json.loads((STEP.parent/'尺寸及网格校验.json').read_text(encoding='utf8'))['rail_volume_mm3']
    if stage=='rail_commit':
        m=mod.IModelDoc2(v(a,'ActiveDoc')._oleobj_)
        assert v(m,'GetTitle')=='零件2' and not v(m,'GetPathName')
        assert win32com.client.dynamic.DumbDispatch(m).FeatureByName('电机导轨_总长180mm_保留两端接口') is not None
        part=mod.IPartDoc(m._oleobj_)
        assert len(part.GetBodies2(0,True))==1
        properties=np.array(mod.IBody2(part.GetBodies2(0,True)[0]._oleobj_).GetMassProperties(1.))
        assert abs(properties[3]*1e9-expected)<.01
    else:
        if stage=='rail':
            e=byref();data=ad.GetImportFileData(str(STEP));p0=ad.LoadFile4(str(STEP),'r',data,e)
            assert p0 is not None,e.value
        else:
            p0=v(a,'ActiveDoc');assert v(p0,'GetTitle')=='rail_180.SLDPRT' and not v(p0,'GetPathName')
        print('Using imported rail document',flush=True)
        p=mod.IModelDoc2(p0._oleobj_);bodies=[mod.IBody2(b._oleobj_) for b in mod.IPartDoc(p._oleobj_).GetBodies2(0,True)]
        assert len(bodies)==1
        properties=np.array(bodies[0].GetMassProperties(1.))
        assert abs(properties[3]*1e9-expected)<.01,(properties[3],expected)
        body=bodies[0].Copy()
        m=mod.IModelDoc2(a.NewDocument(r'C:\ProgramData\SOLIDWORKS\SOLIDWORKS 2026\templates\gb_part.prtdot',0,0.,0.)._oleobj_)
        guard(m,RAIL,True);part=mod.IPartDoc(m._oleobj_)
        feature=part.CreateFeatureFromBody3(body,False,0);assert feature is not None
        mod.IFeature(feature._oleobj_).Name='电机导轨_总长180mm_保留两端接口'
        assert m.EditRebuild3()
    solid=mod.IBody2(part.GetBodies2(0,True)[0]._oleobj_)
    actual=np.array(solid.GetMassProperties(1.));assert np.max(abs(actual-properties))<1e-12
    bounds=exact_bounds(solid)*1000
    span=bounds[1]-bounds[0];assert abs(span[1]-180)<1e-6
    guard(m,RAIL,True);ok,er,wr=_raw_save_as(m,RAIL);assert ok and er==0,(er,wr)
    assert not (ad.GetDocumentDependencies2(str(RAIL),False,True,False) or [])
    write('rail_native.json',{'body_count':1,'length_mm':float(span[1]),'bounds_mm':bounds.tolist(),'volume_mm3':float(actual[3]*1e9),'mass_properties_max_delta':float(np.max(abs(actual-properties))),'external_references':[],'save_errors':er,'save_warnings':wr})
    ad.CloseDoc(v(m,'GetTitle'));ad.CloseDoc('rail_180.SLDPRT')
    print('Saved standalone native rail: length 180 mm; volume agrees with exact STEP.',flush=True)

elif stage=='relink':
    assert RAIL.exists() and not (WORK/'relink.json').exists()
    mapping=plan['mapping'];changes=[]
    for source,target in mapping.items():
        if Path(source).suffix.lower()!='.sldasm':continue
        assert a.GetOpenDocumentByName(target) is None,'Package must be closed while relinking'
        deps=ad.GetDocumentDependencies2(source,False,True,False) or []
        for old in deps[1::2]:
            key=next((k for k in mapping if k.casefold()==old.casefold()),None)
            assert key is not None,(source,old)
            assert ad.ReplaceReferencedDocument(target,old,mapping[key]),(target,old)
            changes.append({'assembly':Path(target).name,'reference':Path(mapping[key]).name})
        print('Relinked',Path(target).name,flush=True)
    deps=ad.GetDocumentDependencies2(str(TOP),True,True,False) or []
    outside=[x for x in deps[1::2] if not Path(x).resolve().is_relative_to(CAD.resolve())]
    assert not outside,outside
    write('relink.json',{'changed_references':changes,'outside_references':outside})
    assert_source_unchanged()

elif stage=='position':
    assert not (WORK/'position.json').exists()
    m,er,wr=opened(TOP,2);tops=components(m)
    assert len(tops)==28
    rail=next(c for c in tops if Path(c.GetPathName())==RAIL)
    stop=next(c for c in tops if '03_可拆限位' in Path(c.GetPathName()).name)
    before={c.Name2:mat(c).tolist() for c in tops}
    delta=mat(rail)[:3,:3]@np.array([0,-.060,0])
    target=mat(stop);target[:3,3]+=delta
    guard(m,TOP);stop.Transform2=xf(target)
    m.ClearSelection2(True);assert m.EditRebuild3()
    after={c.Name2:mat(c).tolist() for c in tops}
    for c in tops:
        expected=target if c.Name2==stop.Name2 else np.array(before[c.Name2])
        assert np.max(np.abs(mat(c)-expected))<1e-8,c.Name2
    guard(m,TOP);e,w=byref(),byref();assert win32com.client.dynamic.DumbDispatch(m).Save3(1,e,w)
    assert e.value==0,(e.value,w.value)
    m.ShowNamedView2('',7);v(m,'ViewZoomtofit2')
    m.SaveBMP(str(WORK/'native180.bmp'),1400,1000)
    write('position.json',{'top_components':len(tops),'stop_component':stop.Name2,'stop_translation_m':delta.tolist(),'matrices':after,'save_errors':e.value,'save_warnings':w.value,'open_errors':er,'open_warnings':wr})
    assert_source_unchanged()
    ad.CloseDoc(v(m,'GetTitle'))
    print('Saved 180 mm assembly; lower stop translated 60 mm along rail.',flush=True)

elif stage=='verify':
    assert not (WORK/'verification.json').exists()
    m,er,wr=opened(TOP,2,True);tops=components(m);allcomps=components(m,False)
    missing=[];outside=[]
    for c in allcomps:
        cp=Path(c.GetPathName())
        if not cp.is_file() or c.GetModelDoc2() is None:missing.append(c.Name2)
        if not cp.resolve().is_relative_to(CAD.resolve()):outside.append(str(cp))
    referenced=sorted({str(TOP)}|{c.GetPathName() for c in allcomps})
    file_refs=[]
    for p in referenced:
        deps=ad.GetDocumentDependencies2(p,False,True,False) or []
        file_refs.extend(x for x in deps[1::2] if not Path(x).resolve().is_relative_to(CAD.resolve()))
    expected=json.loads((WORK/'position.json').read_text(encoding='utf8'))['matrices']
    max_delta=max(float(np.max(abs(mat(c)-np.array(expected[c.Name2])))) for c in tops)
    rail=next(c for c in tops if Path(c.GetPathName())==RAIL)
    rp=mod.IPartDoc(rail.GetModelDoc2()._oleobj_)
    bodies=rp.GetBodies2(0,True);assert len(bodies)==1
    props=mod.IBody2(bodies[0]._oleobj_).GetMassProperties(1.)
    bounds=exact_bounds(mod.IBody2(bodies[0]._oleobj_));length=float((bounds[1,1]-bounds[0,1])*1000)
    assert len(tops)==28 and len(referenced)==50 and not missing and not outside and not file_refs and max_delta<1e-8 and abs(length-180)<.01
    rebuilt=bool(m.EditRebuild3());assert rebuilt
    source_hashes_unchanged=True;assert_source_unchanged()
    report={'native_file_count':len(referenced),'top_components':len(tops),'recursive_components':len(allcomps),'missing_components':missing,'outside_component_references':outside,'outside_file_references':file_refs,'transform_max_delta':max_delta,'rail_length_mm':length,'rail_volume_mm3':float(props[3]*1e9),'rail_body_count':len(bodies),'rebuild_ok':rebuilt,'open_errors':er,'open_warnings':wr,'source_packages_unchanged':source_hashes_unchanged,'referenced_files':[str(Path(p).relative_to(OUT)) for p in referenced]}
    write('verification.json',report);print(json.dumps(report,ensure_ascii=False,indent=2),flush=True)
    ad.CloseDoc(v(m,'GetTitle'))
elif stage=='finish':
    assert not (WORK/'portability.json').exists()
    m,er,wr=opened(TOP,2)
    guard(m,TOP);m.ViewDisplayShaded();m.ShowNamedView2('',7);v(m,'ViewZoomtofit2')
    e,w=byref(),byref();assert win32com.client.dynamic.DumbDispatch(m).Save3(1,e,w) and e.value==0
    assert m.SaveBMP(str(WORK/'native180_shaded.bmp'),1400,1000)
    ad.CloseDoc(v(m,'GetTitle'))
    destination=WORK/'移位解压检查'/'SolidWorks_180mm';destination.mkdir(parents=True,exist_ok=False)
    for path in plan['mapping'].values():shutil.copy2(path,destination/Path(path).name)
    relocated=destination/TOP.name
    m,er,wr=opened(relocated,2,True)
    allcomps=components(m,False);tops=components(m)
    outside=[c.GetPathName() for c in allcomps if not Path(c.GetPathName()).resolve().is_relative_to(destination.resolve())]
    missing=[c.Name2 for c in allcomps if c.GetModelDoc2() is None or not Path(c.GetPathName()).is_file()]
    expected=json.loads((WORK/'position.json').read_text(encoding='utf8'))['matrices']
    delta=max(float(np.max(abs(mat(c)-np.array(expected[c.Name2])))) for c in tops)
    rail=next(c for c in tops if Path(c.GetPathName()).name==RAIL.name)
    body=mod.IBody2(mod.IPartDoc(rail.GetModelDoc2()._oleobj_).GetBodies2(0,True)[0]._oleobj_)
    bounds=exact_bounds(body);length=float((bounds[1,1]-bounds[0,1])*1000)
    rebuild=bool(m.EditRebuild3())
    assert len(tops)==28 and len(allcomps)==111 and not missing and not outside and delta<1e-8 and abs(length-180)<1e-6 and rebuild
    result={'copied_native_files':50,'opened_from_different_directory':True,'open_errors':er,'open_warnings':wr,'missing_components':missing,'components_loaded_from_original_directory':outside,'top_components':len(tops),'recursive_components':len(allcomps),'transform_max_delta':delta,'rail_length_mm':length,'rebuild_ok':rebuild}
    write('portability.json',result);print(json.dumps(result,ensure_ascii=False,indent=2),flush=True)
    ad.CloseDoc(v(m,'GetTitle'));assert_source_unchanged()
else:raise ValueError(stage)
