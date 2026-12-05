"""Create 180 mm print geometry from the validated 120 mm exact solid, in mm."""
from pathlib import Path
import json, io, shutil, zipfile, hashlib, itertools
import numpy as np, trimesh, manifold3d
from OCP.STEPControl import STEPControl_Reader, STEPControl_Writer, STEPControl_AsIs
from OCP.IFSelect import IFSelect_RetDone
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common, BRepAlgoAPI_Fuse, BRepAlgoAPI_Cut
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakePolygon, BRepBuilderAPI_MakeFace, BRepBuilderAPI_Transform
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakePrism
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.gp import gp_Pnt, gp_Vec, gp_Trsf
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.StlAPI import StlAPI_Writer
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_SOLID
from OCP.BRepBndLib import BRepBndLib
from OCP.Bnd import Bnd_Box

ROOT=Path(__file__).parent
SOURCE=Path(r'C:\Users\25336\Desktop\黑客松结构cosplay\肩部滑动连接改版_20261205')
SRC=SOURCE/'交付_STEP_旋转90度'
OLD=SOURCE/'打印文件_120mm_横置绑带_R3'
OUT=ROOT/'打印文件_180mm_滑轨'
assert not OUT.exists(), 'Use a fresh output directory.'
OUT.mkdir(); EVIDENCE=OUT/'校验与源实体'; EVIDENCE.mkdir()
TOTAL=180.; EXT=TOTAL-120.; TRAVEL=TOTAL-84.; CENTER=(TOTAL-39.)/2
report={'units':'mm','total_length_mm':TOTAL,'rail_length_mm':TOTAL-52,
        'slider_guide_length_mm':32,'travel_mm':TRAVEL,'sliding_clearance_mm':.3,
        'extension_mm':EXT,'cut_plane_y_mm':-55,
        'source_sha256':hashlib.sha256((SRC/'rail_120.step').read_bytes()).hexdigest(),
        'verification':'OpenCascade exact solids and STL readback; no SolidWorks launch',
        'mesh':[],'interference':[]}

def volume(s):
    g=GProp_GProps(); BRepGProp.VolumeProperties_s(s,g,1e-9,True,False); return g.Mass()
def count(s):
    ex=TopExp_Explorer(s,TopAbs_SOLID); n=0
    while ex.More(): n+=1; ex.Next()
    return n
def read(path):
    r=STEPControl_Reader(); assert r.ReadFile(str(path))==IFSelect_RetDone
    r.TransferRoots(); s=r.OneShape(); assert BRepCheck_Analyzer(s).IsValid(); return s
def common(a,b):
    op=BRepAlgoAPI_Common(a,b); op.Build(); assert op.IsDone(); return op.Shape()
def diffvol(a,b):
    op=BRepAlgoAPI_Cut(a,b); op.Build(); assert op.IsDone(); return abs(volume(op.Shape()))
def move(s,xyz,rot=None):
    r=np.eye(3) if rot is None else np.array(rot)
    t=gp_Trsf(); t.SetValues(*[float(x) for row,shift in zip(r,xyz) for x in [*row,shift]])
    return BRepBuilderAPI_Transform(s,t,True).Shape()
def box_y(lo,hi):
    return BRepPrimAPI_MakeBox(gp_Pnt(-100,lo,-20),gp_Pnt(100,hi,80)).Shape()
def section_prism(y,depth):
    p=BRepBuilderAPI_MakePolygon()
    for x,z in [(-27,0),(27,0),(27,8),(8,8),(12,14),(-12,14),(-8,8),(-27,8)]:
        p.Add(gp_Pnt(x,y,z))
    p.Close()
    return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(p.Wire()).Face(),gp_Vec(0,-depth,0)).Shape()
def bounds(s):
    b=Bnd_Box(); BRepBndLib.AddOptimal_s(s,b,False,False)
    lo=b.CornerMin(); hi=b.CornerMax(); return [lo.X(),lo.Y(),lo.Z(),hi.X(),hi.Y(),hi.Z()]

original=read(SRC/'rail_120.step'); assert count(original)==1
slice_actual=common(original,box_y(-56,-55)); slice_profile=section_prism(-55,1)
assert diffvol(slice_actual,slice_profile)<1e-5 and diffvol(slice_profile,slice_actual)<1e-5
assert abs(volume(slice_actual)-552)<1e-5
top=common(original,box_y(-55,100))
bottom=move(common(original,box_y(-400,-55)),[0,-EXT,0])
fuse=BRepAlgoAPI_Fuse(top,section_prism(-55,EXT)); fuse.Build(); assert fuse.IsDone()
fuse2=BRepAlgoAPI_Fuse(fuse.Shape(),bottom); fuse2.Build(); assert fuse2.IsDone()
unify=ShapeUpgrade_UnifySameDomain(fuse2.Shape(),True,True,True); unify.Build(); rail=unify.Shape()
assert BRepCheck_Analyzer(rail).IsValid() and count(rail)==1
expected=volume(original)+552*EXT; assert abs(volume(rail)-expected)<1e-4
b=bounds(rail); assert abs(b[4]-b[1]-TOTAL)<1e-6
for label,a,bpart in [('upper_motor_interface',top,common(rail,box_y(-55,100))),
                     ('lower_stop_attachment',bottom,common(rail,box_y(-400,-55-EXT)))]:
    errors=[diffvol(a,bpart),diffvol(bpart,a)]; assert max(errors)<1e-5
    report[label+'_symmetric_difference_mm3']=errors
report.update(rail_bounds_mm=b,rail_volume_mm3=volume(rail),analytic_expected_volume_mm3=expected,
              section_area_mm2=552,body_valid=True,solid_count=1)
writer=STEPControl_Writer(); assert writer.Transfer(rail,STEPControl_AsIs)==IFSelect_RetDone
step=EVIDENCE/'rail_180.step'; assert writer.Write(str(step))==IFSelect_RetDone
readback=read(step); assert count(readback)==1 and abs(volume(readback)-volume(rail))<.002
rail=readback
print('PASS: 180 mm exact solid; preserved motor and lower-stop interfaces.',flush=True)

print_rail=move(rail,[0,CENTER,0])
mesher=BRepMesh_IncrementalMesh(print_rail,.015,False,.08,True); mesher.Perform(); assert mesher.IsDone()
stream=io.BytesIO(); writer=StlAPI_Writer(); writer.ASCIIMode=False; assert writer.Write(print_rail,stream)
(OUT/'01_电机导轨_总长180mm.stl').write_bytes(stream.getvalue())
for name in ['02_自由滑块_槽口朝上.stl','03_可拆下限位挡块.stl','04_横置绑带座_安装面朝下.stl']:
    shutil.copy2(OLD/name,OUT/name)
sizes=[(54.10342056344,TOTAL,14.8),(40,54,12.1),(54,8,6.8),(93.73330931,80,29.28718718)]
shapes=[rail,read(SRC/'slider.step'),read(SRC/'lower_stop.step'),read(SRC/'cuff.step')]
for i,(path,size,shape) in enumerate(zip(sorted(OUT.glob('*.stl')),sizes,shapes)):
    m=trimesh.load_mesh(path,process=True)
    assert m.is_watertight and m.is_winding_consistent and m.is_volume
    assert np.all(m.nondegenerate_faces()) and np.all(m.unique_faces())
    _,edge_counts=np.unique(m.edges_sorted,axis=0,return_counts=True); assert np.all(edge_counts==2)
    mf=manifold3d.Manifold(manifold3d.Mesh(np.asarray(m.vertices,dtype=np.float32),np.asarray(m.faces,dtype=np.uint32)))
    assert mf.status()==manifold3d.Error.NoError and len(mf.decompose())==1
    assert np.allclose(m.extents,size,atol=.035) and abs(m.bounds[0,2])<1e-5
    exact_volume=volume(shape); error=abs(m.volume-exact_volume)/exact_volume; assert error<.0005
    row={'file':path.name,'size_xyz_mm':m.extents.tolist(),'triangles':len(m.faces),
         'watertight':True,'consistent_winding':True,'connected_solids':1,'boundary_edges':0,
         'nonmanifold_edges':0,'degenerate_triangles':0,'manifold_status':'NoError',
         'volume_mm3':float(m.volume),'exact_volume_mm3':exact_volume,
         'volume_error_percent':float(error*100),'sha256':hashlib.sha256(path.read_bytes()).hexdigest()}
    if i:
        row['byte_identical_to_120mm_version']=(OLD/path.name).read_bytes()==path.read_bytes()
        assert row['byte_identical_to_120mm_version']
    report['mesh'].append(row)
    print('PASS STL:',path.name,'size',m.extents.tolist(),flush=True)

cap=move(shapes[2],[0,-EXT,0])
for y in np.linspace(-76.5-EXT,-40.5,5):
    slider=move(shapes[1],[0,y,0])
    cuff=move(shapes[3],[0,y,75.4],[[0,-1,0],[0,0,1],[-1,0,0]])
    positions=[rail,slider,cap,cuff]; pairs=[]
    for i,j in itertools.combinations(range(4),2):
        overlap=abs(volume(common(positions[i],positions[j]))); assert overlap<.001,(y,i,j,overlap)
        pairs.append({'pair':[i,j],'overlap_mm3':overlap})
    report['interference'].append({'slider_center_y_mm':float(y),'pairs':pairs})
    print('PASS stroke sample:',float(y),flush=True)
(EVIDENCE/'尺寸及网格校验.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf8')
note='''# 180 mm 滑轨打印件

单位：毫米。切片按 100% 比例导入。4 个 STL 均已放到 Z=0，按当前朝向摆放。

- 01 电机导轨：1 件，54.103 × 180 × 14.8 mm，大平背面朝下。
- 02 自由滑块：1 件，40 × 54 × 12.1 mm，燕尾槽口朝上。
- 03 可拆下限位挡块：1 件，54 × 8 × 6.8 mm，沉孔朝上。
- 04 横置绑带座：1 件，93.733 × 80 × 29.287 mm，四孔安装面朝下。

如果已打印 120 mm 或 250 mm 版的 02、03、04，直接复用，只需打印新的 01 导轨。

本版在原 120 mm 导轨等截面中段增加 60 mm，保留电机接口、下挡块孔位、燕尾截面和 0.3 mm 设计配合间隙。有效导向段 128 mm，滑块导向脚 32 mm，结构设计行程 96 mm。不要整体缩放 STL 调整配合。

装配顺序：滑块背面放四颗 M3 螺母，安装横置绑带座（穿带槽位于左右）；滑块从导轨下端滑入，最后安装下挡块。复用原紧固件规格。按自己的打印机与材料选择支撑、壁厚和填充参数；试配时先确认滑动顺畅。

校验完成：180 mm 总长、有效单实体、两端保留区双向布尔差、STEP 回读、4 份封闭单实体 STL、法向、边连接及退化面检查；5 个行程位置的 6 对零件未发现体积重叠。本次只输出滑台打印件，不包含肩套或人体。

几何与网格检查不等于实物承载验证，尚未实际打印试装。原精确 STEP 和校验记录保存在本地“校验与源实体”子目录，不放入打印 ZIP。
'''
(OUT/'打印说明.md').write_text(note,encoding='utf8')
archive=ROOT/'肩部滑台_180mm_打印STL.zip'; assert not archive.exists()
with zipfile.ZipFile(archive,'w',zipfile.ZIP_DEFLATED) as z:
    for path in sorted(OUT.glob('*.stl'))+[OUT/'打印说明.md']: z.write(path,path.name)
with zipfile.ZipFile(archive) as z:
    assert z.testzip() is None and len(z.namelist())==5
print('READY:',str(archive),archive.stat().st_size,flush=True)
