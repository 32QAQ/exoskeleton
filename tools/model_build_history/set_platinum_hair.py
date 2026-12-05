from pathlib import Path
import json,sys
import numpy as np
from scipy.spatial import cKDTree

ROOT=Path(__file__).parent
SRC=ROOT/'总装试戴_120mm_20261205'
sys.path.insert(0,str(SRC))
OUT=ROOT/'180mm_单臂双臂_URDF_20261205'
code=(SRC/'human_pose.py').read_text(encoding='utf8')
code=code.replace('ROOT=Path(__file__).parent',f'ROOT=Path({str(SRC)!r})')
code=code.replace('    mesh=trimesh.Trimesh(posed,faces,process=True)',"""    mesh=trimesh.Trimesh(posed,faces,process=True)
    uv=accessor(p['attributes']['TEXCOORD_0'])
    hair_faces=((uv[faces,1]>.35)&(uv[faces,1]<.5)).all(axis=1)
    # Trimesh merges duplicate vertices without reordering these faces.
    assert np.allclose(mesh.triangles_center,posed[faces].mean(axis=1))
    vertex_total=np.bincount(mesh.faces.ravel(),minlength=len(mesh.vertices))
    vertex_hair=np.bincount(mesh.faces[hair_faces].ravel(),minlength=len(mesh.vertices))
    hair_weight=vertex_hair/np.maximum(vertex_total,1)""")
code=code.replace('    sub=vtk.vtkLoopSubdivisionFilter();',"""    attribute=numpy_to_vtk(hair_weight,deep=True);attribute.SetName('hair_weight');poly.GetPointData().AddArray(attribute)
    sub=vtk.vtkLoopSubdivisionFilter();""")
start=code.index("    mesh.export(ROOT/'人体_肩半宽")
end=code.index("if __name__=='__main__':",start)
code=code[:start]+"""    positions=vtk_to_numpy(out.GetPoints().GetData())
    hair=vtk_to_numpy(out.GetPointData().GetArray('hair_weight'))
    dense=hair[cKDTree(positions).query(mesh.vertices)[1]]
    return mesh,dense
"""+code[end:]
scope={'__file__':str(SRC/'human_pose.py'),'__name__':'hair_extract','cKDTree':cKDTree}
exec(compile(code,'hair_extract','exec'),scope)
source,hair=scope['human']()
reports=[]
for mode in ['single','dual']:
    meta_path=OUT/'preview'/f'human_{mode}_rig.json'
    meta=json.loads(meta_path.read_text(encoding='utf8'))
    data=bytearray((OUT/'preview'/meta['binary']).read_bytes())
    attr=meta['attributes']['position']
    pos=np.frombuffer(data,dtype='<f4',count=attr['count'],offset=attr['offset']).reshape(-1,3).copy()
    query=pos.copy()
    if mode=='dual':
        query[:,0]=np.abs(query[:,0])
        valid=source.vertices[:,0]>=-1e-8
        dist,index=cKDTree(source.vertices[valid]).query(query)
        weight=hair[valid][index]
    else:
        dist,index=cKDTree(source.vertices).query(query)
        weight=hair[index]
    # A narrow blended boundary follows the source palette's sculpted hairline.
    weight=np.clip((weight-.20)/.60,0,1)
    weight=weight*weight*(3-2*weight)
    def linear(rgb):
        v=np.array(rgb)/255
        return np.where(v<=.04045,v/12.92,((v+.055)/1.055)**2.4)
    body=linear([188,202,208])
    platinum=linear([242,207,123])
    color=(body[None,:]*(1-weight[:,None])+platinum[None,:]*weight[:,None]).astype('<f4')
    if 'color' in meta['attributes']:
        # Re-runnable: replace only the previously appended color buffer.
        data=data[:meta['attributes']['color']['offset']]
    while len(data)%4:data.append(0)
    meta['attributes']['color']={'offset':len(data),'count':color.size,'itemSize':3,'dtype':'float32'}
    data.extend(color.tobytes())
    del pos
    (OUT/'preview'/meta['binary']).write_bytes(data)
    meta['appearance']={'hair':'warm golden blond','hair_srgb':'#f2cf7b','body_srgb':'#bccad0','mask':'Source TEXCOORD_0 hair palette, Loop-subdivided'}
    meta_path.write_text(json.dumps(meta,ensure_ascii=False,indent=2),encoding='utf8')
    reports.append({'mode':mode,'hair_vertices':int((weight>.5).sum()),'max_hair_transfer_distance_m':float(dist[weight>.5].max())})
print(json.dumps(reports,ensure_ascii=False))
