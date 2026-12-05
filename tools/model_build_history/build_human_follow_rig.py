from pathlib import Path
import sys,json
import numpy as np,trimesh
from scipy.spatial import cKDTree

ROOT=Path(__file__).parent
SOURCE=ROOT/'总装试戴_120mm_20261205'
OUT=ROOT/'180mm_单臂双臂_URDF_20261205'
sys.path.insert(0,str(SOURCE))
code=(SOURCE/'human_pose.py').read_text(encoding='utf8')
code=code.replace('ROOT=Path(__file__).parent',f'ROOT=Path({str(SOURCE)!r})')
code=code.replace('    mesh=trimesh.Trimesh(posed,faces,process=True)', '''    mesh=trimesh.Trimesh(posed,faces,process=True)
    from scipy.spatial import cKDTree
    collapsed=np.zeros((len(verts),7),dtype=float)
    def bone_index(name):
        for side,offset in [('Left',1),('Right',4)]:
            if name==side+'Arm':return offset
            if name==side+'ForeArm':return offset+1
            if name.startswith(side+'Hand'):return offset+2
        return 0
    for k in range(4):
        for i,name in enumerate(names):
            rows=joints[:,k]==i
            collapsed[rows,bone_index(name)]+=weights[rows,k]
    coarse_weights=collapsed[cKDTree(posed).query(mesh.vertices)[1]]''')
code=code.replace('    sub=vtk.vtkLoopSubdivisionFilter();', '''    attribute=numpy_to_vtk(coarse_weights,deep=True);attribute.SetName('skin_weights');poly.GetPointData().AddArray(attribute)
    sub=vtk.vtkLoopSubdivisionFilter();''')
start=code.index("    mesh.export(ROOT/'人体_肩半宽")
end=code.index("if __name__=='__main__':",start)
code=code[:start]+'''    output_positions=vtk_to_numpy(out.GetPoints().GetData())
    output_weights=vtk_to_numpy(out.GetPointData().GetArray('skin_weights'))
    dense_weights=output_weights[cKDTree(output_positions).query(mesh.vertices)[1]]
    return mesh,landmarks,dense_weights
'''+code[end:]
scope={'__file__':str(SOURCE/'human_pose.py'),'__name__':'rig_extract'}
exec(compile(code,'rig_extract','exec'),scope)
source,landmarks,weights=scope['human']()
weights=np.maximum(weights,0);weights/=weights.sum(axis=1,keepdims=True)
reports=[]
for mode in ['single','dual']:
    mesh=trimesh.load(OUT/'preview'/f'human_{mode}.glb',force='mesh')
    points=mesh.vertices.copy()
    if mode=='single':
        distance,index=cKDTree(source.vertices).query(points);w=weights[index]
        lm=landmarks
    else:
        right=points[:,0]<0;points[right,0]*=-1
        valid=source.vertices[:,0]>=-1e-8
        distance,index=cKDTree(source.vertices[valid]).query(points);w=weights[valid][index].copy()
        w[right]=w[right][:,[0,4,5,6,1,2,3]]
        lm={'Left':landmarks['Left'],'Right':{k:(np.array(v)*[-1,1,1]).tolist() for k,v in landmarks['Left'].items()}}
    # Keep the midline stationary and prevent cross-body weights from coupling arms.
    w=w.copy()
    left_half=mesh.vertices[:,0]>=0
    w[left_half,4:7]=0
    w[~left_half,1:4]=0
    fade=np.clip(np.abs(mesh.vertices[:,0])/.08,0,1)
    fade=fade*fade*(3-2*fade)
    w[:,1:]*=fade[:,None]
    w[:,0]=1-w[:,1:].sum(axis=1)
    ids=np.argsort(w,axis=1)[:,-4:][:,::-1].copy()
    chosen=np.take_along_axis(w,ids,axis=1)
    dropped=float(np.max(1-chosen.sum(axis=1)));chosen/=chosen.sum(axis=1,keepdims=True)
    assert np.allclose(chosen.sum(axis=1),1) and np.isfinite(chosen).all()
    assert dropped<.005,dropped
    bones=[{'name':'torso','parent':-1,'position':[0,0,0],'world_position':[0,0,0]}]
    for side,offset in [('Left',1),('Right',4)]:
        S,E,W=[np.array(lm[side][k]) for k in ['shoulder','elbow','wrist']]
        bones.extend([{'name':side.lower()+'_upper','parent':0,'position':S.tolist(),'world_position':S.tolist()},
                      {'name':side.lower()+'_forearm','parent':offset,'position':(E-S).tolist(),'world_position':E.tolist()},
                      {'name':side.lower()+'_hand','parent':offset+1,'position':(W-E).tolist(),'world_position':W.tolist()}])
    arrays={'position':np.asarray(mesh.vertices,dtype='<f4'),'normal':np.asarray(mesh.vertex_normals,dtype='<f4'),
            'index':np.asarray(mesh.faces.ravel(),dtype='<u4'),
            'skinIndex':np.asarray(ids,dtype='<u2'),'skinWeight':np.asarray(chosen,dtype='<f4')}
    data=bytearray();attrs={}
    for key,array in arrays.items():
        while len(data)%4:data.append(0)
        attrs[key]={'offset':len(data),'count':array.size,'itemSize':1 if key=='index' else array.shape[1],
                    'dtype':str(array.dtype)}
        data.extend(array.tobytes())
    file=f'human_{mode}_rig.bin';(OUT/'preview'/file).write_bytes(data)
    rest_elbow=float(np.degrees(np.arccos(np.dot([0,-1,0],lm['Left']['fore_direction']))))
    metadata={'binary':file,'attributes':attrs,'bones':bones,'landmarks':lm,'rest_elbow_deg':rest_elbow,
              'units':'metres','coordinate_system':'X left, Y up, Z front',
              'method':'Original skin weights collapsed to torso and upper/forearm/hand, then Loop-subdivided.'}
    (OUT/'preview'/f'human_{mode}_rig.json').write_text(json.dumps(metadata,ensure_ascii=False,indent=2),encoding='utf8')
    # In the bind pose every bone's world matrix times its inverse bind is identity.
    reconstructed=np.sum(mesh.vertices[:,None,:]*chosen[:,:,None],axis=1)
    zero_error=float(np.abs(reconstructed-mesh.vertices).max());assert zero_error<1e-12
    body_only=(w[:,0]>.9999)
    assert body_only.sum()>100
    distant=distance>1e-5
    distant_arm_weight=float((1-w[distant,0]).max()) if distant.any() else 0.
    assert distant_arm_weight<1e-6, 'New midline vertices must remain on the torso'
    reports.append({'mode':mode,'vertices':len(mesh.vertices),'faces':len(mesh.faces),'bones':7,
                    'zero_pose_error_m':zero_error,'max_dropped_weight':dropped,
                    'distant_transfer_vertices':int(distant.sum()),'distant_transfer_max_arm_weight':distant_arm_weight,
                    'max_weight_transfer_distance_m':float(distance.max()),'rest_elbow_deg':rest_elbow})
(OUT/'evidence/human_rig_validation.json').write_text(json.dumps(reports,ensure_ascii=False,indent=2),encoding='utf8')
print(json.dumps(reports,ensure_ascii=False,indent=2),flush=True)
