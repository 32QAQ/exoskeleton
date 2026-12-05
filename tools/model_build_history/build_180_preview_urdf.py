from pathlib import Path
import sys,json,copy,hashlib,shutil,csv,xml.etree.ElementTree as ET
import numpy as np,trimesh

WORK=Path(__file__).parent
SRC=WORK/'总装试戴_120mm_20261205'
OLD=WORK/'机械设计/外骨骼总装V1.0_URDF'
OUT=WORK/'180mm_单臂双臂_URDF_20261205'
OUT.mkdir(exist_ok=True)
for d in ['meshes_m','preview','urdf','config','evidence','print_stl_mm','launch']:(OUT/d).mkdir(exist_ok=True)
sys.path.insert(0,str(SRC))
from render_util import swmat,render
fit=json.loads((SRC/'fit_transforms.json').read_text(encoding='utf8'))
original=json.loads((SRC/'original_assembly.json').read_text(encoding='utf8'))
records=json.loads((SRC/'mesh_components.json').read_text(encoding='utf8'))
originals={c['name']:swmat(c['transform']) for c in original['components']}
trans={n:np.array(M) for n,M in fit['transforms'].items()}
B=np.array([[0,0,1],[1,0,0],[0,1,0]],float) # canonical Y-up to ROS X-forward,Y-left,Z-up
REF=np.diag([-1.,1.,1.])
assert abs(np.linalg.det(B)-1)<1e-12
ROLES=['mount','shoulder_yoke','rail','upper_arm','forearm','hand']
MOTORS={'HTDW-5022-02-DNE-1':('mount','shoulder_yoke'),
        'HTDW-5022-02-DNE-3':('shoulder_yoke','rail'),
        'HTDW-4530-02-DNE-1':('upper_arm','forearm'),
        'HTDW-3532-02-DNE-3':('forearm','hand')}
mapping={'左肩套-1':'mount','打印件-连接件-肩外翻连接件-1':'mount','打印件-连杆板-肩部-1':'mount',
         '打印件-电机连接支架J1J2-1':'shoulder_yoke','打印件-肩部连杆-1':'upper_arm',
         '肩部固定-1':'upper_arm','打印件-肘部连杆-1':'forearm','肩部固定带2-1':'forearm',
         '腕关节解耦-V2.0-1':'forearm','腕部连杆1-2':'hand','腕部固定带1-3':'hand'}
mapping.update({f'M3×14-{i}':'mount' if i<=4 else 'forearm' for i in [1,2,3,4,5,6,9,10]})
colors={'structure':(.12,.34,.44),'motor':(.23,.26,.30),'guide':(.10,.52,.56),
        'slider':(.96,.52,.12),'stop':(.24,.29,.34),'cuff':(.91,.58,.25)}
def world_matrix(r):
    top=r['name'].split('/')[0]
    return trans[top]@np.linalg.inv(originals[top])@swmat(r['transform'])
def mesh_color(m,col):
    m.visual.vertex_colors=np.array([int(x*255) for x in col]+[255],np.uint8)

# Use the exact output-disc frame of each selected V1.1 motor. Its Y axis was
# identified by concentric mate evidence in V1.0, and the source disc is unchanged.
old_assembly=json.loads((OLD/'evidence/assembly.json').read_text(encoding='utf8'))
old_parts=json.loads((OLD/'evidence/geometry.json').read_text(encoding='utf8'))['parts']
old_components={c['name']:c for c in old_assembly['components']}
old_kin=json.loads((OLD/'config/kinematics.json').read_text(encoding='utf8'))
oldB=np.array(old_kin['cad_to_base_rotation'])
joint_evidence=[];axes={};centers={}
for motor,oldjoint in zip(MOTORS,old_kin['joints'][:4]):
    record=next(r for r in records if r['name'].startswith(motor+'/') and '输出盘' in r['name'])
    oldpart=next(p for p in old_parts if p['name'].startswith(oldjoint['motor']+'/') and '输出盘' in p['name'])
    assert hashlib.sha256(Path(record['path']).read_bytes()).digest()==hashlib.sha256(Path(oldpart['source']).read_bytes()).digest()
    oldframe=swmat(old_components[oldpart['name']]['transform'])
    oldaxis=oldB.T@np.array(oldjoint['axis'])
    assert np.linalg.norm(np.cross(oldframe[:3,1],oldaxis))<1e-10
    assert np.linalg.norm(np.cross(np.array(oldjoint['cad_origin'])-oldframe[:3,3],oldaxis))<1e-10
    M=world_matrix(record);p=M[:3,3];axis=M[:3,1];axis/=np.linalg.norm(axis)
    axes[motor]=axis;centers[motor]=p
    joint_evidence.append({'motor':motor,'output_component':record['name'],'shaft_center_canonical_m':p.tolist(),
                           'shaft_axis_canonical':axis.tolist(),'geometry_identical_to_mate_evidence':True,
                           'old_mate':oldjoint['mate'],'source_sha256':hashlib.sha256(Path(record['path']).read_bytes()).hexdigest()})

items=[];component_map=[]
for r in records:
    top=r['name'].split('/')[0]
    if top not in trans or r['hidden']:continue
    if '/' in r['name']:
        parent,child=MOTORS[top]
        rotor=any(x in r['name'].split('/',1)[1] for x in ['输出盘','输出销','输出编码器销','5047-编码器销','行星轮销'])
        role=child if rotor else parent;kind='motor'
    else:role=mapping[top];kind='motor' if top.startswith('M3') else 'structure'
    path=Path(fit['replacement_cap']['mesh']) if top=='左肩套-1' else SRC/'mesh_source'/r['mesh']
    mesh=trimesh.load(path,force='mesh');mesh.apply_transform(world_matrix(r))
    mesh_color(mesh,colors[kind]);items.append({'mesh':mesh,'role':role,'kind':kind,'name':r['name']})
    component_map.append({'component':r['name'],'link_role':role,'source':str(path)})

railM=np.array(fit['new_parts'][0]['matrix'])
for i,p in enumerate(fit['new_parts']):
    M=np.array(p['matrix'])
    if i==0:
        path=WORK/'打印文件_180mm_滑轨/01_电机导轨_总长180mm.stl'
        mesh=trimesh.load(path,force='mesh');mesh.apply_translation([0,-70.5,0]);mesh.apply_scale(.001)
        assert abs(mesh.extents[1]-.180)<1e-8
    else:
        path=Path(p['mesh']);mesh=trimesh.load(path,force='mesh')
        if i==2:M[:3,3]+=railM[:3,:3]@np.array([0,-.060,0])
    mesh.apply_transform(M)
    role=['rail','upper_arm','rail','upper_arm'][i];kind=['guide','slider','stop','cuff'][i]
    mesh_color(mesh,colors[kind]);name=['180mm导轨','自由滑块','下限位','横置绑带座'][i]
    items.append({'mesh':mesh,'role':role,'kind':kind,'name':name})
    component_map.append({'component':name,'link_role':role,'source':str(path)})

origins={'mount':trans['左肩套-1'][:3,3],'shoulder_yoke':centers['HTDW-5022-02-DNE-1'],
         'rail':centers['HTDW-5022-02-DNE-3'],'upper_arm':np.array(fit['new_parts'][1]['matrix'])[:3,3],
         'forearm':centers['HTDW-4530-02-DNE-1'],'hand':centers['HTDW-3532-02-DNE-3']}
spec=[('shoulder_1','mount','shoulder_yoke','continuous',axes['HTDW-5022-02-DNE-1']),
      ('shoulder_2','shoulder_yoke','rail','continuous',axes['HTDW-5022-02-DNE-3']),
      ('slide','rail','upper_arm','prismatic',railM[:3,:3]@np.array([0.,-1.,0.])),
      ('elbow','upper_arm','forearm','continuous',axes['HTDW-4530-02-DNE-1']),
      ('wrist','forearm','hand','continuous',axes['HTDW-3532-02-DNE-3'])]
links=[];joints=[];max_export_error=0.;rest_geometry={}
for side in ['left','right']:
    mirror=np.eye(3) if side=='left' else REF
    org={role:B@mirror@p for role,p in origins.items()}
    for role in ROLES:
        link={'name':f'{side}_{role}','side':side,'role':role,'origin_world_m':org[role].tolist(),'visuals':[]}
        for kind in sorted({x['kind'] for x in items if x['role']==role}):
            chosen=[x['mesh'].copy() for x in items if x['role']==role and x['kind']==kind]
            mesh=trimesh.util.concatenate(chosen)
            transform=np.eye(4);transform[:3,:3]=B@mirror;mesh.apply_transform(transform)
            expected=mesh.vertices.copy();mesh.apply_translation(-org[role])
            mesh.remove_unreferenced_vertices();path=OUT/'meshes_m'/f'{side}_{role}_{kind}.stl';mesh.export(path)
            check=trimesh.load(path,force='mesh');assert np.isfinite(check.vertices).all()
            expected_bounds=np.array([expected.min(0),expected.max(0)])
            rebuilt_bounds=check.bounds+org[role]
            max_export_error=max(max_export_error,float(np.max(np.abs(rebuilt_bounds-expected_bounds))))
            assert np.allclose(rebuilt_bounds,expected_bounds,atol=2e-7)
            link['visuals'].append({'mesh':path.relative_to(OUT).as_posix(),'color':list(colors[kind])+[1.],
                                    'triangles':len(check.faces),'kind':kind})
        links.append(link)
    joints.append({'name':f'{side}_mount_fixed','parent':'base_link','child':f'{side}_mount','type':'fixed',
                   'origin_xyz':org['mount'].tolist(),'axis':[0,0,1]})
    for name,parent,child,kind,axis in spec:
        # Rotation axes are axial vectors: a reflection contributes det=-1.
        axis=(mirror@axis)*(-1 if side=='right' and kind=='continuous' else 1)
        axis=B@axis;axis/=np.linalg.norm(axis)
        j={'name':f'{side}_{name}','parent':f'{side}_{parent}','child':f'{side}_{child}','type':kind,
           'origin_xyz':(org[child]-org[parent]).tolist(),'axis':axis.tolist()}
        if kind=='prismatic':j.update(lower=-.036,upper=.060,effort=0.,velocity=0.)
        joints.append(j)

def fmt(v):return ' '.join(f'{x:.12g}' if abs(x)>1e-12 else '0' for x in v)
def urdf(path,dual=False,fixed=False,ros=False):
    root=ET.Element('robot',name='exoskeleton_180_'+('dual' if dual else 'left'))
    root.append(ET.Comment('SI units: metres/radians; ROS X forward, Y left, Z up. Zero pose is the fitted pose.'))
    root.append(ET.Comment('Visualization/kinematic model only. Continuous does not certify full rotation. No calibrated inertias or actuator limits.'))
    root.append(ET.Comment('Decoupled worn modules are connected by virtual rigid wearer attachments; no soft tissue or strap dynamics.'))
    ET.SubElement(root,'link',name='base_link')
    for link in links:
        if link['side']=='right' and not dual:continue
        le=ET.SubElement(root,'link',name=link['name'])
        for i,visual in enumerate(link['visuals']):
            for tag in ['visual','collision']:
                ve=ET.SubElement(le,tag,name=f"{link['name']}_{visual['kind']}_{tag}")
                ET.SubElement(ve,'origin',xyz='0 0 0',rpy='0 0 0')
                ge=ET.SubElement(ve,'geometry')
                prefix='package://exoskeleton_180_description/' if ros else ''
                ET.SubElement(ge,'mesh',filename=prefix+visual['mesh'],scale='1 1 1')
                if tag=='visual':
                    ma=ET.SubElement(ve,'material',name=f"{link['name']}_{i}")
                    ET.SubElement(ma,'color',rgba=fmt(visual['color']))
    for j in joints:
        if j['name'].startswith('right_') and not dual:continue
        kind='fixed' if fixed else j['type'];je=ET.SubElement(root,'joint',name=j['name'],type=kind)
        ET.SubElement(je,'parent',link=j['parent']);ET.SubElement(je,'child',link=j['child'])
        ET.SubElement(je,'origin',xyz=fmt(j['origin_xyz']),rpy='0 0 0')
        if kind!='fixed':ET.SubElement(je,'axis',xyz=fmt(j['axis']))
        if kind=='prismatic':ET.SubElement(je,'limit',lower='-0.036',upper='0.060',effort='0',velocity='0')
    ET.indent(root,space='  ');ET.ElementTree(root).write(path,encoding='utf8',xml_declaration=True)
for dual in [False,True]:
    name='dual_arm_180' if dual else 'single_arm_180'
    urdf(OUT/(name+'.urdf'),dual)
    urdf(OUT/(name+'_fixed.urdf'),dual,True)
    urdf(OUT/'urdf'/(name+'.urdf'),dual,ros=True)

single_human=trimesh.load(SRC/'人体参考_mm.stl',force='mesh');single_human.apply_scale(.001)
# Reflect the accepted left half, including its palm orientation. Reconstructing
# the opposite skeleton with a generic frame would introduce an unwanted wrist roll.
left_half=single_human.slice_plane([0,0,0],[1,0,0],cap=False)
right_half=left_half.copy();reflect4=np.eye(4);reflect4[:3,:3]=REF;right_half.apply_transform(reflect4)
dual_human=trimesh.util.concatenate([left_half,right_half]);dual_human.merge_vertices(digits_vertex=8)
dual_human.update_faces(dual_human.unique_faces());dual_human.remove_unreferenced_vertices();dual_human.fix_normals()
assert dual_human.is_watertight and dual_human.is_volume
landmarks={'Left':fit['landmarks'],'Right':{k:(REF@np.array(v)).tolist() for k,v in fit['landmarks'].items()}}
for mode,human in [('single',single_human),('dual',dual_human)]:
    mesh_color(human,(.69,.73,.77));human.export(OUT/'preview'/f'human_{mode}.glb')
    scene=trimesh.Scene();scene.add_geometry(human,node_name='human_reference')
    render_items=[(human,(.69,.73,.77))]
    for side in (['left'] if mode=='single' else ['left','right']):
        for i,item in enumerate(items):
            mesh=item['mesh'].copy()
            if side=='right':
                T=np.eye(4);T[:3,:3]=REF;mesh.apply_transform(T)
            scene.add_geometry(mesh,node_name=f'{side}_{i:03d}_{item["name"]}')
            render_items.append((mesh,colors[item['kind']]))
    scene.export(OUT/'preview'/f'{mode}_180.glb')
    render(render_items,OUT/'preview'/f'{mode}_180.png',camera=(1.8,.6,2.2) if mode=='single' else (.65,.25,2.8),
           target=(.10,1.22,.11) if mode=='single' else (0,1.23,.08),scale=.52 if mode=='single' else .54)
    if mode=='dual':render(render_items,OUT/'preview'/'dual_180_front.png',camera=(0,.02,1),target=(0,1.23,.10),scale=.54)

config={'name':'exoskeleton_180','rail_total_mm':180,'rail_travel_mm':96,'body_dimensions':fit['body_dimensions'],
        'canonical_to_ros':B.tolist(),'links':links,'joints':joints,'dual_human_landmarks':landmarks,
        'max_mesh_bounds_export_error_m':max_export_error,'joint_axis_evidence':joint_evidence,
        'physical_joint_limits_known':False,'dynamics_ready':False,
        'assumptions':['Four motor axes per arm; single-motor wrist selected.',
          'Virtual rigid wearer attachments connect the separated upper-arm, elbow and wrist modules.',
          'Right arm is a geometric mirror; axial vectors reflect with determinant sign.',
          'The slider moves the downstream worn-chain abstraction; the human preview is a static reference.',
          'Motor internal transmission components are lumped into stator/output groups; no gear simulation.',
          'Prismatic effort=0 and velocity=0 are non-actuating placeholders, not measured ratings.',
          'No physical rotary limits, inertias, soft-tissue model, or full-motion collision certification.']}
(OUT/'config/kinematics.json').write_text(json.dumps(config,ensure_ascii=False,indent=2),encoding='utf8')
with (OUT/'evidence/component_map.csv').open('w',encoding='utf-8-sig',newline='') as f:
    w=csv.DictWriter(f,fieldnames=list(component_map[0]));w.writeheader();w.writerows(component_map)
shutil.copy2(SRC/'human_LICENSE.txt',OUT/'preview/HUMAN_LICENSE.txt')
shutil.copytree(SRC/'三维对照/vendor',OUT/'vendor',dirs_exist_ok=True)
shutil.copy2(OLD/'vendor/STLLoader.js',OUT/'vendor/STLLoader.js')
for p in (WORK/'打印文件_180mm_滑轨').glob('*.stl'):shutil.copy2(p,OUT/'print_stl_mm'/p.name)
shutil.copy2(WORK/'打印文件_180mm_滑轨/打印说明.md',OUT/'print_stl_mm/打印说明.md')
print(json.dumps({'output':str(OUT),'links_single':7,'links_dual':13,'movable_per_arm':5,
                  'component_instances_per_arm':len(items),'max_mesh_bounds_export_error_m':max_export_error},ensure_ascii=False),flush=True)
