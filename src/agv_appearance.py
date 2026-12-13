"""Lightweight fleet plates, shared materials, status LEDs and carton labels."""
import json
from functools import lru_cache
from pxr import Gf,Sdf,UsdGeom,UsdShade
from continuous_layout import ROLES
from project_paths import CONFIG_DIR

PALETTE={'putaway':(.07,.62,.53),'supply':(.12,.39,.77),
         'transfer':(.57,.30,.78),'shipping':(.94,.48,.10)}
ROOT='/Warehouse/Looks/AGVFinish'

@lru_cache(maxsize=1)
def labels():return json.loads((CONFIG_DIR/'agv_label_meshes.json').read_text())

def material(stage,name,color,emission=0.):
    path=ROOT+'/'+name
    existing=stage.GetPrimAtPath(path)
    if existing:return UsdShade.Material(existing)
    m=UsdShade.Material.Define(stage,path);s=UsdShade.Shader.Define(stage,path+'/Surface')
    s.CreateIdAttr('UsdPreviewSurface')
    s.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    s.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(.5)
    s.CreateInput('emissiveColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*(v*emission for v in color)))
    m.CreateSurfaceOutput().ConnectToSource(s.ConnectableAPI(),'surface');return m

def bind(prim,mat):UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat)

def cube(stage,path,position,size,mat):
    shape=UsdGeom.Cube.Define(stage,path);shape.CreateSizeAttr(1.)
    xf=UsdGeom.XformCommonAPI(shape);xf.SetTranslate(Gf.Vec3d(*position));xf.SetScale(Gf.Vec3f(*size))
    bind(shape.GetPrim(),mat);return shape

def text_mesh(stage,path,text,width,center,u,v,mat):
    data=labels()[text];mesh=UsdGeom.Mesh.Define(stage,path)
    c=Gf.Vec3d(*center);u=Gf.Vec3d(*u);v=Gf.Vec3d(*v)
    mesh.CreatePointsAttr([c+u*(x*width)+v*(y*width) for x,y in data['points']])
    mesh.CreateFaceVertexCountsAttr([3]*len(data['triangles']))
    mesh.CreateFaceVertexIndicesAttr([i for tri in data['triangles'] for i in tri])
    mesh.CreateSubdivisionSchemeAttr('none');mesh.CreateDoubleSidedAttr(True)
    mesh.GetPrim().CreateAttribute('label:text',Sdf.ValueTypeNames.String).Set(text)
    bind(mesh.GetPrim(),mat);return mesh

def status_material(stage,name):
    colors={'standby':(.70,.80,.90),'moving':(.05,.45,1.),'loaded':(.05,.95,.40),
            'waiting':(1.,.55,.03),'fault':(1.,.06,.04)}
    return material(stage,'LED_'+name,colors[name],2.)

def decorate_agv(stage,robot_id):
    root=f'/Warehouse/Robots/Ridgeback_{robot_id:02d}/ridgeback/base_link/Appearance'
    UsdGeom.Xform.Define(stage,root)
    for face in ('Front','Left','Right'):
        for suffix in ('Plate','Number'):
            prim=stage.GetPrimAtPath(root+'/'+face+suffix)
            if prim:prim.SetActive(False)
    role=ROLES[robot_id]
    paint=material(stage,'Role_'+role,PALETTE[role])
    white=material(stage,'Reflective',(.94,.96,.99),.15)
    yellow=material(stage,'SafetyYellow',(.98,.78,.12),.1)
    for side in (-1,1):
        tag='Right' if side<0 else 'Left';y=side*.400
        cube(stage,root+'/'+tag+'Panel',(0,y,.19),(.76,.004,.18),paint)
        for x in (-.29,.29):cube(stage,root+'/'+tag+str(x).replace('-','N').replace('.','_'),(x,y,.105),(.10,.007,.018),white)
    cube(stage,root+'/FrontPanel',(.470,0,.19),(.004,.66,.18),paint)
    for index,y in enumerate((-.26,.26)):
        cube(stage,root+f'/FrontReflector{index}',(.475,y,.19),(.004,.055,.12),yellow)
    for index,y in enumerate((-.27,.27)):
        cube(stage,root+f'/StatusLED{index}',(.474,y,.285),(.006,.10,.024),status_material(stage,'standby'))
    stage.GetPrimAtPath(root).CreateAttribute('agv:role',Sdf.ValueTypeNames.String).Set(role)

def decorate_payload(stage,payload):
    # Cancel payload asset normalization so decals use base_link metres.
    root=str(payload.GetPath())+'/Finish'
    xf=UsdGeom.Xform.Define(stage,root)
    UsdGeom.Xformable(xf).MakeMatrixXform().Set(UsdGeom.Xformable(payload).GetLocalTransformation().GetInverse())
    tape=material(stage,'PackingTape',(.69,.48,.24))
    white=material(stage,'LabelPaper',(.94,.95,.91))
    ink=material(stage,'LabelInk',(.025,.035,.045))
    cube(stage,root+'/TopTape',(0,0,1.051),(.075,.642,.002),tape)
    for side in (-1,1):
        tag='Right' if side<0 else 'Left';y=side*.321
        cube(stage,root+'/'+tag+'Tape',(0,y,.725),(.075,.002,.65),tape)
        cube(stage,root+'/'+tag+'Label',(.19,y+side*.001,.76),(.30,.002,.19),white)
        u=(-side,0,0)
        for sku in ('SIM-RAW','SIM-FG'):
            text_mesh(stage,root+'/'+tag+sku.replace('-',''),sku,.255,(.19,y+side*.003,.78),u,(0,0,1),ink)
        for index,x in enumerate((-.27,-.17)):
            cube(stage,root+f'/{tag}Arrow{index}',(x,y+side*.002,.81),(.012,.002,.09),ink)
            triangle=UsdGeom.Mesh.Define(stage,root+f'/{tag}ArrowHead{index}')
            triangle.CreatePointsAttr([(x-.028,y+side*.003,.85),(x+.028,y+side*.003,.85),(x,y+side*.003,.89)])
            triangle.CreateFaceVertexCountsAttr([3]);triangle.CreateFaceVertexIndicesAttr([0,1,2]);triangle.CreateSubdivisionSchemeAttr('none');triangle.CreateDoubleSidedAttr(True);bind(triangle.GetPrim(),ink)
    update_payload(stage,payload,False)

def update_payload(stage,payload,finished):
    root=str(payload.GetPath())+'/Finish'
    for tag in ('Left','Right'):
        for sku in ('SIMRAW','SIMFG'):
            p=stage.GetPrimAtPath(root+'/'+tag+sku)
            if p:UsdGeom.Imageable(p).CreateVisibilityAttr('inherited' if (sku=='SIMFG')==finished else 'invisible')

def update_status(stage,robot_id,name):
    root=f'/Warehouse/Robots/Ridgeback_{robot_id:02d}/ridgeback/base_link/Appearance'
    for i in range(2):
        prim=stage.GetPrimAtPath(root+f'/StatusLED{i}')
        if prim:bind(prim,status_material(stage,name))
