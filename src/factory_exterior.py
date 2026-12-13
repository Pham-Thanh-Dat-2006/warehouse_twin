"""Exterior finishing and Isaac-only suppression of AGV route markings."""
import json
from pxr import Usd,UsdGeom,UsdShade,Gf,Sdf
from project_paths import CONFIG_DIR


def hide_agv_routes(stage):
    for path in ('/Warehouse/Zones/Traffic','/Warehouse/Zones/CycleRoads',
                 '/Warehouse/FactoryLive/FlowRoute'):
        prim=stage.GetPrimAtPath(path)
        if prim:
            if not UsdGeom.Imageable(prim):prim=UsdGeom.Xform.Define(stage,path).GetPrim()
            UsdGeom.Imageable(prim).CreateVisibilityAttr('invisible')


def _panel(stage,path,center,size,yaw):
    parent=UsdGeom.Xform.Define(stage,path)
    child=stage.DefinePrim(path+'/Panel')
    child.GetReferences().AddInternalReference('/Warehouse/Architecture/WallPanels/Wall_South/Panel00')
    rotation=Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0,0,1),yaw))
    UsdGeom.Xformable(parent).MakeMatrixXform().Set(rotation)
    cache=UsdGeom.BBoxCache(Usd.TimeCode.Default(),['default','render'])
    bounds=cache.ComputeWorldBound(child).ComputeAlignedRange()
    mid=bounds.GetMidpoint();dims=bounds.GetSize()
    factors=Gf.Vec3d(*(size[i]/dims[i] for i in range(3)))
    shift=Gf.Vec3d(*center)-Gf.Vec3d(*(mid[i]*factors[i] for i in range(3)))
    UsdGeom.Xformable(parent).MakeMatrixXform().Set(
        rotation*Gf.Matrix4d().SetScale(factors)*Gf.Matrix4d().SetTranslate(shift))


def _material(stage,path,color,emission=0.):
    material=UsdShade.Material.Define(stage,path)
    shader=UsdShade.Shader.Define(stage,path+'/Surface')
    shader.CreateIdAttr('UsdPreviewSurface')
    shader.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    shader.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(.4)
    shader.CreateInput('emissiveColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*(c*emission for c in color)))
    material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),'surface')
    return material


def finish_exterior(stage):
    hide_agv_routes(stage)
    data=dict(stage.GetRootLayer().customLayerData)
    if data.get('factoryExteriorFinish')==2:return
    # Thin overlapping matching panels close the rear-right inside corner.
    # Their faces sit ahead of existing cladding to avoid coplanar flicker.
    root='/Warehouse/Architecture/RearRightCorner'
    _panel(stage,root+'/North',(118.5,79.47,5.55),(3,.16,11.1),180)
    _panel(stage,root+'/East',(119.47,78.5,5.55),(.16,3,11.1),90)
    root='/Warehouse/Architecture/ExteriorSign'
    board_material=_material(stage,root+'/Looks/Board',(.015,.035,.075))
    text_material=_material(stage,root+'/Looks/Letters',(.92,.97,1),.15)
    accent_material=_material(stage,root+'/Looks/Accent',(.015,.65,.95),.25)
    def cube(name,center,size,material):
        shape=UsdGeom.Cube.Define(stage,root+'/'+name);shape.CreateSizeAttr(1.)
        transform=UsdGeom.XformCommonAPI(shape)
        transform.SetTranslate(Gf.Vec3d(*center));transform.SetScale(Gf.Vec3f(*size))
        UsdShade.MaterialBindingAPI.Apply(shape.GetPrim()).Bind(material)
    # South exterior: readable from outside, above equipment and below trusses.
    cube('Board',(60,-.65,8),(30,.4,3.6),board_material)
    for name,center,size in (
        ('Top',(60,-.88,9.76),(30,.06,.08)),
        ('Bottom',(60,-.88,6.24),(30,.06,.08)),
        ('Left',(45.04,-.88,8),(.08,.06,3.6)),
        ('Right',(74.96,-.88,8),(.08,.06,3.6))):
        cube(name,center,size,accent_material)
    lettering=json.loads((CONFIG_DIR/'factory_sign_mesh.json').read_text())
    mesh=UsdGeom.Mesh.Define(stage,root+'/Letters')
    mesh.CreatePointsAttr([(60+x,-.90,8+z) for x,z in lettering['points']])
    mesh.CreateFaceVertexCountsAttr([3]*len(lettering['triangles']))
    mesh.CreateFaceVertexIndicesAttr([i for tri in lettering['triangles'] for i in tri])
    mesh.CreateSubdivisionSchemeAttr('none');mesh.CreateDoubleSidedAttr(True)
    mesh.GetPrim().CreateAttribute('sign:text',Sdf.ValueTypeNames.String).Set(lettering['text'])
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(text_material)
    data['factoryExteriorFinish']=2;stage.GetRootLayer().customLayerData=data
