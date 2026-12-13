"""Six-metre west extension for separated return/inbound traffic; runtime only."""
from pxr import Usd,UsdGeom,UsdPhysics,Gf

def prepare_scene(stage):
    data=dict(stage.GetRootLayer().customLayerData)
    if data.get('continuousWestExtension')==6:
        repair_west_panels(stage)
        from factory_exterior import finish_exterior
        finish_exterior(stage)
        return
    paths=['/Warehouse/Architecture/Entrance']
    panels=stage.GetPrimAtPath('/Warehouse/Architecture/WallPanels')
    if panels:paths.extend(str(p.GetPath()) for p in panels.GetChildren() if p.GetName().startswith('Wall_West'))
    paths.extend(str(p.GetPath()) for p in stage.GetPrimAtPath('/Warehouse/Architecture').GetChildren() if p.GetName().startswith(('Column_W','Window_W')))
    cache=UsdGeom.XformCache()
    for path in paths:
        p=stage.GetPrimAtPath(path)
        if not p:continue
        if not UsdGeom.Xformable(p):p=UsdGeom.Xform.Define(stage,path).GetPrim()
        xf=UsdGeom.Xformable(p);matrix=xf.GetLocalTransformation()
        parent=cache.GetLocalToWorldTransform(p.GetParent())
        world=matrix*parent;world.SetTranslateOnly(world.ExtractTranslation()+Gf.Vec3d(-6,0,0))
        xf.MakeMatrixXform().Set(world*parent.GetInverse())
    for name,center,size in (
            ('WestExtensionFloor',(-3,40,-.12),(6,80,.24)),
            ('WestExtensionSouth',(-3,0,5.55),(6,.4,11.1)),
            ('WestExtensionNorth',(-3,80,5.55),(6,.4,11.1))):
        cube=UsdGeom.Cube.Define(stage,'/Warehouse/Architecture/'+name)
        cube.CreateSizeAttr(1.);cube.CreateDisplayColorAttr([Gf.Vec3f(.55,.58,.60)])
        xf=UsdGeom.XformCommonAPI(cube);xf.SetTranslate(Gf.Vec3d(*center));xf.SetScale(Gf.Vec3f(*size))
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    data['continuousWestExtension']=6;stage.GetRootLayer().customLayerData=data
    repair_west_panels(stage)
    from factory_exterior import finish_exterior
    finish_exterior(stage)


def repair_west_panels(stage):
    """Close the extension corners with matching panels and cut a real dock opening.

    The imported entrance wall is a separate mesh behind the moving shutter.
    Replace it with three explicit spans so neither rendering nor collision can
    bridge the forklift opening (y=13..19, z=0..5.6).
    """
    data=dict(stage.GetRootLayer().customLayerData)
    if data.get('continuousWestPanels')==2:return
    wall=stage.GetPrimAtPath('/Warehouse/Architecture/Entrance/UnitsAndAxes/Model/Geometry/wall_01_obj_00')
    if wall:wall.SetActive(False)
    template='/Warehouse/Architecture/WallPanels/Wall_South/Panel00'
    if not stage.GetPrimAtPath(template):
        raise RuntimeError('West wall repair requires the warehouse wall-panel model')
    for name,center,size in (
            ('WestExtensionSouth',(-3,0,5.55),(6,.74,11.1)),
            ('WestExtensionNorth',(-3,80,5.55),(6,.74,11.1)),
            ('EntranceSouthInfill',(-6,11.5,5.55),(.74,3,11.1)),
            ('EntranceNorthInfill',(-6,20.5,5.55),(.74,3,11.1)),
            ('EntranceHeader',(-6,16,8.35),(.74,6,5.5))):
        path='/Warehouse/Architecture/'+name
        # Remove only the runtime cube spec before replacing it with a model.
        stage.RemovePrim(path)
        parent=UsdGeom.Xform.Define(stage,path)
        panel=stage.DefinePrim(path+'/Panel')
        panel.GetReferences().AddInternalReference(template)
        if 'Infill' in name or name=='EntranceHeader':
            UsdGeom.XformCommonAPI(parent).SetRotate(Gf.Vec3f(0,0,-90))
        elif name=='WestExtensionNorth':
            UsdGeom.XformCommonAPI(parent).SetRotate(Gf.Vec3f(0,0,180))
        cache=UsdGeom.BBoxCache(Usd.TimeCode.Default(),['default','render'])
        bounds=cache.ComputeWorldBound(panel).ComputeAlignedRange()
        dims=bounds.GetSize();mid=bounds.GetMidpoint()
        # Work in world axes even for the rotated west-facing panel.
        rotation=UsdGeom.Xformable(parent).GetLocalTransformation()
        factors=Gf.Vec3d(*(size[i]/dims[i] for i in range(3)))
        scale=Gf.Matrix4d().SetScale(factors)
        shift=Gf.Matrix4d().SetTranslate(Gf.Vec3d(*center)-Gf.Vec3d(*(mid[i]*factors[i] for i in range(3))))
        UsdGeom.Xformable(parent).MakeMatrixXform().Set(rotation*scale*shift)
    data['continuousWestPanels']=2;stage.GetRootLayer().customLayerData=data
