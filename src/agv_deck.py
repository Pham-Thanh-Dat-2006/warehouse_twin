"""Arm-free cargo carrier, with normalized payload dimensions for the AGV fleet."""
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

ARM_MOUNT = (-.26, -.055, .43)
STOW_DEGREES = (0., -90., 150., 30., 90., 0.)
ARM_JOINTS = ('shoulder_pan', 'shoulder_lift', 'elbow', 'wrist_1', 'wrist_2', 'wrist_3')
CARGO_POSITION = (0., 0., .40)
CARGO_SCALE = (.80, .64, .65)


def joint_frame(joint, side):
    prim = joint.GetPrim()
    q = prim.GetAttribute('physics:localRot'+side).Get()
    position = prim.GetAttribute('physics:localPos'+side).Get()
    matrix = Gf.Matrix4d().SetRotate(Gf.Quatd(q.GetReal(), Gf.Vec3d(q.GetImaginary())))
    matrix.SetTranslateOnly(Gf.Vec3d(position))
    return matrix


def configure_stowed_arm(stage, robot_id):
    """Author a consistent articulation pose, joint state and drive target.

    All body poses derive from the USD joint frames. Moving only the rendered
    links would let PhysX snap the arm back to its old pose on Play.
    """
    root = f'/Warehouse/Robots/Ridgeback_{robot_id:02d}/ridgeback'
    base = stage.GetPrimAtPath(root+'/base_link')
    if not base:
        raise ValueError('Missing AGV: '+root)
    joints = {p.GetName(): UsdPhysics.RevoluteJoint(p)
              for p in Usd.PrimRange(stage.GetPrimAtPath(root))
              if p.IsA(UsdPhysics.RevoluteJoint) and p.GetName().startswith('ur_arm_')}
    cache = UsdGeom.XformCache()
    world = {base.GetPath(): cache.GetLocalToWorldTransform(base)}
    for index, (name, angle) in enumerate(zip(ARM_JOINTS, STOW_DEGREES)):
        joint = joints['ur_arm_'+name+'_joint']
        if index == 0:
            joint.CreateLocalPos0Attr(Gf.Vec3f(*ARM_MOUNT))
        parent = joint.GetBody0Rel().GetTargets()[0]
        child = joint.GetBody1Rel().GetTargets()[0]
        axis = {'X': (1, 0, 0), 'Y': (0, 1, 0), 'Z': (0, 0, 1)}[joint.GetAxisAttr().Get()]
        rotation = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(*axis), angle))
        world[child] = joint_frame(joint, '1').GetInverse()*rotation*joint_frame(joint, '0')*world[parent]
        body = stage.GetPrimAtPath(child)
        body_parent = cache.GetLocalToWorldTransform(body.GetParent())
        UsdGeom.Xformable(body).MakeMatrixXform().Set(world[child]*body_parent.GetInverse())
        body.GetAttribute('physics:velocity').Set(Gf.Vec3f(0))
        body.GetAttribute('physics:angularVelocity').Set(Gf.Vec3f(0))
        prim = joint.GetPrim()
        prim.CreateAttribute('state:angular:physics:position', Sdf.ValueTypeNames.Float).Set(angle)
        prim.CreateAttribute('state:angular:physics:velocity', Sdf.ValueTypeNames.Float).Set(0.)
        drive = UsdPhysics.DriveAPI.Apply(prim, 'angular')
        drive.CreateTargetPositionAttr(angle)
        drive.CreateTargetVelocityAttr(0.)
        drive.CreateStiffnessAttr(4000.)
        drive.CreateDampingAttr(200.)

    # A short rear pedestal supports the raised arm. The front shelf is above
    # the LiDAR plane, with its support on the far side of the cargo platform.
    deck = root+'/base_link/TransportDeck'
    UsdGeom.Xform.Define(stage, deck)
    pedestal = UsdGeom.Cylinder.Define(stage, deck+'/ArmPedestal')
    pedestal.CreateRadiusAttr(.075)
    pedestal.CreateHeightAttr(.064)
    UsdGeom.XformCommonAPI(pedestal).SetTranslate(Gf.Vec3d(ARM_MOUNT[0], ARM_MOUNT[1], .333))
    pedestal.CreateDisplayColorAttr([Gf.Vec3f(.18, .21, .25)])
    for name, center, size in (
            ('CargoShelf', (.24, 0., .3725), (.40, .40, .015)),
            ('ShelfRail', (.14, .24, .37), (.60, .08, .02)),
            ('ShelfSupport', (-.14, .24, .3305), (.045, .045, .059))):
        cube = UsdGeom.Cube.Define(stage, deck+'/'+name)
        cube.CreateSizeAttr(1.)
        cube.CreateDisplayColorAttr([Gf.Vec3f(.24, .28, .33)])
        xf = UsdGeom.XformCommonAPI(cube)
        xf.SetTranslate(Gf.Vec3d(*center))
        xf.SetScale(Gf.Vec3f(*size))
    return world


def configure_deck(stage, robot_id, keep_arm=False):
    """Remove UR5 links AND joints; preserve the chassis drive and LiDAR.

    Deactivation removes the arm from PhysX as well as rendering. Merely
    hiding its meshes would leave invisible bodies and articulation DOFs.
    """
    if keep_arm:return configure_stowed_arm(stage, robot_id)
    root=f'/Warehouse/Robots/Ridgeback_{robot_id:02d}/ridgeback'
    robot=stage.GetPrimAtPath(root)
    if not robot:raise ValueError('Missing AGV: '+root)
    remove=[p for p in Usd.PrimRange(robot) if p.GetName().startswith('ur_arm_')]
    for prim in reversed(remove):prim.SetActive(False)
    deck=root+'/base_link/TransportDeck'
    UsdGeom.Xform.Define(stage,deck)
    for name in ('ArmPedestal','ShelfRail','ShelfSupport'):
        prim=stage.GetPrimAtPath(deck+'/'+name)
        if prim:prim.SetActive(False)
    shelf=UsdGeom.Cube.Define(stage,deck+'/CargoShelf')
    shelf.CreateSizeAttr(1.)
    shelf.CreateDisplayColorAttr([Gf.Vec3f(.24,.28,.33)])
    transform=UsdGeom.XformCommonAPI(shelf)
    transform.SetTranslate(Gf.Vec3d(0,0,.38))
    transform.SetScale(Gf.Vec3f(.86,.70,.03))
    from agv_appearance import decorate_agv
    decorate_agv(stage,robot_id)
    return {}


def configure_payload(stage, path, asset):
    """Normalize the referenced carton to metres and seat its bottom on the deck."""
    payload=UsdGeom.Xform.Define(stage,path)
    child=UsdGeom.Xform.Define(stage,path+'/Units')
    UsdGeom.XformCommonAPI(child).SetScale(Gf.Vec3f(.01,.01,.01))
    child.GetPrim().GetReferences().AddReference(asset)
    bounds=UsdGeom.BBoxCache(Usd.TimeCode.Default(),['default','render'])
    box=bounds.ComputeRelativeBound(child.GetPrim(),payload.GetPrim()).ComputeAlignedRange()
    size=box.GetSize();mid=box.GetMidpoint()
    if box.IsEmpty() or min(size)<=0:raise ValueError('Invalid payload bounds: '+asset)
    scale=Gf.Vec3f(*(CARGO_SCALE[i]/size[i] for i in range(3)))
    position=Gf.Vec3d(CARGO_POSITION[0]-mid[0]*scale[0],
                      CARGO_POSITION[1]-mid[1]*scale[1],
                      CARGO_POSITION[2]-box.GetMin()[2]*scale[2])
    xf=UsdGeom.XformCommonAPI(payload)
    xf.SetTranslate(position);xf.SetScale(scale)
    for prim in Usd.PrimRange(payload.GetPrim()):
        if prim.HasAPI(UsdPhysics.CollisionAPI):UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr(False)
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):UsdPhysics.RigidBodyAPI(prim).CreateRigidBodyEnabledAttr(False)
    from agv_appearance import decorate_payload
    decorate_payload(stage,payload)
    payload.CreateVisibilityAttr('invisible')
    return payload
