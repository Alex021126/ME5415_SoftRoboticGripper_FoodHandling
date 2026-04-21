from pathlib import Path
import os

import Sofa.Core


ROOT_DIR = Path(__file__).resolve().parents[1]
MESH_DIR = ROOT_DIR / "meshes"
SOFA_ROOT_DIR = Path(os.environ.get("SOFA_ROOT", ROOT_DIR / "SOFA_v25.12.00_MacOS"))
SOFA_SHARE_DIR = SOFA_ROOT_DIR / "share" / "sofa"
ADD_MODEL_DIR = ROOT_DIR / "add_model"

YOUNG_MODULUS = 80e6
POISSON_RATIO = 0.45
DENSITY = 1100.0

DT = 0.02
FRICTION_COEFF = 0.8

LEFT_BOUNDS = {
    "x": (-0.5, 12.5),
    "y": (-0.5, 17.5),
    "z": (-0.5, 37.5),
}
RIGHT_BOUNDS = {
    "x": (-0.5, 12.5),
    "y": (-0.5, 13.5),
    "z": (-0.5, 36.5),
}

TARGET_CENTER_X = 0.0
TARGET_CENTER_Z = 0
TARGET_GAP_Y = 28.0
OBJECT_CENTER_Y = 10
RIGHT_EXTRA_OFFSET_Y = -12

LEFT_TRANSLATION = [
    TARGET_CENTER_X - 0.5 * (LEFT_BOUNDS["x"][0] + LEFT_BOUNDS["x"][1]),
    0.5 * TARGET_GAP_Y - LEFT_BOUNDS["y"][0],
    TARGET_CENTER_Z - 0.5 * (LEFT_BOUNDS["z"][0] + LEFT_BOUNDS["z"][1]),
]
RIGHT_TRANSLATION = [
    TARGET_CENTER_X - 0.5 * (RIGHT_BOUNDS["x"][0] + RIGHT_BOUNDS["x"][1]),
    0.5 * TARGET_GAP_Y - RIGHT_BOUNDS["y"][1] + RIGHT_EXTRA_OFFSET_Y,
    TARGET_CENTER_Z - 0.5 * (RIGHT_BOUNDS["z"][0] + RIGHT_BOUNDS["z"][1]),
]
OBJECT_POSE = [TARGET_CENTER_X, OBJECT_CENTER_Y, TARGET_CENTER_Z, 0.0, 0.0, 0.0, 1.0]
EGG_SIZE_X = 95.53185
EGG_SIZE_Y = 91.07652
EGG_SIZE_Z = 8.0
EGG_TARGET_MAX_SIZE = 22.0
EGG_SCALE = EGG_TARGET_MAX_SIZE / max(EGG_SIZE_X, EGG_SIZE_Y, EGG_SIZE_Z)
EGG_VISUAL_SCALE = [7.5, 7.5, 11.0]
EGG_COLLISION_RADIUS = 7.5
DISABLE_APPROACH_FOR_DEBUG = True
PRINT_CABLE_DEBUG = False
APPROACH_INCREMENT = 0.4
APPROACH_STEPS = 25
APPROACH_MARGIN = 0.3
LEFT_APPROACH_OFFSET = -4.0
RIGHT_APPROACH_OFFSET = 0.0
SETTLE_STEPS = 0
CABLE_INCREMENT = 0.3
CABLE_MAX_DISPLACEMENT = 16
LEFT_CABLE_X_SHIFT = 3.5
RIGHT_CABLE_X_SHIFT = 3.5
LEFT_CABLE_Y = 6.5-4
RIGHT_CABLE_Y = 13.0


def translated_box(box, translation):
    return [
        box[0] + translation[0],
        box[1] + translation[1],
        box[2] + translation[2],
        box[3] + translation[0],
        box[4] + translation[1],
        box[5] + translation[2],
    ]


def rigid_pose(translation):
    return [translation[0], translation[1], translation[2], 0.0, 0.0, 0.0, 1.0]


class GripperClosingController(Sofa.Core.Controller):
    def __init__(self, *args, left_finger, right_finger, left_cable, right_cable, **kwargs):
        super().__init__(*args, **kwargs)
        self.left_dofs = left_finger.getObject("dofs")
        self.right_dofs = right_finger.getObject("dofs")
        self.left_cable_mo = left_finger.getChild("actuation").getObject("cableMO")
        self.right_cable_mo = right_finger.getChild("actuation").getObject("cableMO")
        self.left_cable = left_cable
        self.right_cable = right_cable
        self.displacement = 0.0
        self.step = 0
        self.settle_step = 0
        self.last_debug_displacement = -1.0
        self.left_stop_logged = False
        self.right_stop_logged = False
        self.grasp_logged = False
        self.settle_logged = False

    def _translate_whole_finger(self, dofs, cable_mo, cable_constraint, dy):
        with dofs.position.writeable() as positions:
            positions[:, 1] += dy
        with dofs.rest_position.writeable() as rest_positions:
            rest_positions[:, 1] += dy
        pull_point = list(cable_constraint.pullPoint.value)
        pull_point[1] += dy
        cable_constraint.pullPoint.value = pull_point

    def _y_bounds(self, dofs):
        positions = dofs.position.array()
        return positions[:, 1].min(), positions[:, 1].max()

    def onAnimateBeginEvent(self, _event):
        if not DISABLE_APPROACH_FOR_DEBUG and self.step < APPROACH_STEPS:
            target_top = OBJECT_CENTER_Y + EGG_COLLISION_RADIUS
            left_min_y, _ = self._y_bounds(self.left_dofs)
            left_gap = (left_min_y - LEFT_APPROACH_OFFSET) - target_top
            can_move_pair = left_gap > (APPROACH_MARGIN + APPROACH_INCREMENT)

            if can_move_pair:
                self._translate_whole_finger(self.left_dofs, self.left_cable_mo, self.left_cable, -APPROACH_INCREMENT)
                self._translate_whole_finger(self.right_dofs, self.right_cable_mo, self.right_cable, APPROACH_INCREMENT)
            else:
                if not self.left_stop_logged:
                    print(
                        f"[closingController] left approach stop at step={self.step} "
                        f"left_min_y={left_min_y:.3f} target_top={target_top:.3f}"
                    )
                    self.left_stop_logged = True
                if not self.right_stop_logged:
                    print(f"[closingController] right approach stop coupled to left at step={self.step}")
                    self.right_stop_logged = True

            self.step += 1
            if (not can_move_pair) or self.step == APPROACH_STEPS:
                print(f"[closingController] switching phase: approach -> settle at step={self.step} settleSteps={SETTLE_STEPS}")
                self.settle_logged = True
                self.step = APPROACH_STEPS
            return

        if self.settle_step < SETTLE_STEPS:
            if not self.settle_logged:
                print(
                    f"[closingController] switching phase: approach -> settle at step={self.step} "
                    f"settleSteps={SETTLE_STEPS}"
                )
                self.settle_logged = True
            self.settle_step += 1
            return

        if self.displacement < CABLE_MAX_DISPLACEMENT:
            if not self.grasp_logged:
                print(
                    f"[closingController] switching phase: settle -> grasp at step={self.step} "
                    f"settleStep={self.settle_step}"
                )
                self.grasp_logged = True
            self.displacement = min(CABLE_MAX_DISPLACEMENT, self.displacement + CABLE_INCREMENT)
            self.left_cable.value = [self.displacement]
            self.right_cable.value = [self.displacement]
            if PRINT_CABLE_DEBUG and self.displacement - self.last_debug_displacement >= 1.0:
                print(
                    f"[closingController] left={self.left_cable.value.value[0]:.2f} "
                    f"right={self.right_cable.value.value[0]:.2f}"
                )
                self.last_debug_displacement = self.displacement


def add_required_plugins(root):
    root.addObject(
        "RequiredPlugin",
        pluginName=[
            "SoftRobots",
            "MultiThreading",
            "Sofa.Component.AnimationLoop",
            "Sofa.Component.Collision.Detection.Algorithm",
            "Sofa.Component.Collision.Detection.Intersection",
            "Sofa.Component.Collision.Geometry",
            "Sofa.Component.Collision.Response.Contact",
            "Sofa.Component.Constraint.Lagrangian.Correction",
            "Sofa.Component.Constraint.Lagrangian.Solver",
            "Sofa.Component.Constraint.Projective",
            "Sofa.Component.Engine.Select",
            "Sofa.Component.IO.Mesh",
            "Sofa.Component.LinearSolver.Direct",
            "Sofa.Component.Mass",
            "Sofa.Component.Mapping.Linear",
            "Sofa.Component.Mapping.NonLinear",
            "Sofa.Component.ODESolver.Backward",
            "Sofa.Component.Setting",
            "Sofa.Component.SolidMechanics.FEM.Elastic",
            "Sofa.Component.SolidMechanics.Spring",
            "Sofa.Component.StateContainer",
            "Sofa.Component.Topology.Container.Constant",
            "Sofa.Component.Topology.Container.Dynamic",
            "Sofa.Component.Topology.Mapping",
            "Sofa.Component.Visual",
            "Sofa.GL.Component.Rendering3D",
        ],
    )


def add_visual_from_surface(parent, filename, color, translation=None):
    visual = parent.addChild("visual")
    loader_kwargs = {"name": "loader", "filename": str(filename)}
    if translation is not None:
        loader_kwargs["translation"] = translation
    visual.addObject("MeshSTLLoader", **loader_kwargs)
    visual.addObject("OglModel", src="@loader", color=color)
    visual.addObject("BarycentricMapping")
    return visual


def add_finger_collision(parent):
    collision = parent.addChild("collision")
    collision.addObject("TriangleSetTopologyContainer", name="surfaceTopo")
    collision.addObject("TriangleSetTopologyModifier")
    collision.addObject("Tetra2TriangleTopologicalMapping", input="@../container", output="@surfaceTopo")
    collision.addObject("MechanicalObject", name="surfaceDOFs", template="Vec3d", rest_position="@../dofs.rest_position")
    collision.addObject("TriangleCollisionModel", group=1, selfCollision=False)
    collision.addObject("LineCollisionModel", group=1, selfCollision=False)
    collision.addObject("PointCollisionModel", group=1, selfCollision=False)
    collision.addObject("IdentityMapping")
    return collision


def add_cable(parent, points, pull_point):
    cable = parent.addChild("actuation")
    cable.addObject("MechanicalObject", name="cableMO", position=points)
    cable_constraint = cable.addObject(
        "CableConstraint",
        name="cableConstraint",
        indices=list(range(len(points))),
        pullPoint=pull_point,
        valueType="displacement",
        minForce=0.0,
    )
    cable.addObject("BarycentricMapping")
    return cable_constraint


def add_soft_finger(parent, name, volume_mesh, surface_mesh, translation):
    finger = parent.addChild(name)
    finger.addObject("EulerImplicitSolver", firstOrder=True, rayleighMass=0.02, rayleighStiffness=0.02)
    finger.addObject("SparseLDLSolver", template="CompressedRowSparseMatrixMat3x3d")
    finger.addObject("MeshGmshLoader", name="loader", filename=str(volume_mesh))
    finger.addObject("TetrahedronSetTopologyContainer", name="container", src="@loader")
    finger.addObject("TetrahedronSetTopologyModifier")
    finger.addObject("TetrahedronSetGeometryAlgorithms")
    finger.addObject("MechanicalObject", name="dofs", template="Vec3d", translation=translation)
    finger.addObject("MeshMatrixMass", massDensity=DENSITY)
    finger.addObject(
        "ParallelTetrahedronFEMForceField",
        name="fem",
        template="Vec3d",
        method="large",
        youngModulus=YOUNG_MODULUS,
        poissonRatio=POISSON_RATIO,
    )

    if "left" in name.lower():
        base_box_local = [-2.0, -1.0, -1.0, 14.5, 4.0, 8.0]
    else:
        # The original right-hand mesh has its mounting/base end on the opposite side in local Y.
        base_box_local = [-2.0, 9.0, -1.0, 14.5, 14.5, 8.0]
    base_box = translated_box(base_box_local, translation)
    finger.addObject("BoxROI", name="baseROI", box=base_box, drawBoxes=False)
    finger.addObject(
        "RestShapeSpringsForceField",
        points="@baseROI.indices",
        stiffness=1e12,
        angularStiffness=1e12,
    )
    finger.addObject("GenericConstraintCorrection")

    is_left = "left" in name.lower()
    cable_x_shift = LEFT_CABLE_X_SHIFT if is_left else RIGHT_CABLE_X_SHIFT
    cable_y = LEFT_CABLE_Y if is_left else RIGHT_CABLE_Y
    cable_points = [
        [2.0 + cable_x_shift, cable_y, 7.0],
        [2.0 + cable_x_shift, cable_y, 13.0],
        [2.0 + cable_x_shift, cable_y, 19.0],
        [2.0 + cable_x_shift, cable_y, 25.0],
        [2.0 + cable_x_shift, cable_y, 31.0],
        [2.0 + cable_x_shift, cable_y - 0.5, 35.5],
    ]
    cable_points = [
        [p[0] + translation[0], p[1] + translation[1], p[2] + translation[2]] for p in cable_points
    ]
    pull_point = [2.0 + cable_x_shift + translation[0], cable_y + translation[1], -8.0 + translation[2]]
    cable_constraint = add_cable(finger, cable_points, pull_point)

    add_finger_collision(finger)
    add_visual_from_surface(finger, surface_mesh, color=[0.10, 0.55, 0.95, 1.0], translation=translation)
    return finger, cable_constraint


def add_rigid_egg(parent, name, pose, total_mass=0.07):
    egg = parent.addChild(name)
    egg.addObject("MechanicalObject", name="dofs", template="Rigid3d", position=pose)
    egg.addObject("UniformMass", totalMass=total_mass)
    egg.addObject("FixedProjectiveConstraint", indices=[0])

    collision = egg.addChild("collision")
    collision.addObject("MechanicalObject", name="collisionMO", position=[[0.0, 0.0, 0.0]])
    collision.addObject("SphereCollisionModel", radius=EGG_COLLISION_RADIUS, group=2)
    collision.addObject("RigidMapping")

    visual = egg.addChild("visual")
    visual.addObject(
        "MeshOBJLoader",
        name="loader",
        filename=str(SOFA_SHARE_DIR / "mesh" / "sphere.obj"),
        scale3d=EGG_VISUAL_SCALE,
    )
    visual.addObject("OglModel", src="@loader", color=[0.95, 0.92, 0.82, 1.0])
    visual.addObject("RigidMapping")
    return egg


def createScene(root):
    root.dt = DT
    root.gravity = [0.0, 0.0, 0.0]

    add_required_plugins(root)

    root.addObject(
        "VisualStyle",
        displayFlags="showVisualModels hideBehaviorModels hideBoundingCollisionModels hideForceFields",
    )
    root.addObject("BackgroundSetting", color=[1.0, 1.0, 1.0, 1.0])
    root.addObject(
        "InteractiveCamera",
        name="camera",
        position=[210.0, -5.0, 110.0],
        orientation=[-0.7071068, 0.0, 0.0, 0.7071068],
        lookAt=[0.0, -5.0, 95.0],
        zNear=1.0,
        zFar=500.0,
    )

    root.addObject("FreeMotionAnimationLoop")
    root.addObject("DefaultVisualManagerLoop")
    root.addObject("BlockGaussSeidelConstraintSolver", tolerance=5e-4, maxIterations=80)
    root.addObject("CollisionPipeline")
    root.addObject("ParallelBruteForceBroadPhase")
    root.addObject("ParallelBVHNarrowPhase")
    root.addObject("LocalMinDistance", alarmDistance=1.0, contactDistance=0.3, angleCone=0.05)
    root.addObject("CollisionResponse", response="FrictionContactConstraint", responseParams=f"mu={FRICTION_COEFF}")

    simulation = root.addChild("simulation")

    left_finger, left_cable = add_soft_finger(
        simulation,
        "leftFinger",
        MESH_DIR / "left_finger_ascii.msh",
        MESH_DIR / "left_finger_repaired.stl",
        LEFT_TRANSLATION,
    )
    right_finger, right_cable = add_soft_finger(
        simulation,
        "rightFinger",
        MESH_DIR / "right_finger_ascii.msh",
        MESH_DIR / "right_finger_repaired.stl",
        RIGHT_TRANSLATION,
    )

    add_rigid_egg(simulation, "egg", OBJECT_POSE, total_mass=0.07)

    root.addObject(
        GripperClosingController(
            name="closingController",
            left_finger=left_finger,
            right_finger=right_finger,
            left_cable=left_cable,
            right_cable=right_cable,
        )
    )

    return root
