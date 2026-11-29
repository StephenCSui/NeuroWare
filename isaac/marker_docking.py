"""ArUco marker-based final-docking detection.

Context: this project's actual ranging is PhysX-raycast-based (see
depth_cameras.py), not camera-based -- rendered depth images were found
unreliable for this scene. But shelf_transfer_task.py's final approach to
a pickup object still used a privileged query (query_prim_odom_xy reading
the object's real USD world transform directly) instead of anything a
real robot could actually perceive. A real AGV/AMR doesn't get that --
this module closes that specific gap using a real, narrower technique:
camera-based fiducial marker detection, the same way real fleets do
final-centimeter docking alignment (LiDAR/raycast gets the robot close,
vision gets the last-mile precision). It intentionally does NOT touch
ranging/obstacle avoidance at all.

Detection runs on the front (bearing 0) camera in depth_cameras.py's
rig (DETECTION_CAMERA_NAME), the only one with RGB capture + higher
resolution enabled. The other 3 cameras are untouched by this module.

Each known payload object gets a small textured plane, a real printed-
marker-style ArUco tag, mounted on BOTH its +Y and -Y faces (not just
one) -- this project's approach direction varies (the robot can arrive
at a pickup object from either side depending on where it started, see
shelf_transfer_task.py's approach_direction), so a single-sided marker
would go undetected on the other approach. Marker size is capped to what
each object's own real geometry can actually fit (queried live via
UsdGeom.BBoxCache, not guessed) -- some objects here have thin faces
(e.g. /Cube_01: 0.03m half-extent in Z), well under a real ArUco tag's
usual size, which is why this only claims to work at close range (the
final approach leg), not long range.
"""
import math
import os

import cv2
import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdShade

ARUCO_DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
ARUCO_PARAMS = cv2.aruco.DetectorParameters()
ARUCO_DETECTOR = cv2.aruco.ArucoDetector(ARUCO_DICT, ARUCO_PARAMS)

MARKER_MAX_SIZE_M = 0.08  # upper bound on printed-marker side length --
                             # actual size per object is min(this, 80% of
                             # the real limiting face dimension)
MARKER_TEXTURE_PX = 256
MARKER_QUIET_ZONE_PX = 32  # white border, matches a real printed tag's
                             # required quiet zone -- ArUco detection
                             # degrades without it
MARKER_TEXTURE_DIR = "/tmp/neuroware_aruco_markers"

# One fixed marker ID per known payload object, so detection can tell
# which object's marker it's actually looking at (not needed today --
# only one object is ever carried at a time -- but cheap to keep
# distinct rather than colliding all objects onto id 0).
PAYLOAD_MARKER_IDS = {
    "/Cube": 0,
    "/Cube_01": 1,
    "/Cube_02": 2,
    "/Cylinder": 3,
}


def _generate_marker_png(marker_id):
    os.makedirs(MARKER_TEXTURE_DIR, exist_ok=True)
    path = f"{MARKER_TEXTURE_DIR}/aruco_{marker_id}.png"
    img = cv2.aruco.generateImageMarker(ARUCO_DICT, marker_id, MARKER_TEXTURE_PX)
    bordered = cv2.copyMakeBorder(
        img, MARKER_QUIET_ZONE_PX, MARKER_QUIET_ZONE_PX, MARKER_QUIET_ZONE_PX, MARKER_QUIET_ZONE_PX,
        cv2.BORDER_CONSTANT, value=255)
    cv2.imwrite(path, bordered)
    return path


def _add_marker_face(stage, object_prim_path, marker_id, png_path, half, center, face_sign):
    """One marker plane on the object's +Y or -Y face (face_sign=+-1)."""
    size = min(MARKER_MAX_SIZE_M, 2 * min(half[0], half[2]) * 0.8)
    if size <= 0.005:
        print(f"[marker_docking] WARNING: {object_prim_path} too small for a usable marker "
              f"(limiting half-dim {min(half[0], half[2]):.4f}m) -- skipping")
        return None

    suffix = "Pos" if face_sign > 0 else "Neg"
    mesh_path = f"{object_prim_path}/ArucoMarker{suffix}"
    plane = UsdGeom.Mesh.Define(stage, mesh_path)
    hs = size / 2.0
    # Mesh built in the local XZ plane (matches a Y-facing normal after
    # the +-90deg X rotation below), centered at the object's own center
    # in X/Z, offset out to the +-Y face in Y.
    pts = [Gf.Vec3f(-hs, 0, -hs), Gf.Vec3f(hs, 0, -hs), Gf.Vec3f(hs, 0, hs), Gf.Vec3f(-hs, 0, hs)]
    plane.CreatePointsAttr(pts)
    plane.CreateFaceVertexCountsAttr([4])
    plane.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
    plane.CreateExtentAttr([(-hs, 0, -hs), (hs, 0, hs)])
    plane.CreateDoubleSidedAttr(True)
    st = plane.CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.varying)
    st.Set([(0, 0), (1, 0), (1, 1), (0, 1)])

    pos = Gf.Vec3d(center[0], center[1] + face_sign * (half[1] + 0.002), center[2])
    UsdGeom.Xformable(plane).AddTranslateOp().Set(pos)

    mat_path = f"{object_prim_path}/ArucoMarkerMaterial{suffix}"
    material = UsdShade.Material.Define(stage, mat_path)
    shader = UsdShade.Shader.Define(stage, f"{mat_path}/Shader")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.9)
    reader = UsdShade.Shader.Define(stage, f"{mat_path}/StReader")
    reader.CreateIdAttr("UsdPrimvarReader_float2")
    reader.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
    tex = UsdShade.Shader.Define(stage, f"{mat_path}/Texture")
    tex.CreateIdAttr("UsdUVTexture")
    tex.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(png_path)
    tex.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set("clamp")
    tex.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set("clamp")
    tex.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(reader.ConnectableAPI(), "result")
    tex.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(tex.ConnectableAPI(), "rgb")
    material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    UsdShade.MaterialBindingAPI.Apply(plane.GetPrim()).Bind(material)

    return mesh_path, size


def add_marker_planes(stage, object_prim_path, marker_id):
    """Tags one payload object with ArUco marker planes on both its +Y
    and -Y faces (see module docstring for why both). Best-effort --
    logs and returns None on any failure rather than raising, matching
    every other speculative scene-mutation helper in this project."""
    try:
        prim = stage.GetPrimAtPath(object_prim_path)
        if not prim.IsValid():
            print(f"[marker_docking] WARNING: {object_prim_path} not found -- skipping marker")
            return None
        bbox_cache = UsdGeom.BBoxCache(0, [UsdGeom.Tokens.default_])
        local_range = bbox_cache.ComputeLocalBound(prim).ComputeAlignedRange()
        lo, hi = local_range.GetMin(), local_range.GetMax()
        half = [(hi[i] - lo[i]) / 2.0 for i in range(3)]
        center = [(hi[i] + lo[i]) / 2.0 for i in range(3)]

        png_path = _generate_marker_png(marker_id)
        results = []
        for face_sign in (1.0, -1.0):
            r = _add_marker_face(stage, object_prim_path, marker_id, png_path, half, center, face_sign)
            if r:
                results.append(r)
        if results:
            print(f"[marker_docking] tagged {object_prim_path} with marker id={marker_id} "
                  f"size={results[0][1]:.4f}m ({len(results)} face(s))")
        return results or None
    except Exception as e:
        print(f"[marker_docking] WARNING: add_marker_planes({object_prim_path}) failed ({e}) -- skipping")
        return None


def add_markers_for_known_payloads(stage):
    """Tags every payload object this scene actually has (skips any
    that don't exist in this particular USD, e.g. a single-robot test
    scene without /Cube_01)."""
    for prim_path, marker_id in PAYLOAD_MARKER_IDS.items():
        add_marker_planes(stage, prim_path, marker_id)


def _camera_intrinsics(camera):
    return np.array(camera.get_intrinsics_matrix(), dtype=np.float64)


def detect_marker_pose(camera, expected_marker_id, marker_size_m):
    """Captures the current RGB frame from `camera` and looks for
    `expected_marker_id`. Returns (range_m, bearing_rad) in the CAMERA's
    own frame (bearing: 0 = camera forward, +ve = counterclockwise,
    matching depth_cameras.py's convention) if found, else None.

    Deliberately returns only range+bearing, not a full 6DOF pose --
    this project's docking only needs a 2D odom-frame target point, same
    as everything else in shelf_transfer_task.py/depth_cameras.py."""
    try:
        frame = camera.get_rgba()
        if frame is None or frame.size == 0:
            return None
        bgr = cv2.cvtColor(frame[:, :, :3], cv2.COLOR_RGB2BGR)
        corners, ids, _ = ARUCO_DETECTOR.detectMarkers(bgr)
        if ids is None:
            return None
        ids = ids.flatten()
        if expected_marker_id not in ids:
            return None
        idx = list(ids).index(expected_marker_id)

        camera_matrix = _camera_intrinsics(camera)
        half = marker_size_m / 2.0
        obj_pts = np.array([
            [-half, half, 0], [half, half, 0], [half, -half, 0], [-half, -half, 0],
        ], dtype=np.float64)
        img_pts = corners[idx].reshape(4, 2).astype(np.float64)
        ok, rvec, tvec = cv2.solvePnP(obj_pts, img_pts, camera_matrix, None)
        if not ok:
            return None

        # tvec is the marker's position in the camera's own optical
        # frame (Z forward, X right, Y down -- standard OpenCV/USD
        # camera convention). Project to the camera's local XY ground
        # plane for a range+bearing consistent with depth_cameras.py's
        # body-angle convention (0 = forward, +ve = counterclockwise).
        cam_x, cam_z = float(tvec[0]), float(tvec[2])
        range_m = math.hypot(cam_x, cam_z)
        bearing_rad = math.atan2(-cam_x, cam_z)
        return range_m, bearing_rad
    except Exception as e:
        print(f"[marker_docking] WARNING: detect_marker_pose failed ({e})")
        return None
