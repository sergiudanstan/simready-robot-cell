#!/usr/bin/env python3
"""Convert curated NVIDIA SimReady USD assets + UR5e meshes into web-optimized assets/cell.glb and assets/layout.json."""

import io
import json
import math
from pathlib import Path

import numpy as np
from PIL import Image
from pxr import Gf, Usd, UsdGeom, UsdShade
import trimesh
from trimesh.visual.material import PBRMaterial

REPO_DIR = Path(__file__).resolve().parent.parent
SIMREADY_DIR = REPO_DIR / "raw_usd" / "simready"
UR5E_ASSETS_DIR = REPO_DIR / "raw_usd" / "ur5e" / "universal_robots_ur5e" / "assets"
OUT_DIR = REPO_DIR / "assets"
OUT_DIR.mkdir(parents=True, exist_ok=True)

# Right-handed rotation: USD (+X, +Y, +Z_up) -> Three.js (+X, +Y_up, +Z_front)
USD_TO_THREE = np.array(
    [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, -1.0, 0.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ],
    dtype=np.float64,
)


def make_mat(name: str, rgba, metallic: float = 0.0, roughness: float = 0.55, emissive=None) -> PBRMaterial:
    kw = dict(
        name=name,
        baseColorFactor=rgba,
        metallicFactor=float(metallic),
        roughnessFactor=float(roughness),
    )
    if emissive is not None:
        kw["emissiveFactor"] = emissive
    return PBRMaterial(**kw)


def vertical_cylinder(radius: float, height: float, center, mat: PBRMaterial, sections: int = 28) -> trimesh.Trimesh:
    """Create a cylinder aligned vertically along +Y (Three.js up-axis)."""
    m = trimesh.creation.cylinder(radius=radius, height=height, sections=sections)
    m.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2.0, [1, 0, 0]))
    m.apply_translation(center)
    m.visual = trimesh.visual.TextureVisuals(material=mat)
    return m


def load_resized_image(path: Path, max_dim: int = 256, mode: str = "RGB") -> Image.Image | None:
    if not path or not path.exists():
        return None
    try:
        img = Image.open(path).convert(mode)
        w, h = img.size
        if max(w, h) > max_dim:
            scale = max_dim / max(w, h)
            img = img.resize((max(1, int(w * scale)), max(1, int(h * scale))), Image.Resampling.LANCZOS)
        # Re-encode as compact JPEG in memory when RGB so glTF embeds small textures
        if mode == "RGB":
            buf = io.BytesIO()
            img.save(buf, format="JPEG", quality=78, optimize=True)
            buf.seek(0)
            img = Image.open(buf)
            img.load()
        return img
    except Exception:
        return None


def resolve_usd_asset_path(attr, usd_dir: Path) -> Path | None:
    if not attr:
        return None
    val = attr.Get()
    if val is None:
        return None
    rp = getattr(val, "resolvedPath", "") or ""
    if rp and Path(rp).exists():
        return Path(rp)
    raw = getattr(val, "path", str(val))
    raw = raw.replace("\\", "/")
    cand = (usd_dir / raw).resolve()
    if cand.exists():
        return cand
    # Search in Textures/ folder by filename
    fname = Path(raw).name
    tex_dir = usd_dir / "Textures"
    if tex_dir.exists():
        hit = tex_dir / fname
        if hit.exists():
            return hit
    return None


def extract_pbr_material(mat_prim, usd_dir: Path, tex_cache: dict, max_tex_dim: int = 256) -> PBRMaterial:
    if not mat_prim or not mat_prim.IsValid():
        return make_mat("default_gray", [0.65, 0.65, 0.65, 1.0], 0.1, 0.6)
    mname = mat_prim.GetName()
    if mname in tex_cache:
        return tex_cache[mname]

    base_color = [0.78, 0.78, 0.78, 1.0]
    metallic = 0.15
    roughness = 0.55
    albedo_path = None

    mat = UsdShade.Material(mat_prim)
    # 1. Inspect UsdPreviewSurface first
    surf_out = mat.GetSurfaceOutput()
    if surf_out and surf_out.HasConnectedSource():
        src_info = surf_out.GetConnectedSource()
        if src_info:
            shader = UsdShade.Shader(src_info[0].GetPrim())
            dc_in = shader.GetInput("diffuseColor")
            if dc_in:
                if dc_in.HasConnectedSource():
                    tsrc = dc_in.GetConnectedSource()
                    if tsrc:
                        tsh = UsdShade.Shader(tsrc[0].GetPrim())
                        albedo_path = resolve_usd_asset_path(tsh.GetInput("file"), usd_dir)
                else:
                    v = dc_in.Get()
                    if v is not None:
                        base_color = [float(v[0]), float(v[1]), float(v[2]), 1.0]
            m_in = shader.GetInput("metallic")
            if m_in and not m_in.HasConnectedSource() and m_in.Get() is not None:
                metallic = float(m_in.Get())
            r_in = shader.GetInput("roughness")
            if r_in and not r_in.HasConnectedSource() and r_in.Get() is not None:
                roughness = float(r_in.Get())

    # 2. Fallback to OmniPBR child shader if no albedo yet
    if albedo_path is None:
        for child in mat_prim.GetChildren():
            if not child.IsA(UsdShade.Shader):
                continue
            sh = UsdShade.Shader(child)
            dt = sh.GetInput("diffuse_texture")
            if dt and dt.Get():
                albedo_path = resolve_usd_asset_path(dt, usd_dir)
            tint = sh.GetInput("diffuse_color_constant")
            if tint and tint.Get() is not None and albedo_path is None:
                v = tint.Get()
                base_color = [float(v[0]), float(v[1]), float(v[2]), 1.0]
            mc = sh.GetInput("metallic_constant")
            if mc and mc.Get() is not None:
                metallic = float(mc.Get())
            rc = sh.GetInput("reflection_roughness_constant")
            if rc and rc.Get() is not None:
                roughness = float(rc.Get())

    # Heuristics from material naming when ORM map is omitted to keep GLB compact
    low = mname.lower()
    if "metal" in low or "aluminum" in low or "steel" in low or "chrome" in low:
        metallic = max(metallic, 0.65 if "painted" not in low else 0.25)
        roughness = 0.35 if "glossy" in low else 0.45
    elif "rubber" in low:
        metallic = 0.0
        roughness = 0.85
    elif "wood" in low or "pallet" in low:
        metallic = 0.0
        roughness = 0.78
    elif "plastic" in low:
        metallic = 0.0
        roughness = 0.48

    img = load_resized_image(albedo_path, max_dim=max_tex_dim, mode="RGB") if albedo_path else None
    if img is not None:
        pbr = PBRMaterial(
            name=mname,
            baseColorTexture=img,
            baseColorFactor=[1.0, 1.0, 1.0, 1.0],
            metallicFactor=metallic,
            roughnessFactor=roughness,
        )
    else:
        pbr = make_mat(mname, base_color, metallic=metallic, roughness=roughness)

    tex_cache[mname] = pbr
    return pbr


def triangulate_usd_faces(face_counts: np.ndarray, face_indices: np.ndarray, subset_face_ids=None):
    """Fan-triangulate USD polygon faces and return triangle vertex indices and face-varying indices."""
    offs = np.concatenate([[0], np.cumsum(face_counts)])
    if subset_face_ids is None:
        fids = range(len(face_counts))
    else:
        fids = subset_face_ids
    tri_v = []
    tri_fv = []
    for f in fids:
        c = int(face_counts[f])
        if c < 3:
            continue
        o = int(offs[f])
        v0 = int(face_indices[o])
        for k in range(1, c - 1):
            tri_v.append((v0, int(face_indices[o + k]), int(face_indices[o + k + 1])))
            tri_fv.append((o, o + k, o + k + 1))
    if not tri_v:
        return np.zeros((0, 3), dtype=np.int64), np.zeros((0, 3), dtype=np.int64)
    return np.asarray(tri_v, dtype=np.int64), np.asarray(tri_fv, dtype=np.int64)


def extract_uv_primvar(mesh_prim):
    pv_api = UsdGeom.PrimvarsAPI(mesh_prim)
    for name in ("st", "st0", "UVMap", "uv", "map1"):
        pv = pv_api.GetPrimvar(name)
        if pv and pv.HasValue():
            vals = pv.Get()
            if vals is not None and len(vals) > 0:
                idx = pv.GetIndices() if pv.IsIndexed() else None
                return np.asarray(vals, dtype=np.float32), (
                    np.asarray(idx, dtype=np.int64) if idx is not None else None
                ), pv.GetInterpolation()
    return None, None, None


def load_simready_meshes(asset_dir_name: str, max_tex_dim: int = 256) -> list[tuple[str, trimesh.Trimesh]]:
    """Load all visual meshes of a SimReady USD asset in Three.js (+Y up) coordinates, grouped by material."""
    asset_dir = SIMREADY_DIR / asset_dir_name / "simready_usd"
    usd_files = sorted(asset_dir.glob("*.usd*"))
    if not usd_files:
        raise FileNotFoundError(f"No root USD in {asset_dir}")
    stage = Usd.Stage.Open(str(usd_files[0]))
    mpu = float(UsdGeom.GetStageMetersPerUnit(stage) or 1.0)
    up_axis = UsdGeom.GetStageUpAxis(stage)
    xcache = UsdGeom.XformCache(Usd.TimeCode.Default())
    tex_cache = {}
    by_mat: dict[str, list[trimesh.Trimesh]] = {}
    mat_objs: dict[str, PBRMaterial] = {}

    for prim in stage.Traverse(Usd.TraverseInstanceProxies()):
        if not prim.IsA(UsdGeom.Mesh):
            continue
        # Skip hidden / collider-only meshes
        img_api = UsdGeom.Imageable(prim)
        if img_api.ComputeVisibility() == UsdGeom.Tokens.invisible:
            continue
        purpose = img_api.ComputePurpose()
        if purpose in (UsdGeom.Tokens.guide, UsdGeom.Tokens.proxy):
            continue

        umesh = UsdGeom.Mesh(prim)
        pts_raw = umesh.GetPointsAttr().Get()
        fvc_raw = umesh.GetFaceVertexCountsAttr().Get()
        fvi_raw = umesh.GetFaceVertexIndicesAttr().Get()
        if not pts_raw or not fvc_raw or not fvi_raw:
            continue

        pts = np.asarray(pts_raw, dtype=np.float64) * mpu
        xf = np.asarray(xcache.GetLocalToWorldTransform(prim), dtype=np.float64)
        # USD row-vector transform: p' = p @ R + t
        wpts = pts @ xf[:3, :3] + xf[3, :3] * mpu
        if up_axis == UsdGeom.Tokens.z:
            wpts = (wpts @ USD_TO_THREE[:3, :3].T)

        fvc = np.asarray(fvc_raw, dtype=np.int64)
        fvi = np.asarray(fvi_raw, dtype=np.int64)
        uv_vals, uv_idx, uv_interp = extract_uv_primvar(prim)

        # Build material-to-face-list partition
        subsets = UsdGeom.Subset.GetAllGeomSubsets(umesh)
        groups = []
        used_faces = np.zeros(len(fvc), dtype=bool)
        for ss in subsets:
            s_idx = ss.GetIndicesAttr().Get()
            if not s_idx:
                continue
            fids = np.asarray(s_idx, dtype=np.int64)
            fids = fids[(fids >= 0) & (fids < len(fvc))]
            if len(fids) == 0:
                continue
            used_faces[fids] = True
            mb = UsdShade.MaterialBindingAPI(ss.GetPrim()).ComputeBoundMaterial()[0]
            mat_prim = mb.GetPrim() if mb else None
            groups.append((mat_prim, fids))

        rem = np.nonzero(~used_faces)[0]
        if len(rem) > 0:
            mb = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()[0]
            mat_prim = mb.GetPrim() if mb else None
            groups.append((mat_prim, rem))

        for mat_prim, fids in groups:
            tri_v, tri_fv = triangulate_usd_faces(fvc, fvi, fids)
            if len(tri_v) == 0:
                continue
            pbr = extract_pbr_material(mat_prim, asset_dir, tex_cache, max_tex_dim=max_tex_dim)

            # Build compact mesh preserving UVs when present
            if uv_vals is not None and pbr.baseColorTexture is not None:
                if uv_interp == UsdGeom.Tokens.faceVarying:
                    fv_flat = tri_fv.reshape(-1)
                    if uv_idx is not None:
                        u_flat = uv_vals[uv_idx[fv_flat]]
                    else:
                        u_flat = uv_vals[fv_flat]
                    v_flat = wpts[tri_v.reshape(-1)]
                    # Deduplicate identical (pos, uv) pairs to shrink GLB size
                    key = np.hstack([np.round(v_flat, 5), np.round(u_flat, 4)])
                    _, uniq_idx, inv = np.unique(key, axis=0, return_index=True, return_inverse=True)
                    new_v = v_flat[uniq_idx]
                    new_uv = u_flat[uniq_idx]
                    new_f = inv.reshape(-1, 3)
                    tm = trimesh.Trimesh(vertices=new_v, faces=new_f, process=False)
                    tm.visual = trimesh.visual.TextureVisuals(uv=new_uv, material=pbr)
                else:
                    # Vertex interpolation
                    uniq_v, inv = np.unique(tri_v.reshape(-1), return_inverse=True)
                    new_v = wpts[uniq_v]
                    new_f = inv.reshape(-1, 3)
                    if uv_idx is not None and len(uv_idx) == len(wpts):
                        new_uv = uv_vals[uv_idx[uniq_v]]
                    elif len(uv_vals) == len(wpts):
                        new_uv = uv_vals[uniq_v]
                    else:
                        new_uv = None
                    tm = trimesh.Trimesh(vertices=new_v, faces=new_f, process=False)
                    tm.visual = trimesh.visual.TextureVisuals(uv=new_uv, material=pbr)
            else:
                uniq_v, inv = np.unique(tri_v.reshape(-1), return_inverse=True)
                tm = trimesh.Trimesh(vertices=wpts[uniq_v], faces=inv.reshape(-1, 3), process=False)
                tm.visual = trimesh.visual.TextureVisuals(material=pbr)

            mkey = pbr.name
            mat_objs[mkey] = pbr
            by_mat.setdefault(mkey, []).append(tm)

    out = []
    for mkey, parts in by_mat.items():
        if len(parts) == 1:
            merged = parts[0]
        else:
            verts_list, faces_list, uvs_list = [], [], []
            v_off = 0
            has_uv = all(
                getattr(p.visual, "uv", None) is not None and len(p.visual.uv) == len(p.vertices)
                for p in parts
            )
            for p in parts:
                verts_list.append(p.vertices)
                faces_list.append(p.faces + v_off)
                if has_uv:
                    uvs_list.append(p.visual.uv)
                v_off += len(p.vertices)
            merged = trimesh.Trimesh(
                vertices=np.vstack(verts_list),
                faces=np.vstack(faces_list),
                process=False,
            )
            merged.visual = trimesh.visual.TextureVisuals(
                uv=np.vstack(uvs_list) if has_uv else None,
                material=mat_objs[mkey],
            )
        out.append((mkey, merged))
    return out


def compute_bounds(meshes: list[tuple[str, trimesh.Trimesh]]):
    all_v = np.vstack([m.vertices for _, m in meshes])
    return all_v.min(axis=0), all_v.max(axis=0)


def normalize_meshes(meshes: list[tuple[str, trimesh.Trimesh]], center_xz: bool = True, ground_y: bool = True):
    mn, mx = compute_bounds(meshes)
    shift = np.zeros(3)
    if center_xz:
        shift[0] = -0.5 * (mn[0] + mx[0])
        shift[2] = -0.5 * (mn[2] + mx[2])
    if ground_y:
        shift[1] = -mn[1]
    for _, m in meshes:
        m.apply_translation(shift)
    return compute_bounds(meshes)


def add_mesh_group(
    scene: trimesh.Scene,
    tag: str,
    meshes: list[tuple[str, trimesh.Trimesh]],
    pos=(0.0, 0.0, 0.0),
    rot_y_deg: float = 0.0,
    scale: float = 1.0,
    shared_geom_prefix: str | None = None,
):
    T = np.eye(4)
    if scale != 1.0:
        S = np.eye(4)
        S[0, 0] = S[1, 1] = S[2, 2] = scale
        T = S @ T
    if rot_y_deg != 0.0:
        T = trimesh.transformations.rotation_matrix(math.radians(rot_y_deg), [0, 1, 0]) @ T
    T_p = np.eye(4)
    T_p[:3, 3] = pos
    T = T_p @ T
    gprefix = shared_geom_prefix or tag
    for i, (mname, m) in enumerate(meshes):
        geom_key = f"{gprefix}_g{i}"
        node_key = f"{tag}__{mname[:24]}_{i}"
        if geom_key in scene.geometry:
            scene.graph.update(frame_to=node_key, matrix=T, geometry=geom_key)
        else:
            scene.add_geometry(m, node_name=node_key, geom_name=geom_key, transform=T)


def load_ur5e_link(obj_specs: list[tuple[str, PBRMaterial]]) -> trimesh.Trimesh:
    """Load and merge UR5e OBJ sub-meshes in Three.js coordinates (+Y up) per link."""
    parts = []
    for fname, mat in obj_specs:
        m = trimesh.load(UR5E_ASSETS_DIR / fname, force="mesh", process=False)
        # Convert from MuJoCo Z-up to Three.js Y-up
        m.apply_transform(USD_TO_THREE)
        m.visual = trimesh.visual.TextureVisuals(material=mat)
        parts.append(m)
    return parts


def build_ur5e_into_scene(scene: trimesh.Scene, base_pos: list[float]):
    """Add UR5e link meshes in link-local Three.js frames (re-parented dynamically in app.js)."""
    m_black = make_mat("ur5e_black", [0.08, 0.09, 0.10, 1.0], metallic=0.35, roughness=0.45)
    m_jgray = make_mat("ur5e_jointgray", [0.30, 0.32, 0.35, 1.0], metallic=0.65, roughness=0.38)
    m_lgray = make_mat("ur5e_linkgray", [0.80, 0.82, 0.85, 1.0], metallic=0.72, roughness=0.28)
    m_blue = make_mat("ur5e_blue", [0.22, 0.56, 0.78, 1.0], metallic=0.20, roughness=0.35)
    m_steel = make_mat("gripper_steel", [0.22, 0.24, 0.27, 1.0], metallic=0.75, roughness=0.32)
    m_pad = make_mat("gripper_pad", [0.10, 0.10, 0.11, 1.0], metallic=0.05, roughness=0.88)

    # Vertical steel pedestal riser bolted flush to packing table top
    ped = vertical_cylinder(
        radius=0.108,
        height=0.045,
        center=[base_pos[0], base_pos[1] - 0.0225, base_pos[2]],
        mat=m_steel,
        sections=32,
    )
    scene.add_geometry(ped, node_name="robot_ur5e__pedestal", geom_name="robot_pedestal")

    links = {
        "ur5e_base": [("base_0.obj", m_black), ("base_1.obj", m_jgray)],
        "ur5e_shoulder": [("shoulder_0.obj", m_blue), ("shoulder_1.obj", m_black), ("shoulder_2.obj", m_jgray)],
        "ur5e_upperarm": [
            ("upperarm_0.obj", m_lgray),
            ("upperarm_1.obj", m_black),
            ("upperarm_2.obj", m_jgray),
            ("upperarm_3.obj", m_blue),
        ],
        "ur5e_forearm": [
            ("forearm_0.obj", m_blue),
            ("forearm_1.obj", m_lgray),
            ("forearm_2.obj", m_black),
            ("forearm_3.obj", m_jgray),
        ],
        "ur5e_wrist1": [("wrist1_0.obj", m_black), ("wrist1_1.obj", m_blue), ("wrist1_2.obj", m_jgray)],
        "ur5e_wrist2": [("wrist2_0.obj", m_black), ("wrist2_1.obj", m_blue), ("wrist2_2.obj", m_jgray)],
        "ur5e_wrist3": [("wrist3.obj", m_lgray)],
    }
    for lname, specs in links.items():
        parts = load_ur5e_link(specs)
        for i, m in enumerate(parts):
            scene.add_geometry(m, node_name=f"robot_ur5e__{lname}_{i}", geom_name=f"{lname}_g{i}")

    # Parallel 2-finger industrial gripper (attached to wrist3 attachment site in app.js)
    # Local gripper frame: +Z along tool approach axis (matching UR5e attachment_site), X = finger slide axis
    g_body = trimesh.creation.box(extents=[0.095, 0.052, 0.056])
    g_body.apply_translation([0.0, 0.0, 0.028])
    g_body.visual = trimesh.visual.TextureVisuals(material=m_steel)
    scene.add_geometry(g_body, node_name="robot_ur5e__gripper_body", geom_name="gripper_body_g")

    # Gripper collar: trimesh cylinder is already along +Z (tool approach axis)
    g_collar = trimesh.creation.cylinder(radius=0.036, height=0.022, sections=24)
    g_collar.apply_translation([0.0, 0.0, 0.011])
    g_collar.visual = trimesh.visual.TextureVisuals(material=m_blue)
    scene.add_geometry(g_collar, node_name="robot_ur5e__gripper_collar", geom_name="gripper_collar_g")

    for side, sgn in (("left", -1.0), ("right", 1.0)):
        jaw = trimesh.creation.box(extents=[0.014, 0.024, 0.078])
        jaw.apply_translation([0.0, 0.0, 0.090])
        jaw.visual = trimesh.visual.TextureVisuals(material=m_lgray)
        scene.add_geometry(jaw, node_name=f"robot_ur5e__finger_{side}_jaw", geom_name=f"finger_{side}_jaw_g")

        pad = trimesh.creation.box(extents=[0.005, 0.024, 0.044])
        pad.apply_translation([-sgn * 0.008, 0.0, 0.105])
        pad.visual = trimesh.visual.TextureVisuals(material=m_pad)
        scene.add_geometry(pad, node_name=f"robot_ur5e__finger_{side}_pad", geom_name=f"finger_{side}_pad_g")


def add_cell_peripherals(scene: trimesh.Scene, table_top_y: float, pick_pos: list[float]):
    """Add vertical 3-tier industrial stack light bolted to table and floor-mounted photo-eye stanchion."""
    m_post = make_mat("stack_post", [0.22, 0.24, 0.26, 1.0], metallic=0.72, roughness=0.32)
    m_dark = make_mat("stack_collar", [0.10, 0.11, 0.12, 1.0], metallic=0.35, roughness=0.45)
    m_g = make_mat("stack_green", [0.12, 0.42, 0.20, 1.0], metallic=0.05, roughness=0.22)
    m_a = make_mat("stack_amber", [0.50, 0.36, 0.08, 1.0], metallic=0.05, roughness=0.22)
    m_r = make_mat("stack_red", [0.48, 0.12, 0.12, 1.0], metallic=0.05, roughness=0.22)
    m_sen = make_mat("sensor_body", [0.16, 0.18, 0.20, 1.0], metallic=0.45, roughness=0.38)
    m_lens = make_mat("sensor_lens", [0.12, 0.85, 0.42, 1.0], metallic=0.1, roughness=0.2)

    # Vertical 3-tier industrial stack light bolted flush on rear-right corner of packing table
    sx, sz = 1.12, -0.30
    flange = vertical_cylinder(0.044, 0.016, [sx, table_top_y + 0.008, sz], m_dark, sections=24)
    scene.add_geometry(flange, node_name="stack_light__flange", geom_name="stack_flange_g")

    post_h = 0.48
    post = vertical_cylinder(0.014, post_h, [sx, table_top_y + 0.016 + post_h / 2.0, sz], m_post, sections=20)
    scene.add_geometry(post, node_name="stack_light__post", geom_name="stack_post_g")

    y_cur = table_top_y + 0.016 + post_h
    collar = vertical_cylinder(0.036, 0.026, [sx, y_cur + 0.013, sz], m_dark, sections=28)
    scene.add_geometry(collar, node_name="stack_light__collar", geom_name="stack_collar_g")
    y_cur += 0.026

    # Standard industrial order bottom-to-top: Green -> Amber -> Red
    for idx, (lname, mat) in enumerate([("green", m_g), ("amber", m_a), ("red", m_r)]):
        seg_h = 0.064
        seg = vertical_cylinder(0.033, seg_h, [sx, y_cur + seg_h / 2.0, sz], mat, sections=28)
        scene.add_geometry(seg, node_name=f"stack_light__{lname}", geom_name=f"stack_{lname}_g")
        y_cur += seg_h
        ring = vertical_cylinder(0.0345, 0.006, [sx, y_cur + 0.003, sz], m_dark, sections=28)
        scene.add_geometry(ring, node_name=f"stack_light__ring_{idx}", geom_name=f"stack_ring_{idx}_g")
        y_cur += 0.006

    cap = vertical_cylinder(0.034, 0.018, [sx, y_cur + 0.009, sz], m_dark, sections=28)
    scene.add_geometry(cap, node_name="stack_light__cap", geom_name="stack_cap_g")

    # Floor-mounted vertical stanchion for optical presence sensor (-BG1) at conveyor pick stop
    px, py, pz = pick_pos
    stand_x = px + 0.06
    stand_z = pz + 0.50  # clear of conveyor outer rail, bolted to floor
    stand_h = py + 0.075

    foot = trimesh.creation.box(extents=[0.11, 0.014, 0.11])
    foot.apply_translation([stand_x, 0.007, stand_z])
    foot.visual = trimesh.visual.TextureVisuals(material=m_dark)
    scene.add_geometry(foot, node_name="photo_eye__foot", geom_name="photo_eye_foot_g")

    stanchion = vertical_cylinder(0.016, stand_h, [stand_x, stand_h / 2.0, stand_z], m_post, sections=20)
    scene.add_geometry(stanchion, node_name="photo_eye__stanchion", geom_name="photo_eye_stanchion_g")

    arm_len = 0.26
    arm = trimesh.creation.box(extents=[0.024, 0.024, arm_len])
    arm.apply_translation([stand_x, py + 0.055, stand_z - arm_len / 2.0])
    arm.visual = trimesh.visual.TextureVisuals(material=m_post)
    scene.add_geometry(arm, node_name="photo_eye__arm", geom_name="photo_eye_arm_g")

    head_z = stand_z - arm_len
    head = trimesh.creation.box(extents=[0.032, 0.044, 0.032])
    head.apply_translation([stand_x, py + 0.055, head_z])
    head.visual = trimesh.visual.TextureVisuals(material=m_sen)
    scene.add_geometry(head, node_name="photo_eye__bracket", geom_name="photo_eye_br_g")

    # Lens cylinder aligned along Z (pointing toward -Z across conveyor pick zone)
    lens = trimesh.creation.cylinder(radius=0.011, height=0.014, sections=16)
    lens.apply_translation([stand_x, py + 0.055, head_z - 0.018])
    lens.visual = trimesh.visual.TextureVisuals(material=m_lens)
    scene.add_geometry(lens, node_name="photo_eye__lens", geom_name="photo_eye_lens_g")


def main():
    scene = trimesh.Scene()

    print("1. Loading NVIDIA SimReady USD assets...")
    table_meshes = load_simready_meshes("warehouse_packingTable_heavyDuty_c02", max_tex_dim=256)
    table_mn, table_mx = normalize_meshes(table_meshes, center_xz=True, ground_y=True)
    table_top_y = float(table_mx[1])
    print(f"   packing_table: size={(table_mx - table_mn).round(3)}, top_y={table_top_y:.3f}")

    conv_meshes = load_simready_meshes("conveyor_belt_a02", max_tex_dim=256)
    # Keep conveyor's native local origin so we can align exit roller precisely
    conv_mn, conv_mx = compute_bounds(conv_meshes)
    print(f"   conveyor_belt_a02: min={conv_mn.round(3)}, max={conv_mx.round(3)}")

    klt_meshes = load_simready_meshes("warehouse_klt_small_a01", max_tex_dim=256)
    klt_mn, klt_mx = normalize_meshes(klt_meshes, center_xz=True, ground_y=True)
    print(f"   klt_tote: size={(klt_mx - klt_mn).round(3)}")

    crate_meshes = load_simready_meshes("warehouse_crate_blue_a08", max_tex_dim=256)
    crate_mn, crate_mx = normalize_meshes(crate_meshes, center_xz=True, ground_y=True)
    print(f"   blue_crate: size={(crate_mx - crate_mn).round(3)}")

    pallet_meshes = load_simready_meshes("warehouse_pallet_a01", max_tex_dim=256)
    pallet_mn, pallet_mx = normalize_meshes(pallet_meshes, center_xz=True, ground_y=True)
    print(f"   pallet: size={(pallet_mx - pallet_mn).round(3)}")

    guard_meshes = load_simready_meshes("wire_machineGuard_a01", max_tex_dim=256)
    guard_mn, guard_mx = normalize_meshes(guard_meshes, center_xz=True, ground_y=True)
    print(f"   wire_guard: size={(guard_mx - guard_mn).round(3)}")

    barrier_meshes = load_simready_meshes("barrier_fence_metal_a02", max_tex_dim=256)
    bar_mn, bar_mx = normalize_meshes(barrier_meshes, center_xz=True, ground_y=True)
    print(f"   barrier_fence: size={(bar_mx - bar_mn).round(3)}")

    # 2. Place Packing Table at origin
    add_mesh_group(scene, "packing_table", table_meshes, pos=(0.0, 0.0, 0.0))

    # 3. Place Curved Roller Conveyor (conveyor_belt_a02) on the left of the packing table.
    # In Three.js local coords (after USD_TO_THREE):
    #   roller01 (infeed) center ≈ (2.045, 0.769, -1.495)
    #   roller28 (exit)   center ≈ (0.502, 0.769, -0.045)
    #   arc center        ≈ (2.045, 0.769,  0.000), radius R ≈ 1.495 m
    # Rotate +90° around Y so local (x, y, z) -> (z, y, -x):
    #   roller28 local (0.502, 0.769, -0.045) -> (-0.045, 0.769, -0.502)
    #   roller01 local (2.045, 0.769, -1.495) -> (-1.495, 0.769, -2.045)
    #   arc center local (2.045, 0.769, 0.0)  -> ( 0.000, 0.769, -2.045)
    # Wait: even cleaner! Rotate -90° around Y: (x, y, z) -> (-z, y, x):
    #   roller01 (2.045, 0.769, -1.495) -> (+1.495, 0.769, +2.045)
    # Let's keep rot_y = -90°? No, we want infeed at back-left (-X, -Z) sweeping to exit at (-1.34, 0.769, +0.02)!
    # With rot_y = +180°: (x, y, z) -> (-x, y, -z):
    #   roller01 (2.045, 0.769, -1.495) -> (-2.045, 0.769, +1.495)
    # With rot_y = +90°: (x, y, z) -> (z, y, -x):
    #   roller01 (2.045, 0.769, -1.495) -> (-1.495, 0.769, -2.045)  [back-left!]
    #   roller28 (0.502, 0.769, -0.045) -> (-0.045, 0.769, -0.502)  [pointing toward +X!]
    # Shift by (-1.34, 0.0, +0.52):
    #   roller01 -> (-2.835, 0.769, -1.525)  [back-left infeed!]
    #   roller28 -> (-1.385, 0.769, +0.018)  [right beside table left edge X=-1.24!]
    #   arc center -> (-1.340, 0.769, -1.525)
    conv_pos = (-1.34, 0.0, 0.52)
    conv_rot_y = 90.0
    add_mesh_group(scene, "conveyor", conv_meshes, pos=conv_pos, rot_y_deg=conv_rot_y)

    # Exact pick zone at conveyor exit (roller28 center, slightly inside belt edge)
    roller_top_y = 0.769
    pick_pos = [-1.32, roller_top_y, 0.02]
    arc_center = [-1.34, roller_top_y, -1.525]
    arc_radius = 1.545  # sweeps from angle=pi (back-left -2.885, -1.525) to angle=pi/2 (exit -1.34, +0.02)

    # 4. Robot Base on left-center of packing table (reach check: pick=0.58m, KLT=0.48m, crate=0.58m)
    robot_base = [-0.74, table_top_y + 0.045, -0.02]
    build_ur5e_into_scene(scene, robot_base)

    # 5. VDA-KLT Tote on packing table (front-center-right of robot)
    # KLT size is (0.198 X, 0.146 Y, 0.297 Z) -> rotate 90° so 0.297 along X, 0.198 along Z
    klt_pos = [-0.30, table_top_y, 0.22]
    add_mesh_group(scene, "klt_tote", klt_meshes, pos=klt_pos, rot_y_deg=90.0)
    klt_floor_y = table_top_y + 0.014
    klt_slots = [
        [klt_pos[0] - 0.068, klt_floor_y, klt_pos[2] - 0.045],
        [klt_pos[0] + 0.068, klt_floor_y, klt_pos[2] - 0.045],
        [klt_pos[0] - 0.068, klt_floor_y, klt_pos[2] + 0.045],
        [klt_pos[0] + 0.068, klt_floor_y, klt_pos[2] + 0.045],
    ]

    # 6. Blue Industrial Crate on packing table (rear-center of robot, within UR5e reach)
    crate_pos = [-0.14, table_top_y, -0.17]
    add_mesh_group(scene, "blue_crate", crate_meshes, pos=crate_pos, rot_y_deg=0.0, shared_geom_prefix="crate_shared")
    crate_floor_y = table_top_y + 0.018
    crate_slots = [
        [crate_pos[0] - 0.11, crate_floor_y, crate_pos[2] - 0.05],
        [crate_pos[0] + 0.03, crate_floor_y, crate_pos[2] + 0.05],
    ]

    # 7. Euro Staging Pallet + extra blue crate on floor beside right end of table (clear of table legs)
    pallet_pos = [1.94, 0.0, 0.02]
    add_mesh_group(scene, "pallet", pallet_meshes, pos=pallet_pos, rot_y_deg=90.0)
    add_mesh_group(
        scene,
        "blue_crate_staged",
        crate_meshes,
        pos=(pallet_pos[0], float(pallet_mx[1]), pallet_pos[2] - 0.12),
        rot_y_deg=0.0,
        shared_geom_prefix="crate_shared",
    )

    # 8. Wire-Mesh Safety Guards (back & right perimeter of cell)
    # Reuse the same shared geometry buffers across all 5 guard panels
    add_mesh_group(scene, "guard_fence_back1", guard_meshes, pos=(-0.70, 0.0, -1.20), rot_y_deg=0.0, shared_geom_prefix="guard_shared")
    add_mesh_group(scene, "guard_fence_back2", guard_meshes, pos=(0.70, 0.0, -1.20), rot_y_deg=0.0, shared_geom_prefix="guard_shared")
    add_mesh_group(scene, "guard_fence_back3", guard_meshes, pos=(2.10, 0.0, -1.20), rot_y_deg=0.0, shared_geom_prefix="guard_shared")
    add_mesh_group(scene, "guard_fence_right1", guard_meshes, pos=(2.78, 0.0, -0.45), rot_y_deg=90.0, shared_geom_prefix="guard_shared")
    add_mesh_group(scene, "guard_fence_right2", guard_meshes, pos=(2.78, 0.0, 0.95), rot_y_deg=90.0, shared_geom_prefix="guard_shared")

    # 9. Metal Barrier Fence flanking the conveyor infeed
    add_mesh_group(scene, "barrier_fence_left", barrier_meshes, pos=(-2.30, 0.0, 0.78), rot_y_deg=0.0)

    # 10. Cell peripherals (stack light + photo-eye bracket)
    add_cell_peripherals(scene, table_top_y, pick_pos)

    out_glb = OUT_DIR / "cell.glb"
    print("2. Exporting assets/cell.glb ...")
    data = scene.export(file_type="glb")
    out_glb.write_bytes(data)
    mb = len(data) / (1024 * 1024)
    print(f"   Wrote {out_glb} ({mb:.2f} MB)")

    layout = {
        "table_top_y": round(table_top_y, 4),
        "roller_top_y": round(roller_top_y, 4),
        "robot_base": [round(v, 4) for v in robot_base],
        "pick_pos": [round(v, 4) for v in pick_pos],
        "conveyor_arc": {
            "center": [round(v, 4) for v in arc_center],
            "radius": round(arc_radius, 4),
            "theta_start": round(math.pi * 0.96, 4),
            "theta_end": round(math.pi * 0.50, 4),
            "y": round(roller_top_y, 4),
        },
        "klt_pos": [round(v, 4) for v in klt_pos],
        "klt_slots": [[round(v, 4) for v in s] for s in klt_slots],
        "crate_pos": [round(v, 4) for v in crate_pos],
        "crate_slots": [[round(v, 4) for v in s] for s in crate_slots],
        "stack_light_pos": [1.12, round(table_top_y, 4), -0.30],
        "photo_eye_pos": [round(pick_pos[0] + 0.06, 4), round(roller_top_y + 0.055, 4), round(pick_pos[2] + 0.24, 4)],
        "safety_curtain": {"x_min": -1.50, "x_max": 2.65, "z": 1.15, "height": 1.65},
        "cameras": [
            {"id": "overview", "label": "Overview", "pos": [0.45, 2.55, 3.35], "target": [-0.25, 0.95, -0.15]},
            {"id": "pick", "label": "Pick Zone", "pos": [-1.85, 1.55, 1.35], "target": [-1.15, 0.90, 0.00]},
            {"id": "klt", "label": "KLT & Crate", "pos": [0.25, 1.68, 1.15], "target": [-0.28, 1.05, 0.05]},
            {"id": "pallet", "label": "Pallet & Guard", "pos": [2.20, 1.85, 2.35], "target": [0.95, 0.75, -0.10]},
            {"id": "top", "label": "Top Plan", "pos": [-0.15, 4.65, 0.35], "target": [-0.15, 0.90, -0.15]},
        ],
    }
    out_layout = OUT_DIR / "layout.json"
    out_layout.write_text(json.dumps(layout, indent=2))
    print(f"   Wrote {out_layout}")


if __name__ == "__main__":
    main()
