bl_info = {
    "name": "Native Layer Voxelizer 2.2",
    "author": "ChatGPT",
    "version": (2, 2, 0),
    "blender": (3, 6, 0),
    "location": "View3D > Sidebar > Voxelizer",
    "description": "Native C++ surface voxelizer 2.2 with CGAL layer triangulation, UV atlas baking, and voxelized material sampling.",
    "category": "Object",
}

import bpy
import os
import sys
import math
import struct
import tempfile
import subprocess
from array import array
from mathutils import Vector
from bpy.props import (
    FloatProperty,
    IntProperty,
    BoolProperty,
    EnumProperty,
)

MAGIC_JOB = b"VXJOB11\0"
MAGIC_MESH = b"VXMESH10"
EPS = 1e-9

# -----------------------------------------------------------------------------
# Binary helpers
# -----------------------------------------------------------------------------

def _write(f, fmt, *vals):
    f.write(struct.pack("<" + fmt, *vals))


def _read(f, fmt):
    size = struct.calcsize("<" + fmt)
    data = f.read(size)
    if len(data) != size:
        raise RuntimeError("Unexpected end of native output file")
    vals = struct.unpack("<" + fmt, data)
    return vals[0] if len(vals) == 1 else vals


def _default_native_exe():
    addon_dir = os.path.dirname(os.path.abspath(__file__))
    if sys.platform.startswith("win"):
        return os.path.join(addon_dir, "native", "voxelizer_cli.exe")
    return os.path.join(addon_dir, "native", "voxelizer_cli")


# -----------------------------------------------------------------------------
# Material and image collection
# -----------------------------------------------------------------------------

def find_image_node_upstream(socket, depth=0, max_depth=8):
    if socket is None or depth > max_depth or not socket.is_linked:
        return None
    for link in socket.links:
        node = link.from_node
        if node is None:
            continue
        if node.type == 'TEX_IMAGE' and getattr(node, "image", None):
            return node
        for input_socket in getattr(node, "inputs", []):
            found = find_image_node_upstream(input_socket, depth + 1, max_depth)
            if found:
                return found
    return None


def material_base_color_and_image(mat):
    base = (0.8, 0.8, 0.8, 1.0)
    image = None
    if mat is None:
        return base, image
    try:
        base = tuple(mat.diffuse_color)
    except Exception:
        pass
    if mat.use_nodes and mat.node_tree:
        bsdf = None
        for node in mat.node_tree.nodes:
            if node.type == 'BSDF_PRINCIPLED':
                bsdf = node
                break
        if bsdf:
            base_socket = bsdf.inputs.get("Base Color")
            if base_socket:
                if not base_socket.is_linked:
                    try:
                        base = tuple(base_socket.default_value)
                    except Exception:
                        pass
                else:
                    tex_node = find_image_node_upstream(base_socket)
                    if tex_node and tex_node.image:
                        image = tex_node.image
    return base, image


def image_pixels_rgba_float(image):
    width = int(image.size[0])
    height = int(image.size[1])
    count = width * height * 4
    pixels = array('f', [0.0]) * count
    if width > 0 and height > 0:
        try:
            image.pixels.foreach_get(pixels)
        except Exception:
            pixels = array('f', [1.0]) * count
    return width, height, pixels


class NativeInputData:
    def __init__(self):
        self.materials = []  # (base rgba, image_id)
        self.images = []     # (w,h,array float rgba)
        self.triangles = []  # dict records


def collect_input_data(context):
    depsgraph = context.evaluated_depsgraph_get()
    source_objects = [obj for obj in context.selected_objects if obj.type == "MESH"]
    if not source_objects:
        raise RuntimeError("请先选择至少一个 Mesh 对象。")

    data = NativeInputData()
    material_index = {}
    image_index = {}

    def get_image_id(img):
        if img is None:
            return -1
        key = img.as_pointer()
        if key in image_index:
            return image_index[key]
        w, h, pixels = image_pixels_rgba_float(img)
        image_index[key] = len(data.images)
        data.images.append((w, h, pixels))
        return image_index[key]

    def get_material_id(mat):
        key = mat.as_pointer() if mat else 0
        if key in material_index:
            return material_index[key]
        base, img = material_base_color_and_image(mat)
        img_id = get_image_id(img)
        material_index[key] = len(data.materials)
        rgba = tuple(float(base[i]) if i < len(base) else 1.0 for i in range(4))
        data.materials.append((rgba, img_id))
        return material_index[key]

    for obj in source_objects:
        eval_obj = obj.evaluated_get(depsgraph)
        mesh = eval_obj.to_mesh()
        if not mesh:
            continue
        try:
            mesh.calc_loop_triangles()
            uv_layer = mesh.uv_layers.active
            world_verts = [eval_obj.matrix_world @ v.co for v in mesh.vertices]
            for lt in mesh.loop_triangles:
                a = world_verts[lt.vertices[0]]
                b = world_verts[lt.vertices[1]]
                c = world_verts[lt.vertices[2]]
                n = (b - a).cross(c - a)
                if n.length_squared < EPS:
                    continue
                n.normalize()
                mat = None
                if lt.material_index < len(mesh.materials):
                    mat = mesh.materials[lt.material_index]
                mat_id = get_material_id(mat)
                if uv_layer:
                    try:
                        uvs = [uv_layer.data[li].uv.copy() for li in lt.loops]
                    except Exception:
                        uvs = [Vector((0.0, 0.0)), Vector((0.0, 0.0)), Vector((0.0, 0.0))]
                else:
                    uvs = [Vector((0.0, 0.0)), Vector((0.0, 0.0)), Vector((0.0, 0.0))]
                data.triangles.append({
                    "p0": a, "p1": b, "p2": c,
                    "n": n,
                    "uv0": uvs[0], "uv1": uvs[1], "uv2": uvs[2],
                    "material_id": mat_id,
                })
        finally:
            eval_obj.to_mesh_clear()

    if not data.triangles:
        raise RuntimeError("源模型没有可用三角形。")
    return data


def write_job_file(path, scene, data):
    voxel_size = float(scene.nlv22_voxel_size)
    first_center = Vector((scene.nlv22_center_x, scene.nlv22_center_y, scene.nlv22_center_z))
    grid_origin = first_center - Vector((0.5 * voxel_size, 0.5 * voxel_size, 0.5 * voxel_size))
    reduction_map = {'RAW': 0, 'CONTOUR': 1, 'GREEDY': 2}
    color_map = {'NONE': 0, 'ATLAS': 1}
    with open(path, "wb") as f:
        f.write(MAGIC_JOB)
        _write(f, "d", voxel_size)
        _write(f, "ddd", grid_origin.x, grid_origin.y, grid_origin.z)
        _write(f, "d", float(scene.nlv22_area_threshold))
        _write(f, "i", int(scene.nlv22_max_voxels))
        _write(f, "i", int(scene.nlv22_thread_count))
        _write(f, "i", reduction_map.get(scene.nlv22_reduction_mode, 1))
        _write(f, "i", color_map.get(scene.nlv22_color_mode, 1))
        _write(f, "i", int(scene.nlv22_texels_per_voxel))
        _write(f, "i", int(scene.nlv22_tile_padding))
        _write(f, "i", int(scene.nlv22_dilate_pixels))
        _write(f, "i", int(scene.nlv22_max_texture_size))
        _write(f, "i", 1 if scene.nlv22_material_voxelized else 0)
        _write(f, "III", len(data.triangles), len(data.materials), len(data.images))
        for rgba, image_id in data.materials:
            _write(f, "ffffi", float(rgba[0]), float(rgba[1]), float(rgba[2]), float(rgba[3]), int(image_id))
        for w, h, pixels in data.images:
            _write(f, "II", int(w), int(h))
            f.write(pixels.tobytes())
        for tr in data.triangles:
            p0, p1, p2 = tr["p0"], tr["p1"], tr["p2"]
            n = tr["n"]
            uv0, uv1, uv2 = tr["uv0"], tr["uv1"], tr["uv2"]
            _write(f, "ddddddddd", p0.x, p0.y, p0.z, p1.x, p1.y, p1.z, p2.x, p2.y, p2.z)
            _write(f, "ddd", n.x, n.y, n.z)
            _write(f, "dddddd", uv0.x, uv0.y, uv1.x, uv1.y, uv2.x, uv2.y)
            _write(f, "i", int(tr["material_id"]))


def read_native_mesh(path):
    with open(path, "rb") as f:
        magic = f.read(8)
        if magic != MAGIC_MESH:
            raise RuntimeError("Native output magic 不正确。")
        vertex_count = _read(f, "I")
        tri_count = _read(f, "I")
        has_uv = _read(f, "I")
        atlas_w = _read(f, "I")
        atlas_h = _read(f, "I")
        verts = []
        for _ in range(vertex_count):
            verts.append(_read(f, "fff"))
        faces = []
        uvs = []
        for _ in range(tri_count):
            i0, i1, i2 = _read(f, "III")
            faces.append((i0, i1, i2))
            if has_uv:
                uv0 = _read(f, "ff")
                uv1 = _read(f, "ff")
                uv2 = _read(f, "ff")
                uvs.append((uv0, uv1, uv2))
        pixel_count = _read(f, "Q")
        pixels = None
        if pixel_count:
            raw = f.read(pixel_count * 4)
            if len(raw) != pixel_count * 4:
                raise RuntimeError("Atlas pixel data 不完整。")
            pixels = array('f')
            pixels.frombytes(raw)
        return verts, faces, uvs, atlas_w, atlas_h, pixels


# -----------------------------------------------------------------------------
# Blender output
# -----------------------------------------------------------------------------

def create_material_with_image(image):
    mat = bpy.data.materials.new("Native_Voxel_2_2_Baked_Material")
    mat.use_nodes = True
    nodes = mat.node_tree.nodes
    links = mat.node_tree.links
    bsdf = None
    for n in nodes:
        if n.type == 'BSDF_PRINCIPLED':
            bsdf = n
            break
    tex = nodes.new(type='ShaderNodeTexImage')
    tex.name = "Native_Voxel_2_2_Atlas"
    tex.image = image
    if bsdf:
        links.new(tex.outputs.get('Color'), bsdf.inputs.get('Base Color'))
        if tex.outputs.get('Alpha') and bsdf.inputs.get('Alpha'):
            links.new(tex.outputs.get('Alpha'), bsdf.inputs.get('Alpha'))
        try:
            bsdf.inputs['Alpha'].default_value = 1.0
            mat.blend_method = 'CLIP'
        except Exception:
            pass
    return mat


def create_output_object(name, verts, faces, uvs, atlas_w, atlas_h, pixels, scene):
    mesh = bpy.data.meshes.new(name + "_Mesh")
    mesh.from_pydata(verts, [], faces)
    mesh.update()
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.collection.objects.link(obj)
    for poly in mesh.polygons:
        poly.use_smooth = False

    if uvs:
        uv_layer = mesh.uv_layers.new(name="NativeVoxel22UV")
        for poly_idx, poly in enumerate(mesh.polygons):
            tri_uvs = uvs[poly_idx]
            for li, uv in zip(poly.loop_indices, tri_uvs):
                uv_layer.data[li].uv = uv

    if pixels is not None and atlas_w > 0 and atlas_h > 0:
        img = bpy.data.images.new(name=name + "_Atlas", width=atlas_w, height=atlas_h, alpha=True, float_buffer=False)
        try:
            img.colorspace_settings.name = 'Linear'
        except Exception:
            pass
        img.pixels.foreach_set(pixels)
        img.update()
        if scene.nlv22_pack_texture:
            try:
                img.pack()
            except Exception:
                pass
        mat = create_material_with_image(img)
        mesh.materials.append(mat)
    mesh.update()
    return obj


# -----------------------------------------------------------------------------
# Operators
# -----------------------------------------------------------------------------

class OBJECT_OT_native_layer_voxelize_22(bpy.types.Operator):
    bl_idname = "object.native_layer_voxelize_22"
    bl_label = "Voxelize Selected Native 2.2"
    bl_options = {"REGISTER", "UNDO"}

    def execute(self, context):
        scene = context.scene
        wm = context.window_manager
        if context.mode != "OBJECT":
            bpy.ops.object.mode_set(mode="OBJECT")

        native_exe = _default_native_exe()
        if not os.path.exists(native_exe):
            self.report({'ERROR'}, "找不到内置 native 可执行文件。请重新安装包含 native/voxelizer_cli.exe 的完整插件包。")
            return {'CANCELLED'}

        wm.progress_begin(0, 1000)
        try:
            self.report({'INFO'}, "正在收集 Blender Mesh / 材质 / 贴图数据……")
            wm.progress_update(40)
            data = collect_input_data(context)
            with tempfile.TemporaryDirectory(prefix="native_voxelizer_") as td:
                job_path = os.path.join(td, "input.vxjob")
                out_path = os.path.join(td, "output.vxmesh")
                self.report({'INFO'}, "正在写入 native job……")
                write_job_file(job_path, scene, data)
                wm.progress_update(120)

                cmd = [native_exe, job_path, out_path]
                self.report({'INFO'}, "正在调用 C++ native core……")
                proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
                stderr_lines = []
                while True:
                    line = proc.stderr.readline()
                    if line:
                        line = line.strip()
                        stderr_lines.append(line)
                        if line.startswith("PROGRESS"):
                            parts = line.split()
                            if len(parts) >= 3:
                                try:
                                    ratio = float(parts[2])
                                    wm.progress_update(120 + int(760 * max(0.0, min(1.0, ratio))))
                                except Exception:
                                    pass
                        elif line.startswith("INFO"):
                            self.report({'INFO'}, line)
                    if proc.poll() is not None:
                        rest = proc.stderr.read()
                        if rest:
                            stderr_lines.extend([x.strip() for x in rest.splitlines()])
                        break
                stdout_text = proc.stdout.read() if proc.stdout else ""
                if proc.returncode != 0:
                    msg = "\n".join(stderr_lines[-12:]) or stdout_text or "native core failed"
                    raise RuntimeError(msg)

                self.report({'INFO'}, "正在读取 native 输出并创建 Blender Mesh……")
                wm.progress_update(920)
                verts, faces, uvs, atlas_w, atlas_h, pixels = read_native_mesh(out_path)
                if not faces:
                    raise RuntimeError("native core 没有输出任何面。")
                obj = create_output_object("Native_Layer_Voxelized_2_2", verts, faces, uvs, atlas_w, atlas_h, pixels, scene)
                bpy.ops.object.select_all(action="DESELECT")
                obj.select_set(True)
                context.view_layer.objects.active = obj
                wm.progress_update(1000)
                self.report({'INFO'}, f"完成：{len(verts)} 顶点，{len(faces)} 三角形，Atlas {atlas_w}x{atlas_h}。")
                return {'FINISHED'}
        except Exception as e:
            self.report({'ERROR'}, str(e))
            return {'CANCELLED'}
        finally:
            wm.progress_end()


class OBJECT_OT_native_layer_open_folder_22(bpy.types.Operator):
    bl_idname = "object.native_layer_open_folder_22"
    bl_label = "Show Native Folder"

    def execute(self, context):
        path = os.path.dirname(_default_native_exe())
        os.makedirs(path, exist_ok=True)
        try:
            if sys.platform.startswith("win"):
                os.startfile(path)
            elif sys.platform == "darwin":
                subprocess.Popen(["open", path])
            else:
                subprocess.Popen(["xdg-open", path])
        except Exception as e:
            self.report({'ERROR'}, str(e))
            return {'CANCELLED'}
        return {'FINISHED'}


# -----------------------------------------------------------------------------
# UI
# -----------------------------------------------------------------------------

class VIEW3D_PT_native_layer_voxelizer_22(bpy.types.Panel):
    bl_label = "Native Layer Voxelizer 2.2"
    bl_idname = "VIEW3D_PT_native_layer_voxelizer_22"
    bl_space_type = "VIEW_3D"
    bl_region_type = "UI"
    bl_category = "Voxelizer"

    def draw(self, context):
        layout = self.layout
        scene = context.scene

        layout.label(text="Native Core")
        layout.label(text="Bundled voxelizer_cli is used automatically.")
        layout.operator("object.native_layer_open_folder_22")

        layout.separator()
        layout.label(text="Grid / 体素网格")
        layout.prop(scene, "nlv22_voxel_size")
        layout.prop(scene, "nlv22_area_threshold")
        layout.label(text="First Voxel Center / 首个体素中心")
        row = layout.row(align=True)
        row.prop(scene, "nlv22_center_x")
        row.prop(scene, "nlv22_center_y")
        row.prop(scene, "nlv22_center_z")
        layout.prop(scene, "nlv22_max_voxels")

        layout.separator()
        layout.label(text="Mesh Reduction / 减面")
        layout.prop(scene, "nlv22_reduction_mode")

        layout.separator()
        layout.label(text="Texture / UV 烘焙")
        layout.prop(scene, "nlv22_color_mode")
        col = layout.column(align=True)
        col.enabled = scene.nlv22_color_mode != 'NONE'
        col.prop(scene, "nlv22_material_voxelized")
        col.prop(scene, "nlv22_texels_per_voxel")
        col.prop(scene, "nlv22_tile_padding")
        col.prop(scene, "nlv22_dilate_pixels")
        col.prop(scene, "nlv22_max_texture_size")
        col.prop(scene, "nlv22_pack_texture")

        layout.separator()
        layout.label(text="Performance / 计算")
        layout.prop(scene, "nlv22_thread_count")

        layout.separator()
        layout.label(text="Preview / 过程显示")
        layout.prop(scene, "nlv22_show_build_preview")
        col = layout.column(align=True)
        col.enabled = scene.nlv22_show_build_preview
        col.label(text="当前版本显示 native 进度；实时体素网格预览保留为后续 DLL/timer 模式。")

        layout.separator()
        layout.operator("object.native_layer_voxelize_22", text="Voxelize Selected")


classes = (
    OBJECT_OT_native_layer_voxelize_22,
    OBJECT_OT_native_layer_open_folder_22,
    VIEW3D_PT_native_layer_voxelizer_22,
)


def register():
    for cls in classes:
        bpy.utils.register_class(cls)

    bpy.types.Scene.nlv22_voxel_size = FloatProperty(name="Voxel Size", description="体素边长", default=0.25, min=0.001, soft_max=10.0)
    bpy.types.Scene.nlv22_area_threshold = FloatProperty(name="Projection Area Threshold", description="三角形在体素内部最大投影面积比例阈值；0 为保守体素化", default=0.01, min=0.0, max=1.0, precision=5, soft_max=0.1)
    bpy.types.Scene.nlv22_center_x = FloatProperty(name="X", description="索引 (0,0,0) 体素的中心 X", default=0.0)
    bpy.types.Scene.nlv22_center_y = FloatProperty(name="Y", description="索引 (0,0,0) 体素的中心 Y", default=0.0)
    bpy.types.Scene.nlv22_center_z = FloatProperty(name="Z", description="索引 (0,0,0) 体素的中心 Z", default=0.0)
    bpy.types.Scene.nlv22_max_voxels = IntProperty(name="Max Voxels", description="安全上限", default=300000, min=1000)
    bpy.types.Scene.nlv22_reduction_mode = EnumProperty(
        name="Reduction Mode",
        description="输出面减面模式",
        items=(
            ('CONTOUR', "CGAL Layer CDT", "按层提取轮廓并优先使用 CGAL CDT 三角化；失败时退回 raw faces"),
            ('GREEDY', "Greedy Rectangles", "按层矩形合并，速度快但可能引入大矩形角点"),
            ('RAW', "Raw Faces", "每个外露体素面输出两个三角形"),
        ),
        default='CONTOUR',
    )
    bpy.types.Scene.nlv22_color_mode = EnumProperty(
        name="Color Mode",
        items=(('ATLAS', "UV Atlas Bake", "生成 UV 图集并从原材质/贴图采样"), ('NONE', "None", "不生成 UV 图集")),
        default='ATLAS',
    )
    bpy.types.Scene.nlv22_material_voxelized = BoolProperty(
        name="Voxelized Material",
        description="开启后每个体素小面使用单一采样颜色，使贴图本身也呈现体素/像素化效果",
        default=False,
    )
    bpy.types.Scene.nlv22_texels_per_voxel = IntProperty(name="Texels Per Voxel", default=8, min=1, max=256)
    bpy.types.Scene.nlv22_tile_padding = IntProperty(name="Tile Padding", default=2, min=0, max=64)
    bpy.types.Scene.nlv22_dilate_pixels = IntProperty(name="Dilate Padding Pixels", default=4, min=0, max=64)
    bpy.types.Scene.nlv22_max_texture_size = IntProperty(name="Max Texture Size", default=8192, min=64, max=32768)
    bpy.types.Scene.nlv22_pack_texture = BoolProperty(name="Pack Texture Into Blend", default=True)
    bpy.types.Scene.nlv22_thread_count = IntProperty(name="Thread Count", description="0 表示自动", default=0, min=0, max=64)
    bpy.types.Scene.nlv22_show_build_preview = BoolProperty(name="Show Build Progress", description="显示 native 进度；实时网格预览将在 DLL/timer 模式中启用", default=True)


def unregister():
    props = (
        "nlv22_voxel_size", "nlv22_area_threshold", "nlv22_center_x", "nlv22_center_y", "nlv22_center_z",
        "nlv22_max_voxels", "nlv22_reduction_mode", "nlv22_color_mode", "nlv22_material_voxelized", "nlv22_texels_per_voxel", "nlv22_tile_padding",
        "nlv22_dilate_pixels", "nlv22_max_texture_size", "nlv22_pack_texture", "nlv22_thread_count", "nlv22_show_build_preview",
    )
    for p in props:
        if hasattr(bpy.types.Scene, p):
            delattr(bpy.types.Scene, p)
    for cls in reversed(classes):
        bpy.utils.unregister_class(cls)


if __name__ == "__main__":
    register()
