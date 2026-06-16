# Install and build instructions

## 1. Install the ready-to-use add-on

For normal Blender use, you do not need Visual Studio, CMake, vcpkg, or a
separate `voxelizer_cli.exe` download. The add-on zip includes the native
Windows executable in:

```text
native_layer_voxelizer_2_2/native/voxelizer_cli.exe
```

Install this zip in Blender:

```text
_dist/NativeLayerVoxelizer_2_2_0_Addon.zip
```

In Blender:

```text
Edit > Preferences > Add-ons > Install...
```

Select the zip, enable:

```text
Native Layer Voxelizer 2.2
```

Open the panel:

```text
3D Viewport > N Sidebar > Voxelizer > Native Layer Voxelizer 2.2
```

The add-on automatically uses the bundled native executable. There is no
Native EXE Path setting in the normal UI.

## 2. Developer build requirements

- Blender 3.6 or newer.
- Visual Studio 2022 with the C++ desktop workload.
- CMake 3.22 or newer.
- vcpkg, for the CGAL build.

## 3. Prepare vcpkg

Example location:

```bat
cd C:\dev
git clone https://github.com/microsoft/vcpkg.git
cd C:\dev\vcpkg
bootstrap-vcpkg.bat
setx VCPKG_ROOT C:\dev\vcpkg
```

Close and reopen your terminal after `setx`.

## 4. Build and package the add-on

Unzip the provided package somewhere, for example:

```text
D:\Tools\NativeLayerVoxelizer_2_2_0\native_layer_voxelizer_2_2\
```

Run:

```bat
D:\Tools\NativeLayerVoxelizer_2_2_0\native_layer_voxelizer_2_2\native_src\scripts\build_and_package_vs2022_cgal_vcpkg.bat
```

This produces:

```text
D:\Tools\NativeLayerVoxelizer_2_2_0\_dist\NativeLayerVoxelizer_2_2_0_Addon.zip
```

## 5. Install a locally built package into Blender

In Blender:

```text
Edit > Preferences > Add-ons > Install...
```

Select:

```text
NativeLayerVoxelizer_2_2_0_Addon.zip
```

Enable:

```text
Native Layer Voxelizer 2.2
```

Open the panel:

```text
3D Viewport > N Sidebar > Voxelizer > Native Layer Voxelizer 2.2
```

## 6. Material voxelization switch

In the add-on UI:

```text
Texture / UV 烘焙 > Voxelized Material
```

Off:

- Atlas pixels sample source texture continuously.
- Good for preserving original texture gradients.

On:

- Each exposed voxel face cell uses one sampled color.
- The baked atlas itself becomes voxel/pixel styled.
- This is usually better for pixel-art or voxel-style game assets.

## 7. Build variants

### CGAL build, recommended

```bat
native_layer_voxelizer_2_2\native_src\scripts\build_vs2022_cgal_vcpkg.bat
```

This uses CGAL constrained Delaunay triangulation for layer contour mode.

### No-CGAL fallback build

```bat
native_layer_voxelizer_2_2\native_src\scripts\build_vs2022_no_cgal.bat
```

This compiles without CGAL. It is useful only for checking that the core can build. Layer contour will use the built-in fallback instead of CGAL.

## 8. How to verify backend

When running the add-on, Blender's status reports include native stderr lines. Look for:

```text
INFO native_core_version 2.2.0
INFO triangulation_backend CGAL_CDT
INFO material_voxelized 1
```

If you see:

```text
INFO triangulation_backend builtin_fallback
```

then you are using the no-CGAL build.

## 9. Common problems

### Add-on appears installed but cannot find native exe

Reinstall the complete add-on zip. It must contain:

```text
native_layer_voxelizer_2_2/native/voxelizer_cli.exe
native_layer_voxelizer_2_2/native/gmp-10.dll
```

### vcpkg / CGAL not found

Check:

```bat
echo %VCPKG_ROOT%
```

It should point to the vcpkg root folder, not the `scripts` folder.

### Atlas too large

Lower `Texels Per Voxel`, increase `Max Texture Size`, or use a larger voxel size.

### Too many voxels

Increase `Voxel Size` or increase `Max Voxels`.
