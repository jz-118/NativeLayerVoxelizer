# Native Layer Voxelizer 2.2.0

Blender add-on + bundled C++20 native voxelizer core.

The packaged add-on is plug-and-play on Windows: `native/voxelizer_cli.exe`
and its required runtime DLL are included in the add-on folder, so users do not
need to build the native core or choose an `.exe` path manually.

## Version isolation

This package uses versioned names to avoid conflicts with older test builds:

- Add-on package folder: `native_layer_voxelizer_2_2`
- Blender add-on name: `Native Layer Voxelizer 2.2`
- Scene property prefix: `nlv22_`
- Operator ids: `object.native_layer_voxelize_22`, `object.native_layer_open_folder_22`
- Default output object prefix: `Native_Layer_Voxelized_2_2`
- UV layer name: `NativeVoxel22UV`

## What changed in 2.2.0

- Plug-in shell is included again.
- Job format upgraded to `VXJOB11`.
- Added UI switch: `Voxelized Material`.
- `Voxelized Material` makes each exposed voxel face cell sample one representative color, so the baked texture itself looks voxel/pixel styled.
- Native core is bundled in `native/` and selected automatically by the add-on.
- Native core still accepts old `VXJOB10` jobs for CLI testing.
- CGAL CDT remains the preferred layer triangulation backend.

## Folder layout

```text
native_layer_voxelizer_2_2/
  __init__.py                  Blender add-on entry
  native/                      bundled voxelizer_cli.exe and runtime DLLs
  native_src/                  C++20 native core source for developers
    CMakeLists.txt
    vcpkg.json
    src/voxelizer_cli.cpp
    scripts/
      build_vs2022_cgal_vcpkg.bat
      build_vs2022_no_cgal.bat
      build_and_package_vs2022_cgal_vcpkg.bat
  docs/
    INSTALL.md
    DESIGN_NOTES.md
```

## Install

Use the ready-to-install zip:

```text
_dist/NativeLayerVoxelizer_2_2_0_Addon.zip
```

In Blender:

```text
Edit > Preferences > Add-ons > Install...
```

Select the zip, enable `Native Layer Voxelizer 2.2`, then open:

```text
3D Viewport > N Sidebar > Voxelizer
```

## Developer build

Use `native_src/scripts/build_and_package_vs2022_cgal_vcpkg.bat`.

It will:

1. Configure and build the C++ native core with VS2022 and vcpkg CGAL.
2. Copy `voxelizer_cli.exe` into `native_layer_voxelizer_2_2/native/`.
3. Generate an installable Blender add-on zip at:

```text
_dist/NativeLayerVoxelizer_2_2_0_Addon.zip
```

See `docs/INSTALL.md` for full instructions.
