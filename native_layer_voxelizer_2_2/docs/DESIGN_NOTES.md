# Design notes

## Internal coordinate model

User-facing voxel size is a float, but the native core converts geometry to grid space:

```text
grid_origin = first_center - 0.5 * voxel_size
grid = (world - grid_origin) / voxel_size
world = grid_origin + grid * voxel_size
```

In grid space, voxel `(i,j,k)` occupies:

```text
[i, i+1] × [j, j+1] × [k, k+1]
```

This keeps layer extraction and polygon topology integer based.

## Face layers

Exposed faces are grouped by:

```text
axis + sign + integer plane
```

Examples:

```text
+X face of voxel (i,j,k): plane = i+1, local cell = (j,k)
-Z face of voxel (i,j,k): plane = k,   local cell = (i,j)
```

## Triangulation

Layer contour mode attempts CGAL constrained Delaunay triangulation when compiled with `VOXELIZER_USE_CGAL=ON`.

If CGAL fails on a pathological layer, the core falls back to raw voxel faces instead of greedy rectangles. This keeps shape exact and avoids hiding failures behind large greedy faces.

## Voxelized material

When enabled, texture baking quantizes sampling to the exposed voxel face cell center. Geometry can still be reduced or triangulated, but material color remains per voxel face cell.
