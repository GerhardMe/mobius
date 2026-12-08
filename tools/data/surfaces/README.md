# Test surfaces

Triangle meshes for curved space: each one a manifold surface, its triangles wound counter-clockwise seen from outside (the Möbius strip has no outside). A scene names one in its `surface`.

| File | Surface | Vertices / triangles | Euler characteristic | UVs | Source, licence |
| ---- | ------- | -------------------- | -------------------- | --- | --------------- |
| `spot_smooth.obj` | Spot, a cow, after one round of Loop subdivision (smoother, the same UV layout) | 11,714 / 23,424 | 2 | yes | Spot (Keenan Crane, CC0 1.0) after Displaced's `tools/subdivide_mesh.py`, 1 round |
| `cube.obj` | Cube, side 2: flat faces, all curvature at the 8 corners (90° missing at each) | 386 / 768 | 2 | yes, a tile per face | Displaced's `tools/gen_surfaces.py` |
| `icosphere.obj` | Sphere, radius 1: a subdivided icosahedron, curvature nearly even | 2,562 / 5,120 | 2 | yes, longitude / latitude | Displaced's `tools/gen_surfaces.py` |
| `torus.obj` | Torus, ring radius 1, tube 0.4: like a sphere outside, a saddle inside | 1,152 / 2,304 | 0 | yes, round the ring / the tube | Displaced's `tools/gen_surfaces.py` |
| `plane.obj` | Flat square, side 1, with a boundary: a flat map laid on a surface unchanged | 289 / 512 | 1 | yes, its own coordinates | Displaced's `tools/gen_surfaces.py` |
| `mobius.obj` | A Möbius strip, ring radius 0.36, width 0.24: one-sided, its triangles wound alike but along the seam where its ends meet turned over (16 edges run the same way by both their triangles) | 2,720 / 5,120 | 0 (one boundary loop) | no | the demo's `tools/gen_surfaces.py` |
| `hump.obj` | Two flat sheets, side 800 (level units, scale 1), 140 apart, joined by a wormhole throat (radius 30, at (560, 400)) and a hump on the top sheet; its corners square (vertices of the mesh), each cell split along its shorter diagonal (no triangle over 131°): the default map's | 25,380 / 50,400 | 0 (two boundary loops) | yes, the top sheet the left half, the bottom the right, mirrored | Displaced's `tools/gen_surfaces.py` |

Keenan Crane's models: <https://www.cs.cmu.edu/~kmcrane/Projects/ModelRepository/> (CC0 1.0). The generated ones were made by the game Displaced's `tools/gen_surfaces.py`.

Total curvature (the angles missing round every vertex, added up) is 2π × the Euler characteristic: 4π for the sphere-like ones, 0 for the torus.
