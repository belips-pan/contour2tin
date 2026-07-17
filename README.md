# Contour2TIN

A Python application for generating a Triangulated Irregular Network (TIN) from 3D contour polylines and breaklines stored in DXF format.

The resulting terrain model is exported as AutoCAD DXF 3DFACE entities suitable for CAD and GIS applications.

## Features

- Import 3D contour polylines
- Import breaklines
- Detect duplicate contours
- Preserve breaklines during triangulation
- Automatic boundary generation
- Delaunay triangulation
- Z-value interpolation
- Export TIN as DXF 3DFACE
- Optimized for large terrain models

## Input

DXF containing:

- 3D contour polylines
- 3D breaklines

## Output

DXF containing:

- 3DFACE terrain model (TIN)

## Example

```bash
python contour2tin.py input_contours.dxf output_tin.dxf
```

## Processing Workflow

1. Read 3D polylines.
2. Remove duplicate entities.
3. Classify contours and breaklines.
4. Create boundary points.
5. Build constrained triangulation.
6. Interpolate elevations.
7. Export TIN.

## Libraries

- ezdxf
- numpy
- triangle

## Applications

- Terrain Modeling
- GIS
- Surveying
- Civil Engineering
- Digital Terrain Model generation
- Surface reconstruction

## License

MIT License
