# SHARE SLAM S20 converter for macOS

> Unofficial, community-built software. This project is not affiliated with or
> endorsed by SHARE Technology.

This dependency-free Python tool merges the standard binary PCD chunks written
by a SHARE SLAM S20 and exports:

- `pointcloud.las`: LAS 1.2, point format 2, RGB color, 1 mm coordinate
  resolution. Suitable for CloudCompare, QGIS, Rhino workflows, PDAL, Potree
  conversion, and many CAD/reality-capture tools.
- `pointcloud.ply`: full-resolution binary PLY with RGB color. Suitable for
  CloudCompare, MeshLab, Blender, Open3D, and many browser libraries.
- `web/`: a dependency-free WebGL 2 viewer with no CDN or JavaScript packages.
  By default this is deterministically sampled to about two million points;
  LAS and PLY remain full resolution.

The raw 14 GB ROS bag is not needed for this conversion. The scanner has
already reconstructed the cloud into the `pointcloud.pcd` directory.

## Usage

Open Terminal and run:

```sh
python3 s20_convert.py "/path/to/S20-project" \
  --output "$HOME/Desktop/S20-converted"
```

Do not write the results back to the SD card. A Desktop or external SSD output
folder is safer.

To keep every point in the web viewer too:

```sh
python3 s20_convert.py "/path/to/S20-project" \
  --output "$HOME/Desktop/S20-converted" \
  --web-max-points 0
```

To create only the CAD-oriented files:

```sh
python3 s20_convert.py "/path/to/S20-project" \
  --output "$HOME/Desktop/S20-converted" \
  --formats las,ply
```

## Open the web viewer

Double-click `web/serve.command`. It starts a local-only web server, then open:

<http://localhost:8000>

If macOS blocks the command, Control-click it, choose **Open**, and confirm.
Alternatively:

```sh
cd "$HOME/Desktop/S20-converted/web"
python3 -m http.server 8000
```

Then visit <http://localhost:8000>. The viewer supports orbit, pan, zoom, reset,
and point-size adjustment. It works offline after conversion.

## Coordinates and accuracy

- XYZ values are preserved in the scanner's local coordinate frame and assumed
  to be metres.
- No CRS is assigned. This scan reports zero RTK-fixed positions, so the single
  latitude/longitude in `project_info.json` is not sufficient for defensible
  georeferencing.
- LAS uses a 1 mm scale by default. Change this with `--las-scale`, for example
  `--las-scale 0.0001` for 0.1 mm storage resolution if the scan extent permits.
- The PCD packed color is stored as B, G, R, fourth-byte. RGB is preserved. The
  varying fourth byte is retained as LAS intensity rather than PLY transparency.

## What this does not do

This converts the already reconstructed point cloud. It does not reproduce
SHARE's proprietary SLAM solve, camera colorization, dynamic-object filtering,
mesh generation, 3D Gaussian Splatting, or automatic DWG floor-plan generation.
Those operations require SHARE PointClouds Studio or separate downstream tools.

For E57 or RCS, open the generated LAS/PLY in CloudCompare on macOS and export
E57 if the selected macOS build includes E57 support. RCS is an Autodesk
proprietary format and normally requires Autodesk ReCap on Windows.

## License

[MIT](LICENSE)
