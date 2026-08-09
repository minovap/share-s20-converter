# SHARE S20 macOS conversion research

Checked on 23 July 2026.

## Validated input

The converter was validated against an already reconstructed S20 project with:

- Seven PCD 0.7 binary chunks in `pointcloud.pcd/`
- Fields `x y z rgba`, each stored in a 16-byte record
- A large ROS bag containing raw sensor data
- Calibration, frame poses, a preview, GNSS/PPK data, and project metadata

The raw ROS bag is not needed to merge and convert the existing point cloud.
It would only be needed to repeat SLAM, recolor from the cameras, or process
other sensor streams.

The scan reports `valid_rtk_count: 0` and `rtk_fixed_count: 0`. For that reason,
the converter deliberately retains local metric coordinates and does not infer
a CRS from the one approximate latitude/longitude pair.

## Official software

[SHARE PointClouds Studio](https://www.share3dcam.com/en/app.html) is currently a
Windows download. SHARE lists Windows 11, an NVIDIA RTX 3060 or better, 64 GB
RAM, and at least 100 GB free disk as its recommended environment.

Current official release notes list export to LAS 1.2/1.3/1.4, PLY, PCD, E57,
RCS, and CAD/DWG deliverables. The official software also performs proprietary
operations that this converter cannot reproduce: SLAM reconstruction,
camera-based colorization, filtering, 3D Gaussian Splatting, CAD draft
generation, and RCS export.

## S20-specific third-party work

Searches of GitHub and the wider web did not find a maintained, S20-specific
open-source decoder or a macOS port of SHARE PointClouds Studio. This is less of
a blocker for this dataset than it first appears: its reconstructed chunks are
standard PCD files, so generic point-cloud software can read or convert them.

## Useful third-party options

- [CloudCompare](https://www.cloudcompare.org/release/) has current macOS builds
  for Apple silicon and Intel. Its
  [format table](https://www.cloudcompare.org/doc/wiki/index.php?title=FILE_I%2FO)
  lists PCD, LAS, PLY, and E57 read/write support. Individual macOS builds can
  differ in optional plugins, so verify E57 support in the build you install.
- [PDAL](https://pdal.io/en/stable/) is a strong command-line and pipeline
  alternative. Its official reader list includes PCD, and its LAS tools support
  LAS/LAZ interchange.
- [Potree](https://github.com/potree/potree) and
  [PotreeConverter](https://github.com/potree/PotreeConverter) are the
  established open-source path for publishing large point clouds on the web.
  Feed PotreeConverter the generated LAS file when an octree/LOD web deployment
  is preferable to the included lightweight viewer.
- [WebPointCloud](https://github.com/warhammer50K/WebPointCloud) is a newer
  open-source browser viewer/analysis project that advertises binary PCD, PLY,
  LAS/LAZ, COPC, XYZ, and PTS support. It includes measurement, clipping,
  cross-section, and filtering features, but has a larger Python dependency
  stack than the included standalone viewer.
- [Open3D](https://www.open3d.org/docs/latest/python_api/open3d.io.read_point_cloud.html)
  reads standard point-cloud files and is useful when a Python processing or
  meshing pipeline is needed.

## Recommended workflow

1. Run this converter on macOS to create full-resolution LAS and PLY.
2. Review and crop/clean the cloud in CloudCompare.
3. For CAD, use LAS directly where supported, or export E57 from CloudCompare.
   Point clouds are normally attached as measurable references and traced or
   modeled; they do not become editable CAD solids merely by changing format.
4. For lightweight sharing, use the included WebGL viewer.
5. For a large public deployment with progressive level-of-detail streaming,
   convert the LAS with PotreeConverter or to COPC and use a compatible viewer.
