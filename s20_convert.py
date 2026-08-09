#!/usr/bin/env python3
"""Convert SHARE SLAM S20 PCD chunks to portable CAD and web formats.

The converter intentionally uses only Python's standard library. It accepts
either an S20 project directory or its pointcloud.pcd directory and writes:

* A merged binary PLY point cloud with RGB color.
* A LAS 1.2 / point-format-2 cloud with RGB and the PCD fourth color byte
  retained as LAS intensity.
* A small dependency-free WebGL viewer and its interleaved point buffer.

The S20 data inspected for this implementation uses PCD 0.7, binary records,
FIELDS x y z rgba, and little-endian float32/uint32 values.
"""

from __future__ import annotations

import argparse
import datetime as dt
import json
import math
import os
from pathlib import Path
import struct
import sys
from typing import BinaryIO, Iterator, NamedTuple


VERSION = "1.0.0"
BLOCK_RECORDS = 65_536
LAS_POINT_RECORD = struct.Struct("<iiiHBBbBHHHH")
PLY_POINT_RECORD = struct.Struct("<fffBBB")
WEB_POINT_RECORD = struct.Struct("<fffBBBB")


class PcdInfo(NamedTuple):
    path: Path
    fields: tuple[str, ...]
    sizes: tuple[int, ...]
    types: tuple[str, ...]
    counts: tuple[int, ...]
    points: int
    data_kind: str
    data_offset: int
    record_size: int
    field_offsets: dict[str, int]


class Bounds:
    def __init__(self) -> None:
        self.minimum = [math.inf, math.inf, math.inf]
        self.maximum = [-math.inf, -math.inf, -math.inf]
        self.valid_points = 0
        self.invalid_points = 0

    def add(self, x: float, y: float, z: float) -> None:
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
            self.invalid_points += 1
            return
        self.valid_points += 1
        for i, value in enumerate((x, y, z)):
            self.minimum[i] = min(self.minimum[i], value)
            self.maximum[i] = max(self.maximum[i], value)

    @property
    def center(self) -> list[float]:
        return [
            (self.minimum[i] + self.maximum[i]) / 2.0
            for i in range(3)
        ]

    @property
    def diagonal(self) -> float:
        return math.sqrt(
            sum((self.maximum[i] - self.minimum[i]) ** 2 for i in range(3))
        )


def natural_pcd_key(path: Path) -> tuple[int, str]:
    try:
        return (0, f"{int(path.stem):020d}")
    except ValueError:
        return (1, path.name.casefold())


def discover_pcd_files(source: Path) -> list[Path]:
    source = source.expanduser().resolve()
    candidates = [
        source,
        source / "pointcloud.pcd",
    ]
    for directory in candidates:
        if directory.is_dir():
            files = sorted(
                (path for path in directory.glob("*.pcd") if path.is_file()),
                key=natural_pcd_key,
            )
            if files:
                return files
    if source.is_file() and source.suffix.lower() == ".pcd":
        return [source]
    raise FileNotFoundError(
        f"No .pcd files found in {source} or {source / 'pointcloud.pcd'}"
    )


def read_pcd_header(path: Path) -> PcdInfo:
    values: dict[str, list[str]] = {}
    with path.open("rb") as handle:
        while True:
            line = handle.readline()
            if not line:
                raise ValueError(f"{path}: PCD header ended before DATA")
            try:
                text = line.decode("ascii").strip()
            except UnicodeDecodeError as exc:
                raise ValueError(f"{path}: invalid PCD header") from exc
            if not text or text.startswith("#"):
                continue
            pieces = text.split()
            key = pieces[0].upper()
            values[key] = pieces[1:]
            if key == "DATA":
                data_offset = handle.tell()
                break

    fields = tuple(values.get("FIELDS", values.get("FIELD", [])))
    sizes = tuple(int(v) for v in values.get("SIZE", []))
    types = tuple(v.upper() for v in values.get("TYPE", []))
    counts = tuple(int(v) for v in values.get("COUNT", ["1"] * len(fields)))
    points_values = values.get("POINTS")
    if points_values:
        points = int(points_values[0])
    else:
        points = int(values["WIDTH"][0]) * int(values.get("HEIGHT", ["1"])[0])
    data_kind = values.get("DATA", [""])[0].lower()

    if not fields or not (len(fields) == len(sizes) == len(types) == len(counts)):
        raise ValueError(f"{path}: inconsistent FIELDS/SIZE/TYPE/COUNT header")
    for required in ("x", "y", "z"):
        if required not in fields:
            raise ValueError(f"{path}: required field {required!r} is missing")
    if data_kind != "binary":
        raise ValueError(
            f"{path}: DATA {data_kind!r} is unsupported; expected uncompressed binary"
        )

    field_offsets: dict[str, int] = {}
    offset = 0
    for name, size, count in zip(fields, sizes, counts):
        field_offsets[name] = offset
        offset += size * count

    return PcdInfo(
        path=path,
        fields=fields,
        sizes=sizes,
        types=types,
        counts=counts,
        points=points,
        data_kind=data_kind,
        data_offset=data_offset,
        record_size=offset,
        field_offsets=field_offsets,
    )


def validate_supported_layout(info: PcdInfo) -> None:
    for name in ("x", "y", "z"):
        i = info.fields.index(name)
        if info.sizes[i] != 4 or info.types[i] != "F" or info.counts[i] != 1:
            raise ValueError(f"{info.path}: {name} must be one float32 value")
    color_name = "rgba" if "rgba" in info.fields else "rgb" if "rgb" in info.fields else None
    if color_name:
        i = info.fields.index(color_name)
        if info.sizes[i] != 4 or info.counts[i] != 1 or info.types[i] not in {"F", "U", "I"}:
            raise ValueError(
                f"{info.path}: {color_name} must be one packed 32-bit value"
            )


def iter_raw_blocks(info: PcdInfo) -> Iterator[bytes]:
    expected_bytes = info.points * info.record_size
    with info.path.open("rb") as handle:
        handle.seek(info.data_offset)
        remaining = expected_bytes
        block_size = BLOCK_RECORDS * info.record_size
        while remaining:
            data = handle.read(min(block_size, remaining))
            if not data:
                raise ValueError(
                    f"{info.path}: truncated PCD body; {remaining} bytes missing"
                )
            if len(data) % info.record_size:
                raise ValueError(f"{info.path}: partial PCD point record")
            remaining -= len(data)
            yield data


def iter_points(info: PcdInfo) -> Iterator[tuple[float, float, float, int, int, int, int]]:
    x_offset = info.field_offsets["x"]
    y_offset = info.field_offsets["y"]
    z_offset = info.field_offsets["z"]
    color_name = "rgba" if "rgba" in info.fields else "rgb" if "rgb" in info.fields else None
    color_offset = info.field_offsets[color_name] if color_name else -1
    unpack_float = struct.Struct("<f").unpack_from
    unpack_uint = struct.Struct("<I").unpack_from

    for block in iter_raw_blocks(info):
        view = memoryview(block)
        for base in range(0, len(block), info.record_size):
            x = unpack_float(view, base + x_offset)[0]
            y = unpack_float(view, base + y_offset)[0]
            z = unpack_float(view, base + z_offset)[0]
            if color_name:
                packed = unpack_uint(view, base + color_offset)[0]
                blue = packed & 0xFF
                green = (packed >> 8) & 0xFF
                red = (packed >> 16) & 0xFF
                fourth = (packed >> 24) & 0xFF
            else:
                red = green = blue = 255
                fourth = 0
            yield x, y, z, red, green, blue, fourth


def scan(infos: list[PcdInfo]) -> Bounds:
    bounds = Bounds()
    for index, info in enumerate(infos, 1):
        print(f"[scan {index}/{len(infos)}] {info.path.name} ({info.points:,} records)")
        seen = 0
        for x, y, z, _r, _g, _b, _fourth in iter_points(info):
            bounds.add(x, y, z)
            seen += 1
        if seen != info.points:
            raise ValueError(f"{info.path}: expected {info.points} points, read {seen}")
    if bounds.valid_points == 0:
        raise ValueError("No finite XYZ points were found")
    return bounds


def write_las_header(
    handle: BinaryIO,
    bounds: Bounds,
    scale: float,
    offsets: list[float],
) -> None:
    if bounds.valid_points > 0xFFFFFFFF:
        raise ValueError("LAS 1.2 supports at most 4,294,967,295 points")
    now = dt.datetime.now()
    header = bytearray(227)
    header[0:4] = b"LASF"
    struct.pack_into("<HH", header, 4, 0, 0)
    # Project GUID bytes 8:24 remain zero.
    struct.pack_into("<BB", header, 24, 1, 2)
    header[26:58] = b"SHARE SLAM S20".ljust(32, b"\0")
    header[58:90] = f"s20_convert.py {VERSION}".encode("ascii").ljust(32, b"\0")
    struct.pack_into("<HH", header, 90, int(now.strftime("%j")), now.year)
    struct.pack_into("<HIIBH", header, 94, 227, 227, 0, 2, LAS_POINT_RECORD.size)
    struct.pack_into("<I", header, 107, bounds.valid_points)
    struct.pack_into("<IIIII", header, 111, bounds.valid_points, 0, 0, 0, 0)
    struct.pack_into("<ddd", header, 131, scale, scale, scale)
    struct.pack_into("<ddd", header, 155, *offsets)
    struct.pack_into(
        "<dddddd",
        header,
        179,
        bounds.maximum[0],
        bounds.minimum[0],
        bounds.maximum[1],
        bounds.minimum[1],
        bounds.maximum[2],
        bounds.minimum[2],
    )
    handle.write(header)


def write_ply_header(handle: BinaryIO, point_count: int, source_names: list[str]) -> None:
    source_summary = ", ".join(source_names)
    header = (
        "ply\n"
        "format binary_little_endian 1.0\n"
        "comment Converted from SHARE SLAM S20 PCD chunks\n"
        f"comment Sources: {source_summary}\n"
        f"element vertex {point_count}\n"
        "property float x\n"
        "property float y\n"
        "property float z\n"
        "property uchar red\n"
        "property uchar green\n"
        "property uchar blue\n"
        "end_header\n"
    )
    handle.write(header.encode("ascii"))


def viewer_html(point_count: int, center: list[float], diagonal: float) -> str:
    metadata = json.dumps(
        {
            "pointCount": point_count,
            "center": center,
            "diagonal": diagonal,
            "recordBytes": WEB_POINT_RECORD.size,
        },
        separators=(",", ":"),
    )
    return f"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>SHARE S20 Point Cloud</title>
<style>
  :root {{ color-scheme: dark; font-family: Inter, ui-sans-serif, system-ui, sans-serif; }}
  * {{ box-sizing: border-box; }}
  html, body {{ margin: 0; width: 100%; height: 100%; overflow: hidden; background: #090c12; }}
  canvas {{ display: block; width: 100%; height: 100%; cursor: grab; }}
  canvas.dragging {{ cursor: grabbing; }}
  .panel {{
    position: fixed; top: 16px; left: 16px; width: min(340px, calc(100vw - 32px));
    padding: 14px 16px; border: 1px solid #ffffff24; border-radius: 14px;
    background: #101724dd; backdrop-filter: blur(14px); box-shadow: 0 12px 40px #0008;
  }}
  .title {{ font-weight: 700; letter-spacing: .01em; }}
  .status {{ margin-top: 6px; color: #aebbd0; font-size: 13px; line-height: 1.4; }}
  .row {{ display: flex; align-items: center; gap: 10px; margin-top: 12px; }}
  label {{ color: #d7e0ed; font-size: 13px; }}
  input[type=range] {{ flex: 1; accent-color: #64d2ff; }}
  button, .file-label {{
    border: 1px solid #ffffff2a; border-radius: 9px; padding: 7px 10px;
    background: #1b2738; color: #eaf3ff; font: inherit; font-size: 13px; cursor: pointer;
  }}
  button:hover, .file-label:hover {{ background: #26364d; }}
  #file {{ display: none; }}
  .help {{ margin-top: 11px; color: #8290a5; font-size: 12px; line-height: 1.45; }}
</style>
</head>
<body>
<canvas id="view"></canvas>
<section class="panel">
  <div class="title">SHARE S20 point cloud</div>
  <div id="status" class="status">Loading cloud.bin…</div>
  <div class="row">
    <label for="size">Point size</label>
    <input id="size" type="range" min="0.5" max="6" step="0.1" value="1.6">
    <button id="reset">Reset view</button>
  </div>
  <div class="row">
    <label class="file-label" for="file">Choose cloud.bin</label>
    <input id="file" type="file" accept=".bin,application/octet-stream">
  </div>
  <div class="help">Drag to orbit · Shift-drag or right-drag to pan · Scroll to zoom</div>
</section>
<script>
"use strict";
const META = {metadata};
const canvas = document.getElementById("view");
const statusEl = document.getElementById("status");
const gl = canvas.getContext("webgl2", {{antialias: false, powerPreference: "high-performance"}});
if (!gl) throw new Error("This browser does not support WebGL 2.");

const vertexSource = `#version 300 es
precision highp float;
layout(location=0) in vec3 aPosition;
layout(location=1) in vec4 aColor;
uniform mat4 uMVP;
uniform float uPointSize;
out vec4 vColor;
void main() {{
  gl_Position = uMVP * vec4(aPosition, 1.0);
  gl_PointSize = clamp(uPointSize * (260.0 / max(1.0, gl_Position.w)), 1.0, 10.0);
  vColor = aColor;
}}`;
const fragmentSource = `#version 300 es
precision highp float;
in vec4 vColor;
out vec4 outColor;
void main() {{
  vec2 d = gl_PointCoord - vec2(0.5);
  if (dot(d,d) > 0.25) discard;
  outColor = vec4(vColor.rgb, 1.0);
}}`;
function shader(type, source) {{
  const value = gl.createShader(type);
  gl.shaderSource(value, source); gl.compileShader(value);
  if (!gl.getShaderParameter(value, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(value));
  return value;
}}
const program = gl.createProgram();
gl.attachShader(program, shader(gl.VERTEX_SHADER, vertexSource));
gl.attachShader(program, shader(gl.FRAGMENT_SHADER, fragmentSource));
gl.linkProgram(program);
if (!gl.getProgramParameter(program, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(program));
const mvpLocation = gl.getUniformLocation(program, "uMVP");
const sizeLocation = gl.getUniformLocation(program, "uPointSize");
const vao = gl.createVertexArray();
const buffer = gl.createBuffer();
let pointCount = 0;

function loadBuffer(arrayBuffer) {{
  if (arrayBuffer.byteLength % META.recordBytes) throw new Error("Invalid cloud.bin length");
  pointCount = arrayBuffer.byteLength / META.recordBytes;
  gl.bindVertexArray(vao);
  gl.bindBuffer(gl.ARRAY_BUFFER, buffer);
  gl.bufferData(gl.ARRAY_BUFFER, arrayBuffer, gl.STATIC_DRAW);
  gl.enableVertexAttribArray(0);
  gl.vertexAttribPointer(0, 3, gl.FLOAT, false, META.recordBytes, 0);
  gl.enableVertexAttribArray(1);
  gl.vertexAttribPointer(1, 4, gl.UNSIGNED_BYTE, true, META.recordBytes, 12);
  statusEl.textContent = `${{pointCount.toLocaleString()}} points · local coordinates in metres`;
  draw();
}}

function normalize(v) {{ const n=Math.hypot(...v)||1; return v.map(x=>x/n); }}
function cross(a,b) {{ return [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]]; }}
function dot(a,b) {{ return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]; }}
function lookAt(eye,target,up) {{
  const z=normalize(eye.map((v,i)=>v-target[i])), x=normalize(cross(up,z)), y=cross(z,x);
  return [x[0],y[0],z[0],0,x[1],y[1],z[1],0,x[2],y[2],z[2],0,-dot(x,eye),-dot(y,eye),-dot(z,eye),1];
}}
function perspective(fovy,aspect,near,far) {{
  const f=1/Math.tan(fovy/2), nf=1/(near-far);
  return [f/aspect,0,0,0,0,f,0,0,0,0,(far+near)*nf,-1,0,0,2*far*near*nf,0];
}}
function multiply(a,b) {{
  const out=new Array(16).fill(0);
  for(let c=0;c<4;c++) for(let r=0;r<4;r++) for(let k=0;k<4;k++) out[c*4+r]+=a[k*4+r]*b[c*4+k];
  return out;
}}
let yaw=-0.8, pitch=0.45, distance=Math.max(META.diagonal*0.8,1), target=[0,0,0];
function eyePosition() {{
  const cp=Math.cos(pitch);
  return [target[0]+distance*cp*Math.cos(yaw),target[1]+distance*cp*Math.sin(yaw),target[2]+distance*Math.sin(pitch)];
}}
function resetView() {{ yaw=-0.8; pitch=0.45; distance=Math.max(META.diagonal*0.8,1); target=[0,0,0]; draw(); }}
function resize() {{
  const dpr=Math.min(devicePixelRatio||1,2), w=Math.floor(canvas.clientWidth*dpr), h=Math.floor(canvas.clientHeight*dpr);
  if(canvas.width!==w||canvas.height!==h) {{ canvas.width=w; canvas.height=h; gl.viewport(0,0,w,h); }}
}}
function draw() {{
  resize();
  gl.clearColor(0.035,0.047,0.071,1);
  gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);
  if (!pointCount) return;
  gl.enable(gl.DEPTH_TEST);
  gl.useProgram(program);
  gl.bindVertexArray(vao);
  const eye=eyePosition();
  const view=lookAt(eye,target,[0,0,1]);
  const projection=perspective(55*Math.PI/180,canvas.width/canvas.height,Math.max(META.diagonal/10000,0.001),Math.max(META.diagonal*100,100));
  gl.uniformMatrix4fv(mvpLocation,false,new Float32Array(multiply(projection,view)));
  gl.uniform1f(sizeLocation,parseFloat(document.getElementById("size").value));
  gl.drawArrays(gl.POINTS,0,pointCount);
}}

let dragging=false, mode="orbit", last=[0,0];
canvas.addEventListener("pointerdown",e=>{{ dragging=true; mode=(e.button===2||e.shiftKey)?"pan":"orbit"; last=[e.clientX,e.clientY]; canvas.setPointerCapture(e.pointerId); canvas.classList.add("dragging"); }});
canvas.addEventListener("pointermove",e=>{{
  if(!dragging)return; const dx=e.clientX-last[0],dy=e.clientY-last[1]; last=[e.clientX,e.clientY];
  if(mode==="orbit") {{ yaw-=dx*0.006; pitch=Math.max(-1.48,Math.min(1.48,pitch+dy*0.006)); }}
  else {{
    const eye=eyePosition(), backward=normalize(eye.map((v,i)=>v-target[i])), right=normalize(cross([0,0,1],backward)), up=cross(backward,right), s=distance*0.0015;
    target=target.map((v,i)=>v+(-dx*right[i]+dy*up[i])*s);
  }}
  draw();
}});
canvas.addEventListener("pointerup",e=>{{ dragging=false; canvas.classList.remove("dragging"); canvas.releasePointerCapture(e.pointerId); }});
canvas.addEventListener("contextmenu",e=>e.preventDefault());
canvas.addEventListener("wheel",e=>{{ e.preventDefault(); distance*=Math.exp(e.deltaY*0.001); distance=Math.max(distance,META.diagonal/10000); draw(); }},{{passive:false}});
window.addEventListener("resize",draw);
document.getElementById("size").addEventListener("input",draw);
document.getElementById("reset").addEventListener("click",resetView);
document.getElementById("file").addEventListener("change",async e=>{{ if(e.target.files[0]) loadBuffer(await e.target.files[0].arrayBuffer()); }});

fetch("cloud.bin").then(r=>{{if(!r.ok)throw new Error(r.statusText);return r.arrayBuffer();}}).then(loadBuffer).catch(()=>{{
  statusEl.textContent="Open via serve.command, or choose cloud.bin below.";
}});
</script>
</body>
</html>
"""


def convert(
    infos: list[PcdInfo],
    output_dir: Path,
    formats: set[str],
    scale: float,
    web_max_points: int,
) -> dict[str, object]:
    bounds = scan(infos)
    center = bounds.center
    offsets = center.copy()
    if scale <= 0:
        raise ValueError("LAS scale must be greater than zero")
    for i in range(3):
        max_integer = max(
            abs((bounds.minimum[i] - offsets[i]) / scale),
            abs((bounds.maximum[i] - offsets[i]) / scale),
        )
        if max_integer > 2_147_483_647:
            raise ValueError(
                f"LAS scale {scale:g} is too fine for axis {i}; increase --las-scale"
            )

    output_dir.mkdir(parents=True, exist_ok=True)
    total = bounds.valid_points
    web_step = 1
    if web_max_points > 0 and total > web_max_points:
        web_step = math.ceil(total / web_max_points)
    web_count = math.ceil(total / web_step)

    ply_handle = None
    las_handle = None
    web_handle = None
    try:
        if "ply" in formats:
            ply_handle = (output_dir / "pointcloud.ply").open("wb")
            write_ply_header(ply_handle, total, [i.path.name for i in infos])
        if "las" in formats:
            las_handle = (output_dir / "pointcloud.las").open("wb")
            write_las_header(las_handle, bounds, scale, offsets)
        if "web" in formats:
            web_dir = output_dir / "web"
            web_dir.mkdir(parents=True, exist_ok=True)
            web_handle = (web_dir / "cloud.bin").open("wb")

        valid_index = 0
        written_web = 0
        for file_index, info in enumerate(infos, 1):
            print(f"[write {file_index}/{len(infos)}] {info.path.name}")
            ply_buffer = bytearray()
            las_buffer = bytearray()
            web_buffer = bytearray()
            for x, y, z, red, green, blue, fourth in iter_points(info):
                if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
                    continue
                if ply_handle:
                    ply_buffer += PLY_POINT_RECORD.pack(x, y, z, red, green, blue)
                if las_handle:
                    xi = round((x - offsets[0]) / scale)
                    yi = round((y - offsets[1]) / scale)
                    zi = round((z - offsets[2]) / scale)
                    las_buffer += LAS_POINT_RECORD.pack(
                        xi,
                        yi,
                        zi,
                        fourth * 257,
                        9,  # return 1 of 1
                        0,
                        0,
                        0,
                        0,
                        red * 257,
                        green * 257,
                        blue * 257,
                    )
                if web_handle and valid_index % web_step == 0:
                    web_buffer += WEB_POINT_RECORD.pack(
                        x - center[0],
                        y - center[1],
                        z - center[2],
                        red,
                        green,
                        blue,
                        255,
                    )
                    written_web += 1
                valid_index += 1
                if len(ply_buffer) >= 8 * 1024 * 1024:
                    ply_handle.write(ply_buffer)
                    ply_buffer.clear()
                if len(las_buffer) >= 8 * 1024 * 1024:
                    las_handle.write(las_buffer)
                    las_buffer.clear()
                if len(web_buffer) >= 8 * 1024 * 1024:
                    web_handle.write(web_buffer)
                    web_buffer.clear()
            if ply_handle and ply_buffer:
                ply_handle.write(ply_buffer)
            if las_handle and las_buffer:
                las_handle.write(las_buffer)
            if web_handle and web_buffer:
                web_handle.write(web_buffer)

        if valid_index != total:
            raise ValueError(f"Expected to write {total} valid points, wrote {valid_index}")
        if web_handle and written_web != web_count:
            raise ValueError(f"Expected {web_count} web points, wrote {written_web}")
    finally:
        for handle in (ply_handle, las_handle, web_handle):
            if handle:
                handle.close()

    metadata: dict[str, object] = {
        "converter_version": VERSION,
        "source_files": [str(info.path) for info in infos],
        "source_record_count": sum(info.points for info in infos),
        "valid_point_count": total,
        "invalid_point_count": bounds.invalid_points,
        "bounds": {"minimum": bounds.minimum, "maximum": bounds.maximum},
        "center": center,
        "diagonal_metres": bounds.diagonal,
        "coordinate_system": "S20 local frame; units assumed to be metres; no CRS assigned",
        "color_mapping": "PCD packed bytes interpreted as BGRA; RGB preserved; fourth byte mapped to LAS intensity",
        "las": {
            "version": "1.2",
            "point_format": 2,
            "scale": scale,
            "offset": offsets,
        } if "las" in formats else None,
        "web": {
            "point_count": web_count,
            "sampling_step": web_step,
            "record_layout": "little-endian float32 x/y/z relative to center, uint8 r/g/b/a",
        } if "web" in formats else None,
    }
    (output_dir / "conversion_metadata.json").write_text(
        json.dumps(metadata, indent=2) + "\n", encoding="utf-8"
    )

    if "web" in formats:
        web_dir = output_dir / "web"
        (web_dir / "index.html").write_text(
            viewer_html(web_count, center, bounds.diagonal), encoding="utf-8"
        )
        (web_dir / "metadata.json").write_text(
            json.dumps(metadata, indent=2) + "\n", encoding="utf-8"
        )
        serve_script = """#!/bin/zsh
cd "$(dirname "$0")"
echo "Opening SHARE S20 viewer at http://localhost:8000"
python3 -m http.server 8000
"""
        serve_path = web_dir / "serve.command"
        serve_path.write_text(serve_script, encoding="utf-8")
        serve_path.chmod(0o755)

    return metadata


def parse_args(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Convert SHARE SLAM S20 PCD chunks to LAS, PLY, and a web viewer."
    )
    parser.add_argument(
        "source",
        type=Path,
        help="S20 project directory, pointcloud.pcd directory, or a single .pcd file",
    )
    parser.add_argument(
        "-o",
        "--output",
        type=Path,
        required=True,
        help="output directory",
    )
    parser.add_argument(
        "--formats",
        default="las,ply,web",
        help="comma-separated outputs: las, ply, web (default: las,ply,web)",
    )
    parser.add_argument(
        "--las-scale",
        type=float,
        default=0.001,
        help="LAS coordinate resolution in metres (default: 0.001)",
    )
    parser.add_argument(
        "--web-max-points",
        type=int,
        default=2_000_000,
        help="approximate web-viewer point limit; 0 keeps all (default: 2000000)",
    )
    parser.add_argument("--version", action="version", version=VERSION)
    args = parser.parse_args(argv)
    formats = {value.strip().lower() for value in args.formats.split(",") if value.strip()}
    unsupported = formats - {"las", "ply", "web"}
    if not formats or unsupported:
        parser.error(
            "formats must contain one or more of las, ply, web"
            + (f"; unsupported: {', '.join(sorted(unsupported))}" if unsupported else "")
        )
    args.formats = formats
    return args


def main(argv: list[str] | None = None) -> int:
    args = parse_args(sys.argv[1:] if argv is None else argv)
    try:
        files = discover_pcd_files(args.source)
        infos = [read_pcd_header(path) for path in files]
        for info in infos:
            validate_supported_layout(info)
        print(f"Found {len(infos)} PCD file(s), {sum(i.points for i in infos):,} records")
        metadata = convert(
            infos=infos,
            output_dir=args.output.expanduser().resolve(),
            formats=args.formats,
            scale=args.las_scale,
            web_max_points=args.web_max_points,
        )
        print(
            f"Done: {metadata['valid_point_count']:,} valid points -> "
            f"{args.output.expanduser().resolve()}"
        )
        return 0
    except (OSError, ValueError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
