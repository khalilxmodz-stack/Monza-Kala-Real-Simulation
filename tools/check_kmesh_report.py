#!/usr/bin/env python3
import json, struct, sys
from pathlib import Path
report=json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))
mesh=Path(sys.argv[2]).read_bytes()
if len(mesh)<12 or mesh[:4]!=b"KMSH":
    raise SystemExit("KMSH header or magic is invalid")
magic,version,count,table=struct.unpack_from("<4sHHI",mesh,0)
if version!=1 or count!=report["part_count"] or table+count*60>len(mesh):
    raise SystemExit("KMSH header values do not match report")
names={p["name"] for p in report["parts"]}
required={"Wheel_FL","Wheel_FR","Wheel_RL","Wheel_RR"}
if not required.issubset(names):
    raise SystemExit(f"missing wheel parts: {sorted(required-names)}")
wheels=report["wheel_triangles"]
if set(wheels)!=required or any(int(v)<100 for v in wheels.values()):
    raise SystemExit("one or more separated wheels have too few triangles")
if report["wheelbase_metres"]<2.0 or report["wheelbase_metres"]>3.2:
    raise SystemExit("converted wheelbase is outside plausible BMW E30 bounds")
if report["track_width_metres"]<1.0 or report["track_width_metres"]>2.0:
    raise SystemExit("converted track width is outside plausible BMW E30 bounds")
if report.get("engine_forward_axis") != "-source_X":
    raise SystemExit("engine forward-axis conversion is not the corrected BMW E30 basis")
wheel_parts={p["name"]:p for p in report["parts"]}
front_z=(wheel_parts["Wheel_FL"]["pivot_metres"][2]+wheel_parts["Wheel_FR"]["pivot_metres"][2])*0.5
rear_z=(wheel_parts["Wheel_RL"]["pivot_metres"][2]+wheel_parts["Wheel_RR"]["pivot_metres"][2])*0.5
if front_z<0.7 or rear_z>-0.7 or front_z<=rear_z:
    raise SystemExit("wheel labels or forward-facing pivots are reversed")
for i in range(count):
    off=table+i*60
    _,mat,vc,ic,vo,io,vb,ib,flags=struct.unpack_from("<16s8I",mesh,off)
    if vc==0 or ic==0 or ic%3 or vb!=vc*32 or ib!=ic*2 or vo+vb>len(mesh) or io+ib>len(mesh):
        raise SystemExit(f"part {i} has invalid offsets or geometry counts")
print(f"KMSH validation: PASS ({count} parts, 4 separate wheels, {len(mesh)} bytes)")
