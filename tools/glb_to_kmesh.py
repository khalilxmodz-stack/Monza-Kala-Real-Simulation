#!/usr/bin/env python3
"""Convert a glTF 2.0 GLB into the little-endian KMSH runtime mesh format."""
from __future__ import annotations
import argparse, json, math, struct, sys
from pathlib import Path

HEADER=struct.Struct("<4sHHI")
PART=struct.Struct("<16s8I3f")
VERTEX=struct.Struct("<8f")
COMP={5120:("b",1),5121:("B",1),5122:("h",2),5123:("H",2),5125:("I",4),5126:("f",4)}
TYPES={"SCALAR":1,"VEC2":2,"VEC3":3,"VEC4":4}

class AssetError(ValueError): pass

def read_glb(path):
    data=path.read_bytes()
    if len(data)<20: raise AssetError("GLB is too short")
    magic,version,total=struct.unpack_from("<4sII",data)
    if magic!=b"glTF" or version!=2 or total!=len(data): raise AssetError("expected complete glTF 2.0 GLB")
    off=12; doc=None; binary=b""
    while off<len(data):
        if off+8>len(data): raise AssetError("truncated chunk header")
        size,kind=struct.unpack_from("<II",data,off); off+=8
        if off+size>len(data): raise AssetError("chunk exceeds file")
        chunk=data[off:off+size]
        if kind==0x4e4f534a:
            if doc is not None: raise AssetError("multiple JSON chunks")
            doc=json.loads(chunk.rstrip(b" \t\r\n\x00").decode("utf-8"))
        elif kind==0x004e4942:
            if binary: raise AssetError("multiple BIN chunks")
            binary=chunk
        off+=size
    if doc is None or doc.get("asset",{}).get("version")!="2.0": raise AssetError("missing glTF 2.0 JSON chunk")
    return doc,binary

def accessor(doc,binary,index):
    try: a=doc["accessors"][index]; v=doc["bufferViews"][a["bufferView"]]
    except (IndexError,KeyError) as e: raise AssetError(f"invalid accessor {index}") from e
    if "sparse" in a: raise AssetError("sparse accessors are unsupported")
    if a["componentType"] not in COMP or a["type"] not in TYPES: raise AssetError(f"unsupported accessor {index}")
    fmt,size=COMP[a["componentType"]]; comps=TYPES[a["type"]]
    elem=size*comps; stride=v.get("byteStride",elem); base=v.get("byteOffset",0)+a.get("byteOffset",0)
    count=a.get("count",0)
    if count<0 or stride<elem or base+max(0,count-1)*stride+elem>len(binary): raise AssetError(f"accessor {index} outside BIN chunk")
    out=[]
    for row in range(count):
        vals=struct.unpack_from("<"+fmt*comps,binary,base+row*stride)
        if a.get("normalized") and a["componentType"]!=5126:
            if a["componentType"] in (5120,5122):
                bits=size*8; vals=tuple(max(-1.0,x/((1<<(bits-1))-1)) for x in vals)
            else: vals=tuple(x/((1<<(size*8))-1) for x in vals)
        out.append(vals[0] if comps==1 else tuple(float(x) for x in vals))
    return out

def ident(): return [1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1]
def mul(a,b):
    return [sum(a[k*4+r]*b[c*4+k] for k in range(4)) for c in range(4) for r in range(4)]
def node_matrix(n):
    if "matrix" in n:
        m=[float(x) for x in n["matrix"]]
        if len(m)!=16: raise AssetError("node matrix must have 16 values")
        return m
    tx,ty,tz=n.get("translation",(0,0,0)); sx,sy,sz=n.get("scale",(1,1,1))
    x,y,z,w=n.get("rotation",(0,0,0,1))
    xx,yy,zz=x*x,y*y,z*z; xy,xz,yz=x*y,x*z,y*z; wx,wy,wz=w*x,w*y,w*z
    return [(1-2*(yy+zz))*sx,2*(xy+wz)*sx,2*(xz-wy)*sx,0,
            2*(xy-wz)*sy,(1-2*(xx+zz))*sy,2*(yz+wx)*sy,0,
            2*(xz+wy)*sz,2*(yz-wx)*sz,(1-2*(xx+yy))*sz,0,tx,ty,tz,1]
def point(m,p):
    x,y,z=p; w=m[3]*x+m[7]*y+m[11]*z+m[15]
    if abs(w)<1e-9: w=1
    return ((m[0]*x+m[4]*y+m[8]*z+m[12])/w,
            (m[1]*x+m[5]*y+m[9]*z+m[13])/w,
            (m[2]*x+m[6]*y+m[10]*z+m[14])/w)
def normal(m,n):
    x,y,z=n; q=(m[0]*x+m[4]*y+m[8]*z,m[1]*x+m[5]*y+m[9]*z,m[2]*x+m[6]*y+m[10]*z)
    l=math.sqrt(sum(t*t for t in q))
    return tuple(t/l for t in q) if l>1e-9 else (0,1,0)
def tris(indices,mode):
    if mode==4:
        if len(indices)%3: raise AssetError("triangle index count is not divisible by three")
        return [tuple(indices[i:i+3]) for i in range(0,len(indices),3)]
    if mode==5: return [(indices[i],indices[i+1],indices[i+2]) if i%2==0 else (indices[i+1],indices[i],indices[i+2]) for i in range(len(indices)-2)]
    if mode==6: return [(indices[0],indices[i],indices[i+1]) for i in range(1,len(indices)-1)]
    raise AssetError(f"primitive mode {mode} is not triangle geometry")

def primitive_data(doc,binary,p,mesh_name,node_name,world):
    attrs=p.get("attributes",{})
    if "POSITION" not in attrs: raise AssetError(f"{mesh_name} has no POSITION")
    pos=[point(world,tuple(v)) for v in accessor(doc,binary,attrs["POSITION"])]
    nrm=[normal(world,tuple(v)) for v in accessor(doc,binary,attrs["NORMAL"])] if "NORMAL" in attrs else [(0,1,0)]*len(pos)
    uv=accessor(doc,binary,attrs["TEXCOORD_0"]) if "TEXCOORD_0" in attrs else [(0,0)]*len(pos)
    ids=[int(x) for x in accessor(doc,binary,p["indices"])] if "indices" in p else list(range(len(pos)))
    faces=tris(ids,p.get("mode",4))
    if "NORMAL" not in attrs:
        sums=[[0.0,0.0,0.0] for _ in pos]
        for a,b,c in faces:
            u=[pos[b][i]-pos[a][i] for i in range(3)]; v=[pos[c][i]-pos[a][i] for i in range(3)]
            f=(u[1]*v[2]-u[2]*v[1],u[2]*v[0]-u[0]*v[2],u[0]*v[1]-u[1]*v[0])
            for k in (a,b,c):
                for i in range(3): sums[k][i]+=f[i]
        nrm=[]
        for v in sums:
            l=math.sqrt(sum(x*x for x in v)) or 1
            nrm.append(tuple(x/l for x in v))
    mat=int(p.get("material",0)); mats=doc.get("materials",[])
    matname=mats[mat].get("name","Material") if mat<len(mats) else "Material"
    return {"name":mesh_name,"node":node_name,"material":mat,"matname":matname,
            "pos":pos,"normal":nrm,"uv":[tuple(float(x) for x in q[:2]) for q in uv],"faces":faces}

def collect(doc,binary):
    nodes=doc.get("nodes",[]); meshes=doc.get("meshes",[]); out=[]
    def visit(i,parent):
        if i<0 or i>=len(nodes): raise AssetError(f"invalid scene node {i}")
        n=nodes[i]; world=mul(parent,node_matrix(n))
        if "mesh" in n:
            mi=n["mesh"]
            if mi<0 or mi>=len(meshes): raise AssetError("node references missing mesh")
            m=meshes[mi]
            for p in m.get("primitives",[]): out.append(primitive_data(doc,binary,p,m.get("name",n.get("name","mesh")),n.get("name",f"node_{i}"),world))
        for child in n.get("children",[]): visit(child,world)
    scenes=doc.get("scenes",[]); scene=doc.get("scene",0)
    if scenes and 0<=scene<len(scenes):
        for root in scenes[scene].get("nodes",[]): visit(root,ident())
    else:
        children={c for n in nodes for c in n.get("children",[])}
        for i in range(len(nodes)):
            if i not in children: visit(i,ident())
    if not out: raise AssetError("active scene has no mesh primitives")
    return out

def make_parts(items):
    tire_ids=[i for i,p in enumerate(items) if "tire" in p["matname"].lower() or "tyre" in p["matname"].lower()]
    if not tire_ids: tire_ids=[i for i,p in enumerate(items) if "wheel" in (p["name"]+p["node"]).lower()]
    if not tire_ids: raise AssetError("cannot find a Tire/Wheel mesh to split")
    pts=[v for i in tire_ids for v in items[i]["pos"]]
    minx,maxx=min(v[0] for v in pts),max(v[0] for v in pts)  # transformed X = vehicle forward
    minz,maxz=min(v[2] for v in pts),max(v[2] for v in pts)  # transformed Z = vehicle lateral
    miny,maxy=min(v[1] for v in pts),max(v[1] for v in pts)
    spanx,spanz=maxx-minx,maxz-minz
    if spanx<100 or spanz<100: raise AssetError("Tire mesh does not contain four spatially separated wheels")
    front_x=minx+spanx*0.094; rear_x=maxx-spanx*0.094
    left_z=minz+spanz*0.094; right_z=maxz-spanz*0.094
    origin_x=(front_x+rear_x)*0.5; origin_z=(left_z+right_z)*0.5
    wheel_y=(miny+maxy)*0.5
    # Engine coordinates: X=lateral, Y=up, Z=forward. This GLB faces source -X.
    wheel_defs=[("Wheel_FL",front_x,left_z),("Wheel_FR",front_x,right_z),
                ("Wheel_RL",rear_x,left_z),("Wheel_RR",rear_x,right_z)]
    selected={name:[] for name,_,_ in wheel_defs}; trim=[]
    for source_id in tire_ids:
        item=items[source_id]
        for face in item["faces"]:
            p=[item["pos"][j] for j in face]
            cx=sum(v[0] for v in p)/3; cz=sum(v[2] for v in p)/3
            best=min(range(4),key=lambda k:(cx-wheel_defs[k][1])**2+(cz-wheel_defs[k][2])**2)
            name,wx,wz=wheel_defs[best]
            if abs(cx-wx)<=340 and abs(cz-wz)<=190: selected[name].append((source_id,face))
            else: trim.append((source_id,face))
    def build(name,mat,matname,faces,pivot=None):
        remap={}; vertices=[]; indices=[]
        pv=(0,0,0) if pivot is None else ((pivot[2]-origin_z)*.001,pivot[1]*.001,(origin_x-pivot[0])*.001)
        for source,face in faces:
            item=items[source]
            for old in face:
                key=(source,old); idx=remap.get(key)
                if idx is None:
                    p=item["pos"][old]; n=item["normal"][old]; uv=item["uv"][old]
                    v=((p[2]-origin_z)*.001,p[1]*.001,(origin_x-p[0])*.001)
                    if pivot is not None: v=tuple(v[i]-pv[i] for i in range(3))
                    nn=(n[2],n[1],-n[0]); l=math.sqrt(sum(x*x for x in nn)) or 1; nn=tuple(x/l for x in nn)
                    idx=len(vertices); remap[key]=idx; vertices.append(tuple(v)+tuple(nn)+tuple(uv))
                indices.append(idx)
        return {"name":name,"material":mat,"matname":matname,"vertices":vertices,"indices":indices,"pivot":pv}
    parts=[]
    for i,item in enumerate(items):
        if i in tire_ids: continue
        parts.append(build(item["matname"][:15],item["material"],item["matname"],[(i,f) for f in item["faces"]]))
    for name,wx,wz in wheel_defs:
        if len(selected[name])<100: raise AssetError(f"{name} split yielded only {len(selected[name])} triangles")
        tire=items[tire_ids[0]]
        parts.append(build(name,tire["material"],tire["matname"],selected[name],(wx,wheel_y,wz)))
    if trim:
        tire=items[tire_ids[0]]
        parts.append(build("Tire_Trim",tire["material"],tire["matname"],trim))
    return parts,{"wheel_triangles":{n:len(selected[n]) for n,_,_ in wheel_defs},
                  "unassigned_tire_triangles":len(trim),
                  "wheelbase_metres":(rear_x-front_x)*.001,
                  "track_width_metres":(right_z-left_z)*.001,
                  "engine_forward_axis":"-source_X"}

def write_mesh(parts,path):
    if len(parts)>12: raise AssetError("KMSH supports at most 12 parts")
    table=HEADER.size; blob=bytearray(HEADER.size+len(parts)*PART.size)
    HEADER.pack_into(blob,0,b"KMSH",1,len(parts),table); cursor=len(blob)
    for i,p in enumerate(parts):
        if len(p["vertices"])>65535 or any(x>65535 for x in p["indices"]): raise AssetError(f"{p['name']} exceeds 16-bit mesh limits")
        while cursor%4: blob.append(0); cursor+=1
        vb=b"".join(VERTEX.pack(*v) for v in p["vertices"]); vo=cursor; blob.extend(vb); cursor+=len(vb)
        while cursor%4: blob.append(0); cursor+=1
        ib=struct.pack("<"+"H"*len(p["indices"]),*p["indices"]); io=cursor; blob.extend(ib); cursor+=len(ib)
        PART.pack_into(blob,table+i*PART.size,p["name"].encode("ascii","replace")[:15].ljust(16,b"\0"),
                       p["material"],len(p["vertices"]),len(p["indices"]),vo,io,len(vb),len(ib),0,*p["pivot"])
    path.parent.mkdir(parents=True,exist_ok=True); path.write_bytes(blob)

def write_header(mesh_path,header_path):
    raw=mesh_path.read_bytes()
    lines=["#ifndef MONZA_BMW_E30_ASSET_H","#define MONZA_BMW_E30_ASSET_H",
           "#include <stddef.h>","#include <stdint.h>","static const uint8_t monza_bmw_e30_kmesh[] = {"]
    for i in range(0,len(raw),16): lines.append("    "+", ".join(f"0x{x:02X}" for x in raw[i:i+16])+",")
    lines+=["};","static const size_t monza_bmw_e30_kmesh_size = sizeof(monza_bmw_e30_kmesh);","#endif",""]
    header_path.parent.mkdir(parents=True,exist_ok=True); header_path.write_text("\n".join(lines),encoding="utf-8")

def main():
    ap=argparse.ArgumentParser(); ap.add_argument("glb",type=Path); ap.add_argument("--output",required=True,type=Path)
    ap.add_argument("--header",type=Path); ap.add_argument("--report",type=Path); args=ap.parse_args()
    try:
        doc,binary=read_glb(args.glb); primitives=collect(doc,binary); parts,split=make_parts(primitives)
        write_mesh(parts,args.output)
        if args.header: write_header(args.output,args.header)
        report={"source":args.glb.name,"source_bytes":args.glb.stat().st_size,"format":"KMSH","version":1,
                "vertex_stride_bytes":VERTEX.size,"part_count":len(parts),
                "parts":[{"name":p["name"],"material":p["matname"],"vertices":len(p["vertices"]),
                          "indices":len(p["indices"]),"triangles":len(p["indices"])//3,"pivot_metres":p["pivot"]} for p in parts],**split}
        text=json.dumps(report,indent=2); print(text)
        if args.report:
            args.report.parent.mkdir(parents=True,exist_ok=True); args.report.write_text(text+"\n",encoding="utf-8")
        return 0
    except (OSError,ValueError,KeyError,IndexError,struct.error) as e:
        print(f"GLB to KMSH conversion failed: {e}",file=sys.stderr); return 1

if __name__=="__main__": raise SystemExit(main())
