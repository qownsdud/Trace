"""TRACE offline test: original YOLOE-PF + V5.1 vs V5.2 filters.
Requires the unchanged verify_patrol_bag.py, patrol_v51.py and patrol_wall_map.py
in this directory. Reads only recorded data; never publishes robot commands.
"""
import argparse
import bisect
import csv
import hashlib
import json
import re
import time
from collections import Counter
from pathlib import Path

import cv2
import numpy as np
import yaml
from PIL import Image
from scipy.ndimage import distance_transform_edt
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.time import Time
from ultralytics import YOLOE
import patrol_v51 as old
from verify_patrol_bag import (
    RGB, DEPTH, INFO, MAP, load_bag, matrix, decode_depth,
    map_from_msg, CachedModel, draw,
)

def get_prompts(path):
    cfg = yaml.safe_load(path.read_text(encoding="utf-8-sig"))
    if not isinstance(cfg, dict) or len(cfg) != 75:
        raise ValueError("Expected the existing 75-item SigLIP classes.yaml dictionary")
    names = {}
    for key, variants in cfg.items():
        if not isinstance(variants, list) or not variants or not isinstance(variants[0], str):
            raise ValueError(f"Invalid class prompts for {key}")
        label = re.sub(r"^(?:a|an|the)\s+", "", variants[0].strip().lower())
        if label in names or label == "person":
            raise ValueError(f"Duplicate detector prompt: {label}")
        names[label] = key
    names["person"] = "person"
    return names

def check_external_map(msg, path, image_path):
    cfg = yaml.safe_load(path.read_text())
    if cfg.get("mode","trinary") != "trinary":
        raise ValueError("Expected trinary map")
    path_image = image_path or path.parent/cfg["image"]
    img = np.asarray(Image.open(path_image).convert("L"), dtype=float)
    p = img / 255 if cfg.get("negate",0) else 1-img/255
    occ = np.full(p.shape,-1,dtype=np.int16)
    occ[p > float(cfg["occupied_thresh"])] = 100
    occ[p < float(cfg["free_thresh"])] = 0
    m = msg.info
    yaw = Rotation.from_quat([m.origin.orientation.x,m.origin.orientation.y,
                                m.origin.orientation.z,m.origin.orientation.w]).as_euler("xyz")[2]
    recorded = np.asarray(msg.data,dtype=np.int16).reshape(m.height,m.width)
    if (not np.isclose(m.resolution,float(cfg["resolution"]),atol=1e-7)
            or not np.allclose([m.origin.position.x,m.origin.position.y,yaw],cfg["origin"],atol=1e-6)
            or not np.array_equal(np.flipud(occ),recorded)):
        raise ValueError("External YAML/PGM differs from bag map; do not mix coordinate systems")
    print(f"External map matched all {recorded.size} cells: {path_image}",flush=True)
    return {"matched_cells":int(recorded.size),"yaml":str(path),"image":str(path_image)}

class WallDistance:
    """Same depth sample and projection as WallMap; distance from occupied grid cells."""
    def __init__(self,wm):
        self.wm=wm
        if not np.any(wm.wall):
            raise ValueError("Map contains no occupied cells")
        self.dist=distance_transform_edt(~wm.wall)*wm.res

    def evidence(self,depth,mask,K,Tmap):
        y,x=np.where(mask)
        d=depth[y,x]
        ok=np.isfinite(d)&(d>=.2)&(d<=4.0)
        x,y,d=x[ok],y[ok],d[ok]
        if len(d)<10:
            return None
        idx=np.linspace(0,len(d)-1,min(512,len(d)),dtype=int)
        x,y,d=x[idx],y[idx],d[idx]
        xyz=np.vstack(((x-K[0,2])*d/K[0,0],(y-K[1,2])*d/K[1,1],d))
        mx,my=Tmap[:2,:3]@xyz+Tmap[:2,3:4]
        w=self.wm
        dx,dy=mx-w.ox,my-w.oy
        col=np.floor((w.c*dx+w.s*dy)/w.res).astype(int)
        row=w.wall.shape[0]-1-np.floor((-w.s*dx+w.c*dy)/w.res).astype(int)
        inside=(row>=0)&(row<w.wall.shape[0])&(col>=0)&(col<w.wall.shape[1])
        v=np.full(len(d),np.inf)
        v[inside]=self.dist[row[inside],col[inside]]
        return v

    @staticmethod
    def ratio(v,m):
        return float(np.mean(v<=m+1e-8)) if v is not None else 0.0

def fit_floor(depth,K,T):
    y,x=np.mgrid[0:depth.shape[0]:8,0:depth.shape[1]:8]
    d=depth[y,x]
    ok=np.isfinite(d)&(d>=.2)&(d<=4.)
    x,y,d=x[ok],y[ok],d[ok]

    p=np.column_stack((
        (x-K[0,2])*d/K[0,0],
        (y-K[1,2])*d/K[1,1],
        d
    ))
    p=p@T[:3,:3].T+T[:3,3]
    p=p[abs(p[:,2])<.12]

    if len(p)>2500:
        p=p[np.linspace(0,len(p)-1,2500,dtype=int)]

    if len(p)<100:
        return T,0.

    A=np.column_stack((p[:,:2],np.ones(len(p))))
    best=np.zeros(len(p),bool)
    rng=np.random.default_rng(55)

    for _ in range(48):
        i=rng.choice(len(p),3,replace=False)

        try:
            q=np.linalg.solve(A[i],p[i,2])
        except np.linalg.LinAlgError:
            continue

        if np.linalg.norm(q[:2])>.21 or abs(q[2])>.10:
            continue

        hit=abs(p[:,2]-A@q)<.018

        if hit.sum()>best.sum():
            best=hit

    ratio=float(best.mean())

    if best.sum()<80 or ratio<.55:
        return T,0.

    if np.min(np.ptp(p[best,:2],axis=0))<.25:
        return T,0.

    a,b,c=np.linalg.lstsq(
        A[best],p[best,2],rcond=None
    )[0]

    if np.hypot(a,b)>.21 or abs(c)>.10:
        return T,0.

    G=T.copy()
    G[2]=T[2]-a*T[0]-b*T[1]
    G[2,3]-=c
    G[2]/=np.sqrt(1+a*a+b*b)

    return G,ratio

def world_points(depth,K,Tmap,mask=None):
    if mask is None:
        y,x=np.mgrid[0:depth.shape[0]:10,0:depth.shape[1]:10]
        y,x=y.ravel(),x.ravel()
    else:
        y,x=np.where(mask)
    d=depth[y,x]
    ok=np.isfinite(d)&(d>=.2)&(d<=4.)
    x,y,d=x[ok],y[ok],d[ok]
    if len(d)>3000:
        i=np.linspace(0,len(d)-1,3000,dtype=int)
        x,y,d=x[i],y[i],d[i]
    p=np.column_stack(((x-K[0,2])*d/K[0,0],(y-K[1,2])*d/K[1,1],d))
    return p@Tmap[:3,:3].T+Tmap[:3,3]

def static_reference(path,target_map,scale,pitch):
    data,tf,_=load_bag(path)
    m=data[MAP][0][2]
    if (m.header.frame_id!=target_map.header.frame_id
            or m.info.width!=target_map.info.width
            or m.info.height!=target_map.info.height
            or m.info.resolution!=target_map.info.resolution
            or m.info.origin!=target_map.info.origin
            or list(m.data)!=list(target_map.data)):
        raise ValueError("Empty bag map differs from target bag map")
    ds=[r[0] for r in data[DEPTH]]
    cs=[r[0] for r in data[INFO]]
    counts=Counter();used=0;skipped=0
    for ts,_,msg in data[RGB][::15]:
        try:
            j=bisect.bisect_left(ds,ts)
            j=min(range(max(0,j-1),min(len(ds),j+1)),key=lambda k:abs(ds[k]-ts))
            if abs(ds[j]-ts)>40_000_000:continue
            k=max(0,bisect.bisect_right(cs,ts)-1)
            if abs(cs[k]-ts)>500_000_000:continue
            dm=data[DEPTH][j][2];info=data[INFO][k][2]
            frame=msg.header.frame_id
            if not(frame==dm.header.frame_id==info.header.frame_id):continue
            d=decode_depth(dm)
            if d.shape!=(info.height,info.width):continue
            K=np.asarray(info.p).reshape(3,4)[:,:3].copy()
            K[0,0]*=scale;K[1,1]*=scale
            when=Time.from_msg(msg.header.stamp)
            T=matrix(tf.lookup_transform("base_link",frame,when))
            T[:3,:3]=T[:3,:3]@Rotation.from_euler("x",-pitch,degrees=True).as_matrix()
            M=matrix(tf.lookup_transform(m.header.frame_id,"base_link",when))
            G,fit=fit_floor(d,K,T)
            if fit<=0:continue
            p=world_points(d,K,T)
            # Evaluate signed height with corrected camera-to-ground transform.
            cam=(p-T[:3,3])@T[:3,:3]
            h=cam@G[2,:3]+G[2,3]
            p=p[(h>.07)&(h<1.2)]
            p=p@M[:3,:3].T+M[:3,3]
            counts.update(set(map(tuple,np.floor(p/.10).astype(int))))
            used+=1
        except Exception as e:
            skipped+=1
            if skipped<=3:print("reference skip:",e,flush=True)
    ref={v for v,c in counts.items() if c>=3}
    if used<3 or not ref:
        raise RuntimeError("Insufficient empty-bag reference")
    print(f"STATIC REFERENCE: frames={used}, voxels={len(ref)}, errors={skipped}",flush=True)
    return ref,used

def detect_new(result,rgb,depth,K,T,evidence,wall_m,wall_ratio,floor_T=None,filter_3d=False,reference=None,Tmap=None):
    if result.masks is None:
        return []
    masks=result.masks.data.cpu().numpy()>0.5
    if len(masks)!=len(result.boxes) or masks.shape[1:]!=depth.shape:
        raise ValueError("YOLO mask count/shape mismatch")
    objects=[]
    for box,mask in zip(result.boxes,masks):
        name=result.names[int(box.cls.item())].lower()
        objects.append(dict(name=name,box=tuple(box.xyxy[0].tolist()),
                            conf=float(box.conf.item()),mask=mask,state="PENDING"))
    persons=[o for o in objects if o["name"] in old.PERSON]
    h,w=depth.shape
    hsv=cv2.cvtColor(rgb,cv2.COLOR_BGR2HSV)
    yellow=cv2.inRange(hsv,(18,70,100),(40,255,255))>0
    kept=[]
    for o in sorted(objects,key=lambda obj:old.area(obj["box"]),reverse=True):
        name=o["name"]
        x1,y1,x2,y2=o["box"]
        bw,bh=(x2-x1)/w,(y2-y1)/h
        # Do not let scene-size false detections become parents for containment.
        if name in old.BLACKLIST or name in old.PERSON:
            o["state"]="BLACKLIST"
            continue
        if bw*bh>=.80 or (bw>=.95 and bh>=.50):
            o["state"]="SCENE_BOX_HOLD"
            continue
        if name=="side cabinet" and (x1<=w*.02 or x2>=w*.98):
            o["state"]="STRUCTURE_HOLD"
            continue

        if bw>=.50 and name in {
            "plank","plywood","assembly line",
            "diving board","kitchen island"
        }:
            o["state"]="STRUCTURE_HOLD"
            continue

        if name=="extrude" and np.any(o["mask"]):
            if float(yellow[o["mask"]].mean())>=.35:
                o["state"]="TAPE_MARK_HOLD"
                continue

        if name in old.EDGE and (x1<=w*.02 or x2>=w*.98 or y2>=h*.98):
            o["state"]="EDGE"
            continue
        state=old.ground_state(depth,o["mask"],K,T if floor_T is None else floor_T)
        if state=="GROUND" and filter_3d and floor_T is not None:
            y,x=np.where(o["mask"])
            d=depth[y,x]
            ok=np.isfinite(d)&(d>=.2)&(d<=4.)

            if ok.sum()>=50 and ok.mean()>=.5:
                x,y,d=x[ok],y[ok],d[ok]

                if len(d)>1024:
                    i=np.linspace(0,len(d)-1,1024,dtype=int)
                    x,y,d=x[i],y[i],d[i]

                p=np.column_stack((
                    (x-K[0,2])*d/K[0,0],
                    (y-K[1,2])*d/K[1,1],d
                ))

                p=p@floor_T[:3,:3].T+floor_T[:3,3]

                span=(
                    np.quantile(p[:,:2],.95,axis=0)
                    -np.quantile(p[:,:2],.05,axis=0)
                )

                o["span_3d_m"]=float(np.linalg.norm(span))
                o["plane_p90_m"]=float(
                    np.quantile(abs(p[:,2]),.90)
                )

                if o["span_3d_m"]>=.80 and o["plane_p90_m"]<=.05:
                    state="WIDE_FLOOR_3D_HOLD"

        if state=="GROUND":
            v=evidence(o["mask"])
            if v is None:
                state="HOLD_MAP_DEPTH"
            else:
                for m,key in [(0,"wall_exact"),(.1,"wall_10cm"),(.15,"wall_15cm"),(.2,"wall_20cm")]:
                    o[key]=WallDistance.ratio(v,m)
                o["wall_near"]=WallDistance.ratio(v,wall_m)
                o["map_inside_fraction"]=float(np.isfinite(v).mean())
                if o["wall_exact"]>=.8:
                    state="WALL_MAP"
                elif (
                    (bw<=.25 and bh<=.25 and o["wall_10cm"]>=.85)
                    or
                    ((bw>.25 or bh>.25) and o["wall_near"]>=min(wall_ratio,.40))
                ):
                    # Hold for review, not proof it is a wall: real items may be near one.
                    state="WALL_NEAR_HOLD"
        if state=="GROUND" and reference is not None:
            p=world_points(depth,K,Tmap,o["mask"])
            if len(p)>=30:
                keys=np.floor(p/.10).astype(int)
                ratio=float(np.mean([tuple(v) in reference for v in keys]))
                o["static_overlap"]=ratio
                if ratio>=.80:
                    state="STATIC_MAP_HOLD"
        if state=="GROUND":
            state=old.person_state(depth,o,persons)
        if state=="CLEAR":
            for p in kept:
                a,b,c,d=p["box"]
                if (old.overlap(o["box"],(a-15,b-15,c+15,d+15))>=.8
                        and old.area(p["box"])>=old.area(o["box"])*1.5):
                    state="CONTAINMENT"
                    break
        if state=="CLEAR":
            state="ACCEPT";kept.append(o)
        o["state"]=state
    unique=[]
    for o in sorted(kept,key=lambda x:x["conf"],reverse=True):
        for p in unique:
            both=np.count_nonzero(o["mask"]&p["mask"])
            union=np.count_nonzero(o["mask"]|p["mask"])
            if both/max(1,union)>=.65:
                o["state"]="DUPLICATE";break
        if o["state"]=="ACCEPT":unique.append(o)
    return objects

def main():
    p=argparse.ArgumentParser()
    p.add_argument("--bag",type=Path,required=True)
    p.add_argument("--empty-bag",type=Path,required=True)
    p.add_argument("--model",default="yoloe-26s-seg-pf.pt")
    p.add_argument("--out",type=Path,required=True)
    p.add_argument("--map-yaml",type=Path)
    p.add_argument("--map-image",type=Path)
    p.add_argument("--device",default="cpu")
    p.add_argument("--wall-m",type=float,default=.15)
    p.add_argument("--wall-ratio",type=float,default=.60)
    p.add_argument("--start-frame",type=int,default=0)
    p.add_argument("--end-frame",type=int)
    p.add_argument("--stride",type=int,default=1)
    p.add_argument("--view",action="store_true")
    p.add_argument("--focal-scale",type=float,default=1280/704)
    p.add_argument("--pitch",type=float,default=4.0)
    a=p.parse_args()
    if (a.stride<1 or a.start_frame<0 or (a.end_frame is not None and a.end_frame<=a.start_frame)
            or not 0<=a.wall_m<=.30 or not 0<a.wall_ratio<=1
            or (a.map_image is not None and a.map_yaml is None)):
        p.error("Invalid frame range, wall distance/ratio, stride or map arguments")
    if "-pf" not in Path(a.model).stem:
        p.error("Use the original prompt-free YOLOE-PF model")
    a.out.mkdir(parents=True,exist_ok=False)
    (a.out/"prompts.json").write_text(json.dumps({"mode":"prompt_free","class_restriction":None},indent=2))
    rclpy.init(args=[])
    video=None
    try:
        data,tf,topics=load_bag(a.bag)
        if any(not data[t] for t in (RGB,DEPTH,INFO,MAP)):
            raise RuntimeError("Required recorded topic empty")
        mapmsg=data[MAP][0][2]
        external=check_external_map(mapmsg,a.map_yaml,a.map_image) if a.map_yaml else None
        wm=map_from_msg(mapmsg);wd=WallDistance(wm)
        reference,ref_frames=static_reference(a.empty_bag,mapmsg,a.focal_scale,a.pitch)
        (a.out/"static_reference.json").write_text(json.dumps({"voxel_m":.10,"frames":ref_frames,"voxels":sorted([list(map(int,k)) for k in reference])}))
        model=YOLOE(a.model)
        print("Original YOLOE-PF: unrestricted discovery",flush=True)
        ds=[x[0] for x in data[DEPTH]];ci=[x[0] for x in data[INFO]]
        start_ns=data[RGB][0][0]
        ids=range(*slice(a.start_frame,a.end_frame,a.stride).indices(len(data[RGB])))
        tally=Counter();old_states=Counter();new_states=Counter();t0=time.perf_counter();vn=0
        fields=["source_frame","seconds","rgb_stamp_ns","status","depth_delta_ms","video_frame",
                "floor_fit_ratio","raw_boxes","v56_accepted","v57_accepted","scene_hold","wall_near_hold","elapsed_seconds","error"]
        detfields=["source_frame","seconds","box_id","prompt","item_key","confidence","x1","y1","x2","y2",
                   "v56_state","v56_wall_overlap","v57_state","wall_exact","wall_10cm","wall_15cm","wall_20cm",
                   "wall_near","map_inside_fraction","span_3d_m","plane_p90_m","static_overlap"]
        with (a.out/"frames.csv").open("w",newline="",encoding="utf-8-sig") as ff, (a.out/"detections.csv").open("w",newline="",encoding="utf-8-sig") as df, (a.out/"manual_review.csv").open("w",newline="",encoding="utf-8-sig") as rf:
            fw=csv.DictWriter(ff,fieldnames=fields);fw.writeheader()
            dw=csv.DictWriter(df,fieldnames=detfields);dw.writeheader()
            rw=csv.writer(rf);rw.writerow(["source_frame","seconds","gt_objects","v56_true_positive","v57_true_positive",
                                           "v56_wall_fp","v57_wall_fp","v56_support_fp","v57_support_fp","notes"])
            for n,i in enumerate(ids):
                ts,log,msg=data[RGB][i];seconds=(ts-start_ns)/1e9;begin=time.perf_counter()
                row=dict(source_frame=i,seconds=f"{seconds:.6f}",rgb_stamp_ns=ts,status="OK")
                im=cv2.imdecode(np.frombuffer(bytes(msg.data),np.uint8),cv2.IMREAD_COLOR)
                if im is None:
                    fw.writerow(dict(row,status="INVALID_RGB"));tally["INVALID_RGB"]+=1;continue
                try:
                    j=bisect.bisect_left(ds,ts)
                    j=min(range(max(0,j-1),min(len(ds),j+1)),key=lambda k:abs(ds[k]-ts))
                    delta=(ds[j]-ts)/1e6;row["depth_delta_ms"]=f"{delta:.6f}"
                    if abs(delta)>40:raise ValueError("No depth within 40 ms")
                    k=max(0,bisect.bisect_right(ci,ts)-1)
                    if abs(ci[k]-ts)>500_000_000:raise ValueError("CameraInfo too far from RGB")
                    dm=data[DEPTH][j][2];info=data[INFO][k][2];frame=msg.header.frame_id
                    if not(frame==dm.header.frame_id==info.header.frame_id):raise ValueError("RGB-D frame mismatch")
                    d=decode_depth(dm)
                    if im.shape[:2]!=d.shape or im.shape[:2]!=(info.height,info.width):raise ValueError("Image alignment mismatch")
                    K=np.asarray(info.p).reshape(3,4)[:,:3].copy();K[0,0]*=a.focal_scale;K[1,1]*=a.focal_scale
                    when=Time.from_msg(msg.header.stamp)
                    T=matrix(tf.lookup_transform("base_link",frame,when))
                    T[:3,:3]=T[:3,:3]@Rotation.from_euler("x",-a.pitch,degrees=True).as_matrix()
                    try:
                        Tmap=matrix(tf.lookup_transform(mapmsg.header.frame_id,"base_link",when))@T
                    except Exception as e:
                        row.update(status="NO_MAP_TF",error=str(e));raise
                    result=model.predict(im,conf=.25,imgsz=640,retina_masks=True,device=a.device,verbose=False)[0]
                    raw=[dict(name=result.names[int(b.cls.item())].lower(),box=tuple(b.xyxy[0].tolist()),conf=float(b.conf.item()),state="RAW") for b in result.boxes]
                    G,fit=fit_floor(d,K,T)
                    before=detect_new(result,im,d,K,T,lambda m:wd.evidence(d,m,K,Tmap),a.wall_m,a.wall_ratio,floor_T=G,filter_3d=fit>0)
                    row["floor_fit_ratio"]=fit
                    after=detect_new(result,im,d,K,T,lambda m:wd.evidence(d,m,K,Tmap),a.wall_m,a.wall_ratio,floor_T=G,filter_3d=fit>0,reference=reference,Tmap=Tmap)
                    if len(before)!=len(raw) or len(after)!=len(raw):raise ValueError("Model box/mask count mismatch")
                    b=sum(o["state"]=="ACCEPT" for o in before);c=sum(o["state"]=="ACCEPT" for o in after)
                    scene=sum(o["state"]=="SCENE_BOX_HOLD" for o in after)
                    near=sum(o["state"]=="WALL_NEAR_HOLD" for o in after)
                    row.update(raw_boxes=len(raw),v56_accepted=b,v57_accepted=c,scene_hold=scene,wall_near_hold=near)
                    tally.update({"paired_frames":1,"raw_boxes":len(raw),"v56_accepted":b,"v57_accepted":c,
                                  "v56_frames_with_accept":int(b>0),"v57_frames_with_accept":int(c>0)})
                    old_states.update(o["state"] for o in before);new_states.update(o["state"] for o in after)
                    for idx,(r,g,f) in enumerate(zip(raw,before,after)):
                        dw.writerow(dict(source_frame=i,seconds=f"{seconds:.6f}",box_id=idx,prompt=r["name"],
                            item_key="UNCLASSIFIED",confidence=r["conf"],x1=r["box"][0],y1=r["box"][1],
                            x2=r["box"][2],y2=r["box"][3],v56_state=g["state"],v56_wall_overlap=g.get("wall_exact",""),
                            v57_state=f["state"],**{key:f.get(key,"") for key in detfields[13:]}))
                    panels=[draw(im,raw,f"YOLOE-PF RAW: {len(raw)}",True),draw(im,before,f"V5.6 BASELINE: {b}"),
                            draw(im,after,f"V5.7 STATIC {a.wall_m*100:.0f}cm: {c}")]
                    if i%10==0:rw.writerow([i,f"{seconds:.6f}"]+[""]*8)
                except Exception as e:
                    if row["status"]=="OK":row.update(status="ERROR",error=str(e))
                    panels=[draw(im,[],f"{row['status']}: NOT EVALUATED") for _ in range(3)]
                    if row["status"]=="ERROR":print(f"Frame {i}: {e}",flush=True)
                wide=np.hstack(panels)
                cv2.putText(wide,f"Frame {i} | {seconds:.2f}s",(10,wide.shape[0]-15),cv2.FONT_HERSHEY_SIMPLEX,.62,(255,255,255),2,cv2.LINE_AA)
                if video is None:
                    video=cv2.VideoWriter(str(a.out/"comparison.mp4"),cv2.VideoWriter_fourcc(*"mp4v"),10/a.stride,(wide.shape[1],wide.shape[0]))
                    if not video.isOpened():raise RuntimeError("Cannot open MP4 writer")
                video.write(wide);row["video_frame"]=vn;vn+=1
                row["elapsed_seconds"]=f"{time.perf_counter()-begin:.4f}";fw.writerow(row);tally[row["status"]]+=1
                if (n+1)%10==0:
                    ff.flush();df.flush();rf.flush()
                    print(f"{n+1}/{len(ids)} frame={i} status={row['status']} v56={row.get('v56_accepted','-')} v57={row.get('v57_accepted','-')}",flush=True)
                if a.view:
                    scale=min(1,1800/wide.shape[1]);cv2.imshow("TRACE V5.7 STATIC offline",cv2.resize(wide,(int(wide.shape[1]*scale),int(wide.shape[0]*scale))))
                    if cv2.waitKey(1)&255==ord("q"):break
        model_path=Path(getattr(model,"ckpt_path",None) or a.model)
        summary=dict(bag=str(a.bag),model=str(model_path),model_sha256=hashlib.sha256(model_path.read_bytes()).hexdigest() if model_path.is_file() else None,
                     detector_mode="prompt_free",class_restriction=None,device=a.device,external_map=external,wall_m=a.wall_m,wall_ratio=a.wall_ratio,
                     scene_rule="area>=0.80 OR width>=0.95 AND height>=0.50",focal_scale=a.focal_scale,pitch=a.pitch,
                     confidence=.25,imgsz=640,stride=a.stride,source_frames=len(data[RGB]),selected_frames=len(ids),video_frames=vn,
                     counts=dict(tally),v56_states=dict(old_states),v57_states=dict(new_states),ground_truth_verified=False,experiment='STATIC_MAP_ONLY',empty_bag=str(a.empty_bag),reference_frames=ref_frames,reference_voxels=len(reference),static_overlap_threshold=.80,span_threshold_m=.80,plane_p90_threshold_m=.05,
                     elapsed_seconds=time.perf_counter()-t0,
                     source_sha256={name:hashlib.sha256((Path(__file__).resolve().parent/name).read_bytes()).hexdigest() for name in ("patrol_v51.py","patrol_wall_map.py","verify_patrol_bag.py","verify_patrol_v54.py","verify_patrol_v55_ransac.py","verify_patrol_v56_geometry.py","verify_patrol_v57_static.py")})
        (a.out/"summary.json").write_text(json.dumps(summary,indent=2,ensure_ascii=False))
        print(json.dumps(summary,indent=2,ensure_ascii=False),flush=True)
        if not tally["paired_frames"]:raise RuntimeError("No paired frames evaluated. See frames.csv")
        print("RESULT:",a.out,flush=True)
    finally:
        if video:video.release()
        if a.view:cv2.destroyAllWindows()
        if rclpy.ok():rclpy.shutdown()

if __name__=="__main__":
    main()
