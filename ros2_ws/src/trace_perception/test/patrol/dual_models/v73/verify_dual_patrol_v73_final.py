"""TRACE dual model -> ground, SLAM and existing spatial guards.
Offline only. Requires verify_dual_patrol.py, verify_patrol_bag.py,
patrol_v51.py, patrol_wall_map.py, verify_patrol_v57_static.py unchanged.
The two detectors, prompts, confidence and fusion are reused from RGB-only test.
"""
import argparse
import bisect
import csv
import json
import time
from collections import Counter, defaultdict
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.time import Time
from scipy.ndimage import label as cc_label
from scipy.spatial.transform import Rotation
from ultralytics import YOLO, YOLOE

import verify_dual_patrol as dual
import patrol_v51 as old
from verify_patrol_bag import RGB, DEPTH, INFO, MAP, load_bag, matrix, decode_depth, map_from_msg
from verify_patrol_v57_static import fit_floor, static_reference, world_points, WallDistance

CONF, IMGSZ = .15, 640
FOCAL_SCALE, PITCH = 1280/704, 4.
WALL_M, WALL_RATIO = .15, .60


def infer_masks(model, im, source, device, mapping=None):
    # Preserve the exact phase-1 inference and box IDs. Capture actual masks
    # without running the model a second time.
    class Capture:
        task = model.task
        def predict(self, *args, **kwargs):
            self.result = model.predict(*args, **kwargs)
            return self.result
    cap = Capture()
    rows, elapsed = dual.infer(cap, im, source, CONF, IMGSZ, device, mapping)
    result = cap.result[0]
    if result.masks is not None:
        masks = result.masks.data.cpu().numpy() > .5
        if masks.shape[1:] != im.shape[:2] or len(masks) != len(result.boxes):
            raise ValueError("Segmentation mask alignment mismatch")
        for r in rows:
            r["mask"] = masks[int(r["det_id"].split(":")[-1])]
    return rows, elapsed


def valid_depth(d):
    return np.isfinite(d) & (d >= .2) & (d <= 4.)


def bbox_depth_mask(depth, box):
    """Detection-only fallback: depth-consistent central ROI, NOT a true mask.
    Require valid depth and a connected component extending into lower box.
    Missing or ambiguous support stays HOLD, never an automatic acceptance.
    """
    h,w = depth.shape
    x1,y1,x2,y2 = box
    x1,x2 = max(0,int(np.floor(x1))), min(w,int(np.ceil(x2)))
    y1,y2 = max(0,int(np.floor(y1))), min(h,int(np.ceil(y2)))
    bw,bh = x2-x1,y2-y1
    if bw<5 or bh<4:return None,0.
    trim = int(bw*.10)
    x1+=trim;x2-=trim
    roi=depth[y1:y2,x1:x2];hh,ww=roi.shape
    ok=valid_depth(roi)
    bottom=np.arange(hh)[:,None]>=int(hh*.70)
    bottom=np.broadcast_to(bottom,roi.shape)
    coverage=float(ok.mean())
    if coverage<.50 or ok[bottom].mean()<.50 or np.count_nonzero(ok&bottom)<6:
        return None,coverage
    cy0,cy1=int(hh*.25),max(int(hh*.75),int(hh*.25)+1)
    cx0,cx1=int(ww*.25),max(int(ww*.75),int(ww*.25)+1)
    center=roi[cy0:cy1,cx0:cx1]
    seed=center[valid_depth(center)]
    if len(seed)<4:return None,coverage
    median=float(np.median(seed))
    coherent=ok & (abs(roi-median)<=max(.04,.025*median))
    labels,n=cc_label(coherent)
    if n==0:return None,coverage
    core=labels[cy0:cy1,cx0:cx1].ravel()
    counts=np.bincount(core,minlength=n+1);counts[0]=0
    k=int(counts.argmax())
    if counts[k]==0:return None,coverage
    chosen=labels==k
    if chosen.mean()<.30 or np.count_nonzero(chosen&bottom)<6 or chosen[bottom].mean()<.30:
        return None,coverage
    mask=np.zeros(depth.shape,bool);mask[y1:y2,x1:x2]=chosen
    return mask,coverage


def mask_for(o, general, depth):
    if o.get("mask") is not None:return o["mask"],"segmentation",1.
    parent=general.get(o.get("parent_id"))
    if parent is not None and parent.get("mask") is not None:
        # The exact general detection was associated by the phase-1 fusion.
        # Intersect its mask with specialist box to avoid importing background.
        h,w=depth.shape;x,y,X,Y=o["box"]
        x,y,X,Y=max(0,int(np.floor(x))),max(0,int(np.floor(y))),min(w,int(np.ceil(X))),min(h,int(np.ceil(Y)))
        m=np.zeros(depth.shape,bool);m[y:Y,x:X]=parent["mask"][y:Y,x:X]
        if m.sum()>=10:return m,"matched_segmentation",1.
    m,c=bbox_depth_mask(depth,o["box"])
    return m,"bbox_depth_proxy",c


class MapGuard:
    def __init__(self,msg):
        self.wm=map_from_msg(msg)
        self.wd=WallDistance(self.wm)
        self.grid=np.asarray(msg.data,dtype=np.int16).reshape(msg.info.height,msg.info.width)
    def cells(self,points):
        w=self.wm
        dx,dy=(np.asarray(points)-[w.ox,w.oy]).T
        col=np.floor((w.c*dx+w.s*dy)/w.res).astype(int)
        row=np.floor((-w.s*dx+w.c*dy)/w.res).astype(int)
        inside=(row>=0)&(row<self.grid.shape[0])&(col>=0)&(col<self.grid.shape[1])
        val=np.full(len(row),-2,dtype=int)
        val[inside]=self.grid[row[inside],col[inside]]
        return val
    def evaluate(self,o,depth,K,Tmap):
        mask=o["mask"];y,x=np.where(mask)
        d=depth[y,x];ok=valid_depth(d)
        if np.count_nonzero(ok)<10:return "HOLD_MAP_DEPTH"
        bottom=y>=np.quantile(y,.70)
        p=np.column_stack(((x[ok]-K[0,2])*d[ok]/K[0,0],(y[ok]-K[1,2])*d[ok]/K[1,1],d[ok]))
        points=p@Tmap[:2,:3].T+Tmap[:2,3]
        support=points[bottom[ok]]
        if len(support)<6:return "HOLD_MAP_DEPTH"
        center=np.median(support,axis=0)
        cell=int(self.cells(center[None,:])[0])
        origin=Tmap[:2,3]
        # Retain V5.6 wall thresholds, and log V5.9-style ray evidence.
        v=self.wd.evidence(depth,mask,K,Tmap)
        if v is None:return "HOLD_MAP_DEPTH"
        vals=self.cells(points)
        o.update(map_x=float(center[0]),map_y=float(center[1]),map_cell=cell,
                 map_outside_ratio=float(np.mean(vals==-2)),
                 map_unknown_ratio=float(np.mean(vals==-1)),
                 map_free_ratio=float(np.mean(vals==0)),
                 wall_exact=self.wd.ratio(v,0),wall_10cm=self.wd.ratio(v,.10),
                 wall_near=self.wd.ratio(v,WALL_M))
        if cell==-2 or o["map_outside_ratio"]>=.80:return "MAP_OUTSIDE_HOLD"
        if cell==-1 or o["map_unknown_ratio"]>=.80:return "MAP_UNKNOWN_HOLD"
        if cell>65 or o["wall_exact"]>=.80:return "WALL_MAP"
        if cell!=0 or o["map_free_ratio"]<.80:return "MAP_MIXED_HOLD"
        if int(self.cells(origin[None,:])[0])!=0:return "HOLD_MAP_ORIGIN"
        idx=np.linspace(0,len(points)-1,min(128,len(points)),dtype=int)
        blocked=[]
        for pt in points[idx]:
            delta=pt-origin;length=np.linalg.norm(delta)
            if length<=.30:blocked.append(False);continue
            steps=np.arange(.15,length-.15,self.wm.res/2)
            ray=origin+steps[:,None]*delta/length
            blocked.append(bool(np.any(self.cells(ray)>65)))
        o["map_blocked_ratio"]=float(np.mean(blocked))
        if o["map_blocked_ratio"]>=.80:return "MAP_OCCLUDED_HOLD"
        h,w=depth.shape;x,y,X,Y=o["box"];bw,bh=(X-x)/w,(Y-y)/h
        if ((bw<=.25 and bh<=.25 and o["wall_10cm"]>=.85)
                or ((bw>.25 or bh>.25) and o["wall_near"]>=min(WALL_RATIO,.40))):
            return "WALL_NEAR_HOLD"
        return "CLEAR"


def floor_filter(o,depth,K,G,fit,yellow):
    if fit<=0:return "HOLD_FLOOR"
    m=o["mask"]
    y,x=np.where(m);d=depth[y,x];ok=valid_depth(d)
    if ok.sum()<10:return "HOLD_DEPTH"
    bottom=y>=np.quantile(y,.70)
    p=np.column_stack(((x[ok]-K[0,2])*d[ok]/K[0,0],(y[ok]-K[1,2])*d[ok]/K[1,1],d[ok]))
    p=p@G[:3,:3].T+G[:3,3]
    if np.any(bottom[ok]):o["ground_low_m"]=float(np.quantile(p[bottom[ok],2],.20))
    o["ground_high_m"]=float(np.quantile(p[:,2],.90))
    state=old.ground_state(depth,m,K,G)

    if state == "HOLD_HEIGHT":
        low = o.get("ground_low_m")
        high = o.get("ground_high_m")

        if low is not None and high is not None:
            if -0.03 <= low <= 0.05 and high < 0.005:
                state = "GROUND"

    if state!="GROUND":return state
    # Reuse V5.6 wide-planar shape exclusion.
    if ok.sum()>=50 and ok.mean()>=.50:
        span=np.quantile(p[:,:2],.95,axis=0)-np.quantile(p[:,:2],.05,axis=0)
        o["span_3d_m"]=float(np.linalg.norm(span))
        o["plane_p90_m"]=float(np.quantile(abs(p[:,2]),.90))
        if o["span_3d_m"]>=.80 and o["plane_p90_m"]<=.05:return "WIDE_FLOOR_3D_HOLD"
    # The old floor-tape label was 'extrude'; 75-class model calls it 'toy'.
    # Require BOTH yellow and near-planar depth (do not reject all yellow toys).
    if o["item_key"]=="toy" or o["raw_class"]=="extrude":
        o["yellow_ratio"]=float(yellow[m].mean())
        if o["yellow_ratio"]>=.35 and float(np.quantile(abs(p[:,2]),.90))<=.02:
            return "TAPE_MARK_HOLD"
    return "GROUND"



EQUIPMENT_CLASSES = {"__dock__"}

def equipment_xy(o, depth, K, Tmap):
    mask = o.get("mask")
    if mask is None:
        return

    y, x = np.where(mask)
    if len(y) < 10:
        return

    d = depth[y, x]
    ok = valid_depth(d)
    bottom = y >= np.quantile(y, .70)
    ok = ok & bottom

    if np.count_nonzero(ok) < 6:
        return

    p = np.column_stack((
        (x[ok] - K[0,2]) * d[ok] / K[0,0],
        (y[ok] - K[1,2]) * d[ok] / K[1,1],
        d[ok]
    ))

    points = p @ Tmap[:2,:3].T + Tmap[:2,3]
    center = np.median(points, axis=0)

    o["equipment_map_x"] = float(center[0])
    o["equipment_map_y"] = float(center[1])
    o["equipment_depth_points"] = len(points)


def equipment_overlap(box, equipment):
    x, y, X, Y = box
    area = max(1e-9, (X-x)*(Y-y))
    ratios = []

    for e in equipment:
        a, b, c, d = e["box"]
        inter = (
            max(0, min(X,c)-max(x,a))
            * max(0, min(Y,d)-max(y,b))
        )
        ratios.append(inter / area)

    return max(ratios, default=0.0)


def filtered(fused,gg,depth,rgb,K,G,fit,Tmap,guard,reference):
    general={o["det_id"]:o for o in gg}
    persons=[dict(o,mask=o["mask"]) for o in gg if o["item_key"]=="__person__" and o.get("mask") is not None]
    yellow=cv2.inRange(cv2.cvtColor(rgb,cv2.COLOR_BGR2HSV),(18,70,100),(40,255,255))>0
    result=[]
    equipment = [
        o for o in gg
        if o["item_key"] in EQUIPMENT_CLASSES
    ]
    h,w=depth.shape
    for raw in fused:
        o=dict(raw);o.update(ground_state="NOT_CHECKED",map_state="NOT_CHECKED",state="PENDING")
        m,kind,c=mask_for(o,general,depth)
        o.update(mask=m,mask_kind=kind,bbox_depth_coverage=c)

        equipment_xy(o, depth, K, Tmap)

        if o["item_key"] in EQUIPMENT_CLASSES:
            o["state"] = (
                "HOLD_DOCK_CLASS"
                if o["item_key"] == "__dock__"
                else "HOLD_ROBOT_CLASS"
            )
            result.append(o)
            continue

        o["equipment_overlap"] = equipment_overlap(
            o["box"], equipment
        )
        x,y,X,Y=o["box"];bw,bh=(X-x)/w,(Y-y)/h
        if o["raw_class"] in old.BLACKLIST or o["raw_class"] in old.PERSON:
            state="BLACKLIST"
        elif bw*bh>=.80 or (bw>=.95 and bh>=.50):
            state="SCENE_BOX_HOLD"
        elif o["raw_class"] in {"side cabinet","kitchen island"} or (bw>=.5 and o["raw_class"] in {"plank","plywood","assembly line","diving board"}):
            state="STRUCTURE_HOLD"
        elif o["raw_class"] in old.EDGE and (x<=w*.02 or X>=w*.98 or Y>=h*.98):
            state="EDGE"
        elif m is None:
            state="HOLD_DEPTH_PROXY"
        else:
            state=floor_filter(o,depth,K,G,fit,yellow)
        o["ground_state"]=state
        if state=="GROUND":
            state=guard.evaluate(o,depth,K,Tmap);o["map_state"]=state
        if state=="CLEAR" and reference is not None:
            p=world_points(depth,K,Tmap,o["mask"])
            if len(p)>=30:
                ratio=float(np.mean([tuple(v) in reference for v in np.floor(p/.10).astype(int)]))
                o["static_overlap"]=ratio
                if ratio>=.80:state="STATIC_MAP_HOLD"
        if state=="CLEAR" and o["equipment_overlap"] >= .80:
            state="HOLD_EQUIPMENT_OVERLAP"

        if state=="CLEAR":
            state=old.person_state(depth,o,persons)
        o["state"]="ACCEPT" if state=="CLEAR" else state
        result.append(o)
    # Existing containment, then mask IoU deduplication. Run only on
    # spatially accepted candidates so failed boxes cannot hide real objects.
    kept=[]
    for o in sorted(result,key=lambda q:old.area(q["box"]),reverse=True):
        if o["state"]!="ACCEPT":continue
        for p in kept:
            a,b,c,d=p["box"]
            if old.overlap(o["box"],(a-15,b-15,c+15,d+15))>=.8 and old.area(p["box"])>=old.area(o["box"])*1.5:
                o["state"]="CONTAINMENT";break
        if o["state"]=="ACCEPT":kept.append(o)
    unique=[]
    for o in sorted(kept,key=lambda q:q["confidence"],reverse=True):
        for p in unique:
            m,n=o["mask"],p["mask"]
            mask_iou=np.count_nonzero(m&n)/max(1,np.count_nonzero(m|n))
            # Same tuned detector may label one passport as both classes.
            same_source_box=(o["source"]==p["source"]=="specialist" and dual.iou(o["box"],p["box"])>=.80)
            if mask_iou>=.65 or same_source_box:
                o["state"]="DUPLICATE";break
        if o["state"]=="ACCEPT":unique.append(o)
    return result


def panel(im,rows,title,predicate,color):
    out=im.copy()
    for o in rows:
        if not predicate(o):continue
        x,y,X,Y=map(int,o["box"])
        cv2.rectangle(out,(x,y),(X,Y),color,2)
        cv2.putText(out,f"{o['item_key']} {o['confidence']:.2f}",(x,max(40,y-4)),cv2.FONT_HERSHEY_SIMPLEX,.40,color,1,cv2.LINE_AA)
    cv2.rectangle(out,(0,0),(out.shape[1],34),(20,20,20),-1)
    cv2.putText(out,title,(8,23),cv2.FONT_HERSHEY_SIMPLEX,.55,(255,255,255),2,cv2.LINE_AA)
    return out


FIELDS=["source_frame","seconds","det_id","source","raw_class","item_key","confidence","x1","y1","x2","y2",
        "parent_id","merge_iou","mask_kind","bbox_depth_coverage","ground_state","ground_low_m","ground_high_m",
        "span_3d_m","plane_p90_m","yellow_ratio","map_state","map_x","map_y","map_cell","map_free_ratio",
        "map_outside_ratio","map_unknown_ratio","wall_exact","wall_10cm","wall_near","map_blocked_ratio","static_overlap","state"]


FIELDS = list(FIELDS) + [
    "equipment_map_x",
    "equipment_map_y",
    "equipment_depth_points",
    "equipment_overlap",
]

def main():
    p=argparse.ArgumentParser(description=__doc__)
    for x in ("bag","general-model","special-model","classes","out"):
        p.add_argument("--"+x,type=Path,required=True)
    p.add_argument("--empty-bag",type=Path,help="Optional previous V5.7 empty reference, same map")
    p.add_argument("--device",default="cpu")
    p.add_argument("--start-frame",type=int,default=200);p.add_argument("--end-frame",type=int,default=350)
    p.add_argument("--stride",type=int,default=1);p.add_argument("--view",action="store_true")
    a=p.parse_args()
    if a.stride<1 or a.start_frame<0 or a.end_frame<=a.start_frame:p.error("Invalid range")
    if "-pf" in a.general_model.stem:p.error("General model must be promptable YOLOE")
    for v in (a.bag,a.general_model,a.special_model,a.classes,a.empty_bag):
        if v is not None and not v.exists():p.error(f"Missing {v}")
    import yaml


    prompts = yaml.safe_load(
        a.classes.read_text(encoding="utf-8-sig")
    )

    assert isinstance(prompts, dict)
    assert prompts.get("person") == "__person__"
    assert "__dock__" in prompts.values()
    assert "__robot__" not in prompts.values()

    a.out.mkdir(parents=True,exist_ok=False)
    (a.out/"prompts.json").write_text(json.dumps(prompts,indent=2))
    tally=Counter();states=Counter();before_cls=Counter();after_cls=Counter()
    timings=[];writer=None;t0=time.perf_counter();meta={"complete":False,"ground_truth_verified":False}
    rclpy.init(args=[])
    try:
        data,tf,topics=load_bag(a.bag)
        if any(not data[t] for t in (RGB,DEPTH,INFO,MAP)):raise ValueError("Missing required topic")
        msgmap=data[MAP][0][2];guard=MapGuard(msgmap)
        reference=None
        if a.empty_bag:
            reference,num=static_reference(a.empty_bag,msgmap,FOCAL_SCALE,PITCH)
            meta.update(static_reference_frames=num,static_reference_voxels=len(reference))
        general=YOLOE(str(a.general_model));general.set_classes(list(prompts))
        special=YOLO(str(a.special_model))
        if general.task!="segment" or special.task!="detect" or dual.names_set(special.names)!=dual.SPECIAL_CLASSES:
            raise ValueError(f"Unexpected model types/classes: {general.task}, {special.task}, {special.names}")
        ds=[q[0] for q in data[DEPTH]];cs=[q[0] for q in data[INFO]]
        ids=list(range(*slice(a.start_frame,a.end_frame,a.stride).indices(len(data[RGB]))))
        if not ids:raise ValueError("Empty frame range")
        meta.update(bag=str(a.bag),empty_bag=str(a.empty_bag) if a.empty_bag else None,
                    general_model=str(a.general_model),special_model=str(a.special_model),
                    models_sha256={k:dual.sha(v) for k,v in [("general",a.general_model),("specialist",a.special_model)]},
                    classes_sha256=dual.sha(a.classes),source_frames=len(data[RGB]),selected_frames=len(ids),
                    start_frame=ids[0],end_frame_exclusive=a.end_frame,stride=a.stride,device=a.device,
                    scope="offline RGB-D/TF/recorded SLAM; no robot commands",
                    parallel=False,confidence=CONF,imgsz=IMGSZ,focal_scale=FOCAL_SCALE,pitch=PITCH,
                    static_enabled=reference is not None,wall_m=WALL_M,wall_ratio=WALL_RATIO,
                    floor_fit_required=True,map_free_min=.80,map_blocked_ratio=.80,
                    mask_fallback="depth-coherent bbox ROI; unverified proxy",
                    source_sha256={n:dual.sha(Path(__file__).parent/n) for n in
                    ("verify_dual_patrol.py","verify_patrol_bag.py","patrol_v51.py","patrol_wall_map.py",
                     "verify_patrol_v57_static.py",Path(__file__).name)})
        ff=["source_frame","seconds","rgb_stamp_ns","status","depth_delta_ms","floor_fit_ratio","raw","ground","map","accepted","seconds_used","error","video_frame"]
        first=data[RGB][0][0]
        with (a.out/"frames.csv").open("w",newline="",encoding="utf-8-sig") as f, (a.out/"detections.csv").open("w",newline="",encoding="utf-8-sig") as dfile, (a.out/"manual_review.csv").open("w",newline="",encoding="utf-8-sig") as rf:
            fw=csv.DictWriter(f,fieldnames=ff);fw.writeheader()
            dw=csv.DictWriter(dfile,fieldnames=FIELDS);dw.writeheader()
            rw=csv.writer(rf);rw.writerow(["source_frame","seconds","ground_truth","detected_items","missed_items","false_positives","notes"])
            for i in ids:
                ts,_,msg=data[RGB][i];sec=(ts-first)/1e9;begin=time.perf_counter()
                row=dict(source_frame=i,seconds=sec,rgb_stamp_ns=ts,status="OK")
                im=cv2.imdecode(np.frombuffer(bytes(msg.data),np.uint8),cv2.IMREAD_COLOR)
                if im is None:raise ValueError(f"Invalid RGB {i}")
                gg,_=infer_masks(general,im,"general",a.device,prompts)
                ss,_=infer_masks(special,im,"specialist",a.device)
                generic_items = [
                    o for o in gg
                    if o["item_key"] not in EQUIPMENT_CLASSES
                ]
                fused,merges=dual.fuse(generic_items,ss)
                fused.extend(
                    dict(o) for o in gg
                    if o["item_key"] in EQUIPMENT_CLASSES
                )
                before_cls.update(o["item_key"] for o in fused);row["raw"]=len(fused)
                tally.update(raw=len(fused),merged=len(merges))
                try:
                    j=bisect.bisect_left(ds,ts);j=min(range(max(0,j-1),min(len(ds),j+1)),key=lambda k:abs(ds[k]-ts))
                    delta=(ds[j]-ts)/1e6;row["depth_delta_ms"]=delta
                    if abs(delta)>40:raise ValueError("No depth within 40 ms")
                    k=max(0,bisect.bisect_right(cs,ts)-1)
                    if abs(cs[k]-ts)>500_000_000:raise ValueError("CameraInfo too far")
                    dm=data[DEPTH][j][2];info=data[INFO][k][2];frame=msg.header.frame_id
                    if not(frame==dm.header.frame_id==info.header.frame_id):raise ValueError("RGB-D frame mismatch")
                    depth=decode_depth(dm)
                    if im.shape[:2]!=depth.shape or depth.shape!=(info.height,info.width):raise ValueError("RGB-D alignment mismatch")
                    K=np.asarray(info.p).reshape(3,4)[:,:3].copy();K[0,0]*=FOCAL_SCALE;K[1,1]*=FOCAL_SCALE
                    when=Time.from_msg(msg.header.stamp)
                    T=matrix(tf.lookup_transform("base_link",frame,when))
                    T[:3,:3]=T[:3,:3]@Rotation.from_euler("x",-PITCH,degrees=True).as_matrix()
                    Tmap=matrix(tf.lookup_transform(msgmap.header.frame_id,"base_link",when))@T
                    G,fit=fit_floor(depth,K,T);row["floor_fit_ratio"]=fit
                except Exception as e:
                    row.update(status="HOLD_SENSOR_OR_TF",error=str(e))
                    result=[dict(o,ground_state="NOT_CHECKED",map_state="NOT_CHECKED",state="HOLD_SENSOR_OR_TF") for o in fused]
                else:
                    # Logic errors are not converted into sensor holds.
                    result=filtered(fused,gg,depth,im,K,G,fit,Tmap,guard,reference)
                    if fit<=0:row["status"]="HOLD_FLOOR"
                ng=sum(o["ground_state"]=="GROUND" for o in result)
                nm=sum(o["map_state"]=="CLEAR" for o in result)
                na=sum(o["state"]=="ACCEPT" for o in result)
                row.update(ground=ng,map=nm,accepted=na)
                tally.update(ground=ng,map=nm,accepted=na,frames_with_accept=int(na>0))
                for o in result:
                    states[o["state"]]+=1
                    if o["state"]=="ACCEPT":after_cls[o["item_key"]]+=1
                    x,y,X,Y=o["box"]
                    dw.writerow(dict(source_frame=i,seconds=sec,x1=x,y1=y,x2=X,y2=Y,**{k:o[k] for k in FIELDS if k in o}))
                rw.writerow([i,sec,"","","","",""])
                A=panel(im,result,f"A DUAL RAW: {len(result)}",lambda o:True,(0,185,255))
                B=panel(im,result,f"B FLOOR / DEPTH: {ng}",lambda o:o["ground_state"]=="GROUND",(255,200,0))
                C=panel(im,result,f"C SLAM MAP: {nm}",lambda o:o["map_state"]=="CLEAR",(255,160,0))
                D=panel(im,result,f"D FINAL: {na} {row['status']}",lambda o:o["state"]=="ACCEPT",(0,255,0))
                wide=np.vstack((np.hstack((A,B)),np.hstack((C,D))))
                cv2.putText(wide,f"Frame {i} | {sec:.2f}s",(10,wide.shape[0]-12),cv2.FONT_HERSHEY_SIMPLEX,.65,(255,255,255),2)
                if writer is None:
                    writer=cv2.VideoWriter(str(a.out/"comparison.mp4"),cv2.VideoWriter_fourcc(*"mp4v"),10/a.stride,(wide.shape[1],wide.shape[0]))
                    if not writer.isOpened():raise RuntimeError("Cannot open video writer")
                writer.write(wide);row["video_frame"]=tally["processed_frames"]
                elapsed=time.perf_counter()-begin;timings.append(elapsed);row["seconds_used"]=elapsed
                fw.writerow(row);tally["processed_frames"]+=1;tally[row["status"]]+=1
                if tally["processed_frames"]%10==0:
                    for file in (f,dfile,rf):file.flush()
                    print(f"{tally['processed_frames']}/{len(ids)} frame={i} {row['status']} raw={len(result)} floor={ng} map={nm} final={na}",flush=True)
                if a.view:
                    cv2.imshow("TRACE dual / floor / map / final",cv2.resize(wide,(1060,1060)))
                    if cv2.waitKey(1)&255==ord("q"):break
        meta["complete"]=tally["processed_frames"]==len(ids)
    except BaseException as e:
        meta["error"]=f"{type(e).__name__}: {e}";raise
    finally:
        if writer:writer.release()
        if a.view:cv2.destroyAllWindows()
        if rclpy.ok():rclpy.shutdown()
        meta.update(counts=dict(tally),final_states=dict(states),raw_class_counts=dict(before_cls),accepted_class_counts=dict(after_cls),
                    mean_seconds=float(np.mean(timings)) if timings else None,elapsed_seconds=time.perf_counter()-t0)
        (a.out/"summary.json").write_text(json.dumps(meta,indent=2,ensure_ascii=False))
        print(json.dumps(meta,indent=2,ensure_ascii=False),flush=True);print("RESULT:",a.out,flush=True)

if __name__=="__main__":main()
