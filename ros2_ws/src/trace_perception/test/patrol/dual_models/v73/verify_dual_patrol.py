"""TRACE: offline paired-frame comparison of generic and specialized detectors.

Phase 1: RGB only, no spatial filtering, no robot commands. Preserves all raw
boxes and the conservative 2D merge decisions. Human review is required for
accuracy/recall; box counts alone are not performance metrics.
Requires existing verify_patrol_bag.py (for original bag frame indexing).
"""
import argparse
import csv
import hashlib
import json
import re
import time
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import cv2
import numpy as np
import rclpy
import yaml
from ultralytics import YOLO, YOLOE
from verify_patrol_bag import RGB, load_bag

SPECIAL_CLASSES = {"wallet", "passport"}

def prompts_from_yaml(path):
    cfg = yaml.safe_load(path.read_text(encoding="utf-8-sig"))
    if not isinstance(cfg, dict) or len(cfg) != 75:
        raise ValueError("Expected 75-item classes.yaml dictionary")
    prompts = {}
    for key, variants in cfg.items():
        if not isinstance(variants, list) or not variants or not isinstance(variants[0], str):
            raise ValueError(f"Invalid prompt for {key}")
        label = re.sub(r"^(?:a|an|the)\s+", "", variants[0].strip().lower())
        if label in prompts or label == "person":
            raise ValueError(f"Duplicate prompt: {label}")
        prompts[label] = key
    if not SPECIAL_CLASSES.issubset(prompts.values()):
        raise ValueError("Missing wallet/passport in classes.yaml")
    prompts["person"] = "__person__"  # non-item guard, not a 76th lost item
    return prompts

def name_at(names, i):
    return str(names[i]).strip().lower()

def names_set(names):
    return {str(n).strip().lower() for n in (names.values() if isinstance(names, dict) else names)}

def iou(a, b):
    x1,y1,x2,y2 = a
    X1,Y1,X2,Y2 = b
    inter = max(0,min(x2,X2)-max(x1,X1))*max(0,min(y2,Y2)-max(y1,Y1))
    union = max(0,x2-x1)*max(0,y2-y1)+max(0,X2-X1)*max(0,Y2-Y1)-inter
    return inter/max(union,1e-9)

def infer(model, image, source, conf, imgsz, device, mapping=None):
    start = time.perf_counter()
    opts = dict(conf=conf, imgsz=imgsz, device=device, verbose=False)
    if model.task == "segment":
        opts["retina_masks"] = True
    result = model.predict(image, **opts)[0]
    rows = []
    if result.boxes is not None:
        for i,(box,c,cls) in enumerate(zip(result.boxes.xyxy.cpu().numpy(),
                                           result.boxes.conf.cpu().numpy(),
                                           result.boxes.cls.cpu().numpy())):
            label = name_at(result.names,int(cls))
            key = mapping[label] if mapping is not None else label
            h,w = image.shape[:2]
            x1,y1,x2,y2 = map(float, box)
            x1,x2 = np.clip([x1,x2],0,w)
            y1,y2 = np.clip([y1,y2],0,h)
            if x2<=x1 or y2<=y1: continue
            rows.append(dict(det_id=f"{source}:{i}", source=source, raw_class=label,
                             item_key=key, confidence=float(c), box=(float(x1),float(y1),float(x2),float(y2)),
                             mask_available=int(result.masks is not None),
                             parent_id="", merge_iou=""))
    return rows, time.perf_counter()-start

def fuse(generic, special):
    # Keep specialist first. Merge only high-overlap detections from different
    # models. Do not compare their confidence scores as calibrated probabilities.
    # Conflicting classes require greater overlap.
    general = [dict(r) for r in generic if r["item_key"] != "__person__"]
    specialist = [dict(r) for r in special]
    matches = []
    for g in general:
        for s in specialist:
            v = iou(g["box"],s["box"])
            if v >= (.50 if g["item_key"]==s["item_key"] else .70):
                matches.append((v,g["det_id"],s["det_id"]))
    used_g,used_s = set(),set()
    records = []
    for v,gid,sid in sorted(matches,reverse=True):
        if gid in used_g or sid in used_s:continue
        used_g.add(gid);used_s.add(sid)
        records.append(dict(general_id=gid,specialist_id=sid,iou=v))
    partner = {r["specialist_id"]:r for r in records}
    out = []
    for r in specialist:
        m = partner.get(r["det_id"])
        out.append(dict(r, parent_id=m["general_id"] if m else "",
                        merge_iou=m["iou"] if m else ""))
    out.extend(r for r in general if r["det_id"] not in used_g)
    return out, records

COLORS = {"pf":(0,185,255),"general":(235,200,40),"specialist":(190,65,240)}

def panel(image, rows, title, fused=False):
    im=image.copy()
    for r in rows:
        x,y,X,Y = map(int,r["box"])
        color=COLORS[r["source"]]
        if r["item_key"]=="__person__": color=(145,145,145)
        label=r["item_key"] if r["item_key"]!="__person__" else "person (guard)"
        if fused:label=("FT " if r["source"]=="specialist" else "E ")+label
        cv2.rectangle(im,(x,y),(X,Y),color,2)
        cv2.putText(im,f"{label[:30]} {r['confidence']:.2f}",(x,max(52,y-5)),
                    cv2.FONT_HERSHEY_SIMPLEX,.44,color,1,cv2.LINE_AA)
    cv2.rectangle(im,(0,0),(im.shape[1],34),(20,20,20),-1)
    cv2.putText(im,title,(8,23),cv2.FONT_HERSHEY_SIMPLEX,.55,(255,255,255),2,cv2.LINE_AA)
    return im

def sha(path):
    with Path(path).open("rb") as f:return hashlib.file_digest(f,"sha256").hexdigest()

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--bag",type=Path,required=True)
    p.add_argument("--general-model",type=Path,required=True)
    p.add_argument("--special-model",type=Path,required=True)
    p.add_argument("--pf-model",type=Path)
    p.add_argument("--classes",type=Path,required=True)
    p.add_argument("--out",type=Path,required=True)
    p.add_argument("--device",default="cpu")
    p.add_argument("--start-frame",type=int,default=0)
    p.add_argument("--end-frame",type=int)
    p.add_argument("--stride",type=int,default=1)
    p.add_argument("--conf",type=float,default=.25)
    p.add_argument("--imgsz",type=int,default=640)
    p.add_argument("--parallel",action="store_true",help="Separate model threads; actual GPU overlap not guaranteed")
    p.add_argument("--view",action="store_true")
    a=p.parse_args()
    if a.stride<1 or a.start_frame<0 or (a.end_frame is not None and a.end_frame<=a.start_frame) or not 0<a.conf<1:
        p.error("Invalid frame/stride/conf")
    for path in (a.bag,a.general_model,a.special_model,a.classes,a.pf_model):
        if path is not None and not path.exists(): p.error(f"Path does not exist: {path}")
    if "-pf" in a.general_model.stem: p.error("Use promptable YOLOE, not PF, for --general-model")
    if a.pf_model is not None and "-pf" not in a.pf_model.stem:p.error("Expected original PF checkpoint for --pf-model")
    prompts=prompts_from_yaml(a.classes)
    a.out.mkdir(parents=True,exist_ok=False)
    (a.out/"prompts.json").write_text(json.dumps(prompts,indent=2,ensure_ascii=False))
    meta=dict(bag=str(a.bag),general_model=str(a.general_model),special_model=str(a.special_model),
              pf_model=str(a.pf_model) if a.pf_model else None,models_sha256={k:sha(v) for k,v in
              [("general",a.general_model),("specialist",a.special_model),("pf",a.pf_model)] if v},
              classes_sha256=sha(a.classes),script_sha256=sha(Path(__file__)),device=a.device,
              parallel=a.parallel,conf=a.conf,imgsz=a.imgsz,stride=a.stride,
              scope="RGB only; no spatial filtering or robot commands",ground_truth_verified=False,
              same_class_merge_iou=.50,cross_class_merge_iou=.70,complete=False)
    t0=time.perf_counter()
    tally=Counter()
    by_class={k:Counter() for k in ("pf","general","specialist","fused")}
    writer=None
    pool=None
    error=None
    rclpy.init(args=[])
    try:
        general=YOLOE(str(a.general_model));general.set_classes(list(prompts))
        special=YOLO(str(a.special_model))
        if names_set(special.names)!=SPECIAL_CLASSES or special.task!="detect":
            raise ValueError(f"Unexpected specialist: {special.task}, {special.names}")
        pf=YOLOE(str(a.pf_model)) if a.pf_model else None
        meta.update(general_task=general.task,specialist_task=special.task,
                    specialist_names=special.names,pf_task=pf.task if pf else None)
        print("General:",general.task,"75 lost items + person guard")
        print("Specialist:",special.task,special.names)
        data,_,_=load_bag(a.bag)
        rgb=data[RGB]
        ids=list(range(*slice(a.start_frame,a.end_frame,a.stride).indices(len(rgb))))
        if not ids:raise ValueError("No selected frames")
        meta.update(source_frames=len(rgb),selected_frames=len(ids),start_frame=ids[0],end_frame_exclusive=ids[-1]+1)
        tfirst=rgb[0][0]
        def decode(i):
            im=cv2.imdecode(np.frombuffer(bytes(rgb[i][2].data),np.uint8),cv2.IMREAD_COLOR)
            if im is None:raise ValueError(f"Invalid RGB frame {i}")
            return im
        def get_generic(im):return infer(general,im,"general",a.conf,a.imgsz,a.device,prompts)
        def get_special(im):return infer(special,im,"specialist",a.conf,a.imgsz,a.device)
        def get_pf(im):return infer(pf,im,"pf",a.conf,a.imgsz,a.device)
        warm=decode(ids[0])
        meta["warmup_seconds"]={"general":get_generic(warm)[1],"specialist":get_special(warm)[1]}
        if pf:meta["warmup_seconds"]["pf"]=get_pf(warm)[1]
        if a.parallel:pool=ThreadPoolExecutor(max_workers=2)
        ff=["source_frame","seconds","rgb_stamp_ns","video_frame","pf_boxes","general_targets","general_person",
            "specialist_boxes","fused_boxes","merged","pf_seconds","general_seconds","specialist_seconds","dual_seconds"]
        df=["source_frame","seconds","configuration","det_id","source","raw_class","item_key","confidence",
            "x1","y1","x2","y2","mask_available","parent_id","merge_iou"]
        mf=["source_frame","seconds","general_id","specialist_id","iou"]
        dt=[]
        with (a.out/"frames.csv").open("w",newline="",encoding="utf-8-sig") as f, \
             (a.out/"detections.csv").open("w",newline="",encoding="utf-8-sig") as g, \
             (a.out/"merges.csv").open("w",newline="",encoding="utf-8-sig") as h, \
             (a.out/"manual_review.csv").open("w",newline="",encoding="utf-8-sig") as rev:
            fw=csv.DictWriter(f,fieldnames=ff);fw.writeheader()
            dw=csv.DictWriter(g,fieldnames=df);dw.writeheader()
            mw=csv.DictWriter(h,fieldnames=mf);mw.writeheader()
            rw=csv.writer(rev);rw.writerow(["source_frame","seconds","ground_truth","pf_review","general_review","specialist_review","fused_review","notes"])
            for i in ids:
                im=decode(i)
                ts=rgb[i][0];seconds=(ts-tfirst)/1e9
                begin=time.perf_counter()
                if pool:
                    q=pool.submit(get_generic,im);r=pool.submit(get_special,im)
                    gg,tg=q.result();ss,tspec=r.result()
                else:
                    gg,tg=get_generic(im);ss,tspec=get_special(im)
                fused,merges=fuse(gg,ss)
                dual=time.perf_counter()-begin
                dt.append(dual)
                rr,tp=get_pf(im) if pf else ([],"")
                nt=sum(x["item_key"]!="__person__" for x in gg)
                person=len(gg)-nt
                fr=dict(source_frame=i,seconds=seconds,rgb_stamp_ns=ts,video_frame=tally["processed_frames"],
                        pf_boxes=len(rr) if pf else "",general_targets=nt,general_person=person,
                        specialist_boxes=len(ss),fused_boxes=len(fused),merged=len(merges),pf_seconds=tp,
                        general_seconds=tg,specialist_seconds=tspec,dual_seconds=dual)
                fw.writerow(fr)
                rw.writerow([i,seconds,"","","","","",""])
                tally.update(processed_frames=1,general_targets=nt,general_person=person,
                             specialist_boxes=len(ss),fused_boxes=len(fused),merged=len(merges))
                if pf:tally["pf_boxes"]+=len(rr)
                for mode,rows in [("pf",rr),("general",gg),("specialist",ss),("fused",fused)]:
                    for o in rows:
                        x1,y1,x2,y2=o["box"]
                        dw.writerow(dict(source_frame=i,seconds=seconds,configuration=mode,x1=x1,y1=y1,x2=x2,y2=y2,
                                         **{k:v for k,v in o.items() if k!="box"}))
                        by_class[mode][o["item_key"]]+=1
                for m in merges:mw.writerow(dict(source_frame=i,seconds=seconds,**m))
                A=panel(im,rr,f"A PF RAW: {len(rr)}" if pf else "A PF NOT RUN")
                B=panel(im,gg,f"B YOLOE 75: {nt} items")
                C=panel(im,ss,f"C TUNED: {len(ss)}")
                D=panel(im,fused,f"D FUSED: {len(fused)} (merge {len(merges)})",True)
                wide=np.vstack((np.hstack((A,B)),np.hstack((C,D))))
                cv2.putText(wide,f"Frame {i} | {seconds:.2f}s | RGB ONLY",(8,wide.shape[0]-13),
                            cv2.FONT_HERSHEY_SIMPLEX,.6,(255,255,255),2,cv2.LINE_AA)
                if writer is None:
                    writer=cv2.VideoWriter(str(a.out/"comparison.mp4"),cv2.VideoWriter_fourcc(*"mp4v"),
                                           10/a.stride,(wide.shape[1],wide.shape[0]))
                    if not writer.isOpened():raise RuntimeError("Cannot open MP4 writer")
                writer.write(wide)
                if tally["processed_frames"]%10==0:
                    for fobj in (f,g,h,rev):fobj.flush()
                    print(f"{tally['processed_frames']}/{len(ids)} frame={i} E={nt} FT={len(ss)} FUSED={len(fused)} dual={dual:.3f}s",flush=True)
                if a.view:
                    cv2.imshow("TRACE: raw model comparison (RGB only)",cv2.resize(wide,(960,960)))
                    if cv2.waitKey(1)&255==ord("q"):break
        meta["complete"]=tally["processed_frames"]==len(ids)
        if dt:meta.update(dual_mean_seconds=float(np.mean(dt)),dual_p95_seconds=float(np.quantile(dt,.95)))
    except BaseException as e:
        error=f"{type(e).__name__}: {e}"
        raise
    finally:
        if pool:pool.shutdown(wait=True)
        if writer:writer.release()
        if a.view:cv2.destroyAllWindows()
        if rclpy.ok():rclpy.shutdown()
        meta.update(counts=dict(tally),class_counts={k:dict(v) for k,v in by_class.items()},
                    elapsed_seconds=time.perf_counter()-t0,error=error)
        (a.out/"summary.json").write_text(json.dumps(meta,indent=2,ensure_ascii=False))
        print(json.dumps(meta,indent=2,ensure_ascii=False),flush=True)
        print("RESULT:",a.out,flush=True)

if __name__=="__main__":main()
