"""Offline RGB-D/TF/occupancy-map test for TRACE Patrol V5.1.
No ROS publishers, subscriptions, robot commands, or parameter changes.
Use from a directory containing the unchanged patrol_v51.py and patrol_wall_map.py.
"""
import argparse
import bisect
import csv
import hashlib
import json
import time
from collections import Counter
from pathlib import Path

import cv2
import numpy as np
import rclpy
import rosbag2_py
from rclpy.duration import Duration
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation
from tf2_ros import Buffer
from ultralytics import YOLOE
from patrol_v51 import detect
from patrol_wall_map import WallMap

RGB = "/robot1/oakd/rgb/image_raw/compressed"
DEPTH = "/robot1/oakd/stereo/image_raw/compressedDepth"
INFO = "/robot1/oakd/rgb/camera_info"
MAP = "/robot1/map"
TF = "/robot1/tf"
STATIC = "/robot1/tf_static"


def stamp(m):
    s = m.header.stamp
    return s.sec * 10**9 + s.nanosec


def matrix(tf):
    t, q = tf.transform.translation, tf.transform.rotation
    T = np.eye(4)
    T[:3, :3] = Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix()
    T[:3, 3] = [t.x,t.y,t.z]
    return T


def decode_depth(m):
    if m.format.split(";")[0].strip().upper() != "16UC1":
        raise ValueError("Expected 16UC1 recorded depth")
    data = bytes(m.data)
    offset = data.find(bytes.fromhex("89504e470d0a1a0a"))
    if offset not in (0,12):
        raise ValueError("Invalid compressedDepth PNG header")
    d = cv2.imdecode(np.frombuffer(data[offset:],np.uint8), cv2.IMREAD_UNCHANGED)
    if d is None or d.ndim != 2 or d.dtype != np.uint16:
        raise ValueError("Bad uint16 depth")
    return d.astype(np.float32) * 0.001


def load_bag(path):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path),storage_id="mcap"),
                rosbag2_py.ConverterOptions("cdr","cdr"))
    types = {x.name:get_message(x.type) for x in reader.get_all_topics_and_types()
             if x.name in {RGB,DEPTH,INFO,MAP,TF,STATIC}}
    missing = {RGB,DEPTH,INFO,MAP,TF,STATIC} - types.keys()
    if missing:
        raise RuntimeError(f"Required topics absent: {missing}")
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
    data = {t:[] for t in (RGB,DEPTH,INFO,MAP)}
    buf = Buffer(cache_time=Duration(seconds=3600))
    # The bag contains both static base_link->base_footprint and dynamic
    # odom->base_footprint, so use only the unambiguous base_link chain.
    count = Counter()
    while reader.has_next():
        topic, raw, log = reader.read_next()
        msg = deserialize_message(raw,types[topic])
        count[topic] += 1
        if topic in data:
            data[topic].append((stamp(msg),log,msg))
        elif topic == STATIC:
            for tf in msg.transforms:
                if tf.child_frame_id != "base_footprint":
                    buf.set_transform_static(tf,"recorded")
        else:
            for tf in msg.transforms:
                if (tf.header.frame_id,tf.child_frame_id) in {
                        ("odom","base_link"),("map","odom")}:
                    buf.set_transform(tf,"recorded")
    for t in data:
        data[t].sort(key=lambda x:x[0])
    print("Recorded topics:",dict(count),flush=True)
    return data,buf,count


def map_from_msg(msg):
    # Occupancy grid stores 0 free, 100 occupied, -1 unknown in this recording.
    # Reuse original WallMap.overlap implementation with the recorded map.
    w = WallMap.__new__(WallMap)
    w.res = float(msg.info.resolution)
    p,q = msg.info.origin.position,msg.info.origin.orientation
    w.ox,w.oy = p.x,p.y
    yaw = Rotation.from_quat([q.x,q.y,q.z,q.w]).as_euler("xyz")[2]
    w.c,w.s = np.cos(yaw),np.sin(yaw)
    grid = np.asarray(msg.data,dtype=np.int16).reshape(msg.info.height,msg.info.width)
    w.wall = np.flipud(grid > 65).copy()
    return w


class CachedModel:
    """Reuse the exact same YOLOE result for the two filter variants."""
    def __init__(self,result):
        self.result=result
    def predict(self,*args,**kwargs):
        return [self.result]


def draw(image, objects, title, raw=False):
    im=image.copy()
    for i,o in enumerate(objects):
        if not raw and o["state"] != "ACCEPT":
            continue
        x1,y1,x2,y2=map(int,o["box"])
        color=(0,185,255) if raw else (0,255,0)
        cv2.rectangle(im,(x1,y1),(x2,y2),color,2)
        cv2.putText(im,f'{o["name"][:24]} {o["conf"]:.2f}',
                    (x1,max(42,y1-3)),cv2.FONT_HERSHEY_SIMPLEX,.39,color,1,cv2.LINE_AA)
    cv2.rectangle(im,(0,0),(im.shape[1],33),(20,20,20),-1)
    cv2.putText(im,title,(8,23),cv2.FONT_HERSHEY_SIMPLEX,.59,(255,255,255),2)
    return im


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument("--bag",required=True,type=Path)
    ap.add_argument("--model",required=True,type=Path)
    ap.add_argument("--device",default="cpu")
    ap.add_argument("--out",required=True,type=Path)
    ap.add_argument("--stride",type=int,default=1)
    ap.add_argument("--limit",type=int,default=0)
    ap.add_argument("--view",action="store_true")
    # The exact defaults of patrol_live_v51.py are preserved.
    ap.add_argument("--focal-scale",type=float,default=1280/704)
    ap.add_argument("--pitch",type=float,default=4.0)
    a=ap.parse_args()
    if a.stride < 1 or a.limit < 0:
        ap.error("--stride must be >=1; --limit >=0")
    a.out.mkdir(parents=True,exist_ok=False)
    rclpy.init(args=[])
    video=None
    try:
        data,tf,counts=load_bag(a.bag)
        if any(not data[t] for t in (RGB,DEPTH,INFO,MAP)):
            raise RuntimeError("Empty required topic")
        ds=[x[0] for x in data[DEPTH]]
        ci=[x[0] for x in data[INFO]]
        mapmsg=data[MAP][0][2]
        wm=map_from_msg(mapmsg)
        model=YOLOE(str(a.model))
        frames=data[RGB][::a.stride]
        if a.limit: frames=frames[:a.limit]
        fields=["source_frame","rgb_stamp_ns","rgb_log_ns","seconds","depth_delta_ms",
                "status","video_frame","raw_boxes","ground_accepted","map_accepted","wall_removed",
                "elapsed_seconds","error"]
        detfields=["source_frame","seconds","box_id","yoloe_class","confidence",
                   "x1","y1","x2","y2","ground_state","map_state","wall_overlap"]
        tally=Counter()
        start_ns=data[RGB][0][0]
        t0=time.perf_counter()
        video_frame=0
        with (a.out/"frames.csv").open("w",newline="",encoding="utf-8-sig") as ff, (a.out/"detections.csv").open("w",newline="",encoding="utf-8-sig") as df, (a.out/"manual_review.csv").open("w",newline="",encoding="utf-8-sig") as rf:
            fw=csv.DictWriter(ff,fieldnames=fields);fw.writeheader()
            dw=csv.DictWriter(df,fieldnames=detfields);dw.writeheader()
            rw=csv.writer(rf)
            rw.writerow(["source_frame","seconds","ground_truth_items","raw_matched_items","ground_matched_items","map_matched_items","raw_wall_fp","ground_wall_fp","map_wall_fp","raw_support_fp","ground_support_fp","map_support_fp","notes"])
            for n,(ts,log,m) in enumerate(frames):
                i=n*a.stride
                seconds=(ts-start_ns)/1e9
                row=dict(source_frame=i,rgb_stamp_ns=ts,rgb_log_ns=log,seconds=f"{seconds:.6f}",status="OK")
                begin=time.perf_counter()
                im=cv2.imdecode(np.frombuffer(bytes(m.data),np.uint8),cv2.IMREAD_COLOR)
                if im is None:
                    row.update(status="INVALID_RGB",error="RGB decode failed")
                    fw.writerow(row);tally["INVALID_RGB"]+=1;continue
                j=bisect.bisect_left(ds,ts)
                j=min(range(max(0,j-1),min(len(ds),j+1)),key=lambda k:abs(ds[k]-ts))
                delta=(ds[j]-ts)/1e6
                row["depth_delta_ms"]=f"{delta:.6f}"
                # Current/latest preceding CameraInfo (or nearest first if available).
                k=max(0,bisect.bisect_right(ci,ts)-1)
                try:
                    if abs(delta)>40:
                        raise ValueError("No depth within 40 ms")
                    if abs(ci[k]-ts)>500_000_000:
                        raise ValueError("CameraInfo too far from RGB")
                    dm=data[DEPTH][j][2];info=data[INFO][k][2]
                    frame=m.header.frame_id
                    if not (frame==dm.header.frame_id==info.header.frame_id):
                        raise ValueError("RGB/depth/camera_info frame mismatch")
                    d=decode_depth(dm)
                    if im.shape[:2] != d.shape or im.shape[:2] != (info.height,info.width):
                        raise ValueError("RGB/depth/CameraInfo shape mismatch")
                    K=np.asarray(info.p).reshape(3,4)[:,:3].copy()
                    K[0,0]*=a.focal_scale;K[1,1]*=a.focal_scale
                    when=Time.from_msg(m.header.stamp)
                    T=matrix(tf.lookup_transform("base_link",frame,when))
                    T[:3,:3]=T[:3,:3] @ Rotation.from_euler("x",-a.pitch,degrees=True).as_matrix()
                    result=model.predict(im,conf=.25,imgsz=640,retina_masks=True,device=a.device,verbose=False)[0]
                    cached=CachedModel(result)
                    raw=[dict(name=result.names[int(b.cls.item())].lower(),box=tuple(b.xyxy[0].tolist()),conf=float(b.conf.item()),state="RAW") for b in result.boxes]
                    g=detect(cached,im,d,K,T,a.device)
                    # Map TF may not exist for early RGB stamps. Do not count these as filtered negatives.
                    eligible=True
                    try:
                        Tmap=matrix(tf.lookup_transform(mapmsg.header.frame_id,"base_link",when)) @ T
                    except Exception as e:
                        eligible=False;row["status"]="NO_MAP_TF";row["error"]=str(e)
                    f=detect(cached,im,d,K,T,a.device,wall_check=lambda mask:wm.overlap(d,mask,K,Tmap)) if eligible else []
                    acg=sum(o["state"]=="ACCEPT" for o in g)
                    row.update(raw_boxes=len(raw),ground_accepted=acg)
                    if eligible:
                        acf=sum(o["state"]=="ACCEPT" for o in f)
                        removed=sum(o["state"]=="WALL_MAP" for o in f)
                        row.update(map_accepted=acf,wall_removed=removed)
                        tally["paired_frames"]+=1;tally["paired_raw_boxes"]+=len(raw);tally["paired_ground_accepted"]+=acg;tally["paired_map_accepted"]+=acf;tally["wall_map_reason"]+=removed
                    else:
                        acf=None
                    for idx,o in enumerate(raw):
                        # detect() preserves source order and returns all mask-backed boxes.
                        gg=g[idx] if idx<len(g) else {}
                        fm=f[idx] if idx<len(f) else {}
                        dw.writerow(dict(source_frame=i,seconds=f"{seconds:.6f}",box_id=idx,
                            yoloe_class=o["name"],confidence=o["conf"],x1=o["box"][0],y1=o["box"][1],x2=o["box"][2],y2=o["box"][3],
                            ground_state=gg.get("state","NO_MASK"),map_state=fm.get("state","NO_MAP_TF" if not eligible else "NO_MASK"),wall_overlap=fm.get("wall_overlap","")))
                    panels=[draw(im,raw,f"RAW YOLOE: {len(raw)}",True),draw(im,g,f"V5.1 RGB-D: {acg}"),
                            draw(im,f,f"V5.1 + MAP: {acf}" if eligible else "MAP: TF unavailable")]
                    if eligible and i % 10 == 0:
                        rw.writerow([i,f"{seconds:.6f}"]+[""]*11)
                except Exception as e:
                    row.update(status="ERROR",error=str(e))
                    panels=[draw(im,[],"FRAME NOT EVALUATED") for _ in range(3)]
                    print(f"Frame {i}: {e}",flush=True)
                wide=np.hstack(panels)
                cv2.putText(wide,f"Frame {i} | {seconds:.2f}s",(10,wide.shape[0]-15),cv2.FONT_HERSHEY_SIMPLEX,.62,(255,255,255),2,cv2.LINE_AA)
                if video is None:
                    video=cv2.VideoWriter(str(a.out/"comparison.mp4"),cv2.VideoWriter_fourcc(*"mp4v"),10/a.stride,(wide.shape[1],wide.shape[0]))
                    if not video.isOpened(): raise RuntimeError("Cannot open MP4 writer")
                video.write(wide)
                row["video_frame"]=video_frame;video_frame+=1
                row["elapsed_seconds"]=f"{time.perf_counter()-begin:.4f}";fw.writerow(row);tally[row["status"]]+=1
                if (n+1)%10==0:
                    ff.flush();df.flush();rf.flush();print(f"{n+1}/{len(frames)} source={i} status={row['status']}",flush=True)
                if a.view:
                    cv2.imshow("TRACE offline patrol comparison",cv2.resize(wide,(min(1800,wide.shape[1]),int(wide.shape[0]*min(1800,wide.shape[1])/wide.shape[1]))))
                    if cv2.waitKey(1)&255==ord("q"):break
        summary=dict(source_bag=str(a.bag),model=str(a.model),model_sha256=hashlib.sha256(a.model.read_bytes()).hexdigest(),device=a.device,source_frames=len(data[RGB]),selected_frames=len(frames),processed_frames=sum(tally[s] for s in ("OK","NO_MAP_TF","ERROR","INVALID_RGB")),focal_scale=a.focal_scale,pitch=a.pitch,ground="base_link",map_frame=mapmsg.header.frame_id,map_occupancy_threshold=">65",imgsz=640,confidence=.25,stride=a.stride,elapsed_seconds=time.perf_counter()-t0,counts=dict(tally),ground_truth_verified=False,video_frames=video_frame,source_code_sha256={name:hashlib.sha256((Path(__file__).resolve().parent/name).read_bytes()).hexdigest() for name in ("patrol_v51.py","patrol_wall_map.py")},map_shape=list(wm.wall.shape),map_resolution_m=wm.res)
        (a.out/"summary.json").write_text(json.dumps(summary,indent=2,ensure_ascii=False),encoding="utf-8")
        print(json.dumps(summary,indent=2,ensure_ascii=False),flush=True)
        print("Result:",a.out,flush=True)
        if not tally["paired_frames"]: raise RuntimeError("No evaluable RGB-D/map frames; check log")
    finally:
        if video:video.release()
        if a.view:cv2.destroyAllWindows()
        if rclpy.ok():rclpy.shutdown()


if __name__=="__main__":
    main()
