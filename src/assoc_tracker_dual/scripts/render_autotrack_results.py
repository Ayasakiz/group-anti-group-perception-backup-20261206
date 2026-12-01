#!/usr/bin/env python3
"""Render native CSV tracks on original frames with enlarged target crops.

No tracking is done in this script. Requires Python OpenCV, NumPy and ffmpeg.
"""
import argparse
import csv
import json
import subprocess
from pathlib import Path
import cv2
import numpy as np

COLORS={'pure':(60,240,60),'hybrid':(0,210,255),'assoc':(255,140,40)}
LABELS={'pure':'AutoTrack (pure)','hybrid':'AutoTrack + YOLO','assoc':'Assoc C++ + YOLO'}


def text(im,s,pos,color=(235,235,235),size=.55):
    cv2.putText(im,s,pos,cv2.FONT_HERSHEY_SIMPLEX,size,color,1,cv2.LINE_AA)


def render(video,folder,ffmpeg):
    summary=json.loads((folder/'summary.json').read_text())
    frames={}
    with (folder/'tracks.csv').open() as f:
        for r in csv.DictReader(f):
            i=int(r.pop('frame'));m=r.pop('mode');frames.setdefault(i,{})[m]={k:float(v) for k,v in r.items()}
    cap=cv2.VideoCapture(str(video));w=int(cap.get(3));h=int(cap.get(4));fps=cap.get(5);height=h+256
    output=folder/'review.mp4'
    command=[ffmpeg,'-hide_banner','-loglevel','error','-y','-f','rawvideo','-pixel_format','bgr24','-video_size',f'{w}x{height}','-framerate',str(fps),'-i','pipe:0','-an','-c:v','libx264','-threads','2','-preset','veryfast','-crf','22','-pix_fmt','yuv420p','-movflags','+faststart',str(output)]
    proc=subprocess.Popen(command,stdin=subprocess.PIPE)
    index=0;shot_frames={summary['initialization_frame'],summary['initialization_frame']+2,summary['initialization_frame']+30,int(summary['source_frames']*.5),summary['source_frames']-1}
    try:
        while True:
            ok,original=cap.read()
            if not ok: break
            canvas=np.zeros((height,w,3),dtype=np.uint8);canvas[:h]=original
            methods=frames.get(index,{})
            text(canvas,f'{video.name} | frame {index} | {index/fps:.2f}s | boxes in source pixels',(12,h+24))
            text(canvas,'Enlarged crops: each is 64 x 48 source pixels (nearest-neighbor)',(12,h+49),size=.48)
            for j,(mode,color) in enumerate(COLORS.items()):
                r=methods.get(mode);left=12+j*300;top=h+65
                text(canvas,LABELS[mode],(left,top),color)
                if not r:
                    text(canvas,'waiting for initial box',(left,top+34),color);continue
                x,y,bw,bh=(r[k] for k in ('x','y','w','h'))
                if bw<=0 or bh<=0:
                    text(canvas,'no output box',(left,top+34),color);continue
                cx,cy=x+bw/2,y+bh/2
                x0=int(round(cx))-32;y0=int(round(cy))-24
                # Construct a padded crop so edge predictions stay visibly at the edge.
                crop=np.full((48,64,3),35,dtype=np.uint8)
                xa,ya=max(0,x0),max(0,y0);xb,yb=min(w,x0+64),min(h,y0+48)
                if xb>xa and yb>ya:crop[ya-y0:yb-y0,xa-x0:xb-x0]=original[ya:yb,xa:xb]
                cv2.rectangle(crop,(int(x-x0),int(y-y0)),(int(x+bw-x0),int(y+bh-y0)),color,1)
                canvas[top+10:top+154,left:left+192]=cv2.resize(crop,(192,144),interpolation=cv2.INTER_NEAREST)
                text(canvas,f"{r['step_ms']:.2f} ms | det IoU {r['nearest_det_iou']:.2f}",(left,top+177),color,size=.45)
                cv2.rectangle(canvas,(int(x),int(y)),(int(x+bw),int(y+bh)),color,2)
                cv2.circle(canvas,(int(cx),int(cy)),4,color,1)
            text(canvas,'Gray/missing target crops indicate drift.',(930,h+91),size=.44)
            text(canvas,'Yellow may be corrected by YOLO.',(930,h+118),size=.44)
            text(canvas,'Detector IoU is NOT ground truth.',(930,h+145),size=.44)
            text(canvas,'Same initial box for all methods.',(930,h+172),size=.44)
            if index in shot_frames:cv2.imwrite(str(folder/f'frame_{index:05d}.jpg'),canvas)
            proc.stdin.write(canvas.tobytes());index+=1
        if index!=summary['source_frames']:raise ValueError(f'decoded {index}, expected {summary["source_frames"]}')
    finally:
        cap.release();proc.stdin.close()
    if proc.wait()!=0:raise RuntimeError('ffmpeg encode failed')
    print('RENDERED',output,index,flush=True)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--video-dir',type=Path,required=True);p.add_argument('--results-dir',type=Path,required=True);p.add_argument('--ffmpeg',default='ffmpeg');p.add_argument('--only',nargs='*');p.add_argument('--resume',action='store_true');a=p.parse_args()
    for video in sorted(a.video_dir.glob('*.mp4'),key=lambda x:int(x.stem)):
        folder=a.results_dir/video.stem
        if a.only and video.stem not in a.only:continue
        if not (folder/'summary.json').exists():continue
        if a.resume and (folder/'review.mp4').exists():continue
        render(video,folder,a.ffmpeg)

if __name__=='__main__':main()
