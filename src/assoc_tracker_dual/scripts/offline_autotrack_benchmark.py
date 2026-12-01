#!/usr/bin/env python3
"""Run the native trackers on every field video; Python only orchestrates I/O.

The reported detector agreement is a diagnostic proxy, not ground-truth accuracy.
Pure AutoTrack sees only the initial box; detections after it are evaluation only.
"""
from __future__ import annotations
import argparse, csv, hashlib, json, statistics, subprocess
from pathlib import Path


def summarize(track_path, init_frame):
    groups={m:[] for m in ('pure','hybrid','assoc')}
    with track_path.open() as f:
        for row in csv.DictReader(f):
            if int(row['frame']) > init_frame:
                groups[row['mode']].append({k:(v if k=='mode' else float(v)) for k,v in row.items()})
    result={}
    for mode,rows in groups.items():
        if not rows: raise ValueError('No post-initialization frames')
        times=sorted(r['step_ms'] for r in rows)
        observed=[r for r in rows if r['det_count']>0]
        result[mode]={
            'evaluated_frames':len(rows), 'mean_ms':statistics.mean(times),
            'p50_ms':statistics.median(times), 'p95_ms':times[min(len(times)-1,int(.95*len(times)))],
            'tracker_fps':1000/statistics.mean(times),
            'detector_observed_frames':len(observed),
            'detector_iou_0_3_fraction':sum(r['nearest_det_iou']>=.3 for r in observed)/max(1,len(observed)),
            'detector_center_20px_fraction':sum(r['w']>0 and r['h']>0 and 0<=r['nearest_det_center_px']<=20 for r in observed)/max(1,len(observed)),
            'detector_corrections':int(sum(r['detector_correction'] for r in rows)),
            'model_freeze_frames':sum(not r['updated'] for r in rows) if mode!='assoc' else None,
        }
    return result


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--binary',type=Path,required=True)
    p.add_argument('--video-dir',type=Path,required=True)
    p.add_argument('--detections-dir',type=Path,required=True)
    p.add_argument('--output-dir',type=Path,required=True)
    p.add_argument('--color-names',type=Path,required=True)
    p.add_argument('--max-frames',type=int,default=0)
    p.add_argument('--only',nargs='*')
    p.add_argument('--resume',action='store_true')
    args=p.parse_args(); args.output_dir.mkdir(parents=True,exist_ok=True)
    summary={}
    for video in sorted(args.video_dir.glob('*.mp4'),key=lambda x:int(x.stem)):
        if args.only and video.stem not in args.only: continue
        out=(args.output_dir/video.stem).resolve();out.mkdir(parents=True,exist_ok=True)
        cache=args.detections_dir/(video.stem+'.json')
        data=json.loads(cache.read_text(encoding='utf-8'))
        # Deterministic one-box initialization, no manual retuning per clip.
        initial=None
        for index,ds in enumerate(data['frames']):
            candidates=[d for d in ds if d[4]>=.5 and min(d[0],d[1],1280-d[2],704-d[3])>=16]
            if candidates:
                d=max(candidates,key=lambda d:d[4]);initial=(index,[d[0],d[1],d[2]-d[0],d[3]-d[1]])
                break
        if initial is None: raise ValueError('No valid initialization: '+str(video))
        config={'video':str(video.resolve()),'detections':str(cache.resolve()),'output':str(out),
                'color_names':str(args.color_names.resolve()),'init_frame':initial[0],
                'init_box':initial[1],'max_frames':args.max_frames}
        cfg=out/'config.json'
        same_config=cfg.exists() and json.loads(cfg.read_text(encoding='utf-8'))==config
        cfg.write_text(json.dumps(config,indent=2,ensure_ascii=False),encoding='utf-8')
        print('RUN',video.name,'initialization',initial,flush=True)
        if not (args.resume and same_config and (out/'summary.json').exists()):
            with (out/'run.log').open('w') as log:
                subprocess.run([str(args.binary.resolve()),str(cfg)],check=True,stdout=log,stderr=subprocess.STDOUT)
        methods=summarize(out/'tracks.csv',initial[0])
        s={'video':video.name,'source_frames':data['source_frames'],'fps':data['source_fps'],
           'initialization_frame':initial[0],'initialization_xywh':initial[1],
           'video_sha256':hashlib.sha256(video.read_bytes()).hexdigest(),
           'detections_sha256':hashlib.sha256(cache.read_bytes()).hexdigest(),
           'detector_weights':Path(data['weights']).name.replace('\\','/').split('/')[-1],
           'detector_params':data['params'],'methods':methods}
        (out/'summary.json').write_text(json.dumps(s,indent=2),encoding='utf-8')
        summary[video.stem]=s
        (args.output_dir/'summary.json').write_text(json.dumps(summary,indent=2),encoding='utf-8')
        print('DONE',video.name,{m:round(v['tracker_fps'],1) for m,v in methods.items()},flush=True)
    with (args.output_dir/'summary.csv').open('w',newline='') as f:
        writer=csv.writer(f);writer.writerow(['video','frames','init_frame','mode','tracker_fps','p95_ms','detector_iou_ge_0.3','detector_center_le_20px','corrections'])
        for s in summary.values():
            for mode,m in s['methods'].items():writer.writerow([s['video'],s['source_frames'],s['initialization_frame'],mode,m['tracker_fps'],m['p95_ms'],m['detector_iou_0_3_fraction'],m['detector_center_20px_fraction'],m['detector_corrections']])

if __name__=='__main__': main()

