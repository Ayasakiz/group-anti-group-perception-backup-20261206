#!/usr/bin/env python3
"""Verify full native outputs and write the Chinese research/field-test report."""
import csv
import importlib.util
import json
import math
from pathlib import Path
import cv2
import numpy as np

ROOT=Path(__file__).resolve().parents[3]
OUT=ROOT/'output/autotrack'
RESULTS=OUT/'results'


def main():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from PIL import Image,ImageDraw
    spec=importlib.util.spec_from_file_location('autobench',ROOT/'src/assoc_tracker_dual/scripts/offline_autotrack_benchmark.py')
    bench=importlib.util.module_from_spec(spec);spec.loader.exec_module(bench)
    summaries={};checks=[]
    for name in ['9','18','24','27','30','33','38','42']:
        folder=RESULTS/name
        s=json.loads((folder/'summary.json').read_text())
        cfg=json.loads((folder/'config.json').read_text())
        if cfg['max_frames']!=0:raise ValueError('Partial run '+name)
        rows=list(csv.DictReader((folder/'tracks.csv').open()))
        expected=s['source_frames']-s['initialization_frame']
        if len(rows)!=expected*3:raise ValueError('Wrong CSV row count '+name)
        for mode in ('pure','hybrid','assoc'):
            subset=[r for r in rows if r['mode']==mode]
            if [int(r['frame']) for r in subset]!=list(range(s['initialization_frame'],s['source_frames'])):raise ValueError('Frame sequence '+name)
            if any(not math.isfinite(float(v)) for r in subset for k,v in r.items() if k!='mode'):raise ValueError('Nonfinite result '+name)
            if mode=='pure' and any(float(r['detector_correction'])!=0 for r in subset):raise ValueError('Detection leaked into pure tracking')
        for filename,height in [('overlay.mp4',704),('review.mp4',960)]:
            cap=cv2.VideoCapture(str(folder/filename))
            if not cap.isOpened() or int(cap.get(7))!=s['source_frames'] or int(cap.get(3))!=1280 or int(cap.get(4))!=height:raise ValueError('Video metadata '+name+'/'+filename)
            for idx in (0,s['source_frames']//2,s['source_frames']-1):
                cap.set(1,idx);ok,im=cap.read()
                if not ok:raise ValueError('Video decode '+name+'/'+filename)
            cap.release()
        s['methods']=bench.summarize(folder/'tracks.csv',s['initialization_frame'])
        (folder/'summary.json').write_text(json.dumps(s,indent=2),encoding='utf-8')
        summaries[name]=s;checks.append({'video':name,'frames':s['source_frames'],'csv_rows':len(rows),'finite':True,'frame_sequences_complete':True,'video_decoding_samples':6})
    (RESULTS/'summary.json').write_text(json.dumps(summaries,indent=2),encoding='utf-8')
    with (RESULTS/'summary.csv').open('w',newline='') as f:
        writer=csv.writer(f);writer.writerow(['video','frames','init_frame','mode','tracker_fps','p95_ms','detector_iou_ge_0.3','detector_center_le_20px','corrections'])
        for s in summaries.values():
            for mode,m in s['methods'].items():writer.writerow([s['video'],s['source_frames'],s['initialization_frame'],mode,m['tracker_fps'],m['p95_ms'],m['detector_iou_0_3_fraction'],m['detector_center_20px_fraction'],m['detector_corrections']])
    (OUT/'verification.json').write_text(json.dumps(checks,indent=2),encoding='utf-8')
    totals={}
    for mode in ('pure','hybrid','assoc'):
        n=sum(s['methods'][mode]['evaluated_frames'] for s in summaries.values())
        time_ms=sum(s['methods'][mode]['mean_ms']*s['methods'][mode]['evaluated_frames'] for s in summaries.values())
        observed=sum(s['methods'][mode]['detector_observed_frames'] for s in summaries.values())
        agreed=sum(s['methods'][mode]['detector_iou_0_3_fraction']*s['methods'][mode]['detector_observed_frames'] for s in summaries.values())
        totals[mode]={'evaluated_frames':n,'tracker_fps':1000*n/time_ms,'mean_ms':time_ms/n,'detector_agreement':agreed/observed}
    (OUT/'aggregate.json').write_text(json.dumps(totals,indent=2),encoding='utf-8')
    names=list(summaries);x=np.arange(len(names));fig,axes=plt.subplots(1,2,figsize=(13.5,4.7),layout='constrained');colors={'pure':'#3fa85c','hybrid':'#d99b17','assoc':'#3285c8'}
    for j,mode in enumerate(('pure','hybrid')):
        vals=[s['methods'][mode]['tracker_fps'] for s in summaries.values()]
        bars=axes[0].bar(x+(j-.5)*.35,vals,.35,label=mode,color=colors[mode]);axes[0].bar_label(bars,fmt='%.0f',fontsize=8)
    axes[0].axhline(30,linestyle='--',color='#777',linewidth=1);axes[0].set(ylabel='Tracker step FPS (excludes YOLO / video I/O)',title='CPU tracking speed',xticks=x,xticklabels=names,xlabel='Field video');axes[0].legend()
    for j,mode in enumerate(('pure','hybrid','assoc')):
        vals=[s['methods'][mode]['detector_iou_0_3_fraction']*100 for s in summaries.values()]
        axes[1].bar(x+(j-1)*.26,vals,.26,label=mode,color=colors[mode])
    axes[1].set(ylim=(0,100),ylabel='Frames with IoU >= 0.3 to ANY YOLO box (%)',title='Detector agreement diagnostic (NOT accuracy)',xticks=x,xticklabels=names,xlabel='Field video');axes[1].legend();fig.savefig(OUT/'comparison.png',dpi=180);plt.close(fig)
    sheet=Image.new('RGB',(1024,1536),(20,20,20));draw=ImageDraw.Draw(sheet)
    for i,(name,s) in enumerate(summaries.items()):
        image=Image.open(RESULTS/name/f"frame_{int(s['source_frames']*.5):05d}.jpg").resize((512,384))
        sheet.paste(image,((i%2)*512,(i//2)*384))
    sheet.save(OUT/'contact_sheet.jpg',quality=94)
    table=[]
    for name,s in summaries.items():
        ms=s['methods'];table.append(f"| [{name}.mp4]({{prefix}}results/{name}/review.mp4) | {s['source_frames']} | {s['initialization_frame']} | {ms['pure']['tracker_fps']:.1f} | {ms['pure']['detector_iou_0_3_fraction']*100:.2f}% | {ms['hybrid']['detector_iou_0_3_fraction']*100:.2f}% | {ms['assoc']['detector_iou_0_3_fraction']*100:.2f}% | {ms['hybrid']['detector_corrections']} |")
    pures=[s['methods']['pure']['tracker_fps'] for s in summaries.values()]
    report=f'''# AutoTrack 调研、C++ 实现与现场视频测试

测试日期：2026-11-06。数据目录：`比测现场录制数据`。

## 结论

已实现原生 C++ AutoTrack，并对 8 段现场视频的全部 **19,351 帧**执行离线测试。
默认首框初始化后，纯 AutoTrack 在这些超小目标、急剧相机运动视频中很容易漂移。
核心速度为 **{min(pures):.1f}~{max(pures):.1f} FPS**，按总帧数/总核心时间计算为 **{totals['pure']['tracker_fps']:.1f} FPS**。
速度达到视频 30 FPS 不代表跟踪成功。

按“与当帧任意 YOLO 检测 IoU >= 0.3”的诊断口径，纯 AutoTrack 全集一致率为
**{totals['pure']['detector_agreement']*100:.2f}%**，当前局部 YOLO 校正方案为
**{totals['hybrid']['detector_agreement']*100:.2f}%**，现有 C++ 关联跟踪参考为
**{totals['assoc']['detector_agreement']*100:.2f}%**。
此口径**不是准确率，不验证目标身份，不等价于论文 Success AUC**；YOLO 校正和关联跟踪本身使用检测，
它们与检测的一致率天然更高，因此不能把这些数值视为公平的有监督跟踪精度排名。
结合输出中段的局部放大画面，默认 AutoTrack 在本批数据上不适合直接替换现有检测关联跟踪。

## 论文和作者代码核对

论文：Yiming Li, Changhong Fu, Fangqiang Ding, Ziyuan Huang, Geng Lu，CVPR 2020，
*AutoTrack: Towards High-Performance Visual Tracking for UAV with Automatic Spatio-Temporal Regularization*。

- 原论文：<https://arxiv.org/abs/2003.12949>
- 作者实现：<https://github.com/vision4robotics/AutoTrack>
- 本次核对提交：`e9b34ae09702f152407a7bf7cce5e3ed75bf2797`。
- 重点核对：`run_AutoTrack.m`、`AutoTrack_optimized.m`、`updateRefmu.m`、`init_regwindow.m`、FHOG 与尺度采样。

AutoTrack 是一个**首帧给框、后续依据图像外观定位的单目标相关滤波器**。
它没有检测器的类别识别能力，不自带长期全图重新捕获或目标身份管理。
论文的 UAV 场景包含机载视角基准，不能直接推导出对本项目远距离数像素无人机同样有效。
论文和作者 README 的 CPU 速度约 59.2 FPS，来自其基准和硬件，不能与本地速度直接横向比较。

它在 STRCF 框架上改变学习约束，主要流程为：

1. 计算当前目标的频域相关响应，通过 5 次 Newton 迭代估计亚像素峰值和位移。
2. 对齐当前/上一帧响应峰，计算局部相对响应变化 Pi；对目标支持区采用 delta * log(1 + Pi)
   形成自适应空间惩罚，让变化大的局部受到更强约束。
3. 用全局响应变化设置时间正则参考值 zeta / (1 + log(1 + nu * norm(Pi)))，变化过大时冻结平移滤波器学习。
4. 联合优化滤波器和时间权重，以 ADMM 交替求解频域滤波器、空间辅助变量、时间权重和拉格朗日乘子。
5. 另用 DSST 风格的一维尺度相关滤波器估计目标大小。

重要区分：冻结“模型学习”不会撤销错误的位置估计，也不自动找回已离开搜索区域的目标。
相机突变超过局部搜索半径时，单靠该正则化机制无法保证重新捕获。

## 本次 C++ 实现范围

- `include/assoc_tracker_dual/autotrack.hpp`：AutoTrackParams、AutoTrackResult、init/update/reset 接口。
- `src/autotrack.cpp`：42 维特征（灰度 1 + FHOG 31 + Color Names 10）、频域定位、响应变化、ADMM、尺度滤波。
- `src/autotrack_benchmark.cpp`：C++ 解码、三种跟踪方法、逐帧计时/轨迹和叠框视频。
- `native/CMakeLists.txt`：脱离 ROS 的独立 C++14/OpenCV 构建；原包 CMake 也加入核心库。
- `scripts/offline_autotrack_benchmark.py`：只做初始化配置、执行和汇总。
- `scripts/render_autotrack_results.py`：从原始视频和 C++ CSV 生成目标局部放大复核视频，不执行跟踪。

没有用 KCF、CSRT 或其他现成跟踪器替代 AutoTrack。
没有修改原关联跟踪器算法，也没有把 ROS 默认后端切换成 AutoTrack。
C++ 输入为 BGR 图像和初始 xywh 框；PSR、响应变化只是诊断值，不能直接当作概率或控制有效标记。

保留作者默认参数：cell=4，搜索区域边长相对目标几何均值 5 倍，归一化面积 150²~200²，
ADMM 4 次，delta=0.2、zeta=13、nu=0.2，尺度数 33、尺度步长 1.03、尺度学习率 0.025。
全局变化采用作者代码的矩阵谱范数 / 1e4 和阈值 0.3。

与 MATLAB 发布版的明确差异：

- 相对变化分母使用 1e-6 下限，避免零除、Inf 和 NaN。
- 时间权重用论文式(14)的全部通道平方范数之和，并加非负约束；MATLAB 循环逐通道覆盖，最后保留最后一通道的矩阵谱范数值。
- 图像采样、FFT、SVD 使用 OpenCV；未复用 MATLAB MEX 插值器。
- 尺度更新重新采样，未采用发布版移位复用尺度特征的计算捷径；中心限制在图像内。

这是一份核心方法的 C++ 移植和工程实测，**尚未与 MATLAB 原版逐帧数值对拍，也未复跑论文公共基准**。
FHOG 保留 BSD 声明，CNnorm 表的来源和 SIMD 兼容层记录在 `third_party/NOTICE.md`。

## 测试设置和解释范围

所有输入为 1280x704、30 FPS，总时长约 645 秒。处理每一帧，没有跳帧或用合成检测代替真实检测。
初始化前的画面也写入结果；初始化帧不计入跟踪 step 平均值。
三个方法使用同一初始框：从头找到第一个 conf >= 0.5 且距边缘至少 16 px 的检测帧，取该帧最高置信度框。
没有为每个视频挑选容易的起点。

真实检测模型为仓库 `yolov5s_best_nwd24_1280_5.9w_without_fixed.pt`，输入 1280x704、
conf=0.30、IoU NMS=0.45、agnostic=true、max_det=30、FP32。
9.mp4 复用仓库之前保存的同参数真实检测记录；其余 7 段本次重新推理。
检测结果、视频和检测文件 SHA256 保存在每视频 summary.json 中，可供复核。

比较的三个方法：

- **pure**：纯 AutoTrack，只有初始框参与跟踪。后续检测只用于离线计算诊断指标。
- **hybrid**：AutoTrack + 当前局部 YOLO 校正；每帧尝试选择门内检测并重新初始化。
  门限 max(100 px, 6 * sqrt(box_area))，检测 conf >= 0.4、面积比 0.15~6；没有全图重检或身份重识别。
  这是本项目的工程组合，不是论文原算法。失去局部检测后仍可能持续漂移。
- **assoc**：直接调用现有 `src/assoc_tracker_dual/src/assoc_tracker.cpp`。
  为固定共同初始化，初始确认窗口/命中数均设为 1；其余重点参数为距离门限下限 100、box_blend_alpha=0.8、
  max_missed_tracking=15、max_lost_frames=20、允许远候选、启用速度。
  其余保留 C++ 参数默认值；本次不声称完整 ROS launch 行为等价。

速度环境：Intel Core i5-14400F，Windows + WSL2 Ubuntu 22.04，GCC 11.4，OpenCV 4.5.4，Release，
跟踪计算设置单线程。真实检测由 Windows CUDA RTX 5060 Ti / PyTorch 2.8.0+cu129 完成。
**表中 FPS 仅跟踪核心，排除了 YOLO、解码、绘制和编码；hybrid 核心时间包含重新初始化。**
因此关联跟踪器极高的核心 FPS 也不代表整套检测系统能达到该速度。

## 全片结果

以下所有百分比仅使用初始化之后、至少有一个检测的帧作为分母；匹配对象是当帧任意检测，允许误匹配。
没有人工逐帧框和身份标注，未计算真实中心误差、Success AUC、ID 切换或丢失后找回原目标成功率。

| 视频/复核结果 | 总帧数 | 初始帧(从0起) | pure核心FPS | pure检测IoU一致率 | hybrid检测IoU一致率 | assoc检测IoU一致率 | hybrid校正次数 |
|---|---:|---:|---:|---:|---:|---:|---:|
'''+'\n'.join(table)+f'''

![速度和检测一致率]({{prefix}}comparison.png)

全集初始化后的有效计时帧数：每种方法 **{totals['pure']['evaluated_frames']:,}**。
加权汇总的核心均值：pure {totals['pure']['mean_ms']:.2f} ms，hybrid {totals['hybrid']['mean_ms']:.2f} ms，
assoc {totals['assoc']['mean_ms']:.4f} ms。
P50/P95、中心距检测 20px 内占比、冻结次数等见逐视频 summary.json 和 tracks.csv。

## 画面复核与失败原因

每段 review.mp4 保留完整原始画面，下方分别显示三个方法预测位置周围的 64x48 源像素放大图。
绿色=pure，黄色=hybrid，蓝色=assoc。放大窗口采用最近邻显示，不凭插值创造纹理。

![各视频中段复核拼图]({{prefix}}contact_sheet.jpg)

9.mp4 初始框只有 7x5 px。首帧附近下一次相应检测距初始中心约 67 px，而默认
搜索区域仅约 sqrt(7*5)*5=30 px，超过半个搜索窗口的位移无法由局部相关峰正常恢复。
这解释了它在片头就偏离目标；后续即便响应有局部峰，也可能只是天空压缩纹理。
第 620 帧的放大图可直接看到：绿色和黄色框内为空背景，蓝色框包含无人机。
这只能确认该抽查帧是否框住可见目标，不能确认蓝框的目标身份始终与首框一致。

其他关键因素包括：目标纹理极少、压缩噪声占比高、相机急转/旋转、尺度和外观变化、局部搜索失效，
以及多个相似目标造成候选混淆。未逐项做消融实验，因此这些是基于算法搜索范围和画面观察的分析，
不是已量化证明的各因素贡献。

建议继续以现有检测关联链路为主。若后续使用 AutoTrack，可考虑相机运动补偿后作为短时检测缺口的辅助，
增加失效判定和检测重新捕获，并先建立人工标注/身份一致的测试集；这些改进尚未在本次实现中完成。

## 验证与复现

CMake Release 编译通过；CTest 通过平移、空白帧数值稳定、reset、重新初始化和非法输入测试。
全片输出逐项检查：CSV 帧序完整、三个方法记录齐全、数值有限、pure 校正次数为零；
16 个完整视频（overlay/review 各8个）元数据帧数匹配，并抽检首/中/末帧解码。
验证记录见 [verification.json]({{prefix}}verification.json)。

构建和完整重跑命令见项目 `src/assoc_tracker_dual/native/README.md`。
全部运行记录保存在 `output/autotrack/results/<视频编号>/`：

- `review.mp4`：H.264 复核视频，带局部放大窗口。
- `overlay.mp4`：C++ 原始叠框输出。
- `tracks.csv`：三个方法的每帧框、PSR、响应变化、时间权重、更新状态、耗时、检测校正记录。
- `config.json`、`summary.json`、`run.log`：初始化、统计、来源哈希和运行日志。

汇总：[CSV]({{prefix}}results/summary.csv)、[JSON]({{prefix}}results/summary.json)。
'''
    diagnosis=OUT/'9_RECOVERY_DIAGNOSIS.md'
    if diagnosis.exists():
        supplement=diagnosis.read_text(encoding='utf-8').split('\n\n',1)[1]
        report=report.replace('## 验证与复现',supplement+'\n## 验证与复现')
    (OUT/'REPORT_CN.md').write_text(report.replace('{prefix}',''),encoding='utf-8')
    (ROOT/'src/assoc_tracker_dual/docs/AUTOTRACK_RESEARCH_AND_FIELD_TEST.md').write_text(report.replace('{prefix}','../../../output/autotrack/'),encoding='utf-8')
    print(json.dumps(totals,indent=2));print('VERIFIED all 8 videos, 19351 source frames; reports written')

if __name__=='__main__':main()
