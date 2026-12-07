"""Twenty paired field trials at 500 mm/s, boundary-synchronized with the F407."""
import argparse
from collections import defaultdict
import html
import json
import math
import re
import statistics
import time
from pathlib import Path

import numpy as np
import serial

from tune_shuttle import DEFAULT, FIELDS, Link, OUT, RESULT


MET = re.compile(r"MET (\d+) yr=(\d+) n=(\d+) dv=(\d+) pairs=(\d+) bal=(\d+) ey=(-?\d+) wheel=(\d+)")
MKEYS = "seq yaw_rms_cdeg speed_samples delta_v laser_pairs balance_mae end_yaw_cdeg end_wheel".split()
STATE = re.compile(r"SH (\w+) leg=(\d+) dir=(-?1) .*? why=(.*?) rev=SHUTTLE75R(?:1[6-9]|2[0-6])")
LINE = re.compile(r"LIN (\d+) rms=(\d+) peak=(\d+) n=(\d+)")
RANGES = re.compile(r"FBLR=(-?\d+)/(-?\d+)/(-?\d+)/(-?\d+)")
BASE = dict(DEFAULT, speed=500, lined=360, yawd=440)
GRID = [(850,175),(650,225),(1100,140),(650,140),(1100,225),(850,140),
        (1100,175),(650,175),(850,225),(1100,225),(650,140),(850,175),(1100,140),(650,225)]


def credit(value, good, poor):
    return max(0., min(1., (poor-value)/(poor-good)))


def score_leg(s,timed=False):
    if s["speed_samples"]<5 or s["laser_pairs"]<5 or s["front_mae"]<0:
        return None
    points=dict(
        heading=13*credit(s["yaw_rms_cdeg"],25,360)+7*credit(s["yaw"],60,900),
        smooth=10*credit(s["sd"],12,175)+5*credit(s["delta_v"],12,160)
               +10*math.exp(-.65*s["low"]-.38*s["holds"]),
        straight=11*credit(s["front_mae"],3,32)+4*credit(s["normal"],6,75),
        balance=15*credit(s["balance_mae"],8,95),
        pace=15*credit(abs(500-s["v"]),15,300),
        endpoint=5*credit(abs(s["end_yaw_cdeg"]),10,200)+3*credit(abs(s["wall"]-75),0,7)
                 +credit(abs(s["front"]-75),0,7)+credit(s["end_wheel"],2,14))
    if timed:
        points["heading"]*=17/20
        points["straight"]*=12/15
        points["balance"]*=10/15
        points["pace"]*=11/15
        points["time"]=15*credit(s["ms"]/1000,8,17)
        if "line_frames" in s:
            if s["line_frames"]<5: return None
            points["straight"]=(6*credit(s["line_rms"],3,25)+2*credit(s["line_peak"],8,55)
                                +2*credit(s["normal"],7,60)+2*credit(s["reversals"],4,24))
        if s.get("near_mm") is not None:
            points["clearance_penalty"]=-6*(1-credit(-s["near_mm"],-45,-20))
    return points


def record_clearance(line, samples):
    state=STATE.fullmatch(line)
    if not state or state[1]!="RUN" or state[2]=="0" or state[4]=="ROUND WAIT":
        return
    ranges=RANGES.search(line)
    if not ranges:
        return
    f,b,l,r=map(int,ranges.groups())
    valid=[value for value in (f,b,l if state[3]=="-1" else r) if value>0]
    if valid:
        samples.setdefault(int(state[2]),[]).append(min(valid))


def near_distance(samples,seq):
    lowest=sorted(samples.get(seq,[]))
    return lowest[1] if len(lowest)>=2 else None


def group_rank(rows, minimum=1):
    groups=defaultdict(list)
    for r in rows:
        if r["score"] is not None:
            groups[tuple(r["settings"])].append(r["score"])
    return sorted(((.6*statistics.mean(v)+.4*min(v),key,len(v))
                   for key,v in groups.items() if len(v)>=minimum),reverse=True)


def wheel_gain(n,rows,finalists,retired):
    design=(160,100,230,100,230,160)
    available=[k for k in (100,160,230) if k not in retired]
    if not available: raise RuntimeError("All wheel gains interrupted repeatedly")
    if n<=len(design):
        return (design[n-1] if design[n-1] in available else min(available,key=lambda k:sum(r["settings"][0]==k for r in rows)),)
    if n<=8:
        # UCB on the observed 0..100 reward. Sparse or uncertain arms get another trial.
        def upper(k):
            rewards=[r["score"] for r in rows if r["settings"][0]==k and r["score"] is not None]
            return statistics.mean(rewards)+6*math.sqrt(math.log(n)/len(rewards)) if rewards else math.inf
        return (max(available,key=upper),)
    if not finalists:
        finalists.extend(k for _,k,_ in group_rank(rows,2) if k[0] in available)
        del finalists[2:]
    finalists[:]=[k for k in finalists if k[0] in available]
    return finalists[(n-9)%len(finalists)] if finalists else (available[0],)


def surface(rows):
    def basis(p,a):
        x=(p-850)/225; y=(a-175)/40
        return [1,x,y,x*y,x*x,y*y]
    valid=[r for r in rows if r["score"] is not None]
    X=np.array([basis(*r["settings"]) for r in valid])
    z=np.array([r["score"] for r in valid])
    if len(valid)<8 or np.linalg.matrix_rank(X)<6:
        return None
    coef=np.linalg.solve(X.T@X+np.diag([0,1,1,2,2,2]), X.T@z)
    candidates=[(float(np.dot(basis(p,a),coef)),(p,a))
                for p in range(650,1101,25) for a in range(140,226,5)]
    return max(candidates)[1]


def settings_for(n,rows,finalists):
    if n<=len(GRID): return GRID[n-1]
    ranks=group_rank(rows)
    if not ranks: return (850,175)
    if n==15: return ranks[0][1]
    if not finalists:
        reference=(group_rank(rows,2) or ranks)[0][1]
        predicted=surface(rows) or reference
        finalists.extend([reference,predicted])
    return finalists[(n%2)==0]


def feed_for(n,rows,finalists):
    # Two balanced passes over three priors. Only the left feedforward is
    # varied; the front/rear measurements still update it during each leg.
    design=(60,100,25,100,25,60)
    if n<=6:
        return (design[n-1],)
    if not finalists:
        ranks=group_rank(rows,2)
        if not ranks:
            return (60,)
        empirical=ranks[0][1][0]
        means={v:statistics.mean(r["score"] for r in rows if r["settings"][0]==v and r["score"] is not None)
               for v in sorted({r["settings"][0] for r in rows if r["score"] is not None})}
        estimated=empirical
        if len(means)==3:
            fit=np.polynomial.Polynomial.fit(list(means),list(means.values()),2)
            estimated=max(range(25,101,5),key=lambda k:float(fit(k)))
        other=estimated if estimated!=empirical or len(ranks)<2 else ranks[1][1][0]
        finalists.extend([(empirical,),(other,)])
    return finalists[(n%2)==1]


class Bench(Link):
    def __init__(self,uart,log):
        super().__init__(uart,log)
        self.active=False
        self.state=""
        self.leg=0
        self.reason=""
        self.legs={}; self.metrics={}
        self.clearances={}
        self.query_time=0.

    def poll(self):
        now=time.monotonic()
        if self.active and now-self.beat>.38:
            self.send("beat"); self.beat=time.monotonic()
        for line in super().poll():
            record_clearance(line,self.clearances)
            state=STATE.fullmatch(line)
            if state:
                self.state,self.leg,self.reason=state[1],int(state[2]),state[4]
                self.last_rx=time.monotonic()
                if self.active and self.state=="STOPPED":
                    raise RuntimeError("Board stopped: "+line)
            for regex,keys,store in ((RESULT,FIELDS,self.legs),(MET,MKEYS,self.metrics)):
                m=regex.fullmatch(line)
                if m:
                    data=dict(zip(keys,map(int,m.groups())))
                    store[data["seq"]]=data
                    self.last_rx=time.monotonic()
            yield line

    def wait_state(self,test,timeout,continue_if_live=False):
        until=time.monotonic()+timeout
        while True:
            if time.monotonic()>=until:
                if not (continue_if_live and self.state=="RUN" and time.monotonic()-self.last_rx<3):
                    break
                self.send("tofdiag")
                print(f"Leg {self.leg} still active: {self.reason}; elapsed time remains in score",flush=True)
                until=time.monotonic()+15
            if time.monotonic()>self.query_time:
                self.send("status"); self.query_time=time.monotonic()+.85
            list(self.poll())
            if test(): return
        raise RuntimeError(f"Timed out at leg {self.leg}, state={self.state}, reason={self.reason}")

    def read_leg(self,num):
        for cmd,store,rgx in (("leg",self.legs,RESULT),("met",self.metrics,MET)):
            if num not in store:
                self.expect(f"{cmd} {num}",lambda s:bool(rgx.fullmatch(s)) and s.startswith(f"{cmd.upper()} {num} "),10)
        return dict(self.legs[num],**self.metrics[num])


def save(path,obj):
    tmp=path.with_suffix(".tmp")
    tmp.write_text(json.dumps(obj,indent=2,ensure_ascii=False,allow_nan=False),encoding="utf8")
    tmp.replace(path)


def report(folder,rows,rank,total=20):
    if total==10:
        timed_report(folder,rows,rank)
        return
    def cell(x): return f"<td>{html.escape(str(x))}</td>"
    def entry(items):return "<tr>"+"".join(map(cell,items))+"</tr>"
    body=""
    for r in rows:
        for name,s in zip(("右移","左移"),r["legs"]):
            body+=entry([r["round"],name,*r["settings"],s["score"],r["score"],s["v"]/10,s["sd"]/10,
                         s["yaw"]/100,s["low"],s["holds"],s["balance_mae"],s["laser_pairs"],
                         s["front_mae"],s["wall"],s["front"],s["end_yaw_cdeg"]/100,s["end_wheel"]])
    data=("<meta charset=utf-8><title>横移实车评分</title><style>"
          "body{font:15px system-ui;margin:32px;color:#142e3b}table{border-collapse:collapse}td,th{padding:7px;border:1px solid #ccd8dc;text-align:right}th{background:#e4f2ee}</style>"
          "<h1>50 cm/s 横移实车评分</h1><p>巡航为设定值。每轮得分取较低方向的 65% 加较高方向的 35%。"
          "航向 20 分、平滑 25 分、直线 15 分、净空均衡 15 分、实际巡航 15 分、停车 10 分。"
          "端点记录车停稳时的有符号航向差及靠墙探头读数。均衡分只统计两端探头同时看到近边界的帧。</p>")
    data+=f"<p>已记录 {len(rows)} / 20 轮。单程只有收到轮速反馈、停车时四轮最大余速不超过 12 mm/s，且前距和靠墙侧距均进入 70–80 mm 后才结束。"
    data+="停车的 10 分分给航向 5 分、靠墙侧距 3 分、前距 1 分和四轮余速 1 分。速度波动是编码器横移速度的标准差。尽端开口的远处回波不参与前后净空差。</p>"
    if rank:
        matched=[r for r in rows if r["score"] is not None and tuple(r["settings"])==rank[1]]
        highest=max((r for r in rows if r["score"] is not None),key=lambda r:r["score"])
        data+=f"<h2>实测选型</h2><p>重复组按 60% 平均分和 40% 最低分排序。排第一的参数为 linep={rank[1][0]}、nacc={rank[1][1]} mm/s²，共 {rank[2]} 轮，综合 {rank[0]:.2f} 分。"
        data+=f"该组分数范围 {min(r['score'] for r in matched):.2f} 至 {max(r['score'] for r in matched):.2f}。全场单轮最高分 {highest['score']:.2f}，来自第 {highest['round']} 轮，参数 {tuple(highest['settings'])}。</p>"
        data+="<table><tr><th>该组实测均值</th><th>横移速度 cm/s</th><th>速度波动 cm/s</th><th>停车航向绝对误差 °</th><th>靠墙侧距 mm</th><th>前后净空差 mm</th><th>途中降速 / 近障暂缓总次数</th></tr>"
        for i,name in enumerate(("右移","左移")):
            parts=[r["legs"][i] for r in matched]
            mean=lambda key:statistics.mean(p[key] for p in parts)
            data+=entry([name,round(mean("v")/10,1),round(mean("sd")/10,1),
                         round(statistics.mean(abs(p["end_yaw_cdeg"]) for p in parts)/100,2),
                         round(mean("wall"),1),round(mean("balance_mae"),1),
                         f"{sum(p['low'] for p in parts)} / {sum(p['holds'] for p in parts)}"])
        data+="</table>"
    if len(rows)>=16:
        estimated=surface(rows[:15])
        if estimated:
            reference=(group_rank(rows[:15],2) or group_rank(rows[:15]))[0][1]
            comparison="与当时实测参考一致，后五轮对同一组做重复验证。" if estimated==reference else f"后五轮与当时实测参考 {reference} 交替验证。"
            data+=f"<p>前 15 轮用于拟合含交互项和二次项的正则化响应面，搜索范围为 linep 650–1100、nacc 140–225 mm/s²。推算候选为 {estimated}。"+comparison
            data+="linep 影响前距误差转换为前后修正速度的增益，nacc 限制前后修正加速度。表中均为这台车在本场地的测量值，编码器和激光用于估计轨迹。</p>"
    headings="轮 方向 linep nacc 单程分 来回分 中段cm/s 波动cm/s 航向峰值° 降速次 近障暂缓次 净空平均差mm 双测样本 前距平均误差mm 端点侧距mm 端点前距mm 停车航向° 停车最大轮速mm/s".split()
    data+="<table><thead><tr>"+"".join(f"<th>{h}</th>" for h in headings)+"</tr></thead><tbody>"+body+"</tbody></table>"
    (folder/"评分报告.html").write_text(data,encoding="utf8")


def timed_report(folder,rows,rank):
    if rows and "line_frames" in rows[0]["legs"][0]:
        journal=folder/"interrupted.jsonl"
        events=[json.loads(line) for line in journal.read_text(encoding="utf8").splitlines()] if journal.exists() else []
        retired={k for k in (100,160,230) if sum(e["settings"]==[k] and e["reason"]=="HEADING" for e in events)>=2}
        rankings=group_rank(rows)
        eligible=[r for r in rankings if r[2]>=2 and r[1][0] not in retired]
        rank=eligible[0] if eligible else None
        parts=["<meta charset=utf-8><title>横移三闭环实测</title><style>body{font:15px system-ui;margin:32px;color:#19373e}table{border-collapse:collapse}td,th{padding:7px;border:1px solid #cedbde;text-align:right}</style>",
               f"<h1>R20 横移三闭环 · {len(rows)}/10 个来回</h1>",
               "<p>巡航 50 cm/s。每趟 100 分，航向 17、平滑 25、直线 12、净空均衡 10、中段速度 11、端点 10、用时 15。过近另扣最多 6 分。来回取右移 60%、左移 40%。直线项按前墙相对起步的中段 RMS 偏差、峰值、法向速度和修正反向次数计分。光窗低于 40 mm 时计近障，不作精确轨迹测量。轨迹为传感器估计。</p>",
               "<p>固定积分增益 0.08/s 和左移前馈 60‰。前六轮平衡比较三种速度比例增益，第七、八轮按奖励与探索项选择，最后两轮复测领先组。同一轮因航向、CAN 或终点异常中断，每次在完成后的来回分中扣 10 分。各组按 60% 平均分加 40% 最低分排名。</p>"]
        if rank:
            parts.append(f"<p>重复组首选速度比例增益 {rank[1][0]/1000:.2f}，实测 {rank[2]} 轮，综合 {rank[0]:.2f} 分。</p>")
        if retired:
            names="、".join(f"{k/1000:.2f}" for k in sorted(retired))
            parts.append(f"<p>速度比例增益 {names} 在试验中分别累计两次航向中断，退出候选。中断单程保存在日志中，不计入十个完整来回。</p>")
        parts.append("<h2>参数对照</h2><table><tr><th>速度 Kp</th><th>有效来回</th><th>综合分</th><th>右移中段均速 cm/s</th><th>右移轨迹 RMS 均值 mm</th><th>每趟右移低速次数</th><th>左移中段均速 cm/s</th><th>每趟左移低速次数</th><th>中断次数</th></tr>")
        for group_score,settings,count in rankings:
            group=[r for r in rows if tuple(r["settings"])==settings and r["score"] is not None]
            right=[r["legs"][0] for r in group]; left=[r["legs"][1] for r in group]
            def mean(legs,key): return statistics.mean(s[key] for s in legs)
            cells=(settings[0]/1000,count,round(group_score,2),round(mean(right,"v")/10,1),
                   round(mean(right,"line_rms"),1),round(mean(right,"low"),1),
                   round(mean(left,"v")/10,1),round(mean(left,"low"),1),sum(e["settings"]==list(settings) for e in events))
            parts.append("<tr>"+"".join(f"<td>{v}</td>" for v in cells)+"</tr>")
        parts.append("</table><h2>每个单程</h2>")
        heads="轮 方向 速度Kp 用时s 中段cm/s 轮速波动cm/s 轨迹RMS毫米 轨迹峰值毫米 光学帧 修正反向 低速 近障暂缓 端点侧距毫米 端点前距毫米 停车航向° 单程分 来回分".split()
        parts.append("<table><tr>"+"".join(f"<th>{h}</th>" for h in heads)+"</tr>")
        for r in rows:
            for s in r["legs"]:
                cells=(r["round"],"右" if s["dir"]==1 else "左",r["settings"][0]/1000,s["ms"]/1000,
                       s["v"]/10,s["sd"]/10,s["line_rms"],s["line_peak"],s["line_frames"],s["reversals"],
                       s["low"],s["holds"],s["wall"],s["front"],s["end_yaw_cdeg"]/100,s["score"],r["score"])
                parts.append("<tr>"+"".join(f"<td>{v}</td>" for v in cells)+"</tr>")
        (folder/"评分报告.html").write_text("".join(parts)+"</table>",encoding="utf8")
        return
    parts=["<meta charset=utf-8><title>横移十轮实测</title><style>body{font:15px system-ui;margin:32px;color:#17343c}td,th{padding:7px;border-bottom:1px solid #ccd8dc;text-align:right}table{border-collapse:collapse}</style>",
           f"<h1>横移十轮实测 · {len(rows)}/10</h1><p>目标 50 cm/s。每单程 100 分，航向 17、平滑 25、轨迹 12、前后净空均衡 10、实际速度 11、端点 10、用时 15。8 秒及以下得满时间分，17 秒及以上得零时间分，其间线性计分。用时从离端到下一端停稳，包含途中降速和端点校正。每轮取较低方向的 65% 加较高方向的 35%。</p>"]
    parts.append("<p>在已有 100 分基础上，沿途过近另扣最多 6 分。取该单程遥测中前、后及行进侧有效距离的第二低观测值，45 mm 起扣、20 mm 及以下扣满。这个读数反映近障，不能单独确认发生了碰撞。临时等待计入本趟用时。</p>")
    if rank:
        parts.append(f"<p>重复实测综合最高的左移前馈初值为 {rank[1][0]}‰，验证 {rank[2]} 轮，综合 {rank[0]:.2f} 分。该参数表示每 1000 mm/s 横向指令初始补多少 mm/s 的前向速度，车上持续以实际激光与轮编码位移修正。</p>")
        parts.append("<h2>不同前馈的左移效果</h2><table><tr><th>前馈 ‰</th><th>来回数</th><th>来回综合分</th><th>左移中段均速 cm/s</th><th>左移用时中位数 s</th><th>每趟左移低速次数</th><th>每趟左移近障暂缓次数</th></tr>")
        for robust,settings,repeats in group_rank(rows):
            legs=[s for r in rows if tuple(r["settings"])==settings and r["score"] is not None
                  for s in r["legs"] if s["dir"]==-1]
            avg=lambda k:statistics.mean(s[k] for s in legs)
            vals=(settings[0],repeats,round(robust,2),round(avg("v")/10,1),
                  round(statistics.median(s["ms"] for s in legs)/1000,2),round(avg("low"),2),round(avg("holds"),2))
            parts.append("<tr>"+"".join(f"<td>{v}</td>" for v in vals)+"</tr>")
        parts.append("</table><p>来回综合分取组内平均分的 60% 加最低分的 40%。中段速度由轮编码器估算，用时取自板载时钟。</p>")
    earlier=[p for p in folder.parent.glob("score20-*/results.json")
             if p.parent.name.split("-",1)[-1]<folder.name.split("-",1)[-1]]
    if earlier:
        baseline=json.loads(max(earlier).read_text(encoding="utf8"))["rounds"]
        parts.append("<h2>与上一组实车对照</h2><table><tr><th>批次</th><th>方向</th><th>单程数</th><th>平均用时 s</th><th>中段均速 cm/s</th><th>轮速波动 cm/s</th><th>每趟低速次数</th><th>每趟近障暂缓次数</th><th>前后平均距离差 mm</th></tr>")
        for title,group in (("上一组",baseline),("本组",rows)):
            for direction in (1,-1):
                legs=[p for r in group for p in r["legs"] if p["dir"]==direction]
                avg=lambda k:statistics.mean(p[k] for p in legs)
                cells=(title,"右移" if direction==1 else "左移",len(legs),round(avg("ms")/1000,2),
                       round(avg("v")/10,1),round(avg("sd")/10,1),round(avg("low"),2),round(avg("holds"),2),round(avg("balance_mae"),1))
                parts.append("<tr>"+"".join(f"<td>{v}</td>" for v in cells)+"</tr>")
        parts.append("</table><p>低速事件由中段轮速从至少 80 mm/s 降到不超过 12 mm/s 触发，端点主动减速另外计时。近障暂缓次数来自前后探头与预测净空，两个计数可能对应同一事件。试验按先后批次进行，地面与轮胎状况的影响未单独测量。</p>")
    parts.append("<h2>每趟实测</h2>")
    heads="轮 前馈‰ 方向 用时s 时间分 中段均速cm/s 速度波动cm/s 低速次数 近障暂缓次数 前后净空差mm 近距观测mm 过近扣分 停车侧距mm 停车前距mm 停车航向° 单程分 来回分".split()
    parts.append("<table><tr>"+"".join(f"<th>{h}</th>" for h in heads)+"</tr>")
    for r in rows:
        for s in r["legs"]:
            items=(r["round"],r["settings"][0],"右移" if s["dir"]==1 else "左移",s["ms"]/1000,
                   round((s["components"] or {}).get("time",0),2),s["v"]/10,s["sd"]/10,s["low"],s["holds"],
                   s["balance_mae"],s.get("near_mm","—"),round(-(s["components"] or {}).get("clearance_penalty",0),2),
                   s["wall"],s["front"],s["end_yaw_cdeg"]/100,s["score"],r["score"])
            parts.append("<tr>"+"".join(f"<td>{v}</td>" for v in items)+"</tr>")
    (folder/"评分报告.html").write_text("".join(parts)+"</table>",encoding="utf8")


def run(port,total,resume=None,wheel=False):
    folder=resume if resume else OUT/time.strftime(f"score{total}-%Y%m%d-%H%M%S")
    folder.mkdir(parents=True,exist_ok=bool(resume))
    saved=json.loads((folder/"results.json").read_text(encoding="utf8")) if resume else {}
    if resume and wheel and saved.get("parameter")!="velp": raise ValueError("Different experiment")
    wheel=wheel or saved.get("parameter")=="velp"
    if wheel and total!=10: raise ValueError("Wheel-gain experiment requires 10 rounds")
    baseline=dict(BASE,leftff=60,velp=160,veli=80) if wheel else BASE
    rows=saved.get("rounds",[]); finalists=saved.get("finalists",[])
    offset=len(rows)
    if saved.get("total",total)!=total or offset>=total or [r["round"] for r in rows]!=list(range(1,offset+1)):
        raise ValueError("Saved round count does not match this run")
    if total==10 and rows and any("near_mm" not in s for row in rows for s in row["legs"]):
        # Earlier completed legs precede any restart of the board's local counter.
        samples={}
        observed={}
        for logline in (folder/"uart.log").read_text(encoding="utf8",errors="replace").splitlines():
            _,_,line=logline.partition(" ")
            record_clearance(line,samples)
            result=RESULT.fullmatch(line)
            if result and int(result[1]) not in observed:
                seq=int(result[1])
                observed[seq]=near_distance(samples,seq)
            if len(observed)>=2*offset: break
        for row in rows:
            for s in row["legs"]:
                if "near_mm" in s: continue
                s["near_mm"]=observed.get(s["seq"])
                s["components"]=score_leg(s,True)
                if s["components"] is not None: s["score"]=round(sum(s["components"].values()),3)
            scores=[s["score"] for s in row["legs"]]
            row["score"]=round(.65*min(scores)+.35*max(scores),3) if None not in scores else None
    (OUT/"stop.flag").unlink(missing_ok=True)
    previous={}
    attempt_round=None
    journal_path=folder/"interrupted.jsonl"
    events=[json.loads(line) for line in journal_path.read_text(encoding="utf8").splitlines()] if journal_path.exists() else []
    retired={k for k in (100,160,230) if sum(e["settings"]==[k] and e["reason"]=="HEADING" for e in events)>=2}
    with serial.Serial(port,115200,timeout=.03,write_timeout=.5) as uart,(folder/"uart.log").open("a",encoding="utf8") as log:
        b=Bench(uart,log)
        try:
            versions=("SHCHECK SHUTTLE75R20",) if wheel else ("SHCHECK SHUTTLE75R17","SHCHECK SHUTTLE75R18","SHCHECK SHUTTLE75R19")
            reply=b.expect("shcheck",lambda s:s in versions or (total==20 and s=="SHCHECK SHUTTLE75R16") or
                           (total==10 and not resume and s=="SHCHECK SHUTTLE75R20"))
            if reply=="SHCHECK SHUTTLE75R20" and not wheel:
                wheel=True
                baseline=dict(BASE,leftff=60,velp=160,veli=80)
            attitude=b.expect("imu",lambda s:bool(re.fullmatch(r"IMU yaw_cdeg=-?\d+ age_ms=\d+ frames=\d+ control_yaw_cdeg=-?\d+ wheel_backup=\d+",s)) and int(s.split("age_ms=")[1].split()[0])<220)
            observed_ref=int(attitude.split("yaw_cdeg=")[1].split()[0])
            ref=saved.get("reference_cdeg",observed_ref) if wheel else observed_ref
            b.apply(dict(baseline,ref=ref),{})
            previous=baseline.copy()
            b.active=True; b.send("beat"); b.send(f"series{total}")
            b.wait_state(lambda:b.state=="RUN" and b.leg==0 and b.reason=="ROUND WAIT",45,continue_if_live=True)
            for n in range(offset+1,total+1):
                local=n-offset
                attempt_round=n
                if wheel:
                    key=wheel_gain(n,rows,finalists,retired)
                    current=dict(baseline,velp=key[0])
                elif total==10:
                    key=feed_for(n,rows,finalists)
                    current=dict(BASE,leftff=key[0])
                else:
                    key=settings_for(n,rows,finalists)
                    current=dict(BASE,linep=key[0],nacc=key[1])
                b.apply(current,previous); previous=current
                # Sequence-qualified release, safe to retry if the ACK was lost.
                cmd=f"next {local}"
                for attempt in range(5):
                    b.send(cmd)
                    try:
                        b.wait_state(lambda:b.leg>=2*local-1,2.8)
                        break
                    except RuntimeError:
                        if b.state=="STOPPED" or attempt==4: raise
                b.wait_state(lambda:b.leg==2*local and (b.reason=="ROUND WAIT" or b.state=="DONE"),85,continue_if_live=True)
                legs=[b.read_leg(2*local-1),b.read_leg(2*local)]
                for part in legs:
                    part["local_seq"]=part["seq"]
                    if wheel:
                        seq=part["seq"]
                        response=b.expect(f"lin {seq}",lambda s:bool(LINE.fullmatch(s)) and s.startswith(f"LIN {seq} "),10)
                        part["line_rms"],part["line_peak"],part["line_frames"]=map(int,LINE.fullmatch(response).groups()[1:])
                    if total==10: part["near_mm"]=near_distance(b.clearances,part["local_seq"])
                    part["seq"]+=2*offset
                    part["components"]=score_leg(part,total==10)
                    part["score"]=round(sum(part["components"].values()),3) if part["components"] is not None else None
                scores=[s["score"] for s in legs]
                paired=round(.65*min(scores)+.35*max(scores),3) if None not in scores else None
                if wheel and None not in scores: paired=round(.60*scores[0]+.40*scores[1],3)
                retries=[]
                if wheel:
                    retries=[e for e in events if e["round"]==n and e["settings"]==list(key)]
                    if paired is not None: paired=max(0.,paired-10*len(retries))
                rows.append(dict(round=n,settings=key,score=paired,legs=legs,session_reference_cdeg=ref,
                                 interrupted_attempts=len(retries)))
                attempt_round=None
                rank=group_rank(rows,2)
                save(folder/"results.json",dict(total=total,parameter="velp" if wheel else "leftff" if total==10 else "linep/nacc",
                    reference_cdeg=saved.get("reference_cdeg",ref),base=baseline,finalists=finalists,retired=sorted(retired),rounds=rows))
                report(folder,rows,rank[0] if rank else None,total)
                print(f"ROUND {n}/{total} {key} scores={scores} pair={paired} speeds={[s['v'] for s in legs]} times={[s['ms']/1000 for s in legs]} lows={[s['low'] for s in legs]} holds={[s['holds'] for s in legs]}",flush=True)
            b.active=False
            if offset:
                b.send("stop")
                b.expect("status",lambda s:s.startswith("SH STOPPED ") and "why=UART" in s)
            else:
                b.expect("status",lambda s:s.startswith("SH DONE ") and f"why=ROUND{total}" in s)
            rank=group_rank(rows,2)
            if wheel: rank=[item for item in rank if item[1][0] not in retired]
            if rank:
                k=rank[0][1]
                winning=dict(baseline,velp=k[0]) if wheel else dict(BASE,leftff=k[0]) if total==10 else dict(BASE,linep=k[0],nacc=k[1])
                b.apply(winning,previous)
                # Verify all settings against the board in its stopped state.
                for k,v in winning.items():
                    b.expect("cfg "+k,lambda s:s==f"CFG {k}={v}")
                save(folder/"best.json",dict(parameters=winning,rank_score=rank[0][0],repeats=rank[0][2],
                    highest_round=max((r for r in rows if r["score"] is not None),key=lambda r:r["score"])["round"],
                    verified_in_ram=True))
                print("FINISH",folder,rank[0],flush=True)
        except RuntimeError:
            if wheel and attempt_round and b.state=="STOPPED" and b.reason in ("HEADING","CAN","NO END WALL"):
                with (folder/"interrupted.jsonl").open("a",encoding="utf8") as journal:
                    journal.write(json.dumps(dict(round=attempt_round,settings=key,reason=b.reason,local_leg=b.leg))+"\n")
            raise
        finally:
            b.active=False
            if b.state!="DONE":
                for _ in range(3):
                    b.send("stop");time.sleep(.09)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--port",default="COM18")
    p.add_argument("--rounds",type=int,choices=[10,20],default=10)
    p.add_argument("--wheel-loop",action="store_true",help="R20 closed-loop wheel-gain experiment")
    p.add_argument("--resume",type=Path,help="continue saved complete pairs in a stationary new session")
    p.add_argument("--report",type=Path,help="rebuild the HTML report from saved results without opening the serial port")
    args=p.parse_args()
    if args.report:
        record=json.loads((args.report/"results.json").read_text(encoding="utf8"))
        saved=record["rounds"]
        ranks=group_rank(saved,2)
        report(args.report,saved,ranks[0] if ranks else None,record.get("total",20))
    else:
        run(args.port,args.rounds,args.resume,args.wheel_loop)
