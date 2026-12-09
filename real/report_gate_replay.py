"""Validate the completed pairs and publish the frozen metrics and plots."""
import argparse
import csv
import hashlib
from itertools import groupby
import json
from pathlib import Path
import statistics
import zipfile

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import Patch
import numpy as np

from replay_gate_study import PRIMARY_BASE, SCENARIOS, save_rows, tasks

OFF, ON, STATION, FAULT = "#ad4728", "#006c83", "#806890", "#e5b039"


def read_csv(path):
    with path.open(newline="") as f:
        rows = list(csv.DictReader(f))
    for row in rows:
        for key, value in row.items():
            if not value or key in ("scenario","seed_set","case","window") or "sha256" in key:
                continue
            try:
                row[key] = int(value)
            except ValueError:
                row[key] = float(value)
    return rows


def table(headers, rows):
    def line(row):
        return "| " + " | ".join(map(str,row)) + " |"
    return "\n".join([line(headers), line(["---"]*len(headers)), *(line(r) for r in rows)])


def score_text(row, prefix=""):
    return f"{row[prefix+'max_xy_cm']:.2f} / {row[prefix+'rms_xy_cm']:.2f}"


def paired_label(off, on):
    return f"{off} / {on}"


def validate(rows, details):
    pairs = {}
    expected = {(n,sc,seed,kind) for n,sc,seed,kind,_ in tasks(details)}
    for r in rows:
        key = r["flight"],r["scenario"],r["seed"],r["seed_set"]
        group = pairs.setdefault(key, {})
        assert r["gate"] not in group
        group[r["gate"]] = r
        assert r["threshold"] == 9 and r["max_reject"] == r["recover_k"] == 10
        assert r["injected_reached_ekf"] <= r["injected_reads"] <= r["fault_window_flow_reads"]
        assert r["injected_reached_ekf"] + r["injected_blocked_before_ekf"] == r["injected_reads"]
        assert r["driver_flow_rows"] == r["all_valid_flow_reads"]+r["driver_skipped_0x30"]+r["driver_outliers"]
        for scope in ("all_","eval_"):
            v = {k.removeprefix(scope): val for k,val in r.items() if k.startswith(scope)}
            assert v["injected_reject_any"] <= r["injected_reached_ekf"]
            assert v["injected_reject_both"] <= v["injected_reject_any"]
            assert v["reject_any"] == v["injected_reject_any"]+v["uninjected_reject_any"]
            assert v["reject_any"] == v["reject_x"]+v["reject_y"]-v["reject_both"]
            assert max(v["recovery_x_ms"],v["recovery_y_ms"]) <= v["recovery_any_ms"] <= v["recovery_x_ms"]+v["recovery_y_ms"]
            if r["gate"] == 0:
                assert v["reject_any"] == v["recovery_any_ms"] == v["force_x"]+v["force_y"] == 0
        if r["scenario"] == "zero":
            assert r["injected_reads"] == r["injected_reached_ekf"] == r["fault_window_flow_reads"]
    assert len(rows) == 1070 and pairs.keys() == expected
    for key,g in pairs.items():
        assert g.keys() == {0,2}
        for k in ("input_sha256","raw_flow_sha256","eval_n","station_filtered_n","injected_reads",
                  "injected_reached_ekf","all_valid_flow_reads"):
            assert g[0][k] == g[2][k], (key,k)
    for n in range(1,6):
        for gate in (0,2):
            group = [r for r in rows if r["flight"] == n and r["gate"] == gate]
            assert len({(r["offset_x_cm"],r["offset_y_cm"],r["eval_start_z_diff_cm"]) for r in group}) == 1
    return pairs


def known_loss_intervals(stations, left, right):
    """Hold each reported station mask until the next packet, clipping to the plot."""
    spans = []
    for i, row in enumerate(stations):
        if row["mask"] == 3:
            continue
        a = max(left, row["elapsed_s"])
        b = min(right, stations[i+1]["elapsed_s"] if i+1 < len(stations) else right)
        if a < b:
            if spans and a <= spans[-1][1]:
                spans[-1] = (spans[-1][0],max(spans[-1][1], b))
            else:
                spans.append((a, b))
    return spans


def draw_xy(ax, data, off, on, stations, ytop):
    t = np.array([r["elapsed_s"] for r in data])
    errors = [np.array([r[k] for r in data]) for k in ("off_xy_cm","on_xy_cm")]
    assert len(data) == off["eval_n"] and data[0]["device_ms"] == off["eval_start_ms"]
    assert data[-1]["device_ms"] == off["eval_end_ms"]
    # Independent closed-interval test of the raw packet mask, separate from the runner's searchsorted.
    absolute_ms = np.array([r["device_ms"] for r in data])
    keep = np.ones(len(t), dtype=bool)
    for station in stations:
        if station["mask"] != 3:
            when = round(station["elapsed_s"]*1000)+off["replay_start_ms"]
            keep &= np.abs(absolute_ms-when) > 200
    assert np.array_equal(keep, [r["station_keep"] for r in data])
    for series, row in zip(errors,(off,on)):
        assert np.isclose(series.max(), row["max_xy_cm"], rtol=0,atol=1e-10)
        assert np.isclose(np.sqrt(np.mean(series**2)), row["rms_xy_cm"], rtol=0,atol=1e-10)
        assert np.isclose(series[keep].max(), row["station_filtered_max_xy_cm"],rtol=0,atol=1e-10)
    shift = t[0]
    fstart = (off["fault_start_ms"]-off["replay_start_ms"])/1000 - shift
    ax.axvspan(fstart, fstart+4, color=FAULT, alpha=.19, lw=0, zorder=0)
    for a,b in known_loss_intervals(stations,t[0],t[-1]):
        ax.axvspan(a-shift,b-shift,color=STATION,alpha=.17,lw=0,zorder=0)
        ax.axvspan(a-shift,b-shift,ymin=.97,ymax=1.,color=STATION,alpha=.75,lw=0)
    for values,row,color,caption in zip(errors,(off,on),(OFF,ON),("Gate off","Gate on")):
        ax.plot(t-shift, values, color=color, lw=1.45, label=f"{caption}  ·  max {row['max_xy_cm']:.1f} cm")
    label = "Clean" if off["scenario"] == "clean" else "Spike 50 dense"
    ax.set_title(f"Flight {off['flight']:02}   |   {label}", loc="left", weight="semibold")
    ax.set(xlim=(0,t[-1]-shift), ylim=(0,ytop), xlabel="Time from first shuttle_out sample (s)", ylabel="XY error (cm)")
    ax.grid(axis="y",alpha=.18)
    ax.spines[["top","right"]].set_visible(False)
    handles,labels = ax.get_legend_handles_labels()
    window = "Matched 4 s interval (clean)" if label=="Clean" else "4 s injection window"
    ax.legend(handles+[Patch(facecolor=FAULT,alpha=.34),Patch(facecolor=STATION,alpha=.45)],
              labels+[window,"Fewer than 2 stations"],loc="upper left",
              fontsize=8,ncol=2,framealpha=.94,borderpad=.45)


def make_plots(root, primary):
    details, plots = root/"stage2_details", root/"plots"
    plots.mkdir(exist_ok=True)
    plt.rcParams.update({"font.size":10, "axes.titlepad":8, "axes.labelcolor":"#30343a",
                         "axes.edgecolor":"#81848a","pdf.fonttype":42})
    traces, offsets = [], []
    with PdfPages(plots/"flight_plots.pdf") as pdf:
        for n in range(1,6):
            stations = read_csv(details/"traces"/f"f{n:02}_stations.csv")
            scenarios = ("clean","spike50_dense")
            ytop = np.ceil(1.28*max(primary[n,sc][g]["max_xy_cm"] for sc in scenarios for g in (0,2))/5)*5
            page, axes = plt.subplots(2,1,figsize=(9.2,7.7),layout="constrained")
            for ax,sc in zip(axes,scenarios):
                data = read_csv(details/"traces"/f"f{n:02}_{sc}.csv")
                group = primary[n,sc]
                draw_xy(ax,data,group[0],group[2],stations,ytop)
                fig,single = plt.subplots(figsize=(8.7,3.8),layout="constrained")
                draw_xy(single,data,group[0],group[2],stations,ytop)
                fig.savefig(plots/f"flight_{n:02}_{sc}.png",dpi=175)
                plt.close(fig)
            pdf.savefig(page)
            plt.close(page)
        fig,axes = plt.subplots(3,2,figsize=(10,8),layout="constrained")
        for n,ax in zip(range(1,6),axes.flat):
            data = read_csv(details/"traces"/f"f{n:02}_startup.csv")
            traces.extend(data)
            for gate,color,style in ((0,OFF,"-"),(2,ON,"--")):
                z = [r for r in data if r["gate"] == gate]
                assert [r["elapsed_ms"] for r in z] == list(range(501))
                obs = [r for r in z if r["reference_z_m"] != ""]
                p = max(obs,key=lambda r:abs(r["replay_z_m"]-r["reference_z_m"]))
                final = obs[-1]
                z_min = min(z,key=lambda r:r["replay_z_m"])
                z_max = max(z,key=lambda r:r["replay_z_m"])
                g = primary[n,"clean"][gate]
                offsets.append({k:g[k] for k in ("flight","gate","eval_start_ms","offset_x_cm","offset_y_cm",
                                "offset_norm_cm","eval_start_z_diff_cm")} | {
                                "eval_start_elapsed_s":(g["eval_start_ms"]-g["replay_start_ms"])/1000,
                                "peak_obs_time_ms":p["elapsed_ms"],"peak_obs_z_diff_cm":100*(p["replay_z_m"]-p["reference_z_m"]),
                                "last_obs_time_ms":final["elapsed_ms"],"last_obs_z_diff_cm":100*(final["replay_z_m"]-final["reference_z_m"]),
                                "native_min_z_cm":100*z_min["replay_z_m"],"native_min_first_ms":z_min["elapsed_ms"],
                                "native_max_z_cm":100*z_max["replay_z_m"],"native_max_first_ms":z_max["elapsed_ms"],
                                "replay_z_at_500ms_cm":100*z[-1]["replay_z_m"]})
                ax.plot([r["elapsed_ms"] for r in z],[100*r["replay_z_m"] for r in z],style,color=color,
                        lw=2.2 if gate==0 else 1.3, label="Gate off" if gate==0 else "Gate on")
            ax.scatter([r["elapsed_ms"] for r in obs],[100*r["reference_z_m"] for r in obs],
                       s=7,color="#3c3f46",alpha=.75,label="Logged reference",zorder=3)
            ax.set_title(f"Flight {n:02}",loc="left",weight="semibold")
            ax.set(xlabel="Time from replay reset (ms)",ylabel="Z (cm)",xlim=(0,500))
            ax.spines[["top","right"]].set_visible(False)
            ax.grid(axis="y",alpha=.2)
        axes.flat[-1].axis("off")
        handles,labels=axes.flat[0].get_legend_handles_labels()
        axes.flat[-1].legend(handles,labels,loc="center left",frameon=False)
        fig.suptitle("Altitude in the first 0.5 s of replay",fontsize=15,weight="semibold")
        fig.savefig(plots/"startup_z.png",dpi=160)
        pdf.savefig(fig)
        plt.close(fig)
    save_rows(details/"startup_z.csv",traces)
    save_rows(details/"eval_offsets.csv",offsets)
    return offsets


def seed_stats(pairs):
    summary = []
    for n in range(1,6):
        for sc in SCENARIOS:
            if not sc.startswith("spike"):
                continue
            sample = [pairs[n,sc,s,"extra"] for s in range(1,21)]
            row = dict(flight=n,scenario=sc,number_seeds=len(sample))
            for g,label in ((0,"off"),(2,"on")):
                vals = [p[g]["max_xy_cm"] for p in sample]
                row.update({f"{label}_{k}_cm":v for k,v in (("mean",statistics.mean(vals)),("sd",statistics.stdev(vals)),
                                                            ("min",min(vals)),("max",max(vals)))})
            row["on_smaller"] = sum(p[2]["max_xy_cm"]<p[0]["max_xy_cm"] for p in sample)
            row["ties"] = sum(p[2]["max_xy_cm"]==p[0]["max_xy_cm"] for p in sample)
            summary.append(row)
    return summary


def render_report(root, primary, extras, offsets):
    details = root/"stage2_details"
    clean = [primary[n,"clean"] for n in range(1,6)]
    dense = [primary[n,"spike50_dense"] for n in range(1,6)]
    mean_delta = statistics.mean(p[2]["max_xy_cm"]-p[0]["max_xy_cm"] for p in clean)
    wins = sum(p[2]["max_xy_cm"] < p[0]["max_xy_cm"] for p in dense)
    weak = [primary[n,"spike5_dense"] for n in range(1,6)]
    weak_delta = statistics.mean(g[2]["max_xy_cm"]-g[0]["max_xy_cm"] for g in weak)
    extra_wins = {sc:sum(r["on_smaller"] for r in extras if r["scenario"]==sc)
                  for sc in ("spike5_dense","spike50_dense")}
    verdict = lambda flag: "PASS" if flag else "FAIL"
    sections = [
        "# Real-flight Flow NIS gate replay",
        f"**Clean {verdict(abs(mean_delta)<=3)}。** 五趟 primary run 的最大 XY error，gate on 减 off 的平均差为 **{mean_delta:+.3f} cm**。冻结标准是平均差介于 −3 和 +3 cm，按未四舍五入的数值判断。",
        f"**Spike 50 dense {verdict(wins>=4)}。** Gate on 在 **{wins}/5** 趟取得较小的最大 XY error，冻结标准要求至少 4/5。结果来自同一批已经飞完的轨迹上的 offline estimator replay。",
        table(["Flight","Clean off max (cm)","Clean on max (cm)","On − off (cm)","Spike 50 dense off max (cm)",
               "Spike 50 dense on max (cm)","On − off (cm)","Injected / reached EKF"],
              [[f"{n:02}",f"{c[0]['max_xy_cm']:.3f}",f"{c[2]['max_xy_cm']:.3f}",f"{c[2]['max_xy_cm']-c[0]['max_xy_cm']:+.3f}",
                f"{d[0]['max_xy_cm']:.3f}",f"{d[2]['max_xy_cm']:.3f}",f"{d[2]['max_xy_cm']-d[0]['max_xy_cm']:+.3f}",
                paired_label(d[0]["injected_reads"],d[0]["injected_reached_ekf"])] for n,(c,d) in enumerate(zip(clean,dense),1)]),
        "Clean 数据上 gate 对各 flight 的影响不同，应把表中的单趟损失与总体标准一起读。额外 seeds、剔除 station dropout 和重新对齐起点的数字都只作补充。",
        f"在较弱的 spike 5 dense 上，primary 的平均最大误差变化为 {weak_delta:+.2f} cm。额外 seeds 中，gate 只在 {extra_wins['spike5_dense']}/100 对得到较小最大误差。相同计数下 spike 50 dense 为 {extra_wins['spike50_dense']}/100。这个差别限制了结论适用的故障幅度。",
        "## 同一份 sim 记录的单因素对照",
        "每行都使用原来的 gate-off online EKF 作为 reference，并保留 logger-format 的 100 Hz IMU。分别只恢复一项。表中单位是 cm，各格为 max / RMS。原始 sim trajectory 全程 62 s，move window 为 20 至 52 s。对照没有运行新 physics。",
    ]
    factors=read_csv(details/"sim_factors.csv")
    factor_groups={k:{r["window"]:r for r in rows} for k, rows in groupby(factors,key=lambda r:r["case"])}
    sections += [table(["恢复的项目","全程，6,201 点","Move，3,200 点"],
                       [[name,*(f"{w[k]['max_xy_cm']:.4f} / {w[k]['rms_xy_cm']:.4f}" for k in ("full","shuttle"))]
                        for name,w in factor_groups.items()]),
        "保留原始 float Flow counts 后，全程最大差值降至约 0.088 cm。在这条 sim 轨迹上，整数化解释了大部分差值。真机 PMW counts 本来就是整数，实验继续逐条使用日志中的数值。[单因素完整精度](stage2_details/sim_factors.csv)",
        "## Primary runs",
        "表中是冻结窗口内所有 position samples 的 XY error，单位 cm，各格为 max / RMS。参考值为机载 Lighthouse-aided EKF。Gate off 为 mode 0，on 为 mode 2。每个 flight 的 primary seed 为 20261122 加上 flight 编号。其余五种场景只报告数值。",
        table(["Scenario","Flight","Gate off","Gate on","On − off max (cm)"],
             [[sc,f"{n:02}",score_text(g[0]),score_text(g[2]),f"{g[2]['max_xy_cm']-g[0]['max_xy_cm']:+.2f}"]
              for sc in SCENARIOS for n in range(1,6) for g in [primary[n,sc]]]),
        "## Secondary A 和 B",
        "A 在任一 bsReceive ≠ 3 packet 的前后 200 ms 内排除 position samples，含边界。B 保留所有样本，先从每个二维误差向量减去窗口第一个样本的二维误差，再算距离。两种处理分别应用。每格为 max / RMS，单位 cm。额外 seeds 同样计算，完整数值在 [results.csv](results.csv)。",
        table(["Flight","Scenario","A 保留 / 原始点数","A off","A on","B off","B on"],
              [[f"{n:02}",sc,paired_label(g[0]["station_filtered_n"],g[0]["eval_n"]),
                score_text(g[0],"station_filtered_"),score_text(g[2],"station_filtered_"),
                score_text(g[0],"recentered_"),score_text(g[2],"recentered_")]
               for n in range(1,6) for sc in SCENARIOS for g in [primary[n,sc]]]),
        "## Secondary C，20 个 extra seeds",
        "每格是 20 个 maximum XY errors 的 mean ± sample SD（cm，分母 19）。胜出次数使用严格小于，ties 单列。最小值和最大值也已保存。[Seed summary CSV](stage2_details/extra_seed_summary.csv)",
        table(["Flight","Scenario","Off mean ± SD","On mean ± SD","On 较小 / 20","Ties"],
              [[f"{r['flight']:02}",r["scenario"],f"{r['off_mean_cm']:.2f} ± {r['off_sd_cm']:.2f}",
                f"{r['on_mean_cm']:.2f} ± {r['on_sd_cm']:.2f}",r["on_smaller"],r["ties"]] for r in extras]),
        "## Secondary D，gate decisions",
        "下面按整段 replay 统计 primary seeds。Valid 是抵达 C Flow update 的 read。Gate 按 X、Y 分别决定，表中的 rejected 表示至少一轴被拒，forced 仍算接受。Injected 是 RNG 选中并执行注入的 reads，包含原 status 为 0x30 的 spike。Reached 只统计通过 driver、送到 EKF 的注入。Clean 没有注入。零场景统计整个强制窗口，包括本来就是零的读数。",
        "每对的 off/on 收到相同数据。Off 的 rejection、force、re-arm 和 RECOVERY 时间均为 0。下表 gate decisions 来自 on。Inj / other rejected 分别是在 injected 和未注入 reads 中至少一轴被拒的次数。Rejection rate 的分母是 valid reads。RECOVERY 时间按 device time 积分，含稀疏读数之间的间隔。任一轴处于 RECOVERY 都计入 union 时间。CSV 还给出每轴时间、部分或双轴拒绝、完整 replay 和仅 evaluation window 两套统计。每一个 spike seed、每一个 gate setting 的注入和送达数都在 [results.csv](results.csv)。",
        table(["Flight","Scenario","Valid","Injected / reached","Inj / other rejected","Reject any (%)",
               "Recovery union (s)","Force X / Y","Re-arm X / Y"],
             [[f"{n:02}",sc,r["all_valid_flow_reads"],paired_label(r["injected_reads"],r["injected_reached_ekf"]),
               paired_label(r["all_injected_reject_any"],r["all_uninjected_reject_any"]),f"{r['all_reject_any_pct']:.2f}",
               f"{r['all_recovery_any_ms']/1000:.3f}",paired_label(r["all_force_x"],r["all_force_y"]),
               paired_label(r["all_rearm_x"],r["all_rearm_y"])]
              for n in range(1,6) for sc in SCENARIOS for r in [primary[n,sc][2]]]),
        "## 第一个 evaluation sample 的 XY offset 与启动 Z",
        "Offset 使用 replay − reference，X、Y 为 Lighthouse world frame，单位 cm。正常的 takeoff-origin 坐标转换已应用。每个 flight 和 gate 的起点早于注入，已逐行验证相同 gate 的所有场景和 seeds 在此处一致。",
        table(["Flight","Gate","起点距 reset (s)","ΔX (cm)","ΔY (cm)","XY norm (cm)","起点评估 ΔZ (cm)"],
              [[f"{r['flight']:02}",r["gate"],f"{r['eval_start_elapsed_s']:.3f}",f"{r['offset_x_cm']:+.3f}",
                f"{r['offset_y_cm']:+.3f}",f"{r['offset_norm_cm']:.3f}",f"{r['eval_start_z_diff_cm']:+.3f}"] for r in offsets]),
        "Z trace 使用每个 replay tick，0 至 500 ms 共 501 个点。Reference 只在真实 position packet 时刻提供，不插值。下表报告与真实 packet 对齐后的最大绝对差所对应的有符号 ΔZ，以及窗口末端最后一条 reference 的有符号差。[完整 Z trace](stage2_details/startup_z.csv) · [Offsets CSV](stage2_details/eval_offsets.csv) · [Z 图](plots/startup_z.png)",
        table(["Flight","Gate","峰值时刻 (ms)","峰值 ΔZ (cm)","末端 reference 时刻 (ms)","末端 ΔZ (cm)","500 ms replay Z (cm)"],
              [[f"{r['flight']:02}",r["gate"],r["peak_obs_time_ms"],f"{r['peak_obs_z_diff_cm']:+.2f}",r["last_obs_time_ms"],
                f"{r['last_obs_z_diff_cm']:+.2f}",f"{r['replay_z_at_500ms_cm']:.2f}"] for r in offsets]),
        "Flight 01 和 04 的大 Z 差值出现在起飞前的最初几十毫秒，到约 0.5 s 已缩至约 2–3 cm。到 shuttle evaluation 首个样本，两趟的 Z 差值绝对值均低于 2 cm。该观测说明大的高度偏差已经衰减。仅凭这些 trace 无法确定起点 XY offset 中有多少来自这个瞬态。",
        "1 kHz trace 还显示，Flight 05 在两种 gate 下的 replay Z 均在 30 至 32 ms 达到 −17.03 cm。相邻机载 reference 样本出现在 21 和 33 ms，最低点缺少同时刻的 reference，因此这次下冲只作为 replay 高度报告。Offsets CSV 另列了每趟的 full-rate 高度极值。",
        "## Plots",
        "每张 XY 图从第一条计分的 shuttle_out sample 开始。金色代表约定的 4 s 注入窗口，clean 图在相同时段标记对照窗口。紫色代表最新 station packet 显示不足两个 base stations 的区间。Secondary A 的 ±200 ms 排除范围单独由每条实际 packet 计算。[全部图的 PDF](plots/flight_plots.pdf) · [图包](plots.zip)",
        table(["Flight","Clean","Spike 50 dense"], [[f"{n:02}",f"[Clean PNG](plots/flight_{n:02}_clean.png)",
                  f"[Spike PNG](plots/flight_{n:02}_spike50_dense.png)"] for n in range(1,6)]),
        "## 冻结设置与适用范围",
        "- 5 趟 completed 飞行都有 Lighthouse 和 Flow deck，真机 stock firmware 为 54f31e243a0b，采集时 motion.disable=1。离线使用 integration@cca38157d7df 的同一 C EKF build，gate 2 参数为 threshold 9、maxReject 10、recoverK 10。Gate 的每轴决策取自 C。数据归档和 C extension 的 SHA-256 在 [manifest](stage2_details/manifest.json)。",
        "- 从 measure_origin 首个 device sample 初始化。时间只取 timestamp_unwrapped_ms，沿用 Stage 1 的 IMU、ToF、driver、supervisor 和 flight_origin 坐标处理。每趟 clean/off 的完整 XYZ trace 已与 Stage 1 逐点精确核对。",
        "- Evaluation 从第一段 shuttle_out 的首个 position sample 到最后一段 hold_home 的最后一个 position sample。按各自的 device 时间算平面距离。Primary 保留窗口内所有观测。Fault 从第三段 shuttle_out 的首条 Flow read 开始，区间为左闭右开 4.000 s。",
        "- Spike 直接调用 sim FlowFault.apply，在 firmware-aligned X/Y counts 上使用独立符号和同一 RNG，饱和到 [−99,99]。Dense p=0.10，sparse p=0.01。每条原始 read 都有被抽中的机会。Spike 保留原 status，zero 把 counts 清零并强制 0xB0。标签只供离线统计。每对 off/on 消费同一组不可写的数值和同一 flying stream，分别计算后核对输入 SHA-256。",
        "- 总共 535 对、1,070 次 replay，其中 35 对为 primary，500 对为额外 spike seeds 1–20。Results 内的 *_cm 是厘米，*_ms 是毫秒，all_ 为整段 replay，eval_ 为冻结窗口。input_sha256 对应顺序化的 EKF 输入，raw_flow_sha256 对应逐行原始轴 counts 与 status。",
        "- Lighthouse reference 是融合 IMU、ToF、Lighthouse 的机载 EKF。它和 replay 共用部分传感器，失去一台 station 时 reference 也可能变化。真机只有 100 Hz IMU 快照、整数 Flow 与 held ToF，无法恢复所有原生时序。结果适用于这一批已飞轨迹在软件注入下的估计误差，机载 gate 闭环飞行仍需另行验证。",
    ]
    (root/"REPORT.md").write_text("\n\n".join(sections)+"\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root",type=Path)
    args = parser.parse_args()
    root, details = args.root,args.root/"stage2_details"
    rows = read_csv(root/"results.csv")
    pairs = validate(rows, details)
    primary = {(n,s):pairs[n,s,PRIMARY_BASE+n,"primary"] for n in range(1,6) for s in SCENARIOS}
    extra = seed_stats(pairs)
    save_rows(details/"extra_seed_summary.csv",extra)
    offsets = make_plots(root,primary)
    render_report(root,primary,extra,offsets)
    with zipfile.ZipFile(root/"plots.zip","w",compression=zipfile.ZIP_DEFLATED) as z:
        for f in sorted((root/"plots").iterdir()):
            z.write(f,"plots/"+f.name)
    files = [root/"results.csv",root/"REPORT.md",root/"plots.zip",details/"sim_factors.csv",
             details/"eval_offsets.csv",details/"startup_z.csv",details/"extra_seed_summary.csv",
             root/"stage1"/"real-replay.patch"]
    native_so = Path("/workspace/build/_cffirmware.cpython-311-x86_64-linux-gnu.so")
    work = Path(__file__).resolve().parent
    files += [work/"replay_gate_study.py",work/"replay_sim_factors.py",work/"report_gate_replay.py",
              work/"replay_flights.py",work/"replay_sim_check.py",work/"tests"/"test_replay_gate_study.py",native_so]
    manifest = {"base_commit":"cca38157d7df7b7d5ef56c2135b56bba81ee5bd5",
                "archive_sha256":"eda44caa36aeeb22ad23bbe7b6b18e4bb053581b425e41662d8544e5447013a7",
                "pair_count":len(pairs),"rows":len(rows),"gate_on":{"mode":2,"threshold":9,"maxReject":10,"recoverK":10},
                "sim_source_hashes":(details/"sim_capture_sha256.txt").read_text().splitlines(),
                "sha256":{p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in files}}
    (details/"manifest.json").write_text(json.dumps(manifest,indent=2)+"\n")
    print(f"Verified {len(pairs)} exact input pairs, {len(rows)} rows and 10 XY plots plus startup Z.")


if __name__ == "__main__":
    main()
