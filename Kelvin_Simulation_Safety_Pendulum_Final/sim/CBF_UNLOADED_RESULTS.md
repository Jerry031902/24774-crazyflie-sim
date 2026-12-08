# 無負載 CBF 修正與上機前驗收 — 2026-11-25

本輪任務：依既有比較修正導航／Safety 交接，移植無負載 CBF，補上真實 C PID 的
模型轉移測試。沒有啟動實體飛機。2026-11-26 的實機 CBF 先限定為 motors-off shadow；
不能因時程把一階模擬通過視為實機避障許可。

## 設計變更及原因

### 1. 有限度保留計畫，不改安全判準

先前新增實際運動覆蓋後，多航點重複遇到低速方向切換造成的 unobserved_motion。
直接呼叫 navigator.resume 會重啟整個避障 episode，反覆掃描耗時。

新增 preserve_coverage_plan，預設 false，研究組明確選用：

- 只有 unobserved_motion／unobserved_direction，且速度 <=2×stop_speed，才可暫停。
- 既有 need_replan 不能被清除。
- 暫停最多 recover_time/2，位移最多 margin/2。
- 距離／資料／其他故障，或超出上述界限，就使暫停失效並要求重規劃。
- 原停止門檻、三個不同健康封包、RAW Backup、距離與控制限制都不變。

這是命令所有權／計畫交接修正，不是允許穿過盲區，也不是暫停一到期就放行。
Python 與 MATLAB 都有實作及對應故障測試。歷史基準仍保留。

### 2. Python CBF 移植，保留原 PID 與備援

`sim/safety/cbf.py` 實作 scalar／vector 速度濾波，放在現有 Primary 前。
原 PID、積分器、馬達限制及高度控制不變；數值或可行性失敗交回原 BRAKE／HOLD。

模型為 v_next=(1-beta)v+beta*u_world，beta=dt/tau。以 PID 停止包絡和資料時序選擇
保守 shaping horizon T，再用 h_i=g_i-T*Cbar_i(v) 約束：

\[
g_i-(T+\Delta t)\bar C_i(v_{next})\ge(1-\gamma)h_i.
\]

g_i 扣除機體、range reserve、雜訊餘量與 sample-to-now 位移。
三維感測錐投影到水平面的 support enclosure 保留傾角影響，不把錐間隙凸化成自由區域。
求解使用無額外套件的二維候選枚舉；包含解析案例、無解及 tilted-cone enclosure 測試。

Python 版本依 Isaac 停止包絡選 T，不是 MATLAB 一階模型停止公式的逐位元複製。
Scalar／vector 還有不同的方向可行性限制；不能把所有差異歸因於變數維度。
Vector 保留「命令與預測速度在同一已觀測錐」的額外條件；沒有為通關刪除。

ISAAC CLI 新增 `--safety-filter`、`--safety-motion-coverage`、`--safety-preserve-plan`，
以及 `--nav-speed`。預設仍為舊 supervisor；新研究功能不會默默啟用。

## 實驗 D：120 次新的任務模擬

事前協議在 `CBF_UNLOADED_PROTOCOL.md`。六個場景、五組方法，開發 seed 101，
未使用過的評估 seeds 811／812／813。同一輪的導航、輸入限制、感測與備援一致。
每組評估 18 任務：OFF 15 完成、3 碰撞；四個 Safety 組各 18 完成、0 碰撞。
這些是有限條件計數，不是普遍成功率。

| 方法 | 多航點平均完成 | 漂移平均完成 | 漂移最小淨空，取三次較差值 |
|---|---:|---:|---:|
| 原 override 基準 | 81.66 s | 38.02 s | 4.32 cm |
| motion coverage＋有限計畫暫停 | 83.49 s | 36.23 s | 12.97 cm |
| 同共同改進＋scalar CBF | 83.49 s | 33.10 s | 36.02 cm |
| 同共同改進＋vector CBF | 122.64 s | 33.10 s | 36.02 cm |

相同開發 seed 101 的 motion guard，多航點由 C 輪 136.20 s 降至 D 輪 85.62 s，
約減少 37.1%；原 legacy 在同 seed 仍為 82.62 s。這隔離了本輪交接變更，
不能把不同評估 seeds 的均值直接當作配對改善。

**決策：保留修正版 override 作主線，scalar 作低速 CBF 候選；vector 不作明天優先方案。**
Vector 不只是比較慢，多航點最小淨空在部分 seed 也較小。Scalar 在多航點沒有效率提升，
其漂移改善仍包括路徑／時序作用；固定世界擾動不是同一相遇狀態的純控制因果實驗。

## CPU firmware PID：27 次配對模型轉移診斷

在隔離 build/cbf_host312 編譯未改動的 firmware PID／mixer。每個 case 用新 process，
避免 C PID 全域狀態污染。CPU 六自由度剛體用現有 47-17 力轉換及量測慣量；
不使用 Docker／radio，不冒稱 PhysX。初始條件是在 0.3 m 的空中，沒有起飛／接觸模型。

三種速度 .1／.2／.5 m/s、三種條件（nominal、40 ms actuator lag＋85% authority、
200 ms telemetry latency），三種方法，共 27 次。先 hover／cruise，再給定相同初始
虛擬牆觀測；降到停止門檻後，各組共同鎖存原地保持，避免繼續把固定命令推向牆。
九組配對的介入前完整 state／motor-command prefix SHA256 均一致。

27 次皆沒有碰撞或 plant-height/tilt error，停止後皆進 terminal hold。
但 **18 個 CBF case 全部曾因 cbf_outside_set 交回備援**。
所以結果支持的是 hybrid CBF＋Backup 的保護行為，不能宣稱 CBF 保證了 PID 安全。

nominal 的代表數值：

| 初速 | 方法 | 虛擬牆觀測交接到首次停止 | 接管後到停止 | 最小淨空 |
|---|---|---:|---:|---:|
| .1 m/s | Override | 2.08 s | .34 s | 4.86 cm |
| .1 m/s | Scalar CBF＋Backup | 1.81 s | .31 s | 7.54 cm |
| .5 m/s | Override | 1.15 s | .45 s | 31.66 cm |
| .5 m/s | Scalar CBF＋Backup | .97 s | .43 s | 40.46 cm |

前一時間包含接近牆的行程，不能當作煞車反應時間；改善主要是較早介入，不是提高煞車力。
較高初速使用較大初始牆距，不能跨速度直接比較 min_gap。

原 CPU-A 有重複 sequence 對應相同 sample_time 的初始化錯誤，觸發 nonmonotonic_frame，
所以整組保留為無效 harness 診斷，不計入正式 27 次。CPU-B 修正初始採樣佇列並加入
共同 terminal-hold 定義後完整重跑；本輪圖表只使用 B。這不是刪除控制器失敗案例。

既有 Isaac zero-target +X .2／.5 m/s 記錄的 20 ms 一階預測最大速度誤差約 .0157／.0393 m/s，
再次支持姿態／PID 反應不能以單一 tau 精確描述。尚未建立可轉移的確定性誤差界。

## 真正 Isaac 驗證

使用者已啟動 `sim/run_unloaded_cbf_isaac.sh`，輸出在
`build/unloaded_cbf_isaac/run-vhSbqp`。三組共同設定：single_obstacle、0.1 m/s、
target_z=.3 m、truth-feedback firmware PID、Ranger noise on、seed 917。
這個場景與 MATLAB 單箱子幾何／速度不同，不能跨平台直接比較完成時間。

本節的最終三組結果由 `analyze_unloaded_isaac.py` 讀完整報告後產生，
未完成的第三組不會被填成成功。EKF／noise-on 為另一個後續 gate，不能以 truth 替代。

## 測試與明天可執行的範圍

- MATLAB：85 項回歸通過。
- Python sim：128 項通過，包含實際 C binding 的導航／PID 測試。
- real/ 離線：62 項通過，沒有初始化 radio 或啟動飛機。
- 完整 Python/C replay 原本漏傳 timestamped RangerFrame；已補記 seq/time/yaw，
  以相同輸入界面重放，保留原 mode 與誤差 assertions，沒有放寬測試標準。

新增 `real/cbf_shadow_check.py`，無 --fly／--height 選項、不傳送 setpoint，預設 scalar。
未知 raw range 保持 INVALID；明確標記 acquisition_age_certified=0。這是界面診斷，
不是已完成的實機 CBF flight adapter。步驟見 `real/TOMORROW_UNLOADED_CHECKLIST.md`。

上機 gate 仍包含：實機 raw Ranger 狀態與取樣姿態／age、Flow/ToF 高度校正、
供電／真實停止包絡、獨立 command-loss 行為、單一命令所有權及 EKF 模型誤差。
沒有修改昨天的實機電壓門檻來強行起飛；也沒有準備忽略未知方向的 CBF 指令。
