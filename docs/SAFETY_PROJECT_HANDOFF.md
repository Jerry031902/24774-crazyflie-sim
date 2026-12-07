# Crazyflie WedgeBug + Safety Layer：專案狀態與 LLM 開發交接

更新日期：2026-11-29，美東時間。本文已納入當日晚間的無風三輪、資料凍結與風扇實飛紀錄。
用途：讓組員、老師或新的 LLM 在不讀完整聊天紀錄的情況下，了解設計、證據、限制與接續工作。

> **接手摘要**：目前的正式實機路徑是 Jerry 機載 WedgeBug + 可開關的機載前向規則式 Safety v5。
> OFF 不走 Safety 過濾；ON 在原導航輸出送入既有控制器前限制正向速度。
> 同版v5無風三次完成／模式：OFF平均64.055秒，ON平均65.126秒，約+1.67%；另保留一次ON啟動確認錯誤。
> 三次輸入凍結都觸發stale reason3與reason17降落。風扇完成試飛OFF／ON各兩次，另一次ON在SETTLE估測越界降落；尚未出現OFF撞、ON過的對照。
> v5 不是 CBF，也不包含早先模擬的四向退離與位置 HOLD。

## 1. 專案目標與不可改掉的比較定義

這是 Advanced Control System Integration 課程專題。Safety 的價值必須透過可解釋的控制需求、相同導航的配對比較與可重現紀錄說明，而不是單純讓 ON 比 OFF 更慢或讓 OFF 被人為削弱。

使用者確認的三個目標一直是：

1. **不妨礙原本 WedgeBug 完成正常任務。** 同一張固定障礙物地圖、無風時，OFF／ON 都成功，完成時間相近。
2. **可透過 Python 設定故障輸入以啟動 Safety。** ON 能偵測對應故障，懸停或降落；目前 v5 選擇資料過期後降落。
3. **在擾動使原導航餘裕不足時提供額外保護。** 希望找到同設定下無風兩者都成功、有風 OFF 碰撞而 ON 成功避障的案例。這仍是待驗證假設，不是既有成果。

OFF／ON 的定義：

| 項目 | OFF | ON |
|---|---|---|
| 導航 | Jerry 原機載 WedgeBug | 完全相同導航 |
| 下游控制器／PID 介面 | 原版 | 原版 |
| dSweep、速度、高度、任務、估測器設定 | 相同 | 相同 |
| 新增 Safety | 繞過 | 導航輸出過濾 + consumer-frame age 檢查 |
| 原 Jerry／韌體保護 | 保留 | 保留 |
| Python 飛行期間角色 | 設定、啟動、記錄 | 相同 |

**不要再把導航搬到 Python 透過無線逐筆送命令。不要重新加入主機發送耗時80ms、主機遙測年齡等共用中止條件。**
前一套主機控制方案已造成不必要中止，且不符合使用者要求的 Jerry 機載基準。
參數／版本設定確認與原有機載保護仍保留，不等於刪除所有 watchdog。

「不影響」目前解讀為任務與時間的影響足夠小，並非宣稱 ON 零介入。最新成功 ON 確實介入一次。
先前實驗曾使用時間差10%作為比較指標；若沿用，應在下一批資料收集前固定，不能看完結果才改。

## 2. 分支、基準與程式入口

建議分享分支：`codex/native-safety-v5-handoff`。
建立基準：Jerry commit `0d2f13821e44772fd0aaf60954062a17d19f2cae`，訊息 `Wedgebug for Hardware Added`。
原 `apps/wedgebug/` 保留不改；新功能以獨立 app 來源放在 `real/jerry_native_pair/firmware/`。

```text
apps/wedgebug/                         原 Jerry 基準（此分支不修改）
real/wedgebug_mission.py               原 Jerry 任務 runner，保留原始內容
real/log_flight.py                     原基準連線／參數等輔助函式
real/run_jerry_native_pair.py          OFF／ON 的 Python 設定包裝
real/jerry_native_pair.sh              build／flash／connect／dry／飛行入口
real/jerry_telemetry.py                callback／關閉記錄的同步處理，不產生控制命令
real/jerry_native_pair/
  README.md                           快速入口
  one_box.json                        任務及名義箱子幾何 metadata
  build_firmware.sh                   編譯及來源／成品 manifest；不燒錄
  check_firmware.py                   唯讀機載版本確認
  firmware/src/
    wedgebug.c、wedgebug.h             與 Jerry 基準逐位元相同
    wedgebug_app.c                    原任務狀態機 + 可選 Safety hook
    pair_app.inc                      v5 前向仲裁、原掃描交接、過期輸入處理
    front_safety.c、front_safety.h    前向停止距離與判斷
    Kbuild                            僅編入本版需要的來源
  tests/                              離線 C harness／Python 驗證
  analyze_recorded_pair.py             唯讀紀錄分析，不匯入無線控制程式
  evidence/2026-11-29/                 精選原始資料、歷史meta、摘要與圖
docs/SAFETY_PROJECT_HANDOFF.md         本文件；LLM 接手先讀
```

本分支移除了啟動／測試對作者電腦 `build/jerry-hardware-...` 路徑的依賴。
現在直接使用分支內原始 `real/wedgebug_mission.py` 與 `apps/wedgebug/`。
runner SHA-256 仍固定為 `b0c6f63334efab4efe0a61efb026ce7d82e4375abc2cacf9dadd744199d74e21`。
整理只改包裝／建置路徑；v5 控制來源與成功飛行 note 內的雜湊一致。

不要使用舊本機入口 `build/safety-layer-v2/real/safety_pair.sh` 啟動這批實驗。
那是不同的主機控制架構，不是現行 native 配對版。

## 3. 硬體、座標與目前固定設定

- Crazyflie CF2、Crazyradio、機內 IMU。
- **Multi-ranger deck + Flow deck v2** 是目前實飛組合。Flow 底部光流及 ToF 支援機內運動／高度估測。
- Lighthouse 是專案可選的定位／比較資源；本批紀錄不能當作 Lighthouse ground truth 比較。
- Ranger 本身不提供完整水平速度／位置估測；不能把現在的自主飛行描述為只有 Ranger 就能定位。

| 設定 | 現值 |
|---|---:|
| 起點／初始航向 | (0,0)，沿機頭為任務 +X |
| 終點 | (3,0) m；不是五個 waypoint |
| 巡航／沿牆速度指令 | vCruise=vFollow=0.1 m/s |
| 高度目標 | 0.3 m |
| 原機載 zMax | 0.45 m，保留使用者0.5m上限的餘裕 |
| 前方 dSweep | 0.3 m；先前 Jerry 試飛常用1.0m |
| 側向 dSide | 0.25 m，未更改 |
| 沿牆 dWall／dClose | 0.30／0.22 m，未更改 |
| kStop／hysteresis | 2.0 s⁻¹／0.15 m |
| 任務範圍 | x∈[-0.5,3.8]、y∈[-1.5,1.5] m |
| 任務最長時間／到達後保持 | 120／2 s |
| 機載 app | 約50Hz；Ranger nominal更新約100ms |
| Safety 紀錄 | safety.csv 約100ms；其餘主要飛行紀錄20ms |

機體 body +X 是前、+Y 是左；yaw／角速度在C導航介面使用rad／rad/s。
`wedgebug.x/y/yaw` 是任務座標；`stateEstimate.*` 是 EKF 座標，legacy yaw 日誌以degree表示。
不要混用角度單位，也不要將估測位置標成真實位置。

箱子名義配置：60×60×60cm，前面 x=1.5m、中心 y=0，終點在箱子後方 x=3m。
`one_box.json` 的箱子位置是地圖／作圖metadata，不會自動給飛機一張障礙物地圖。
實際仍由 Ranger 偵測。日誌本身無法驗證箱子每次擺放都完全相同。

## 4. 控制架構與為什麼保留 Jerry

```mermaid
flowchart LR
    R[Multi-ranger] --> W[Jerry onboard WedgeBug]
    E[IMU + Flow / ToF → EKF] --> W
    W --> N[原導航 body vx, vy, yawRate]
    N --> S{Safety 開關}
    S -->|OFF:原命令| P[原 sendHover / 既有下游控制器]
    S -->|ON:前向過濾| F[vxBody必要時設0；vy與yaw保留]
    F --> P
    R --> H[ON consumer-frame age檢查]
    H -->|過期| L[原降落狀態機：reason17]
    P --> M[姿態／馬達／實際運動]
    M --> E
```

Safety 改的是速度參考，不直接把真實速度歸零，不直接設定馬達反向，不增加 PID 加速度能力。
發出0速度後，既有控制器透過傾角／推力改變使飛機減速；停止距離、風與估測誤差仍然存在。
本版沒有改 PID 參數／控制器來源。這不等於用這份日誌已完成所有機載控制器參數的獨立認證。

### 4.1 WedgeBug 原本已會減速

簡化正常直行邏輯，速度命令同時受以下限制：

\[
u_{nav}=\min\{v_{cruise},\;k_{stop}d_{goal},\;
k_{stop}\max(r_f-d_{stopAt},0),\;u_{side}\}.
\]

障礙擋在目標前面時，`d_stopAt` 通常使用 `dSweep`。
側邊另有接近距離、沿牆／轉角與速度限制；掃描近距離鎖存使用 `dSweep+0.02m`，並有hysteresis。
因此「dSweep=.3m」不是「到.3m才第一次開始煞車」。
忽略其他條件，.1m/s配kStop=2會在約.35m開始降命令；.75m/s則約.675m就可能開始減速。

WedgeBug 也使用估測速度來決定停穩後是否可轉向等，例如原 `SWEEP_STOP` 在速度小於 `vTurn=.05m/s` 後才轉向。
它的距離比例降速，與 Safety 額外的速度相關停止需求不是同一條規則。
外力可能使實際／估測速度偏離速度指令，但「有風」不必然使 EKF 誤判；需要量測分析，不能預設。

## 5. v5 Safety 的實際數學與程式行為

### 5.1 用估測的前向速度決定距離

以機頭方向投影機載估測水平速度：

\[
v_f=\max(\hat v_x\cos\psi+\hat v_y\sin\psi,0).
\]

零速度命令後的名義停止距離模型：

\[
D(v)=0.3368956679v+0.01\min(v/0.03,1).
\]

當v超過1.006252289m/s，取 `max(D(v),v²)`；v²項對應a=.5m/s²的回退假設。
這是工程回退模型，不是已量測的高速或有風實機能力。

前向Ranger原始距離的停止需求：

\[
r_{stop}(v)=0.25+0.055+0.03+0.35v+D(v)
           =0.335+0.35v+D(v).
\]

- .25m：保留間距；.055m：機體extent；.03m：量測／模型誤差餘裕。
- .35s×v：反應距離；它與watchdog數值同為.35，但意義與程式用途不同。
- D來自 Isaac 無風零命令煞車量測，不是實機校正或風擾動保證。
- r_stop(0)=.335m；r_stop(.1)≈.41369m。
- `.03` 在D中是距離餘裕漸入速度，不是目前v5另外要求停穩的門檻。
  v5已移除舊Safety的額外.03m/s停止判定，改由Jerry的SWEEP_STOP處理交接。

目前 `wbsafety.gap=front-.085` 只是前向距離扣除extent與誤差的診斷值，**不是四向最短機體間距**。

### 5.2 何時介入、介入什麼

```text
先檢查消費中的Ranger frame是否存在且新鮮。
原Jerry navStep每個控制tick持續執行。
若Jerry要求正向vxBody，且前方有限距離 <= r_stop，或前方為NaN：
    vxBody = 0
    vyBody、yawRate 保留Jerry輸出
    若尚未在原AVOID/SWEEP，呼叫wedgebugResume，交給原SWEEP_STOP→掃描
否則：保留Jerry輸出。
```

沒有額外保持距離解除條件、退離路徑、旋轉限制或Safety恢復超時。
`wbsafety.resumes` 在本版代表請求原掃描的次數，不代表完整恢復／成功到達次數。
`wbsafety.brakes` 記錄煞車事件數；日誌是100ms，不保證每個短暫介入tick都被獨立記到。

此範圍設計的理由：舊Safety暫停導航／yaw，造成「提前停住但還沒到Jerry的掃描門檻」的死結。
v5借用原本的停止與掃描，讓導航繼續處理繞行。前向保護因此較容易與原導航整合。
代價是它**不承諾側向、倒退、轉彎或箱角的完整二維防撞**；保留vy時水平總速度也不一定歸零。

### 5.3 32.766／32.767與資料新鮮度

實際raw常見32766或32767mm。經Jerry原轉換後，超出有效4m範圍／無效門檻會變成正infinity。
它表示沒有可用有限回波，不是精確32m空間，也不能辨識所有光學故障。
為保留原導航，**新frame內的no-return不會單獨導致限速或持續HOLD**。

數值一樣不表示資料凍結。`rangeGetUpdateCount`表示感測驅動寫入了新值；四個水平感測器都更新後才承認新frame。
ON以app察覺該frame的時間計算age；不是精確感測曝光時間：

\[
age=t_{now}-t_{last\,consumed\,frame};\quad age>0.35s\Rightarrow\text{零命令並請求降落(reason17)}.
\]

因此v5距離控制只看前方，但frame健康仍依四個水平感測器共同更新。
新時間戳包著錯誤的常數／錯誤no-return，不一定會被這個watchdog辨識。

原 Jerry 另有約500ms無Ranger frame降落、1秒無線斷線降落、圍籬、上方遮擋、低電量、supervisor與任務超時保護；OFF也保留它們。

## 6. 最新實飛證據與可以說到哪裡

證據在 `real/jerry_native_pair/evidence/2026-11-29/`；目前campaign涵蓋24次歷史meta與全部16次v5嘗試。
完整逐次總表見 [CAMPAIGN_RESULTS.md](../real/jerry_native_pair/evidence/2026-11-29/campaign/CAMPAIGN_RESULTS.md)。

| 條件 | OFF | ON | 時間／結果 |
|---|---|---|---|
| v5無風正式三輪 | 3次完成／3次 | 3次完成／4次嘗試 | 完成者平均64.055 vs65.126秒，ON約+1.67% |
| v5資料凍結 | 未做這批OFF | 3次指定保護降落／3次 | stale reason3、age約.36s，reason17降落 |
| v5風扇 rear_low_fixed | 2次完成／2次 | 2次完成／3次嘗試 | 完成者平均71.987 vs76.760秒，ON約+6.63% |

無風ON另一次紀錄為 `20261129T214535Z...`：主機回報未確認到start被app接收，但console出現TAKEOFF。
該筆資料不完整，不能當作成功，也不能直接說飛機全程在地面。之後有保留重試成功紀錄。
風扇ON另一次 `20261129T223743Z...` 在SETTLE、尚未NAVIGATE時以reason10估測邊界違反降落。

上述時間都是主機NAVIGATE→ARRIVE事件；較早本機分析用console四捨五入時間，平均數略有差異，不能混用。
平均相近不表示每次都相近：無風R3 ON=78.400秒、OFF=69.176秒；有風ON的兩次完成時間也相差甚大。
不得只挑較快的ON。失敗／未完成嘗試不進完成時間平均，但必須同時報告完整嘗試數。

![最新完整測試總覽](../real/jerry_native_pair/evidence/2026-11-29/campaign/campaign.png)

較早首次v5 ON `20261129T211806Z...` 約63.897秒完成、一次介入；先前初版OFF約67.633秒。
這組探索比較仍保留在 `analysis/`，不混入正式三輪，不以效能選樣。首次ON被100ms日誌記到的介入約導航13.38秒：front=.428m、當時r_stop≈.437m。

目前支持：同版無風三輪完成時間平均相近，指定過期資料能三次觸發降落；低風量完成試驗OFF／ON都能導航。
目前不支持：有風OFF碰撞但ON成功、ON普遍更快、真實機體間距保證或所有壞資料都能辨識。
先前本機分析註記操作者回報完成的無風／風扇試飛無接觸及人工介入；來源另存 `reported_observations/`。
這是人工回報，與機載completed或外部ground truth證據不同；原始遙測本身不能獨立判定接觸。

### 6.1 成品與來源身份

本次整理重新編譯的v5成品SHA-256為：

```text
0e9740db16436e92e7b7e9f6d5492dbc5f227da9bc887893a0a6b27a3b1d5278
```

與本機既有v5成品一致；成功飛行note所列控制來源hash與整理來源相符。
原飛行meta未直接記錄實際flash成品hash，因此這是來源／本機成品一致性證據，不是日誌獨立驗出的flash hash。
`firmware_reported`的Git revision不足以辨別所有app版本；不要只靠它認定相同binary。
`hardware_validated:false`是當時寫入note的預設欄位，不抹消這次成功，但也不能改寫成全面硬體驗證完成。

### 6.2 先前失敗是什麼

| 美東時間11/29 | 架構／版本 | 紀錄顯示的原因 |
|---|---|---|
| 14:55附近 | 舊主機控制OFF | Setpoint call exceeded80ms，主機共用檢查中止 |
| 15:20 | 初版native ON | 無線斷線，沒有正常任務結果 |
| 15:24 | 初版native ON | 障礙記憶期限到，被當fault5而降落 |
| 15:37 | native v2 ON | 煞停後恢復死結，hold incomplete |
| 15:50 | native v3 ON | 側向近距離限制仍無法解開，hold incomplete |
| 15:58 | native v4 ON | 第一次退離恢復成功；第二次escape path unavailable而降落 |
| 16:18 | native v5 ON | 完成單箱，reason1 |

v4失敗附近frame age約.04s，並非資料過期。
console沒有細分escape哪個子條件失敗；方向對齊等只是需離線重建的候選，不能直接說是EKF或PID壞了。
舊版全向reserve與沿牆距離不一致、暫停yaw與過多恢復條件，是v5刻意縮小範圍的理由。
不同版本不能混算同一控制器的成功率。

## 7. 三個目標的實驗計畫：只做有必要的比較

### Stage A：無風、固定箱子，先確認不妨礙導航

理由：沒有名義任務基準，就無法把有風的差異歸因於Safety。這階段目前已取得三次完成／模式，另保留一次ON啟動確認錯誤。

- 同一個v5 firmware只切enable；相同起終點、箱子、估測、導航/PID與速度。
- 已補同build OFF／ON三輪；目前先檢視各輪差異與一次啟動確認錯誤，不需為湊成功率立即重飛。後續新增試驗仍交錯OFF/ON並記錄電池及布置。
- 指標：到達、任務時間、人工中止／接觸、介入次數與交接是否成功。
- 時間差使用每對ON相對OFF及整體差異；不能挑最好的一次。預先固定「相近」的門檻。
- 不以估測軌跡當真實最小間距；有外部影片／量測才另外報告。

### Stage B：固定箱子、固定持續風，再測擾動保護

理由：想證明同一導航在擾動下餘裕不足，而Safety利用目前速度提前限制命令。

目前已完成固定低風量的OFF兩次、ON兩次導航，另保留一次ON導航前的估測越界降落。
沒有出現OFF碰撞對照；下一步應先分析風量、估測與啟動異常，不能把相同低速試飛反覆重跑當成新證據。

- 風扇固定在起點後方，沿世界／任務+X吹；OFF/ON位置、檔位與時段相同，不追著轉彎機體改方向。
- 先記錄空場在該風況的實際速度／制動反應，再回單箱比較。
- 現行launcher固定.1m/s，沒有高速參數；若增加速度，先另版本化介面與測試，再設定兩模式一致的值。
- dSweep=.3m只是目前設定，不保證一定找到OFF撞而ON過。WedgeBug原本也會提前減速，PID也可能抵抗風。
- 先在相同控制器的模擬找到「無風兩者完成、有風OFF失效、ON完成」；保留找不到對照的結果。
- 實飛沿用原保護與人工中止；不要為了湊碰撞結果讓OFF故意撞擊。
- 外部中止、接觸、持續停住與任務超時都分別記錄，不能一律算成碰撞，也不能把不動當完成。

### Stage C：故意壞資料，驗證watchdog的指定故障範圍

已取得三次v5實飛：均記錄stale reason3、age約.36s，並以reason17降落／結束。這是指定過期故障的保護成功，不是任務到達成功。

理由：把資料新鮮度保護與距離煞車分開驗證，保持因果單純。

目前已實作：Python `--freeze`設定機載`wbsafety.freeze`，在導航10.0–10.8秒固定提供舊輸入frame給導航／Safety。
數值、更新序號與時間一起凍結；實際感測driver、無線連線與原Jerry guards繼續工作。
這不是Python把物理Ranger改壞，而是**Python配置的機載consumer輸入故障注入**。

- ON依最後新frame的age超過.35s而降落；不一定是freeze開始後恰好.35s，還包含原frame已有的age。
- 記錄凍結開始、最後新frame、首次過期判定、降落開始、水平位移及是否正常結束。
- v5選擇降落，沒有「更新恢復後自動回到任務」功能；不要用舊模擬恢復成功代替。
- spikes、帶新timestamp的錯誤距離、假no-return是不同故障模型，尚未保證能處理。未實作前不要統稱「壞資料都能處理」。

## 8. 手動操作與重現指令

以下指令均從這個分支的repository根目錄執行。分析／測試不啟動飛機；flash與飛行是操作者獨立動作。
Python>=3.10，cflib以既有requirements的0.1.34為基準。

```bash
python3 -m venv real/.venv
real/.venv/bin/python -m pip install -r real/requirements.txt
real/.venv/bin/python -m pip install -r real/jerry_native_pair/requirements-analysis.txt

# gcc離線測試與原始紀錄分析，完全不連線
real/.venv/bin/python -m unittest discover -s real/jerry_native_pair/tests -p 'test_*.py' -v
make -C apps/wedgebug/test
real/.venv/bin/python real/jerry_native_pair/analyze_recorded_pair.py
real/.venv/bin/python real/jerry_native_pair/analyze_campaign.py

# ARM GCC工具鏈需先安裝；初始化submodules，然後只編譯
git submodule update --init --recursive
bash real/jerry_native_pair.sh build
```

產物：`build/jerry_native_pair/cf2.bin`、`manifest.json`、`source_snapshot/`；都是本機build產物，不放Git。
一般clone以本repo為firmware base；開發者可用`CF_FIRMWARE_BASE`指向相同Jerry firmware及已初始化的submodules。
本次重新編譯使用既有相同Jerry checkout的submodules，成功產生上列相同binary hash；未另外做全新網路clone。

```bash
# 操作者燒錄：先取下槳葉並關閉其他radio client
bash real/jerry_native_pair.sh flash

# 唯讀確認，不起飛
bash real/jerry_native_pair.sh connect

# dry不飛，但原runner會配置任務參數；不是完全唯讀
bash real/jerry_native_pair.sh dry

# 下列會飛，使用原Jerry Enter提示及Ctrl+C降落
bash real/jerry_native_pair.sh clear
bash real/jerry_native_pair.sh off 1
bash real/jerry_native_pair.sh on 1

# 前述名義測試確認後，再由操作者選擇執行
bash real/jerry_native_pair.sh fan-off 1 "記錄風扇位置、方向、檔位"
bash real/jerry_native_pair.sh fan-on 1 "相同設定"
bash real/jerry_native_pair.sh freeze-on 1
```

可用`CF_URI`選擇其他機體；預設URI是這次測試使用的`radio://0/80/2M/E7E7E7E701`。
`clear`是.5m短程空場任務，不能拿它代替3m單箱比較。
新的飛行紀錄在忽略的`real/data/<UTC timestamp>_wedgebug_native_*`。
分析輸出預設在忽略的`real/jerry_native_pair/analysis_output/`。

## 9. 離線測試、圖與原始證據

目前11項C harness測試通過：原導航／起飛／sendHover／guards不變、OFF繞過、前向停止、vy/yaw保留、原SWEEP_STOP交接、no-return、過期、freeze及速度相關門檻等。
另新增4項報表測試，確認reason17本身不被誤認為保護成功、非正常結束不計完成，以及重試失敗不被遺漏。共15項Python測試。這些是功能／回歸檢查，不代替實飛。
原Jerry的`make -C apps/wedgebug/test`另有13個既有情境，本次也全部通過。

分享的證據包括：

- 初版native OFF完成：全部原CSV、meta與console。
- v5 ON完成：全部原CSV、meta與console。
- v4 ON未完成：全部原CSV、meta與console，避免只保存成功案例。
- 全部24次native嘗試的meta歷史快照，以及16次v5嘗試的完整raw（包含未完成／重試）；保留原早期OFF與v4失敗raw，共18組。
- 本機v5 build manifest、早期探索配對與目前campaign分析JSON／表格／圖；先前分析中的操作者無接觸回報另存reported_observations並標示來源。

分析使用機載估測；不繪製未驗證箱子當真實地圖、不補造碰撞標記、不把32766/32767畫成精確距離。
原始資料hash可由分析summary核對；Git屬性保留evidence原始換行，避免clone後hash改變。
對外展示圖應標示「初步單筆比較、不同build、機載估測」。

## 10. 既有MATLAB／Isaac研究：脈絡與限制

專案之前做過：規則式overwrite、反向主動煞車、Scalar／Vector CBF、資料新鮮度、有限感測錐覆蓋、位置HOLD、退離與終點交接。
舊版問題包括：EKF估測的斜向低速運動落在四個約27°感測錐之間，觸發`unobserved_motion`；掃描時障礙記憶／yaw造成過度限制；持續外力下零速度HOLD仍漂移。
這些不應被不加區分地重新接到目前v5。

### 10.1 名義煞車模型來源

Isaac無風／無雜訊、PID零速度命令的六點量測：

| 初速m/s | 最大向前位移m |
|---:|---:|
| .1005846 | .0262308 |
| .2011338 | .0524385 |
| .3016819 | .0786247 |
| .5027635 | .1308999 |
| .7541071 | .1959591 |
| 1.0062523 | .2825017 |

選擇`1.2×max(D_measured/v)=.3368956679s`，再加最多1cm漸入餘裕。
20%與1cm是明示的工程選擇，不是統計信賴區間。這個名義模型沒有被證明涵蓋持續風或真機。
.75/1m/s有超過舊10cm/s倒退速度門檻的紀錄；不能因前進停止就忽略高速限制。

### 10.2 持續力與位置HOLD

過去Isaac對.03kg機體施加固定世界+X外力.009N，相當於.3m/s²外加加速度；不是量測到的風速。
空場中零速度HOLD曾漂移約.510m，位置回授HOLD降到約.0527m最大漂移。
另一次終點交接修復後，ON無風約37.34s、有持續力約54.94s完成；但無風箱角間距約8.48cm仍低於當時12cm規格。
資料過期恢復時也曾漂移超標。資料偵測與穩定位置保持是不同條件。

這些是**不同控制架構的歷史模擬結果**，不等於當前前向v5已具備位置HOLD或抗風認證。
部分失敗判準使用7cm圓形包絡與箱子幾何重疊，不等於PhysX接觸或實機接觸。

### 10.3 研究碼保存位置與移植範圍

作者原工作區的近期研究在本機worktree `build/safety-layer-v2/`（分支`codex/safety-layer-v2`，當時HEAD `0e76d34a`），以及主工作區未提交的MATLAB／Isaac修改。
這是**本機開發來源索引，不保證都已上GitHub**。不能在新clone直接假設那些ignored路徑存在。
本分享分支以Jerry為base，保留該base既有MATLAB／Isaac檔案，但沒有把其餘分支／未提交研究全部混入。
若下一步要在Isaac比較現行v5，應明確移植相同`front_safety`與`pair_app`行為、模型及交接，另存實驗設定；不要直接啟動舊腳本就稱作v5。

## 11. CBF如何延續：尚未部署的研究方向

目前v5是規則式基準。CBF有機會在限制內保留更多導航命令，但不會自動解決資料失效、不可行停止、模型錯誤或導航交接。
比較時必須保留同一導航、估測、輸入故障策略、速度／控制限制及交接，只替換過濾律。

一個可供後續推導的一維模型（**不是目前實機程式**）：

\[
\dot r=-v,\qquad \dot v=(u-v)/\tau+w,\qquad |w|\le\bar w.
\]

令`g=r-extent-error`，`B(v)=L v+D(v)`，選

\[
h=g-d_{reserve}-B(v),\qquad \dot h+\alpha h\ge0.
\]

在v>0且B可微、靜止障礙及上述模型成立時：

\[
-v-B'(v)((u-v)/\tau+\bar w)+\alpha h\ge0.
\]

可以據此形成對u的限制，再最小化

\[
\min_u\;(u-u_{nav})^2+\lambda(u-u_{prev})^2.
\]

第一項保留導航意圖，第二項減少命令跳變。輸入上下限、不可行fallback及資料過期策略必須另行明確定義。
v=0、D折點、取樣／延遲／模型不確定、實際速度飽和與有限感測錐，都需處理；沒有理由宣稱理論條件在真機已被保證。
先完成現行無負載規則式基準，再比較CBF。Pendulum僅是可能的平行模擬延伸，不是目前硬體測試需求。

## 12. GitHub應包含與排除什麼

**這次包含**：正式native v5來源、可攜launcher／build、必要callback輔助、15項離線測試、唯讀分析、少量代表性raw、歷史meta、manifest、圖與本交接。
以獨立`codex/native-safety-v5-handoff`分支分享，不直接改Jerry的`jerry`／`master`。

**不包含**：venv、TOC cache、整個build/worktree、韌體bin/elf/object、core dump、全部重複飛行資料、原始影片、舊host控制入口、未整理完的CBF／Matlab／Isaac修改。
大型影片若要分享可放Release或其他媒體儲存，再在文件連結；不要把所有實驗輸出直接`git add .`。

最新raw留本機`real/data/`，需要發布的副本才放`evidence/`。失敗資料仍保留本機；精選一筆v4失敗與全meta也已納入證據。
這個分支的commit／push狀態以Git實際結果為準，不要把建立branch誤寫成已上傳。

## 13. 給下一個LLM的接手順序與限制

1. 先讀本文件，再讀`pair_app.inc`、`front_safety.c`、launcher及最新v5成功meta；不要從歷史聊天推測目前參數。
2. 對照build manifest與來源hash，區分已飛過的來源、新修改與編譯成品。不要只看Git firmware revision。
3. 先重現15項離線測試及既有圖，不連線、不燒錄、不自行起飛。
4. 目前控制碼不需因為舊v2–v4失敗再重改；先讀完已完成的三輪名義配對、三次凍結與風扇全部嘗試，勿把已做過的試驗當未做。
5. 依序處理風與資料凍結，只做能回答目標的實驗。任何高速介面／CBF新控制律都另版本化，先模擬再實飛。
6. 不修改`apps/wedgebug`基準、不把任務改成主機控制、不新增主機共用飛行中止檢查。
7. 不用放寬門檻把失敗改成成功；保留舊判準與原始資料，解釋設計改變。
8. 明確區分到達、接觸、人工中止、故障降落、HOLD超時與估測誤差；不以completed自動推論無碰撞。
9. 若研究碼不在此分支，先說明缺少的來源與整合範圍，不要假裝舊模擬已驗證現行v5。

**下一個里程碑**：目前無風三輪時間平均相近、三次指定frame凍結降落已有證據；接著釐清ON啟動／SETTLE異常，並在相同v5架構的模擬中設計可解釋的風擾動對照。現有低風量試驗沒有出現OFF碰撞，不要改寫成已證明抗風防撞優勢，也不宣稱CBF已可上機。
