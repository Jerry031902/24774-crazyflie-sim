# Control Systems Final Project：Safety／CBF 模擬開發紀錄

日期：2026-11-25。結論：**保留原 Safety 作效率基準；選 CBF vector 作下一階段
PID／PhysX 驗證候選，不直接部署到實機。** CBF 在本輪漂移場景表現較好，
原 Safety 在多航點場景仍較快，沒有全面勝出的控制器。

本輪為 **MATLAB 一階水平動態**，不是 Isaac／firmware PID 模擬。既有 Isaac 資料
已顯示一階模型不能預測反向超調，所以不能由本輪推論真實停止距離或飛行安全。
本輪沒有操作 Crazyradio、起飛、修改 real/ 程式、降低實機電壓門檻或上傳 GitHub。

## 1. 從實體問題形成設計理由

| 昨天的觀察 | 新增的模擬／介面設計 | 理由與限制 |
|---|---|---|
| 曾成功的 hover 啟動也短暫低於 3.3 V；新程式立即中止 | 獨立 HealthInterlock：低電壓持續判定＋嚴重電壓立即判定 | 區分瞬變與持續異常；候選值 3.3 V／0.2 s、3.0 V 未經電池校正 |
| 正常資料在 Flow 0x30／0xB0 間變化 | 正常靜止與移動都接受，並要求非零 quality | 「沒有 motion」不等於失效；不以此宣稱定位精度已驗證 |
| supervisor locked，重跑指令不能恢復 | 即時 inhibit；故障鎖存，不能因電壓回升自動恢復 | 分清起飛許可、飛行中降落請求與水平避障 |
| 原始 Ranger 32766 沒有足夠狀態語意 | 保留未知值，不當作無障礙 | 本輪沒有解決真機每方向 status／acquisition age 缺失 |
| 既有漂移案例在零命令下仍撞到感測錐間隙 | Primary 和 RAW Backup 都可選擇檢查實際運動覆蓋 | 監控機體運動，不只監控導航意圖；增加停頓的風險必須量測 |

HealthInterlock 程式：`sim/safety/health.py`；以選用的 `health_evidence` 接入 Python
Supervisor，輸出 inhibit／request_land 和診斷欄位。request_land 是上層介面要求，
**尚未接到 Isaac 垂直起降控制器**。沒有證明真機低電壓時一定還有足夠推力降落。
接收時間只能證明 packet delivery，不能證明各感測器的 acquisition freshness。

原來的同程序 heartbeat／raw timeout 保留；本輪沒有完成可在整個 Python 卡死時
仍動作的獨立 watchdog。firmware Commander watchdog 也不等於完整避障保證。

## 2. 控制架構與數學

```text
Flow／電壓／Supervisor ─→ Health interlock ─→ inhibit／landing request

Ranger／估測狀態 → WedgeBug → [CBF 選用] → Primary ─┐
原始封包／時序／實際運動覆蓋 ─────────────→ Backup ─┴→ 仲裁
                                                   ↓
                                      BRAKE／HOLD／RECOVER
                                                   ↓
                                     水平速度目標 → 動態模型
```

MATLAB 使用：

\[
v_{k+1}=\operatorname{sat}_{v_{\max}}\left(v_k+
\Delta t\operatorname{sat}_{a_{\max}}\left(\frac{R(\psi_k)u_k-v_k}{\tau}\right)\right),
\qquad p_{k+1}=p_k+\Delta t(v_{k+1}+w_k).
\]

\(\tau=0.25\) s、\(\Delta t=0.02\) s、\(a_{\max}=2\) m/s²；不是恆定物理煞車能力。
這個模型沒有 PID 積分、姿態／馬達延遲、電池推力或垂直動態。

原 Safety 比較觀測淨空與反應、停止距離及誤差餘量；超界時切零速度目標備援。
本輪各 Safety 組都保留同一備援，不使用主動煞車來混淆 CBF 的影響。

既有離散 CBF 用 \(h_i=g_i-T\bar C_i(v)\)，限制

\[
h_{i,k+1}\ge(1-\gamma)h_{i,k}.
\]

Scalar 保留命令方向，投影速度大小；vector 在已觀測錐的可行集合中選擇最接近
nominal 的二維速度。輸入／加速度約束、Primary、RAW Backup、恢復程序維持一致。
條件只針對持有的觀測和所用模型；不保證新封包更新、突現障礙或所有取樣間安全。
CBF 可行性失敗會交回備援，不把放寬 safety slack 當成成功。

## 3. 實驗順序與保留的負結果

完整事前協議：`SAFETY_FINAL_PROJECT_PROTOCOL.md`；後續單一假設：
`SAFETY_HANDOFF_PROTOCOL.md`。資料均在 `build/final_project_safety/`。

1. E0：兩份原始飛行紀錄重放＋七種合成健康情境。
2. E1：81 項 MATLAB 回歸通過；Python 核心 36 項、健康／覆蓋新增 8 項、
   選擇規則新增 3 項通過。這些是不同工具層的檢查，不是實飛成功次數。
3. E2：4 種速度×3 種初始淨空×5 方法＝60 次固定意圖牆面診斷。
4. B 輪任務：6 場景×3 seeds×5 方法＝90 次。
5. C 輪交接消融：同 6 場景×3 seeds×5 方法＝90 次。總計 **240 次正式 rollout**。

六場景：空場、單箱子、原多航點、0.8 m 窄通道、固定世界時刻 popup、晚發側向漂移。
每輪 seed 101 用於開發；B 評估 401／402，C 評估未用過的 403／404。保留所有失敗，
兩個 seed 不是統計顯著性或一般成功率的估計。

B 輪新增 motion coverage 後，多航點停滯。第一次接管在 15.78 s，速度 0.03489 m/s。
導航允許低於 0.05 m/s 開始轉向，但 Safety 低於 0.03 m/s 才視為停止；
這支持殘餘速度／視野／重規劃交接不一致的解釋，並非所有失敗的唯一因果證明。

C 輪唯一改變是 **所有組別**轉向門檻共同收緊到 0.02 m/s；沒有縮小 reserve、
放寬視野或提高加速度。B→C 是導航／Safety 介面消融，不是純 CBF 改善。
各輪內才是相同導航設定的控制器比較。C 完成後沒有再調參。

A 資料夾是首次報表 struct2table 錯誤留下的一個重複牆面案例，保留但不計入 240。
修正僅涉及 CSV 輸出，B 在新目錄完整執行。沒有覆蓋舊研究或原始飛行 CSV。

## 4. 健康檢查結果

- 原成功 hover：瞬時規則有 11 筆低電壓記錄（含降落）；新候選重放沒有觸發故障。
- 原中止前進：5 筆低電壓記錄；新候選重放沒有觸發故障。**不能推論若不中止仍能安全飛行**，
  因為重放含有原本中止所造成的後續動作，並非反事實閉迴路。
- 合成 50 ms dip：不觸發；300 ms dip：低壓開始 0.2 s 後觸發。
- 合成嚴重低壓／locked：立即觸發；壞 Flow：持續 0.2 s 後觸發。
- 合成停傳：0.15 s age 界限後觸發。故障鎖存，不能因好資料回來而自動重啟。

這只支持誤報與故障判斷邏輯，不是電池模型、推力能力或實機門檻的驗證。

## 5. Safety／CBF 比較

下表為每輪 **評估 seeds 的 12 任務**，開發 seed 不混入計數。

| 輪次／方法 | 完成 | 碰撞 | 其他未完成 |
|---|---:|---:|---:|
| B OFF | 10/12 | 2 | 0 |
| B 原 Safety | 10/12 | 2 | 0 |
| B motion guard | 8/12 | 0 | 4 |
| B scalar CBF | 10/12 | 0 | 2 |
| B vector CBF | 12/12 | 0 | 0 |
| C OFF | 10/12 | 2 | 0 |
| C 原 Safety | 12/12 | 0 | 0 |
| C motion guard | 12/12 | 0 | 0 |
| C scalar CBF | 12/12 | 0 | 0 |
| C vector CBF | 12/12 | 0 | 0 |

不能只以這個表說 C 改善完全來自 CBF；原 Safety 也因共同的交接修改而改變。
C 開發 seed 的 motion guard 漂移任務仍未完成；上述 12/12 沒有把這個負結果刪除，
它在完整 240 筆資料中保留，說明成功並不穩健。

**C 輪相同設定的兩個評估 seeds：**

| 方法 | 多航點平均完成時間 | 漂移平均完成時間 | 漂移最小淨空，取兩次較差值 |
|---|---:|---:|---:|
| 原 Safety | 81.22 s | 38.04 s | 4.31 cm |
| motion guard | 136.15 s | 39.72 s | 13.06 cm |
| scalar CBF | 136.15 s | 33.10 s | 36.11 cm |
| vector CBF | 116.23 s | 33.10 s | 36.11 cm |

相對共同 motion guard，vector 多航點約快 14.6%、漂移快 16.7%，符合事前的下一階段
模擬候選判準；scalar 也因漂移時間改善通過。vector 進一步改善多航點且無新增失敗，
因此作優先候選。但 **相對原 Safety，vector 多航點慢約 43.1%**，不能宣稱全面更靈活。
漂移中 CBF 的 HOLD 反而由 guard 0.64 s 增至 1.78 s、介入由 2 次增至 4 次；
任務更快不等於每個局部指標都改善。

Fixed-intent 牆面 12 條件中，OFF 有 11 次碰撞；所有四種 Safety 方法各有 1 次碰撞、
10 次在 5 s 內停止且未碰撞、1 次仍移動。初始近距離／高速已可能不可恢復。
這組診斷不含 WedgeBug，不用它宣稱完整導航 OFF 一定撞。

Popup 各組均完成且無碰撞，本輪不能以 popup 證明 ON 避免 OFF 碰撞。
固定世界排程的 popup／漂移相遇狀態可能不同；CBF 的較大淨空包含路徑與時序改變，
不等於同一相遇狀態下純煞車能力增加。

桌面 MATLAB 各 run 的最大 p95 CBF 呼叫時間：scalar 0.122 ms、vector 0.771 ms；
不是機載 WCET。Total variation 是命令變化量，不是實際 jerk 或抗擺證據。
失敗 case 的原始 finish_s 可能是 unreachable 終止時間，只有 success=true 才作到達時間；
分析不把碰撞提早終止／超時當作更快。

## 6. 決策與下一個驗收關卡

1. **效率基準：原 Safety＋一致的轉向停止條件。** 保留它，不因 CBF 名稱而替換。
2. **保護候選：motion coverage＋vector CBF＋同一 Backup。** 下一階段先在 PID／PhysX
   比較上述兩者，重點驗證反向超調、估測延遲、視野空隙及恢復停滯。
3. 整個程序卡死的 watchdog、真機 raw status／sample age、電壓與 Flow 健康介面、
   起降命令所有權與真實停止包絡確認前，**不進實體障礙物測試**。

本機可執行 MATLAB。Docker daemon 本輪沒有直接權限，sudo -n 回報需要密碼；
因此沒有啟動 Isaac 新驗證，也沒有把本輪命名為 PID／PhysX 結果。
這是環境存取限制，不是自動審查拒絕；沒有要求或讀取 sudo 密碼。

## 7. 重現方式與交付物

從 repo root，以本機 MATLAB 執行新輸出資料夾（不可覆蓋）：

```bash
/usr/local/MATLAB/R2026b/bin/matlab -batch "addpath('matlab-trajectory-sim'); setup_paths; final_project_campaign('build/final_project_safety/NEW-B','B');"
/usr/local/MATLAB/R2026b/bin/matlab -batch "addpath('matlab-trajectory-sim'); setup_paths; final_project_campaign('build/final_project_safety/NEW-C','C');"
```

既有正式資料：`run-20261125-B`／`run-20261125-C` 的 MAT、完整 results.csv、source／tests
快照、協議與 verification.json。E0 在 `health-20261125-B`。
報告圖／未篩選 CSV／分析 JSON／來源 hashes 在 `output/safety_final_project_20261125_verified/`。
圖檔包括 outcomes、braking envelope、B/C 路徑、C 速度比較與原始電壓重放。

原 Safety 預設不變；新的 motion-coverage 與 health evidence 都是明確選用介面。
不要把已知有代價的研究候選默默啟用到真機或既有任務。
