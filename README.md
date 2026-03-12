# Go1 隨機地形模擬專案

基於 PyBullet 的輕量化機器人模擬環境，以 **Unitree Go1** 規格為參考，實作 Sim-to-Real 優化與碎石/草地隨機地形上的 Trot 步態行走。

## 功能摘要

- **隨機高度場地形**：模擬碎石地/草地的不規則起伏
- **Sim-to-Real 優化**：域隨機化、感測器雜訊、動作延遲、力矩限制（23.7 Nm）
- **Trot 步態**：對角線腿組正弦波驅動，適合崎嶇地形
- **可選無 GUI 模式**：`p.DIRECT` 適合伺服器或大量訓練

## 環境需求

- [Miniconda](https://docs.conda.io/en/latest/miniconda.html) 或 Anaconda
- Python 3.8+
- 無需 GPU（可選 GUI 或 DIRECT 模式）

## 安裝步驟（Miniconda）

**1. 安裝 Miniconda（若尚未安裝）**

- 下載：<https://docs.conda.io/en/latest/miniconda.html>
- 安裝完成後重開終端，確認可執行 `conda`。

**若使用 Fish shell：** 安裝程式只會改寫 bash 設定，fish 不會載入。請先開一個 **bash** 終端（或執行 `bash`），在裡面執行一次：

```bash
# 在 bash 裡執行（Miniconda 路徑依實際安裝為準）
/Users/kevin.k/miniconda3/bin/conda init fish
```

關閉並重開 fish，之後在 fish 裡即可使用 `conda`。若 Miniconda 裝在不同路徑，請改為該路徑下的 `bin/conda`。

**2. 建立專案環境並安裝依賴**

在專案目錄 `mybot/` 下執行：

```bash
# 依 environment.yml 建立環境 mybot
conda env create -f environment.yml

# 啟用環境
conda activate mybot
```

**3. 驗證**

```bash
python -c "import pybullet; print('pybullet OK')"
```

### 若不想用 environment.yml（手動建立環境）

```bash
conda create -n mybot python=3.10 -y
conda activate mybot
conda install -c conda-forge pybullet numpy -y
```

### 使用 pip/venv（選用）

若偏好 venv，可參考 `requirements.txt`；若遇「Failed building wheel for pybullet」，建議改用上述 Miniconda 安裝。

### 若出現「No space left on device」或磁碟空間不足

目前只剩約 **323 MB** 時，建立 conda 環境會失敗（建議至少 **1.5～2 GB** 可用）。

1. **查看剩餘空間：** `df -h`（看 `/` 或 `/System/Volumes/Data` 的 Avail）。
2. **清 conda 快取：** `conda clean --all -y`。
3. **刪除不需要的 conda 環境：** `conda env list` → `conda env remove -n 環境名稱`。
4. **在 macOS 釋出空間：**
   - **系統設定 → 一般 → 儲存空間**：查看大項目，刪除「時間機器本地快照」、清垃圾桶、移除不用的 app 或大檔案。
   - 刪除用不到的 **安裝程式 .dmg / .pkg**、舊的 **Cursor Installer** 等掛載映像（可先 `umount` 再刪除下載檔）。
   - 清瀏覽器快取、Xcode 衍生資料（若有）：`rm -rf ~/Library/Developer/Xcode/DerivedData/*`。
5. 釋出至少約 **2 GB** 後，再執行 `conda env create -f environment.yml`。

## 執行方式

```bash
# 啟動 GUI 模擬（預設 10 秒，隨機地形 + Trot 步態）
python run_sim.py

# 無視窗模式（適合遠端或訓練）
python run_sim.py --direct
```

## 專案結構

```
mybot/
├── environment.yml     # Miniconda 環境定義（推薦）
├── requirements.txt    # pip 依賴（選用）
├── README.md           # 說明
├── run_sim.py          # 主程式進入點
├── terrain.py          # 隨機高度場地形
├── go1_sim.py          # Go1 Sim-to-Real 模擬與優化
├── gait.py             # Trot 步態訊號
└── bot.md              # 需求與設計參考
```

## 參考規格（Unitree Go1）

| 項目       | 數值        |
|------------|-------------|
| 質量       | ~12 kg      |
| 關節力矩上限 | 23.7 Nm   |
| 控制頻率   | 50–100 Hz   |
| 物理步長   | 240 Hz      |

## 授權與參考

本專案依 `bot.md` 內討論之流程與程式片段整理實作，供學習與實驗使用。
