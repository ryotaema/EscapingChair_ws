# WSL で動かす（一からのセットアップ）

Windows の PC で開発・確認するための手順．上から順に進める．各手順の「確認」が通ってから次へ進む．

## 全体の構成

| 場所 | 入れるもの |
|---|---|
| Windows | NVIDIA ドライバ，Ollama（画像からセリフを作る），VOICEVOX（声を作る） |
| WSL2（Ubuntu 22.04） | ROS 2 Humble，このリポジトリ，認識に使う Python パッケージ |

WSL の `voice_node` が，`localhost:11434`（Ollama）と `localhost:50021`（VOICEVOX）で Windows 側につなぐ．
音は WSL から Windows のスピーカーに出る．

| やること | WSL で |
|---|---|
| 状態遷移の確認（`fake.launch.py`），しゃべる，写真・動画での認識 | できる |
| Gazebo のシミュレーション | できる（PC によっては重い） |
| USB カメラ | そのままでは見えない．写真か動画を使う（実機の前カメラは下の `Start-Chair.cmd` が usbipd-win で渡す） |
| 椅子の実機を動かす | できる．この手順のあと，README の[「Windows から WSL 2 で起動する」](../README.md#windows-から-wsl-2-で起動する)（`Start-Chair.cmd`） |

必要なもの：Windows 11 22H2 以降（手順 2 のミラーモードに要る）．GPU は NVIDIA を想定．なくても CPU で動く．

コマンドを打つ場所は，見出しの **［PowerShell］** と **［WSL］** で区別する．

## 1. WSL と Ubuntu 22.04 を入れる

**［PowerShell（管理者）］**

```powershell
wsl --install -d Ubuntu-22.04
```

Windows を再起動し，スタートメニューの「Ubuntu 22.04」を開いて，ユーザー名とパスワードを決める．
ROS 2 Humble は 22.04 用なので，ほかの版（24.04 など）にしない．WSL が入っている PC では，先に `wsl --update` をする．

**確認［PowerShell］**：`wsl -l -v` で `Ubuntu-22.04` の VERSION が `2`．

GPU のドライバは **Windows 側にだけ**入れる（NVIDIA の通常のドライバ）．WSL の中に Linux 用のドライバを入れてはいけない．

**確認［WSL］**：`nvidia-smi` で GPU の名前が出る．

## 2. WSL から Windows に `localhost` で届くようにする

**［PowerShell］**

```powershell
notepad "$env:USERPROFILE\.wslconfig"
```

次を書いて保存する（すでに `[wsl2]` があれば，その下に 1 行足す）．

```ini
[wsl2]
networkingMode=mirrored
```

```powershell
wsl --shutdown    # 開いている WSL はすべて終了する
```

**確認［WSL］**（開き直してから）：`wslinfo --networking-mode` が `mirrored`．

## 3. Windows に Ollama と VOICEVOX を入れる

### Ollama

1. <https://ollama.com/download> から Windows 版を入れる．入れたあとは裏で動き続ける．
2. **［PowerShell］** モデル（約 3.2 GB）を落とす．

   ```powershell
   ollama --version          # 0.7 以降が要る
   ollama pull qwen2.5vl:3b
   ```

### VOICEVOX

<https://voicevox.hiroshiba.jp/> から Windows 版を入れて起動する．**使う間はアプリを開いたままにする**（閉じるとエンジンも止まる）．
声を使うときは，キャラクターごとの利用規約に従う．

### 確認［WSL］

```bash
sudo apt update && sudo apt install -y curl
curl -s http://localhost:11434/api/version; echo    # {"version":"..."}
curl -s http://localhost:11434/api/tags | grep -o 'qwen2.5vl:3b' | head -1
curl -s http://localhost:50021/version; echo        # "0.x.x"
```

3 つとも出れば，Ollama と VOICEVOX を WSL の中に入れる必要はない．出なければ「[困ったとき](#困ったとき)」へ．

## 4. ROS 2 Humble を入れる

ここから先はすべて **［WSL］**．

先に，ROS のリポジトリが登録済みでないかを見る．

```bash
grep -Rn "packages.ros.org" /etc/apt/sources.list /etc/apt/sources.list.d/
```

- 何も出ない：次のコマンドで登録する．
- `ros2.sources` だけが出る：登録済み．次のコマンドは飛ばす．
- `ros2.list` が出る：古い手順の登録．`sudo mv /etc/apt/sources.list.d/ros2.list ~/ros2.list.bak` で外す．`ros2.sources` がなければ次のコマンドで登録する．

```bash
sudo apt install -y software-properties-common curl
sudo add-apt-repository -y universe
export ROS_APT_SOURCE_VERSION=$(curl -fsSL -o /dev/null -w '%{url_effective}' https://github.com/ros-infrastructure/ros-apt-source/releases/latest | awk -F/ '{print $NF}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.jammy_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
```

> `ros2.list` を手で作る手順（古い記事に多い）は使わない．両方あると `Conflicting values set for option Signed-By` で apt が止まる．

ROS 2 を入れる．`upgrade` は省かない（省くと，ROS を入れるときに大事なパッケージが消えることがある）．

```bash
sudo apt update && sudo apt upgrade -y
sudo apt install -y ros-humble-desktop ros-dev-tools
```

端末を開くたびに読み込まれるようにする．

```bash
echo 'source /opt/ros/humble/setup.bash' >> ~/.bashrc
echo 'export ROS_DOMAIN_ID=42' >> ~/.bashrc
source ~/.bashrc
```

`ROS_DOMAIN_ID` は，同じネットワークの**椅子の実機やほかの人の ROS と混ざらないようにする**ため．ミラーモードでは WSL も LAN に直接つながる．
1〜101 で，人ごとに違う番号にする（実機は，設定していなければ 0）．

**確認**：`echo $ROS_DISTRO` が `humble`．

## 5. リポジトリを取ってきてビルドする

**`/mnt/c/...`（Windows 側）ではなく，WSL のホーム（`~`）に置く**．Windows 側だと遅く，権限やリンクの問題も出やすい．

```bash
cd ~
git clone https://github.com/ryotaema/EscapingChair_ws.git   # 認証を求められたら，アクセス権のある GitHub アカウントで
cd ~/EscapingChair_ws
```

依存を入れてビルドする．

```bash
sudo rosdep init        # 「already exists」と出たら，そのまま次へ
rosdep update
rosdep install --from-paths src --ignore-src -y
sudo apt install -y pulseaudio-utils python3-tk python3-pil.imagetk fonts-noto-cjk   # 音，GUI，日本語の表示
colcon build --symlink-install --base-paths src
```

ワークスペースも自動で読み込まれるようにする．

```bash
echo 'source ~/EscapingChair_ws/install/setup.bash' >> ~/.bashrc
source ~/.bashrc
```

**確認**：ビルドの最後が `Summary: 9 packages finished`（失敗したら「[困ったとき](#困ったとき)」へ）．次が動き，状態が移り変わるログが出る（Ctrl+C で止める．止めたときに `Traceback` や `process has died` が出るのは問題ない）．

```bash
ros2 launch chair_bringup fake.launch.py scenario:=sit_failed
```

## 6. しゃべらせる

VOICEVOX のアプリを開いておく．まず，音が出るかを確かめる（「テストです」と聞こえる）．

```bash
curl -s -X POST -G localhost:50021/audio_query --data-urlencode "text=テストです" -d speaker=3 > /tmp/q.json
curl -s -X POST -H "Content-Type: application/json" -d @/tmp/q.json "localhost:50021/synthesis?speaker=3" > /tmp/t.wav
paplay /tmp/t.wav
```

### 決まったセリフ

```bash
# 端末 1
ros2 launch chair_bringup voice.launch.py camera:=false
# 端末 2（端末 1 に「qwen2.5vl:3b を読み込んだ」と出てから）
ros2 topic pub --once /voice/taunt chair_interfaces/msg/TauntEvent "{kind: 1}"
```

### 写真を見て煽る

人の写った写真（jpg，png）を入れたフォルダを渡す．Windows のフォルダは `/mnt/c/Users/...` で指定できる．

```bash
# 端末 1（<ユーザー名> とフォルダ名は自分のものに）
ros2 launch chair_bringup voice.launch.py source:="/mnt/c/Users/<ユーザー名>/Pictures/chair_test"
# 端末 2
ros2 topic pub --once /voice/taunt chair_interfaces/msg/TauntEvent "{kind: 4}"
```

`~` は展開されないので，ホームの下を指すときは `source:=$HOME/photos` と書く．
写真は 1 秒に 30 枚の速さで切り替わるので，どれを見たかを確かめたいときは 1 枚だけ入れる．

合図の種類，セリフの変え方は [chair_voice の README](../src/chair_voice/README.md)．

## 7. 認識（姿勢推定）を動かす

NVIDIA の GPU がある PC：

```bash
sudo apt install -y python3-pip python3-tqdm
pip install --user --no-deps rtmlib==0.0.16 onnxruntime-gpu==1.23.2 coloredlogs humanfriendly flatbuffers \
  "nvidia-cuda-runtime-cu12~=12.0" "nvidia-cuda-nvrtc-cu12~=12.0" "nvidia-cufft-cu12~=11.0" \
  "nvidia-curand-cu12~=10.0" "nvidia-cublas-cu12~=12.0" "nvidia-cudnn-cu12~=9.0"
```

GPU のない PC：

```bash
sudo apt install -y python3-pip python3-tqdm
pip install --user --no-deps rtmlib==0.0.16 onnxruntime==1.23.2 coloredlogs humanfriendly flatbuffers
```

`--no-deps` は外さない（外すと新しい numpy が入り，apt の OpenCV などが動かなくなることがある）．

動画か写真のフォルダで動かす．モデルは初回に自動で落ちてくる．

```bash
ros2 launch chair_bringup perception.launch.py source:=$HOME/clip.mp4 view:=true
```

NVIDIA の GPU と `onnxruntime-gpu` があれば GPU，なければ CPU を自動で選ぶ．ログの「使うモデル」の行が，GPU なら `rtmo_s（cuda）`，CPU なら `rtmo_t（cpu）` になる．
GPU があるのに `cpu` になるときは，`ls /usr/lib/wsl/lib/libcuda.so.1` でファイルがあるかを見る（なければ Windows の NVIDIA ドライバを入れ直す）．

**確認**：人に骨格が重なって表示される．GPU のときは，ログに `EP Error` や `Falling back to ['CPUExecutionProvider']` が**出ていない**こと．
RTMO はセッション作成後にも CUDA が使えるか確認する．初期化に失敗すると警告を出し，モデル自動選択時は CPU 用の RTMO-t に戻る（重みのパスを指定した場合はそのモデルを維持する）．

`Start-Chair.cmd` と `chair_gui.py` から起動する ROS は，WSL の `~/.local/share/escaping-chair/gpu-1.23.2` に GPU 版を分けて置くと，`.venv/chair-perception` の CPU 版より優先する．この構成にするには上の GPU 用コマンドで `--user` を `--target "$HOME/.local/share/escaping-chair/gpu-1.23.2"` に置き換える．既に CPU 版の環境がある場合は rtmlib，coloredlogs，humanfriendly，flatbuffers は再インストール不要．WSL で `CHAIR_GPU=0 bash tools/start-chair.sh preflight false false` とすると専用フォルダを使わずに起動前チェックができる．

GUI でも `CHAIR_GPU=0 python3 firmware/chair_fw/host/chair_gui.py` で専用フォルダを使わずに比較できる．自動運転を始める前に，起動ログの「使うモデル」で実際の選択を確認する．

## 8. シミュレーション（Gazebo）

```bash
ros2 launch chair_bringup sim.launch.py
ros2 launch chair_bringup sim.launch.py gui:=false   # 重いとき：画面なし
```

ほかの起動のしかたは [README](../README.md)．

## ふだんの使い方

1. Windows で VOICEVOX を開く．Ollama が動いているか（タスクトレイのアイコン）を見る．
2. Ubuntu 22.04 を開き，`cd ~/EscapingChair_ws`．
3. `git pull` したあとは，ビルドし直す．

   ```bash
   rosdep install --from-paths src --ignore-src -y
   colcon build --symlink-install --base-paths src
   ```

## 困ったとき

| 症状 | 原因と直し方 |
|---|---|
| `apt` や `rosdep` が `Conflicting values set for option Signed-By` | ROS のリポジトリの二重登録．手順 4 の最初のとおり `ros2.list` を外し，`sudo apt update` |
| `colcon build` で `ament_cmake` が見つからない | ROS を読み込んでいない．`source /opt/ros/humble/setup.bash`．ファイルがなければ手順 4 から．直したら `rm -rf build install log` してビルドし直す |
| `colcon build` で `chair_gazebo` が失敗し，`PROTOBUF_NAMESPACE_OPEN` などのエラーが大量に出る | 標準より新しい protobuf を読んでいる．「[chair_gazebo が protobuf のエラーで失敗する](#chair_gazebo-が-protobuf-のエラーで失敗する)」へ |
| `ros2: command not found` | ROS を読み込んでいない．`source /opt/ros/humble/setup.bash` |
| `Package 'chair_bringup' not found` | `source ~/EscapingChair_ws/install/setup.bash`．ファイルがなければ手順 5 のビルドから |
| `Ollama につながらない` | Windows で Ollama が動いているか．Windows のブラウザで <http://localhost:11434/api/version> が開けて WSL から届かないなら，手順 2 を見直す |
| `VOICEVOX につながらない` | VOICEVOX のアプリを開く．Windows のブラウザで <http://localhost:50021/version> を開いて，同じように切り分ける |
| セリフが画像と関係ない | モデルがない（`ollama pull qwen2.5vl:3b`），時間切れ，画像に人がいない，のどれか．このときは決まったセリフを言う |
| 音が出ない | `pactl info` が失敗するなら `wsl --update` のあと `wsl --shutdown`．成功するなら Windows の音量と出力先を見る |
| `開けない: 0` | カメラがない．`source:=` に写真のフォルダか動画を渡すか，`voice.launch.py` なら `camera:=false` |
| GUI や画像の窓が出ない | `wsl --update` のあと `wsl --shutdown` |
| GPU のメモリが足りない | Windows のタスクマネージャーで見る．VOICEVOX を CPU モードにするか，`voice.yaml` の `use_vlm: false` で画像を見ないようにする |

### chair_gazebo が protobuf のエラーで失敗する

Gazebo のヘッダは Ubuntu 22.04 標準の protobuf（3.12.4）用で，`PROTOBUF_NAMESPACE_OPEN` などは新しい版にはない．
conda や自分で入れた新しい protobuf が先に見つかると，このエラーになる．

**Gazebo を使わないなら**，`chair_gazebo` を外してビルドすればよい．使えなくなるのは `sim.launch.py`（手順 8）だけ．

```bash
cd ~/EscapingChair_ws
rm -rf build install log
colcon build --symlink-install --base-paths src --packages-ignore chair_gazebo
source install/setup.bash
```

`--packages-skip` では `chair_bringup` も失敗するので，`--packages-ignore` にする．以後のビルドでも毎回付ける．

**Gazebo も使うなら**，新しい protobuf がどこにあるかを調べる（`build/` を消す前に）．

```bash
cd ~/EscapingChair_ws
grep -i protobuf build/chair_gazebo/CMakeCache.txt
ls -d /usr/local/include/google/protobuf /usr/local/lib/cmake/protobuf 2>/dev/null
which -a protoc python3 conda brew
dpkg -l | grep -E 'libprotobuf-dev|protobuf-compiler'
env | grep -E 'CMAKE_PREFIX_PATH|CPATH|CPLUS_INCLUDE_PATH|CONDA'
```

| 見つかった場所 | 直し方 |
|---|---|
| `miniconda3`，`anaconda3` など | `conda deactivate` して，`which python3` が `/usr/bin/python3` になってからビルドし直す |
| `/home/linuxbrew` | brew を PATH から外した端末でビルドし直す |
| `/usr/local` | 自分でソースから入れたもの．ほかで使っていないかを確かめてから，入れたときの手順で外す |
| `dpkg` の版が `3.12.4` 以外 | PPA など別のリポジトリの版．標準の版に戻す |

直したら，`rm -rf build install log` してからビルドし直す（古い場所が `build/` に残っていると，同じエラーになる）．

## ミラーモードが使えないとき

Windows 10 などでは，WSL から見た Windows の IP アドレスでつなぐ．Ollama と VOICEVOX が**同じネットワークのほかの PC からも見える**ようになるので，
Windows のファイアウォールでは「プライベート ネットワーク」だけを許可し，公共の Wi-Fi では使わない．

1. Ollama：Windows の環境変数（ユーザー）に `OLLAMA_HOST` = `0.0.0.0` を足し，タスクトレイから終了して起動し直す．
2. VOICEVOX：アプリを閉じ，エンジンだけを起動する．**［PowerShell］**（入れた場所が違えばパスを直す）

   ```powershell
   & "$env:LOCALAPPDATA\Programs\VOICEVOX\vv-engine\run.exe" --host 0.0.0.0
   ```
3. **［WSL］** つなぎ先だけを変えた設定を作って渡す．IP アドレスは Windows の再起動などで変わるので，つながらなくなったら作り直す．

   ```bash
   WIN_IP=$(ip route show default | awk '{print $3}')
   sed "s#http://localhost:#http://${WIN_IP}:#" ~/EscapingChair_ws/src/chair_bringup/config/voice.yaml > ~/voice_wsl.yaml
   ros2 launch chair_bringup voice.launch.py camera:=false voice_config:=$HOME/voice_wsl.yaml
   ```
