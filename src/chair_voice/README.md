# chair_voice

椅子がしゃべる `voice_node`．behavior の煽りの合図（`voice/taunt`）を受けて，セリフを作って鳴らす．

GUI の「しゃべる」を有効にして「1. 起動」を押すと，音声ノードの起動時に「起動したよ！」と一度だけ話す．
この一言は `voice.yaml` の `startup_line` で変更でき，空にすると省略する．音声タブの単体テストでは流れない．
「2. AUTO 開始」の案内は押し上げが済んで実際に AUTO に入ったときに流れる．

| 合図（kind） | いつ | 言うこと（既定） |
|---|---|---|
| 4 escaped | 逃げ切った | 服の色を含む短い一言．判定できない場合は定型セリフ |
| 2 failed_sit | 座れずに尻もち | 実機の既定では定型セリフ |
| 3 robot_lost | 座られた | 決まったセリフ（言いかけの煽りはやめて，こちらを言う） |
| 1 feint | フェイントを見破った | 決まったセリフ |
| 0 periodic | 待っている間に時々 | 決まったセリフ |
| 11 ready | 準備ができて AUTO に入った（MANUAL から入るたび） | 「自動運転、スタート！かかってこい！」 |
| 9 button | コントローラの十字キー右，GUI のボタン | 画像を見て煽る（型は `templates.button` など．自動運転のセリフとは別） |
| 10 button_fixed | コントローラの十字キー左，GUI のボタン | 決まったセリフ（`lines.button_fixed`） |
| 5 greet / 6 bye / 7 thanks / 8 intro | 手で出したとき（GUI のボタン，コントローラの R1 / RB を押しながら十字キー 上 / 下 / 右 / 左） | 決まったセリフ（`lines.greet` などの「こんにちは〜！」「またね〜！」「ありがとう〜！」と自己紹介） |

- 起動時にカメラを使わず，長辺 `image_size` のダミー画像で Ollama を準備する．`feature` モードでは本番と同じ質問を使う．ログに「Ollama 準備完了」が出るまで，画像を使う発話には定型セリフを使う．準備に失敗した場合は次の画像発話で通常の問い合わせを試す．
- `keep_alive`（実機設定では 24h）はモデルをメモリに残す時間で，GPU のクロックを固定する設定ではない．
- 起動時にモデルを先に読み込み，準備用・本番用の画像送信前に毎回 /api/ps でタグ・コンテキスト長の一致と size_vram = size > 0 を確認する．部分搭載・未搭載・確認失敗時は画像推論を省略し定型セリフを使う．全量が GPU に戻れば次の画像要求から再開する．MANUAL の音声待機中は30秒ごとに確認し，モデルがないときは読み込み，対象モデルが同じ設定で部分搭載の場合は一度解放して読み込み直す．別モデルのみが常駐する場合や状態不明時は再配置しない．確認後の再配置や CPU の補助処理は制限できない．
- 画像は perception と同じ前カメラを，トピック（`front_camera/image_raw/compressed`）でもらう．
- 人が見つかっていれば，その人の枠だけ切り抜いてモデルに見せる．
- 実機の既定では接近時の最大5枚から1枚を選び，後退完了後に肩と腰の間の色を CPU で調べる．`escape_color_template` の `{f}` を服の色に置き換えた音声を MANUAL 中に作り置きし，後退後には1つだけ再生する．未準備なら定型セリフを使う．
- `once_per_escape: true` のまま `escape_color_template: ""` にすると後退後に Ollama で特徴を1回問い合わせる方式に戻る．手動の画像発話（button）では現在の画像を Ollama に見せる．
- 画像から作れなかったとき（つながらない，時間切れ，「人物なし」）は，決まったセリフを言う．時間切れは `think_timeout_s`（6 秒）．上着だけでも答えが取れていれば，それを使う．
- `once_per_escape: false` では逃げ始める前の数秒（`snapshot_keep_s`）から選んだ画像を escaped と failed_sit で使う．保存画像がなければ現在の画像を使う．[比較手順](../../docs/voice-comparison.md)
- 考えている間にまた逃げ始めたら，考えるのをやめる．
- 決まったセリフの音声は，初めて使うときに作って `~/.cache/chair_voice` に残し，次からは読むだけ．作っている間は認識が約 14 → 5 fps に落ちて逃げるのが遅れるので，人を見ている間（WATCH・WARY・ESCAPE）は休む．セリフや声（`character_voice.py`）を変えた分だけ作り直す．**変えたあとは，本番の前に一度 voice_node を起動して作っておく．**
- しゃべっている間に来た合図は捨てる．
- `vlm_mode: feature` では実機の既定で目立つ特徴を1つだけ聞く．`once_per_escape: false` では上着，持ち物，頭にかぶっている物を別々に聞く．
  - 上着は日本語で聞き，`normalize_top` で「黒いジャケット」「グレーの服」の形に組み立て直す．
  - 持ち物と頭は英語で聞き（"nothing" と答えられる），`held_words`・`head_words` の表で日本語にする．表にない物は使わない．
  - 上着に `distinct_words`（赤，柄，ユニフォームなど）が入っていれば上着，そうでなければ持ち物 → 頭 → 上着の順で呼ぶ．
    同じ人（`track_id`）に続けて同じものは使わない．
  - 型：上着と頭は `templates`（{f}），持ち物は `held_templates`（{h}），上着と持ち物の両方は `both_templates`（`both_ratio` の割合）．
  - `held_prompt`・`head_prompt` を空にすると，それは聞かない．
  セリフを直接作らせる（`vlm_mode: line`）と，指示の例文の特徴をまねて，見えていない特徴（マスク，ポニーテールなど）を言いやすい．
  比べ方は [tools/voice_eval](../../tools/voice_eval/README.md)．
- セリフ，型，指示（プロンプト），声は `chair_bringup/config/voice.yaml` で変える．

## 準備

Ollama と VOICEVOX を，voice_node と同じ PC で動かす．GPU メモリは Ollama（qwen2.5vl:3b）約 4.2 GB，
VOICEVOX 約 0.5 GB，認識 約 0.4 GB を使う．NVIDIA のドライバは入っている前提（`nvidia-smi` が動く）．

ネットのない会場で動かすときは，次の 1〜3 を前もって済ませておく（モデル 約 3.2 GB と Docker のイメージを落としておく）．

### 1. Ollama

qwen2.5vl は Ollama 0.7 以降が要る（古いと pull や読み込みで失敗する．`ollama --version` で確かめる）．

```bash
# 公式の入れ方（sudo が要る）．systemd のサービス ollama ができ，電源を入れると自動で起動する
curl -fsSL https://ollama.com/install.sh | sh
ollama pull qwen2.5vl:3b
```

sudo を使わないなら，ホームの下に置き，ユーザーの systemd で起動する（消すときはフォルダ，`~/.ollama`，サービスのファイルを消す）．

```bash
mkdir -p ~/opt/ollama && curl -fsSL https://ollama.com/download/ollama-linux-amd64.tar.zst | zstd -d | tar -x -C ~/opt/ollama
mkdir -p ~/.config/systemd/user
cat > ~/.config/systemd/user/ollama.service <<'EOF'
[Unit]
Description=Ollama
[Service]
ExecStart=%h/opt/ollama/bin/ollama serve
Restart=always
[Install]
WantedBy=default.target
EOF
systemctl --user daemon-reload && systemctl --user enable --now ollama
loginctl enable-linger "$USER"   # ログインしなくても起動する（効かなければログインしたときに起動する）
~/opt/ollama/bin/ollama pull qwen2.5vl:3b
```

### 2. VOICEVOX エンジン（Docker）

Docker と，Docker から GPU を使うための NVIDIA Container Toolkit を入れる（GPU を使わないなら Toolkit は要らない）．

```bash
sudo apt install docker.io
sudo usermod -aG docker "$USER"   # sudo なしで docker を使う（ログインし直すと効く）
# NVIDIA Container Toolkit（https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html）
curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey | sudo gpg --dearmor -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg
curl -fsSL https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list \
  | sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' \
  | sudo tee /etc/apt/sources.list.d/nvidia-container-toolkit.list
sudo apt update && sudo apt install nvidia-container-toolkit
sudo nvidia-ctk runtime configure --runtime=docker && sudo systemctl restart docker
docker run --rm --gpus all ubuntu nvidia-smi   # GPU が見えれば OK
```

エンジンは常駐させる（`--restart unless-stopped` で，電源を入れると自動で起動する）．GPU がなければ `--gpus all` を外し，イメージを `cpu-latest` にする．

```bash
docker run -d --name voicevox --restart unless-stopped --gpus all -p 127.0.0.1:50021:50021 \
  voicevox/voicevox_engine:nvidia-latest
# 止める：docker stop voicevox　消す：docker rm -f voicevox
```

VOICEVOX の声を使うときは，キャラクターごとの利用規約に従う（クレジットの表記など）．

### 3. 音を鳴らすコマンドと ROS の依存

```bash
sudo apt install pulseaudio-utils   # paplay（なければ aplay を使う）
cd ~/EscapingChair_ws && rosdep install --from-paths src --ignore-src -y   # requests，opencv，Pillow など
```

### 4. 確かめる

```bash
curl -s localhost:11434/api/version             # Ollama が起動している（{"version":"..."}）
ollama list | grep qwen2.5vl:3b                 # モデルが入っている
curl -s localhost:50021/version; echo           # VOICEVOX が起動している
# 声が鳴るか（speaker 3 はずんだもん）
curl -s -X POST -G localhost:50021/audio_query --data-urlencode "text=テストです" -d speaker=3 > /tmp/q.json
curl -s -X POST -H "Content-Type: application/json" -d @/tmp/q.json "localhost:50021/synthesis?speaker=3" > /tmp/t.wav
paplay /tmp/t.wav
```

## 動かす

```bash
ros2 launch chair_bringup robot.launch.py voice:=true            # 実機で，ほかと一緒に
ros2 launch chair_bringup voice.launch.py                        # しゃべるところだけ（Webカメラ 0 番）
ros2 launch chair_bringup voice.launch.py source:=~/photos       # 画像のフォルダや動画でも試せる
ros2 topic pub --once /voice/taunt chair_interfaces/msg/TauntEvent "{kind: 4}"   # 合図を手で出す
```

GUI（`firmware/chair_fw/host/chair_gui.py`）からも試せる．
- 「音声」タブ：voice_node だけを起動して，種類ごとのボタンでしゃべらせる（「カメラと認識も起動」で画像を見て煽る）．Ollama と VOICEVOX につながるかも出る．
- 「自動運転」タブ：「しゃべる」に印を付けて起動すると，`voice:=true` で動く．

コントローラ（`joy:=true` か GUI）でもしゃべらせられる．十字キー右で画像を見て煽る（`button`），左で決まったセリフ（`button_fixed`），R1 / RB を押しながら十字キーで手で出すセリフ（上 あいさつ，下 お別れ，右 お礼，左 自己紹介）．AUTO 中でも効く．

ログに，合図から言い終わるまでの時間と，モデルにかかった時間が出る．

モデルに見せた画像と出力を見るには，`voice.yaml` の `save_dir` にフォルダを書く（例 `~/voice_log`）．
`ros2 run chair_voice voice_sheet ~/voice_log` で，1 回 1 行（カメラの画像全体｜見せた画像｜出力と言ったセリフ）の一覧（`sheet.jpg`）を作る．

モデルの出力はときどき壊れる（「????…」など．Ollama の qwen2.5vl で 20 回に 1 回ほど，続くこともある）．
壊れたら決まったセリフを言い，2 回続いたらモデルを読み込み直す．

実機では，perception と一緒に動かして次を確かめる．
- 認識の fps が落ちないか（`ros2 topic hz /perception/person_state`）．
- GPU のメモリが足りるか（`nvidia-smi`）．

足りなければ，`use_vlm: false` にすると画像を見ずに決まったセリフだけを言う．

## WSL で動かす

Windows 11 の WSL2 に Ubuntu 22.04 と ROS 2 Humble を入れれば，同じように動く．ただし次の 3 点に気をつける．

- **音**：WSLg の PulseAudio で，`paplay` がそのまま Windows のスピーカーから鳴る．
- **Ollama と VOICEVOX**：Windows 側で動かしてもよい．
  - `%UserProfile%\.wslconfig` に次を書いて `wsl --shutdown` すると，WSL から `localhost` で届く．

    ```
    [wsl2]
    networkingMode=mirrored
    ```
  - こうしないなら，`voice.yaml` の `ollama_url` と `voicevox_url` を Windows の IP にする．Ollama は環境変数 `OLLAMA_HOST=0.0.0.0` で起動する．
- **カメラ**：WSL からは USB のカメラが見えないことが多い．`source:=` に写真のフォルダか動画を渡して試すのが簡単．

本番は，スピーカーとカメラが付いている椅子のノート PC で動かす．WSL から Wi-Fi 越しに実機の ROS とつなぐのは，DDS の探索が通らないことがあるので勧めない．
