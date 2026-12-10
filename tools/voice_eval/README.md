# voice_eval

椅子がしゃべるセリフ（chair_voice）を，公開データの人の画像でまとめて比べる．
COCO val2017 から人がはっきり写った画像を選び，voice_node と同じように人の枠で切り抜いて，やり方ごとにセリフを作らせて採点する．

```bash
# 1. データ（約 1 GB．画像は Flickr の各ライセンス，注釈は CC BY 4.0．リポジトリには入れない）
mkdir -p ~/datasets/coco && cd ~/datasets/coco
curl -O http://images.cocodataset.org/annotations/annotations_trainval2017.zip && unzip annotations_trainval2017.zip
curl -O http://images.cocodataset.org/zips/val2017.zip && unzip val2017.zip
# 2. 評価用のセット（150 枚の切り抜きと正解）．直す用と確かめる用を分ける（--exclude で重ならないように）
python3 tools/voice_eval/make_set.py ~/datasets/coco ~/datasets/voice_eval/set -n 150
python3 tools/voice_eval/make_set.py ~/datasets/coco ~/datasets/voice_eval/set2 -n 150 --seed 1 --exclude ~/datasets/voice_eval/set
# 3. やり方ごとにセリフを作る（Ollama を起動しておく）
python3 tools/voice_eval/run.py ~/datasets/voice_eval/set ~/datasets/voice_eval/out -v A B C C2 D
python3 tools/voice_eval/run.py ~/datasets/voice_eval/set ~/datasets/voice_eval/out -v A C --model qwen2.5vl:7b
# 4. 採点（表を出す）と，目で確かめる一覧
python3 tools/voice_eval/score.py ~/datasets/voice_eval/set ~/datasets/voice_eval/out
python3 tools/voice_eval/grid.py ~/datasets/voice_eval/set ~/datasets/voice_eval/out -v A C --start 0 -n 12 -o grid.jpg
```

| やり方 | 中身 |
|---|---|
| A | voice.yaml の指示と例文で，セリフを直接作らせる（`vlm_mode: line`） |
| B | A の例文の特徴を「○○」に替える |
| C | 目立つ特徴を「色＋名前」で答えさせ，型に入れる（`vlm_mode: feature`） |
| C2 | C の特徴を渡し，セリフは 2 回目の呼び出しで作らせる |
| E | 上着（日本語），持ち物と頭（英語）を別々に聞いて選び，型に入れる（今の voice.yaml の既定．voice.yaml の値を使う） |
| E1 | 上着と持ち物を 1 回の呼び出しで 2 行答えさせる |
| D | 項目ごと（上着，帽子，メガネ，マスク，持ち物，髪）を選択肢から選ばせ，優先順に 1 つ選んで型に入れる |

採点の正解は COCO の説明文（5 つ）と，人の枠に重なる物（スマホ，バッグ，ネクタイなど）．
説明文は特徴をすべては書かないので，「作り話」は実際より多めに（特に帽子），「色が合う」は少なめに出る．`grid.py` で目で確かめて補正する．
画像は voice_node と同じ前処理（長い辺 512，JPEG）で送る．
直すときは set で答えを見て，set2 で効果を確かめる（set に合わせ込まないため）．

プロンプトを変えたら，3 と 4 をやり直して前の結果と比べる．同じ画像を続けて送ると Ollama が前の計算を使い回して速く見えるので，
時間を測るときは `ollama stop` してから 1 つのやり方だけ動かす．
