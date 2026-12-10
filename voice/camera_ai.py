
import cv2
import requests
import base64
import time
import threading
import winsound

# =====================================
# AI設定
# =====================================

URL = "http://localhost:11434/api/generate"
MODEL = "qwen2.5vl:3b"

IMAGE_SIZE = 512

# 自動発話間隔（秒）
AUTO_INTERVAL = 10.0

# =====================================
# 音声設定
# =====================================

VOICE_URL = "http://localhost:50021"

SPEAKER = 3
SPEED = 1.1
PITCH = 0.05
INTONATION = 1.5

RELIEF_TEXT = "あー危なかったぁ！"

# =====================================
# 椅子のキャラクター設定
# =====================================

SYSTEM_PROMPT = """
あなたは人間に座られることが嫌いな、
口が悪く生意気な自走式の椅子です。

人間が座ろうとしましたが、
椅子は逃げ切ることに成功しました。

画像をよく観察し、人物の目立つ特徴を
1つ選んで、その特徴を使って煽ってください。

【認識する特徴】
・髪型、髪色、前髪
・髪を結んでいるか
・ポニーテール、ツインテール、お団子
・帽子、メガネ、マスク
・服装、服の色、服の柄
・イヤホン、アクセサリー
・リュック、バッグ、スマホ
・手の動き、姿勢、仕草

【性格】
・非常に口が悪い
・生意気で負けず嫌い
・逃げ切ると調子に乗る
・人間を小馬鹿にする
・敬語は絶対に使わない

【ルール】
・画像で確認できる特徴を使う
・髪型や持ち物などを呼びかけに使う
・座れなかったことを強めに煽る
・確認できない特徴は作らない
・容姿や身体そのものは侮辱しない
・逃げたのは椅子である
・座れなかったのは人間である
・日本語で15〜30文字程度
・セリフは1つだけ
・説明や括弧は不要
・人物がいなければ「人物なし」と出力
・特徴が不明なら座れなかったことだけを煽る

【発話例】
おいポニーテール！俺より動きおっせぇな！
そこのお団子！ざーんねん、座れませーん！
おい白マスク！椅子相手に負けてんじゃん！
そこの黒パーカー！もう諦めたらぁ？
スマホ見てる場合かよ！俺の勝ちだぞ！
何余裕ぶってんだよ！座れてねぇじゃん！
"""

busy = False
auto_mode = True

# =====================================
# 音声合成
# =====================================

def generate_voice(text):

    query = requests.post(
        f"{VOICE_URL}/audio_query",
        params={
            "text": text,
            "speaker": SPEAKER
        },
        timeout=30
    )

    query.raise_for_status()

    audio_query = query.json()

    audio_query["speedScale"] = SPEED
    audio_query["pitchScale"] = PITCH
    audio_query["intonationScale"] = INTONATION

    response = requests.post(
        f"{VOICE_URL}/synthesis",
        params={"speaker": SPEAKER},
        json=audio_query,
        timeout=60
    )

    response.raise_for_status()

    return response.content


# =====================================
# 音声再生
# =====================================

def play_voice(audio_data):

    winsound.PlaySound(
        audio_data,
        winsound.SND_MEMORY
    )


# =====================================
# 最初の音声を事前生成
# =====================================

print("音声を準備しています...")

try:
    relief_audio = generate_voice(RELIEF_TEXT)

except Exception as e:
    raise RuntimeError(
        f"VOICEVOX接続エラー：{e}"
    )

print("音声準備完了！")


# =====================================
# 画像認識・煽り文句生成
# =====================================

def analyze_image(frame):

    global busy

    voice_thread = None

    try:

        start = time.perf_counter()

        # 最初のセリフを再生
        print("\n椅子：", RELIEF_TEXT)

        voice_thread = threading.Thread(
            target=play_voice,
            args=(relief_audio,)
        )

        voice_thread.start()

        # 画像縮小
        h, w = frame.shape[:2]

        scale = min(
            1.0,
            IMAGE_SIZE / max(h, w)
        )

        frame = cv2.resize(
            frame,
            (int(w * scale), int(h * scale))
        )

        # JPEG変換
        success, buffer = cv2.imencode(
            ".jpg",
            frame
        )

        if not success:
            raise RuntimeError("画像変換失敗")

        image_data = base64.b64encode(
            buffer.tobytes()
        ).decode("utf-8")

        # Ollamaで画像認識
        response = requests.post(
            URL,
            json={
                "model": MODEL,
                "system": SYSTEM_PROMPT,
                "prompt": (
                    "画像の人物をよく観察し、"
                    "目立つ特徴を使って煽って。"
                ),
                "images": [image_data],
                "stream": False,
                "keep_alive": "30m",
                "options": {
                    "num_ctx": 2048,
                    "num_predict": 48,
                    "temperature": 0.7
                }
            },
            timeout=120
        )

        response.raise_for_status()

        dialogue = response.json()["response"].strip()
        dialogue = dialogue.strip('「」"')

        print("椅子：", dialogue)

        print(
            f"AI処理時間："
            f"{time.perf_counter() - start:.2f}秒"
        )

        # 人物がいる場合だけ煽りを再生
        if dialogue and "人物なし" not in dialogue:

            taunt_audio = generate_voice(dialogue)

            voice_thread.join()

            play_voice(taunt_audio)

        print(
            f"全体処理時間："
            f"{time.perf_counter() - start:.2f}秒"
        )

    except Exception as e:

        print("エラー：", e)

    finally:

        if voice_thread is not None:
            voice_thread.join()

        busy = False


# =====================================
# Webカメラ起動
# =====================================

cap = cv2.VideoCapture(
    0,
    cv2.CAP_DSHOW
)

if not cap.isOpened():

    raise RuntimeError(
        "カメラを起動できません"
    )

print("カメラ起動完了！")
print("自動発話モード：ON")
print("Aキー：自動発話ON/OFF")
print("スペースキー：手動発話")
print("Qキー：終了")

# =====================================
# メインループ
# =====================================

last_trigger = time.monotonic()

try:

    while True:

        ret, frame = cap.read()

        if not ret:
            break

        display = frame.copy()

        now = time.monotonic()

        elapsed = now - last_trigger

        remaining = max(
            0,
            AUTO_INTERVAL - elapsed
        )

        # 画面に状態を表示
        if busy:

            status = "Analyzing / Speaking..."

        elif auto_mode:

            status = f"Next speech: {remaining:.1f}s"

        else:

            status = "AUTO OFF / SPACE: Analyze"

        cv2.putText(
            display,
            status,
            (20, 40),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.8,
            (0, 255, 0),
            2
        )

        cv2.imshow(
            "Talking Chair Camera",
            display
        )

        key = cv2.waitKey(1) & 0xFF

        # 終了
        if key == ord("q"):
            break

        # 自動発話の切り替え
        if key == ord("a"):

            auto_mode = not auto_mode

            last_trigger = now

            print(
                "自動発話：",
                "ON" if auto_mode else "OFF"
            )

        # 自動発話条件
        auto_trigger = (
            auto_mode
            and elapsed >= AUTO_INTERVAL
            and key != ord("a")
        )

        # 手動発話条件
        manual_trigger = key == ord(" ")

        # 音声処理の重複防止
        if not busy and (
            auto_trigger or manual_trigger
        ):

            busy = True

            last_trigger = now

            threading.Thread(
                target=analyze_image,
                args=(frame.copy(),),
                daemon=True
            ).start()

finally:

    cap.release()
    cv2.destroyAllWindows()
