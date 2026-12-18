
import io
import wave
import numpy as np


# =====================================
# 基本音声設定
# =====================================

SPEAKER = 12
SPEED = 1.08
PITCH = 0.03
INTONATION = 1.30
VOLUME = 1.0


# =====================================
# 声質・周波数調整
# =====================================

NASAL = 0.35
NASAL_FREQ = 1350

BODY = 0.30
MUFFLE = 0.08
SOFTNESS = 0.08
ROUGHNESS = 0.00


# =====================================
# 発音・発話時間の調整
# =====================================

VOWEL_SCALE = 1.06
CONSONANT_SCALE = 0.95
PAUSE_SCALE = 0.90

PRE_SILENCE = 0.05
POST_SILENCE = 0.10


# =====================================
# 独自のイントネーション設定
# =====================================

CUSTOM_INTONATION = True

START_RISE = 0.08
MIDDLE_DROP = 0.12
SECOND_RISE = 0.10

END_RISE = 0.30
END_WIDTH = 0.35

QUESTION_RISE = 1.15
PAUSE_RISE = 0.65

START_LENGTH = 1.05
MIDDLE_LENGTH = 0.98
END_LENGTH = 1.35

EXPRESSION = 1.0


# =====================================
# ピッチ変化の計算
# =====================================

def get_pitch_offset(
    pos,
    phrase_end=False,
    question=False,
    pause=False
):

    offset = 0.0

    # 発話の最初を少し上げる
    offset += START_RISE * np.exp(
        -((pos - 0.15) / 0.18) ** 2
    )

    # 中間を少し下げる
    offset -= MIDDLE_DROP * np.exp(
        -((pos - 0.45) / 0.20) ** 2
    )

    # 後半を再び上げる
    offset += SECOND_RISE * np.exp(
        -((pos - 0.70) / 0.15) ** 2
    )

    # 語尾のピッチを上げる
    if phrase_end:

        rise = END_RISE

        if question:
            rise *= QUESTION_RISE

        if pause:
            rise *= PAUSE_RISE

        offset += rise * np.exp(
            -((pos - 1.0) / END_WIDTH) ** 2
        )

    return float(offset * EXPRESSION)


# =====================================
# VOICEVOXの音声クエリを調整
# =====================================

def adjust_query(query):

    query["speedScale"] = SPEED
    query["pitchScale"] = PITCH
    query["intonationScale"] = INTONATION
    query["volumeScale"] = VOLUME

    query["prePhonemeLength"] = PRE_SILENCE
    query["postPhonemeLength"] = POST_SILENCE

    query["outputStereo"] = False
    query["outputSamplingRate"] = 24000

    if not CUSTOM_INTONATION:
        return query

    phrases = query.get("accent_phrases", [])

    for phrase_index, phrase in enumerate(phrases):

        moras = phrase.get("moras", [])
        n = len(moras)

        question = phrase.get(
            "is_interrogative", False
        )

        pause = phrase.get("pause_mora") is not None

        phrase_end = (
            phrase_index == len(phrases) - 1
            or pause
            or question
        )

        for i, mora in enumerate(moras):

            pos = i / (n - 1) if n > 1 else 1.0

            # ピッチ調整
            if mora.get("pitch", 0) > 0:

                mora["pitch"] += get_pitch_offset(
                    pos,
                    phrase_end,
                    question,
                    pause
                )

            # 母音の長さ調整
            if mora.get("vowel") in (
                "a", "i", "u", "e", "o"
            ):

                length = (
                    mora["vowel_length"]
                    * VOWEL_SCALE
                )

                if i == n - 1 and phrase_end:
                    length *= END_LENGTH

                elif i == 0:
                    length *= START_LENGTH

                else:
                    length *= MIDDLE_LENGTH

                mora["vowel_length"] = length

            # 子音の長さ調整
            if mora.get("consonant_length") is not None:

                mora["consonant_length"] *= (
                    CONSONANT_SCALE
                )

        # 発話途中の間を調整
        if pause:

            phrase["pause_mora"]["vowel_length"] *= (
                PAUSE_SCALE
            )

    return query


# =====================================
# 合成後の音声波形を加工
# =====================================

def process_voice(data):

    with wave.open(io.BytesIO(data), "rb") as w:

        params = w.getparams()
        sample_rate = w.getframerate()

        x = np.frombuffer(
            w.readframes(w.getnframes()),
            dtype="<i2"
        ).astype(np.float64)

    if len(x) == 0:
        return data

    # FFTによる周波数分析
    spectrum = np.fft.rfft(x)

    freq = np.fft.rfftfreq(
        len(x),
        d=1.0 / sample_rate
    )

    gain = np.ones_like(freq)

    # 鼻声の調整
    gain += NASAL * np.exp(
        -((freq - NASAL_FREQ) / 450) ** 2
    )

    # 声の厚みを調整
    gain += BODY * np.exp(
        -((freq - 400) / 220) ** 2
    )

    # 高めの周波数を少し抑える
    gain -= MUFFLE * np.exp(
        -((freq - 2600) / 800) ** 2
    )

    # 声を柔らかくする
    gain -= SOFTNESS * (
        1.0 - np.exp(-(freq / 4500) ** 2)
    )

    # 周波数加工
    spectrum *= gain

    # 時間波形に戻す
    y = np.fft.irfft(
        spectrum,
        n=len(x)
    )

    # 声のざらつき調整
    if ROUGHNESS > 0:

        normalized = y / 32768.0

        y = (
            (1.0 - ROUGHNESS) * normalized
            + ROUGHNESS * np.tanh(normalized * 2.0)
        ) * 32768.0

    # 音割れ防止
    peak = np.max(np.abs(y))

    if peak > 31128:
        y *= 31128 / peak

    y = np.clip(
        y,
        -32768,
        32767
    ).astype("<i2")

    # WAV形式に戻す
    output = io.BytesIO()

    with wave.open(output, "wb") as w:

        w.setparams(params)
        w.writeframes(y.tobytes())

    return output.getvalue()
