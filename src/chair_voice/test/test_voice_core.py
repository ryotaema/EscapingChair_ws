import random

from chair_voice.core import (Planner, Snapshot, SnapshotKeeper, VoiceConfig, choose_feature, clean_line, crop_box,
                              is_broken, look_score, normalize_feature, normalize_top,
                              head_from_english, held_from_english, normalize_held, parse_words)


def test_clean_line():
    assert clean_line('「おいポニーテール！座れてねぇじゃん！」') == 'おいポニーテール！座れてねぇじゃん！'
    assert clean_line('椅子：そこの黒パーカー！\n（説明）') == 'そこの黒パーカー！'
    assert clean_line('人物なし') == ''
    assert clean_line('  \n') == ''
    assert clean_line('え' * 48) == ''  # 同じ字の繰り返しは捨てる（決まったセリフにする）
    long = 'おい白マスク！' + 'あ' * 50
    assert clean_line(long, 40) == 'おい白マスク！'  # 長すぎたら文の区切りで切る
    assert len(clean_line('あいうえおかきくけこ' * 6, 40)) == 40  # 区切りがなければ 40 字で切る


def test_crop_box():
    assert crop_box((100, 100, 200, 300), 640, 480, margin=0.25) == (75, 50, 225, 350)
    assert crop_box((0, 0, 640, 480), 640, 480) == (0, 0, 640, 480)  # 画像の外には出ない
    assert crop_box((10, 10, 20, 20), 640, 480) is None              # 小さすぎる
    assert crop_box((float('nan'), 0, 100, 100), 640, 480) is None


def test_plan_and_no_repeat():
    cfg = VoiceConfig(first_line={'escaped': 'あー危なかったぁ！'}, vlm_prompt={'escaped': '煽って'},
                      lines={'escaped': ['A', 'B'], 'feint': ['C']})
    pl = Planner(cfg, random.Random(0))
    p = pl.plan(4)
    assert (p.kind, p.first_line, p.vlm_prompt) == ('escaped', 'あー危なかったぁ！', '煽って')
    picks = [pl.plan(4).fallback for _ in range(6)]
    assert all(a != b for a, b in zip(picks, picks[1:]))  # 続けて同じセリフにしない
    assert pl.plan(1).fallback == 'C' and pl.plan(1).fallback == 'C'  # 1 つしかなければそれ
    assert pl.plan(0).fallback == '' and pl.plan(99).kind == ''


def test_is_broken():
    assert is_broken('?' * 48) and is_broken('え' * 48) and is_broken('?? ?? ?? ?? ??')
    assert not is_broken('おい白Tシャツ！座れてねぇじゃん！') and not is_broken('えええ！') and not is_broken('')


def test_normalize_feature():
    f = normalize_feature
    assert f('青いジャケット') == '青いジャケット'
    assert f('白＋タンクトップ') == '白いタンクトップ' and f('グレー＋ジャケット') == 'グレーのジャケット'
    assert f('青い帽子：Cubs') == '青い帽子' and f('黒い帽子＋黒い帽子') == '黒い帽子'
    assert f('「赤いネクタイ」。') == '赤いネクタイ'
    assert f('Red') == '' and f('?' * 20) == '' and f('とても長い説明が続いてしまった特徴の答え') == ''


def test_normalize_top():
    f = normalize_top
    assert f('青いジャケット') == '青いジャケット' and f('グレー＋セーター') == 'グレーのセーター'
    assert f('黒') == '黒い服' and f('白い。') == '白い服' and f('グレー') == 'グレーの服'      # 色だけ
    assert f('黒＋Nike') == '黒い服' and f('白＋ロゴ') == '白い服'                                 # 服以外の言葉
    assert f('グレーのフード付きスウェットシャツ') == 'グレーのパーカー'
    assert f('白いフィラデルフィアのユニフォーム') == '白いユニフォーム'
    assert f('青＋ストライプシャツ') == '青いストライプシャツ' and f('黒いチェック柄のジャケット') == '黒いチェック柄のジャケット'
    assert f('オリーブグリーンのフリースジャケット') == '緑のジャケット'
    assert f('ピンクチェックシャツ') == 'ピンクのチェックシャツ' and f('ピンクと白のストライプ') == 'ピンクのストライプの服'
    assert f('赤いフリスビーを投げる女性の上着は「ベ') == ''
    assert f('赤い、レッドジャケット') == '赤いジャケット' and f('ストライプのトップス') == 'ストライプのトップス'
    assert f('無着') == '' and f('Red') == '赤い服' and f('?' * 20) == '' and f('上着は「ベ') == ''


def test_fill_templates():
    cfg = VoiceConfig(templates={'escaped': ['おい{f}！', 'そこの{f}！', '型なし']})
    pl = Planner(cfg, random.Random(0))
    assert pl.plan(4).templates and not pl.plan(3).templates
    got = [pl.fill('escaped', '青いジャケット') for _ in range(6)]
    assert set(got) == {'おい青いジャケット！', 'そこの青いジャケット！'}  # {f} のない型は使わない
    assert all(a != b for a, b in zip(got, got[1:]))
    assert pl.fill('feint', '青いジャケット') == ''


def test_choose_feature():
    distinct = ['赤', '黄', '柄', 'ユニフォーム']
    assert choose_feature('赤いジャケット', 'スマホ', distinct) == ('top', '赤いジャケット', '')    # 服が目立つ
    assert choose_feature('黒いジャケット', 'スマホ', distinct) == ('held', 'スマホ', '')          # 服がふつう → 持ち物
    assert choose_feature('黒いジャケット', '', distinct) == ('top', '黒いジャケット', '')
    assert choose_feature('', 'スマホ', distinct) == ('held', 'スマホ', '')
    assert choose_feature('', '', distinct) == ('', '', '')
    assert choose_feature('黒いジャケット', 'スマホ', distinct, last='held') == ('top', '黒いジャケット', '')  # 続けない
    assert choose_feature('黒いジャケット', 'スマホ', distinct, both_ratio=1.0)[0] == 'both'
    assert choose_feature('黒いジャケット', '', distinct, head='赤いキャップ') == ('head', '赤いキャップ', '')  # 持ち物の次は頭
    assert choose_feature('黒いジャケット', 'スマホ', distinct, head='赤いキャップ')[0] == 'held'
    assert choose_feature('黒いジャケット', 'スマホ', distinct, last='held', head='赤いキャップ')[0] == 'head'
    assert choose_feature('赤いジャケット', '', distinct, last='top', head='黒いキャップ')[0] == 'head'


def test_normalize_held_and_both_templates():
    assert normalize_held('スマホ') == 'スマホ' and normalize_held('なし') == '' and normalize_held('何も持っていない') == ''
    pl = Planner(VoiceConfig(both_templates={'escaped': ['おい{f}！{h}持ったまま座れると思ったか？', '{f}だけ']},
                             held_templates={'escaped': ['そこの{h}持ってるやつ！']}, templates={'escaped': ['おい{f}！']}))
    assert pl.fill('escaped', '黒いジャケット', 'スマホ') == 'おい黒いジャケット！スマホ持ったまま座れると思ったか？'
    assert pl.fill('escaped', held='スマホ') == 'そこのスマホ持ってるやつ！'
    assert pl.fill('escaped', top='黒いジャケット') == 'おい黒いジャケット！'
    assert pl.fill('failed_sit', held='スマホ') == ''  # 型がない種類


def test_held_from_english():
    w = parse_words(['phone=スマホ', 'cell phone=スマホ', 'tennis racket=テニスラケット', 'racket=ラケット', 'bad', 'pole=ストック'])
    assert held_from_english('Phone.', w) == 'スマホ' and held_from_english('a cell phone', w) == 'スマホ'
    assert held_from_english('Tennis racket', w) == 'テニスラケット'      # 長いほうを優先
    assert held_from_english('ski poles', w) == 'ストック'                # 複数形
    assert held_from_english('nothing', w) == '' and held_from_english('coin', w) == '' and held_from_english('', w) == ''


def test_head_from_english():
    w = parse_words(['cap=キャップ', 'baseball cap=キャップ', 'helmet=ヘルメット', 'beanie=ニット帽'])
    assert head_from_english('Red baseball cap', w) == '赤いキャップ' and head_from_english('Helmet, black', w) == '黒いヘルメット'
    assert head_from_english('gray beanie', w) == 'グレーのニット帽' and head_from_english('cap', w) == 'キャップ'
    assert head_from_english('nothing', w) == '' and head_from_english('Blue pacifier', w) == ''


def test_look_score():
    xs, ys, sc = [100.0] * 17, [100.0] * 17, [0.9] * 17
    assert look_score(xs, ys, sc, 480, 640) == 7
    back = sc.copy()
    back[0] = back[1] = back[2] = 0.1     # 後ろ向き（顔が見えない）
    assert look_score(xs, ys, back, 480, 640) == 4
    ys[0] = -5.0                          # 鼻が画像の外
    assert look_score(xs, ys, sc, 480, 640) == 6


def _snap(t, score, track_id=1):
    return Snapshot(t, b'%d' % int(t * 10), (0, 0, 1, 1), (480, 640), track_id, score)


def test_snapshot_keeper_prefers_visible_then_new():
    k = SnapshotKeeper(keep_s=8.0, every_s=0.3)
    assert k.best(0.0) is None
    for t, score in ((1.0, 7), (3.0, 7), (5.0, 4), (6.0, 4)):   # 正面で近づき，後ろを向いた
        k.add(_snap(t, score))
    assert k.best(6.1, 1).t == 3.0
    assert k.best(11.5, 1).t == 6.0       # 正面の画像は古くなった
    assert k.best(20.0, 1) is None


def test_snapshot_keeper_uses_target_person():
    k = SnapshotKeeper()
    k.add(_snap(1.0, 7, track_id=1))
    k.add(_snap(2.0, 4, track_id=2))
    assert k.best(2.1, 2).track_id == 2   # よく見えていても別の人の画像は使わない
    assert k.best(2.1, 9).track_id == 2   # 番号が変わったら，いちばん新しい対象の人


def test_snapshot_keeper_keeps_better_within_interval():
    k = SnapshotKeeper(every_s=0.3)
    k.add(_snap(1.0, 4))
    k.add(_snap(1.1, 7))
    k.add(_snap(1.2, 5))
    assert len(k.items) == 1 and k.items[0].score == 7


def test_top_from_english():
    from chair_voice.core import normalize_top, top_from_english
    assert top_from_english('black') == '黒い服'
    assert top_from_english('Black jacket') == '黒いジャケット'
    assert top_from_english('gray hoodie') == 'グレーのパーカー'
    assert top_from_english('白いシャツ') == '白いシャツ'   # 日本語はそのまま
    assert top_from_english('nothing') == ''
    assert normalize_top('black') == '黒い服'
    assert normalize_top('red t-shirt') == '赤いTシャツ'
