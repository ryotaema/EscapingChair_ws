# 煽り発話のリクエスト．台詞の中身は voice_node が kind ごとに決める（voice.yaml）．
uint8 KIND_PERIODIC=0     # 定期的な煽り
uint8 KIND_FEINT=1        # フェイントを見破った
uint8 KIND_FAILED_SIT=2   # 座れず尻もち
uint8 KIND_ROBOT_LOST=3   # 座られてしまった（悔しがる）
uint8 KIND_ESCAPED=4      # 逃げ切った（座ろうとした人を煽る）
# 5〜8 は GUI のボタンかコントローラ（R1 / RB を押しながら十字キー）から手で出す．behavior は出さない
uint8 KIND_GREET=5        # あいさつ（R1＋上）
uint8 KIND_BYE=6          # お別れ（R1＋下）
uint8 KIND_THANKS=7       # お礼（R1＋右）
uint8 KIND_INTRO=8        # 自己紹介（R1＋左）
uint8 KIND_BUTTON=9       # ボタン：画像を見て煽る（十字キー右）
uint8 KIND_BUTTON_FIXED=10 # ボタン：決まったセリフ（十字キー左）
uint8 KIND_READY=11       # 準備ができて AUTO に入った（behavior が出す）

std_msgs/Header header
uint8 kind
string state              # 発話時の behavior 状態
