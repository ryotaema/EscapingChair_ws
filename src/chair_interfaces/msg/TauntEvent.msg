# 煽り発話のリクエスト。台詞の中身は音声担当側で kind ごとに決める。
uint8 KIND_PERIODIC=0     # 定期的な煽り
uint8 KIND_FEINT=1        # フェイントを見破った
uint8 KIND_FAILED_SIT=2   # 座れず尻もち
uint8 KIND_ROBOT_LOST=3   # 座られてしまった（悔しがる）
uint8 KIND_ESCAPED=4      # 逃げ切った（座ろうとした人を煽る）

std_msgs/Header header
uint8 kind
string state              # 発話時の behavior 状態
