# behavior ノードの現在状態。音声・UI・ログが参照する。
std_msgs/Header header
string state            # 末端の状態名（例: WATCH）
string path             # 階層パス（例: ROOT/AUTO/WATCH）
string last_transition  # 直近の遷移名（例: feint）
float32 time_in_state
bool ejected            # 座布団が残っていない（入れ直すまで逃げない）
uint8 cushions          # 座布団の残りの枚数（入れ直すと cushions_per_load）
