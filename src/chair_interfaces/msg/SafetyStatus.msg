# マイコン（今は mock_hardware）からの安全系状態．周期送信が途絶えたら behavior は EMERGENCY へ．
std_msgs/Header header
bool estop_active      # 非常停止が押されている
bool drive_power_on    # 駆動系電源が入っている
