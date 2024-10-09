# mpc_msgs
mpc_navigation用の独自メッセージ
## メッセージ一覧
- mpc_msgs/msg/control_command.hpp (mpc_msgs::msg::ControlCommand)
```
std_msgs/Header header # publish時の時刻と最適速度経路の座標系

mpc_msgs/ControlParams control_params # 制御パラメータ
mpc_msgs/TwistMultiArray optimal_twists # 最適速度経路
```
- mpc_msgs/msg/control_params.hpp (mpc_msgs::msg::ControlParams)
```
std_msgs/Header header # publish時の時刻と最適速度経路の座標系

bool holonomic # ホロノミックなモデルかどうか
bool control_enabled # 制御を有効にするか
float64 dt　# ホライゾンの微小時間[s]
geometry_msgs/Pose target_pose # 目標位置(ゴール位置)
```
- mpc_msgs/msg/twist_multi_array.hpp (mpc_msgs::msg::TwistMultiArray)
```
std_msgs/Header header # publish時の時刻と速度の座標系

geometry_msgs/TwistStamped[] twists # 速度のリスト
```
