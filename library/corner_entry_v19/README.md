# 小车围栏对正与倒车上台 v19

解压后保留 ceshi 下的目录结构。入口是 ceshi/corner_entry/corner_simple_adc3.py。
uptech.py 已收录为实际文件。camera、ADC 与电机需要相同的硬件、接线和设备访问权限。
原车环境为 Linux aarch64、Python 3.8.10、OpenCV 4.10.0、NumPy 1.24.4。
原车已有 /usr/lib/libuptech.so，驱动依赖系统 libgpiod.so.2。runtime 里有该车的 libuptech.so 备份，仅适用于兼容的 ARM64 Linux 设备。
若兼容设备尚未安装该库，可在解压目录中执行以下命令让当前终端使用备份库。

    export LD_LIBRARY_PATH="$PWD/runtime${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

从解压目录运行只读预览

    /bin/python3 ceshi/corner_entry/corner_simple_adc3.py

网页绑定 http://127.0.0.1:8082 ，在 VS Code SSH 中转发 8082 后访问。
先用 Ctrl+C 退出预览，再启动实车模式。按回车后电机会运动。

    /bin/python3 ceshi/corner_entry/corner_simple_adc3.py --hardware

入口脚本负责动作、路线和参数。corner_simple_adc3_wall_observe.py 负责围栏和角点识别、相机重连与预览。
标定点已保存在 JSON 中。包内没有比赛主流程、历史版本、录像和训练数据。
