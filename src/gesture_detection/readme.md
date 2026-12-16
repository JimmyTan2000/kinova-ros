## 1.setup
1.at root: `python3 -m venv .venv --system-site-packages`
2.`export PYTHONPATH=$PYTHONPATH:$(pwd)/.venv/lib/python3.12/site-packages`
3.`pip install -r requirements.txt`
4.`colcon build --packages-select gesture_detection`
5.`source install/setup.bash`
6.`ros2 run gesture_detection thumbs_up_node`
