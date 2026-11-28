sudo apt update
sudo apt install -y git python3-venv python3-pip \
  libxcb-cursor0 libxcb-icccm4 libxcb-keysyms1 libxcb-shape0 libxcb-randr0 \
  libxcb-render-util0 libxcb-xinerama0 libxkbcommon-x11-0 \
  libgl1 libegl1 libopengl0 libgl1-mesa-dri
mkdir -p $HOME/sim_ws/src
python3 -m venv --system-site-packages $HOME/sim_ws/.venv
source $HOME/sim_ws/.venv/bin/activate
python3 -m pip install -U pip
cd $HOME/sim_ws/src
git clone -b dev-jazzy https://github.com/f1tenth/f1tenth_gym_ros.git
cd $HOME/sim_ws/src/f1tenth_gym_ros
git clone -b dev-jax https://github.com/f1tenth/f1tenth_gym.git
cd $HOME/sim_ws/src/f1tenth_gym_ros
git clone -b dev-jax https://github.com/f1tenth/f1tenth_gym.git
pip install -e $HOME/sim_ws/src/f1tenth_gym_ros/f1tenth_gym
pip install -U coverage
python -c "import numpy, rclpy, f1tenth_gym.envs; print('ok, numpy', numpy.__version__)"
source /opt/ros/jazzy/setup.bash
cd $HOME/sim_ws
rosdep install -i --from-path src --rosdistro jazzy -y
colcon build --symlink-install

sudo apt-get install xdg-utils
cd $HOME/sim_ws/src/f1tenth_gym_ros#
pip3  install -e .
cd $HOME/sim_ws
rosdep install -i --from-path src --rosdistro jazzy -y
colcon build
source $HOME/sim_ws/.venv/bin/activate
source /opt/ros/jazzy/setup.bash
source $HOME/sim_ws/install/setup.bash
ros2 launch f1tenth_gym_ros gym_bridge_launch.py 

