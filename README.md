run the docker file in a new terminal 


```
cd ~/ros2_ws/ros2_pure_prsuit/
./f1tenth
```


in the current director which youare inside of where everyhting is 
```
cp Hockenheim_map.yaml Hockenheim_map.png ~/sim_ws/src/f1tenth_gym_ros/maps/
```

go to this path 

```
cd ~/sim_ws/src/f1tenth_gym_ros/config#
```

and edit the 

```
map_path: 'maps/levine'
```

to

```
map_path: 'maps/Hockenheim_map'
```

and also change the 

```
sx = -12.0
```

to 
```
sx = 0
```


your overall sim.yaml should look similar to the one which you have in the pure_pursuit 
or you can also just do 

```
cp sim.yaml ~/sim_ws/src/f1tenth_gym_ros/config/
```

what this is going to do is that it will change the overall thing into an actual racetrack clsoe the file and then run 

what this is going to do is that it going to do is that i will run the simulator on which we are going to simulate the car

in order to see the car go to the 

```
https://app.foxglove.dev/?ds=foxglove-websocket&ds.url=ws://localhost:8765
```


after that is done all that you would need to do is open another new terminal and open the docker container using 

```
docker exec -it ros2_jazzy_dev bash
```

```
cd ~/ros2_ws/ros2_pure_pursuit/pure_pursuit/
colcon build --packages-select purePursuit_pkg
source install/setup.bash
cd .. 
ros2 run purePursuit_pkg pure_pursuit --ros-args -p waypoints_path:="$(pwd)/Hockenheim_map.csv"  -p min_lookahead:=2.0 \ -p max_lookahead:=15.0
```

and doing this you shoul dbe able to se the overall thing going around the track for the other thing you would have to do is this 
# optional for should the slam 

```
sudo apt update
sudo apt install ros-jazzy-slam-toolbox ros-jazzy-nav2-map-server
source /opt/ros/jazzy/setup.bash
ros2 pkg prefix slam_toolbox



mkdir -p ~/sim_ws/config ~/sim_ws/maps
SLAM_SHARE=$(ros2 pkg prefix slam_toolbox)/share/slam_toolbox
cp "$SLAM_SHARE/config/mapper_params_online_async.yaml" ~/sim_ws/config/

```

open the file ~/sim_ws/config/mapper_params_online_async.yaml

and then change these ros_parameters to this specfic thing shown 

```
    odom_frame: map
    map_frame: slam_map
    base_frame: ego_racecar/base_link
    scan_topic: /scan
    mode: mapping
    max_laser_range: 10.0
```

and then after that just run this in a new terminal  

```
source /opt/ros/jazzy/setup.bash
ros2 launch slam_toolbox online_async_launch.py \
  slam_params_file:=$HOME/sim_ws/config/mapper_params_online_async.yaml \
  use_sim_time:=false
```

