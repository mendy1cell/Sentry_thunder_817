# shinji
Global Localization (ROS2 Jazzy)

TEASER++ coarse alignment + small_gicp fine alignment, with temporal voxel filtering for dynamic object removal.

### Build from source

```
# build teaser++ library
cd thirdparty/teaserpp
mkdir build && cd build
cmake .. && make -j 12

# build shinji ros2 package
cd <your_ros2_ws>
colcon build --packages-select shinji -DCMAKE_BUILD_TYPE=Release
```



### Pointcloud map preprocess

```
cd thirdparty/preprocess
mkdir build && cd build
cmake .. && make -j 12

./preprocess ../config.yaml
```



### Usage

```
source <your_ros2_ws>/install/setup.bash
ros2 launch shinji shinji.launch.py
```

```
ros2 service call /shinji/query std_srvs/srv/Empty
```

```
ros2 topic echo /shinji/result
```




# 2. 修 MVS libusb 冲突（去掉 MVS 路径）
export LD_LIBRARY_PATH=$(echo $LD_LIBRARY_PATH | tr ':' '\n' | grep -v MVS | paste -sd':')

