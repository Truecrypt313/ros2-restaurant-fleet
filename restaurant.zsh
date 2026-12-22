#!/usr/bin/env zsh
emulate -L zsh
here=${0:A:h}
cd "$here" || exit 1
source /opt/ros/jazzy/setup.zsh || exit 1
export ROS_DOMAIN_ID=46 GZ_PARTITION=fleet_restaurant_46 PYTHONDONTWRITEBYTECODE=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
base="$here/restaurant"
lib="$base/.build/libRestaurantMotion.so"
if [[ ! -f "$lib" || "$base/motion/motion.cc" -nt "$lib" || "$base/motion/CMakeLists.txt" -nt "$lib" ]]; then
  export CMAKE_PREFIX_PATH="$(echo /opt/ros/jazzy/opt/* | tr ' ' ':'):/opt/ros/jazzy:${CMAKE_PREFIX_PATH:-}"
  cmake -S "$base/motion" -B "$base/.build" && cmake --build "$base/.build" --target RestaurantMotion || exit 1
fi
export GZ_SIM_SYSTEM_PLUGIN_PATH="$base/.build:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
exec python3 -u "$here/restaurant/start.py" "$@"
