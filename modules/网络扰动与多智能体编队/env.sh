export PATH=/usr/local/bin:/usr/bin:/bin:/usr/sbin:/sbin
unset PYTHONPATH PYTHONHOME CONDA_PREFIX VIRTUAL_ENV AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH
source /opt/ros/humble/setup.bash
cd ~/bicycle_ws
source .venv/bin/activate
dds=$PWD/dds/opt/ros/humble
export LD_LIBRARY_PATH=$dds/lib:$dds/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH AMENT_PREFIX_PATH=$dds:$AMENT_PREFIX_PATH
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=62 ROS_LOCALHOST_ONLY=1
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><AllowMulticast>false</AllowMulticast></General><Discovery><ParticipantIndex>auto</ParticipantIndex><Peers><Peer address="127.0.0.1"/></Peers></Discovery></Domain></CycloneDDS>'
export GAZEBO_IP=127.0.0.1 GAZEBO_MASTER_URI=http://127.0.0.1:11662 GAZEBO_MODEL_DATABASE_URI="" OMP_NUM_THREADS=2
if [ -f install/local_setup.bash ]; then source install/local_setup.bash; fi
export GAZEBO_PLUGIN_PATH=$PWD/install/course_bike/lib:${GAZEBO_PLUGIN_PATH:-}
