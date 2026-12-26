# Copy to harness/config/piper.env.sh and edit local paths. The copied file is ignored.
export FAST_RUA_PIPER_ROOT=/data/fast_rua_piper
export FAST_RUA_PIPER_DATA=/data/fast_rua_piper/fast_rua_piper_data
export PIPER_ROS_WS=/data/fast_rua_piper/piper_ros_ws
export RUA_HARNESS_PYTHON=/data/conda/envs/fast_rua_piper_harness/bin/python
export PYTHONPATH=/data/fast_rua_piper/Fast-RUA/harness/src${PYTHONPATH:+:$PYTHONPATH}
export ROS_SETUP=/opt/ros/humble/setup.bash
export PIPER_ROS_SETUP=/data/fast_rua_piper/piper_ros_ws/install/setup.bash
# Required by the URDF/SRDF mesh self-collision preflight in the isolated ROS child.
export PIPER_FCL_PATH="$FAST_RUA_PIPER_DATA/envs/piper_ros_python310"
# Configure these after the SSH tunnels to the A800 host are set up.
# export API_BASE=http://127.0.0.1:48710
# export SAM3_URL=http://127.0.0.1:18300
