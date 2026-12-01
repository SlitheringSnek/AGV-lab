# Simulation mode: local-only ROS on this PC. Nodes started in this terminal CANNOT reach the robot.
# Use:  source ~/AGV-lab/sim.bash   (after ~/ros/setup.bash, in every simulation terminal)
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID=77
export ROS_NAMESPACE=/simtest
echo "SIMULATION mode: local only, domain 77, namespace /simtest (open a new terminal for the robot)"
