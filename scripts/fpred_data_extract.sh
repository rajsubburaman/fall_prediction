#!/bin/bash
echo "Data extraction for fall prediction launched !!!"
declare -i count=1
declare -i f_id=0
# WALKMAN launch check
echo "Checking for bigman launch ..."
v1=$(rosnode list | grep -w "bigman" | cut -d"/" -f2)
if [ "$v1" = "bigman" ]; then
   echo "bigman launched successfully !"  
else
   (echo "Waiting for bigman launch ..."; sleep 5);
   while [ "$v1" != "bigman" ]; do
   v1=$(rosnode list | grep -w "bigman" | cut -d"/" -f2)
   done
   echo "bigman launched successfully !"
fi

# Push Structure launch check
echo "Checking for pushstruct launch ..."
v2=$(rosnode list | grep -w "pushstruct" | cut -d"/" -f2)
if [ "$v2" = "pushstruct" ]; then
   echo "pushstruct launched successfully !"
else
   (echo "Waiting for pushstruct launch ..."; sleep 5);
   while [ "$v2" != "pushstruct" ]; do
   v2=$(rosnode list | grep -w "pushstruct" | cut -d"/" -f2)
   done
   echo "pushstruct launched successfully !"
fi

#Close all the ros nodes
function delete_nodes {
echo "delete all the ros nodes !!!"
(ps -u rajesh | grep roslaunch | tr -d " " | cut -d" " -f1 | cut -d "p" -f1 | xargs kill; sleep 1);
(rosnode cleanup; sleep 1); 
(ps -u rajesh | grep xterm | tr -d " " | cut -d" " -f1 | cut -d "p" -f1 | xargs kill; sleep 1);
echo "all ros nodes deleted successfully !!"
}

# Launch robot_sim_state, fall_detection and gp_predictor
function start_nodes {
(rosnode cleanup; sleep 1);  
(rosservice call /gazebo/reset_world; sleep 2);
read -p "Start All ROS nodes (y/n): " text3;
(xterm -hold -e 'roslaunch robot_sim_state robot_sim_state.launch')&
sleep 2;
echo "robot_sim_state node started !!!"
(xterm -hold -e 'roslaunch fall_detection fall_detection.launch')&
sleep 2;
echo "fall_detection node started !!!"
sleep 2;
}

#Initialize the variables
Dht=( 0 0.1 0.2 0.3 0.4 0.5 0.6 0.7 0.8 0.9 1.0 1.1 );
Force_range1=( 250 500 750 1000 1250 1500 );
Force_range2=( 75 150 225 300 375 450 );
Nht=11;
Nforce=10;
app_force=0;
inc_force="y";
exit_gp="n";

for i in $(seq 3 $Nht); do  
  echo "disturbance height: "${Dht[i]}
  for j in $(seq 2 $Nforce); do
    if [ "$i" -gt 0 ] || [ "$j" -gt 0 ]; then
     delete_nodes;
     start_nodes;
    else
     start_nodes;     
    fi
    if [ "$i" -gt 4 ]; then
       app_force=${Force_range2[j]};
       if [ "$j" -gt 5 ]; then
          app_force=${Force_range2[5]};
       fi
    else
       app_force=${Force_range1[j]};
       if [ "$j" -gt 5 ]; then
          app_force=${Force_range1[5]};
       fi
    fi    
    # Exerting disturbance to the robot
    rosservice call /Push 0 ${Dht[i]} 
    echo "Recording data !!!"
    if [ "$j" -gt 5 ]; then
       fname="${app_force}_${Dht[i]}_$count"
    else
       fname="${app_force}_${Dht[i]}_$count"
    fi
    echo "file name: "$fname
    (xterm -hold -e 'rostopic echo -p /bigman/fall_data > /home/rajesh/catkin_ws/src/fall_detection/scripts/fdat_'$fname'.rtp')&
    sleep 5;    
    echo "Exerting disturbance: "$app_force
    (rosservice call /Push $app_force ${Dht[i]} & sleep 10);
    
    # saving data 
    (ps -u rajesh | grep rostopic | tr -d " " | cut -d" " -f1 | cut -d "p" -f1 | tail -n1 | xargs kill; sleep 0.5);
    ps -u rajesh | grep xterm | tr -d " " | cut -d" " -f1 | cut -d "p" -f1 | tail -n1 | xargs kill; 
    (rosservice call /gazebo/reset_world; sleep 2);
    count=$count+1
    echo "Count: "$count          
    read -p "increase the disturbance force (y/n): " inp1;
    if [ "$inp1" = "n" ]; then
       count=1
       break;
    fi 
  done
    read -p "Apply disturbance from a different height (y/n): " inp2;        
    if [ "$inp2" = "n" ]; then
       delete_nodes;
       break;
    fi 
done
echo "Simulation terminated !!!"
