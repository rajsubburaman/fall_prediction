#!/bin/bash
echo "Gaussian Process based fall prediction launched !!!"
read -p "Choose the desired feature (cog/imu/zmp/fps/opf/all): " sel_feat; 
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
(ps -u rajesh | grep python | tr -d " " | cut -d" " -f1 | cut -d "p" -f1 | xargs kill; sleep 1);
(rosnode cleanup; sleep 1); 
(ps -u rajesh | grep xterm | tr -d " " | cut -d" " -f1 | cut -d "p" -f1 | xargs kill; sleep 1);
echo "all ros nodes deleted successfully !!"
}

# Launch robot_sim_state, fall_detection and gp_predictor
function start_nodes {
echo "start all the ros nodes !!!"
(rosnode cleanup; sleep 1);  
(rosservice call /gazebo/reset_world; sleep 2);
read -p "Start GP Prediction (y/n): " text3;
(xterm -hold -e 'roslaunch robot_sim_state robot_sim_state.launch')&
sleep 2;
echo "robot_sim_state node started !!!"
(xterm -hold -e 'roslaunch fall_detection fall_detection.launch')&
sleep 2;
echo "fall_detection node started !!!"
(xterm -hold -e './gp_fall_pred.py')&
sleep 2;
(rosservice call /GP_FPred_server "$sel_feat" 1);
echo "gp_fall_pred node started !!!"
}

#Initialize the variables
Dht=( 0.1 0.2 0.3 0.4 0.5 0.6 0.7 0.8 0.9 1.0 1.1 );
Force_range1=( 0 1000 1500 2000 2500 3000 );
Force_range2=( 0 500 750 1000 1250 1500 1750 2000 );
Nht=10;
Nforce=8;
inc_force="y";
exit_gp="n";
for i in $(seq 2 $Nht); do
  if [ "$i" -gt 0 ]; then
     delete_nodes;
     start_nodes;
  else
     start_nodes;     
  fi
  echo "disturbance height: "${Dht[i]}
  for j in $(seq 0 $Nforce); do
    echo "force applied: "${Force_range2[j]}
    (rosservice call /Push ${Force_range2[j]} ${Dht[i]} & sleep 10); 
    read -p "increase the disturbance force (y/n): " inp1;
    if [ "$inp1" = "n" ]; then
       break;
    fi 
  done
    read -p "Exit GP Prediction (y/n): " inp2;    
    if [ "$inp2" = "y" ]; then
       delete_nodes;
       break;
    fi
done

