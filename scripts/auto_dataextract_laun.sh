#!/bin/bash

#Launch ros server
(xterm -hold -e roscore)&
sleep 2;
declare -i count=1
rosPID=$(ps -u rajesh | grep xterm | tr -d " " | cut -d" " -f1 | cut -d "p" -f1 | tail -n1);
echo "ROS PID: " $rosPID;
#read -p "Check the ros PID: " text1;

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

# Check for image feature extraction
Feature_ext="n"
function sim_pause_check {
(xterm -hold -e 'rostopic echo -p /bigman/fall_data > image_chk.txt') & sleep 3;

export tempPID=$(ps -u rajesh | grep xterm | tr -d " " | cut -d" " -f1 | cut -d "p" -f1 | tail -n1);
echo "pause chk PID: " $tempPID

    if [[ $tempPID = $rosPID || $tempPID = $fpredPID ]]; then      
          export tempPID=$(ps -u rajesh | grep xterm | tr -d " " | cut -d" " -f1 | cut -d "p" -f1 | tail -n2 | head -n1); 
          echo "pause chk PID2: " $tempPID     
       if [[ $tempPID = $rosPID || $tempPID = $fpredPID ]]; then
          export tempPID=$(ps -u rajesh | grep xterm | tr -d " " | cut -d" " -f1 | cut -d "p" -f1 | tail -n3 | head -n1);
          echo "pause chk PID3: " $tempPID;          
       fi          
     fi              

chkPID=$tempPID;
echo "chkPID: " $chkPID;
kill $chkPID

filename="/home/rajesh/catkin_ws/src/fall_detection/scripts/image_chk.txt";

var1=$(cat $filename | grep 'time' | cut -d"," -f2)
echo $var1
if [ "$var1" = "field.position0" ]; then
   export Feature_ext="y"     
else
   export Feature_ext="n"
fi         

(> image_chk.txt);
echo "Image feature extracted sucessfully: "$Feature_ext
}

# Data extraction routine
Dht=(0 0.1 0.2 0.3 0.4 0.5 0.6 0.7 0.8 0.9 1.0 1.1);
ForceAr=(50 100 150 200 350 500);
NDst=10;
Nht=12;

for i in $(seq 11 $Nht); do    
    for j in $(seq 0 $NDst); do
  echo "Fall data collection: Ht-" ${Dht[i]} ${ForceAr[j]}

# Fall prediction node launch
  (rosservice call /gazebo/reset_world; sleep 2);
  kill $fpredPID
  (rosservice call /gazebo/reset_world; sleep 2);
  #(rosnode cleanup; sleep 1);  
  (rosservice call /gazebo/unpause_physics & sleep 3);
  #read -p "Start the fall detection module (y/n): " text3;
  (xterm -hold -e 'rosrun fall_detection fall_detection_node')&
  sleep 2;
  sim_pause_check;
  
  echo "Checking for fall detection launch ..."
  v3=$(rosnode list | grep -w "fall_detection_node" | cut -d"/" -f2)
if [ "$v3" = "fall_detection_node" ]; then
   echo "fall_detection launched successfully !"
else
   (echo "Waiting for fall_detection launch ..."; sleep 2);
   while [ "$v3" != "fall_detection_node" ]; do
   v3=$(rosnode list | grep -w "fall_detection_node" | cut -d"/" -f2)
   done
   echo "fall_detection launched successfully !"
fi
export tempPID=$(ps -u rajesh | grep xterm | tr -d " " | cut -d" " -f1 | cut -d "p" -f1 | tail -n1)
if [ "$tempPID" = "$rosPID" ]; then
export tempPID=$(ps -u rajesh | grep xterm | tr -d " " | cut -d" " -f1 | cut -d "p" -f1 | tail -n2 | head -n1);
fi
fpredPID=$tempPID
echo "Fall prediction module PID: " $fpredPID;
#read -p "Check the fpred PID: " text2;

# Check for image feature extraction
sim_pause_check

while [ "$Feature_ext" = "n" ]; do
        (ps -u rajesh | grep fall_detection | tr -d " " | cut -d" " -f1 | cut -d "p" -f1 | tail -n1 | xargs kill; sleep 0.5);
        kill $fpredPID
#(rosnode cleanup; sleep 1);
(rosservice call /gazebo/unpause_physics & sleep 3);
(xterm -hold -e 'rosrun fall_detection fall_detection_node')&
sleep 2;

# PID for fall prediction node
export tempPID=$(ps -u rajesh | grep xterm | tr -d " " | cut -d" " -f1 | cut -d "p" -f1 | tail -n1)
if [ "$tempPID" = "$rosPID" ]; then
export tempPID=$(ps -u rajesh | grep xterm | tr -d " " | cut -d" " -f1 | cut -d "p" -f1 | tail -n2 | head -n1);
fi
fpredPID=$tempPID
echo "Fall prediction module PID: " $fpredPID;
#read -p "Check the fpred PID: " text2;
sim_pause_check;
done

# Exerting disturbance to the robot
rosservice call /Push 0 ${Dht[i]} 
echo "Recording data !!!"
if [ "$j" -gt 5 ];then
fname="${ForceAr[5]}_${Dht[i]}_$count"
else
fname="${ForceAr[j]}_${Dht[i]}_$count"
fi
echo "file name: "$fname
(xterm -hold -e 'rostopic echo -p /bigman/fall_data > /home/rajesh/catkin_ws/src/fall_detection/scripts/fdat_'$fname'.rtp')&
sleep 5;
if [ "$j" -gt 5 ];then
text2=${ForceAr[5]}
echo "Exerting disturbance: "$text2
(rosservice call /Push $text2 ${Dht[i]} & sleep 10);
else
echo "Exerting disturbance: "${ForceAr[j]}
(rosservice call /Push ${ForceAr[j]} ${Dht[i]} & sleep 10);
fi
# saving data 
 (ps -u rajesh | grep rostopic | tr -d " " | cut -d" " -f1 | cut -d "p" -f1 | tail -n1 | xargs kill; sleep 0.5);
  ps -u rajesh | grep xterm | tr -d " " | cut -d" " -f1 | cut -d "p" -f1 | tail -n1 | xargs kill; 
(rosservice call /gazebo/reset_world; sleep 2);
count=$count+1
echo "Count: "$count
done
echo "Continue applying disturbance at different height"
read -p "Proceed? " text3
done
  
