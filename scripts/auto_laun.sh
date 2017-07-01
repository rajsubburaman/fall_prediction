#!/bin/bash

#Launch ros server
(xterm -hold -e roscore)&
sleep 2;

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

fp_filename="/home/rajesh/catkin_ws/devel/lib/fall_detection/Fall_PredDet_24062017_VIS_Noise.txt";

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

# Fall prediction routine
FInd=( 0.8 0.8 0.8 0.8 0.8 0.8 0.8 0.8 0.8 0.8 0.8 0.8 0.8 );

echo ${FInd[0]}

NInd=12;
NDst=6;
#Dht=0.3;
Dht=( 0 0.1 0.2 0.3 0.4 0.5 0.6 0.7 0.8 0.9 1.0 1.1 1.2 );
t1=25; 
t2=50; 
for i in $(seq 0 $NInd); do
  if [ $i -gt 9 ]; then
     ForceAr=( 0 250 500 750 1000 1250 1500 )
  else
     ForceAr=( 0 500 750 1250 1750 2250 2750 )
  fi
  echo "Fall prediction evaluation with FInd = ${FInd[i]}"
  read -p "Ready to run the next routine: " text2;
# Fall prediction node launch
  (rosservice call /gazebo/reset_world; sleep 2);
  kill $fpredPID
  (rosservice call /gazebo/reset_world; sleep 2);
  (rosnode cleanup; sleep 1);  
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
(rosnode cleanup; sleep 1);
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
read -p "Check the fpred PID: " text2;
sim_pause_check;
done

#Setting the prediction parameters
if [ "${FInd[i]}" = "0.9" ]; then
   export t1="15";
   export t2="35";
fi
if [ "${FInd[i]}" = "0.99" ]; then
   export t1="1";
   export t2="1";
fi
echo "Setting fall prediction parameters !!"
echo "monitoring time: " $t1 $t2
rosservice call /Set_FpredParam [50,10,1.0,0.0,0.0,0.0,0.0,0.15,10,0.65,0.15,$t1,$t2,2.5,1.0,3.0,6.0,1.75,5,${FInd[i]}];
Fall_Detect="n";
for j in $(seq 0 $NDst); do
# Exerting disturbance to the robot
  echo "Exerting disturbance count: "${ForceAr[j]} ${Dht[i]}
  (rosservice call /Push ${ForceAr[j]} ${Dht[i]} & sleep 10);
  sim_pause_check;
   if [ "$Feature_ext" = "n" ]; then
   echo "Fall Predicted !!"   
  (rosservice call /gazebo/unpause_physics & sleep 3);
  sim_pause_check;
    if [ "$Feature_ext" = "n" ]; then
    export Fall_Detect="y";
    echo "Fall detected !!"
    rosservice call /gazebo/unpause_physics;    
    fi
    if [ "$Fall_Detect" = "n" ]; then
       echo -e "${ForceAr[j]} ${Dht[i]} 0 0 0 0 0" >> $fp_filename;
    fi
    break;
   fi
done
done     
