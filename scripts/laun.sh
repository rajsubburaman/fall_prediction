#!/bin/sh
(xterm -hold -e roscore)&
sleep 2;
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
# (xterm -hold -e 'rosrun balance_control bigman_torque_control_node')&
#sleep 2;
#echo "bigman control node launched successfully !"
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
read -p "Start the fall detection module (y/n): " text3;
(xterm -hold -e 'rosrun fall_detection fall_detection_node')&
sleep 2;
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
read -p "Image feature extracted successfully (y/n): " Feature_ext;
while [ "$Feature_ext" = "n" ]; do
        #(ps -u rajesh | grep fall_detection | tr -d " " | cut -d" " -f1 | cut -d "p" -f1 | tail -n1 | xargs kill; sleep 0.5);
         (rosnode kill /fall_detection_node; sleep 5);
         #(ps aux | grep 'fall_detection' | cut -d " " -f5 | head -n1 | xargs kill; sleep 10);
         (pgrep -f 'fall_detection fall_detection_node' | xargs kill; sleep 5);        
(rosnode cleanup; sleep 2);
(xterm -hold -e 'rosrun fall_detection fall_detection_node')&
sleep 2;
read -p "Image feature extracted successfully (y/n): " Feature_ext;
done     
Pcont="y"
Rlaun_fall="y"
Record_data="y"
while [ "$Pcont" = "y" ]; do
read -p "Enter the disturbance force and pushing height: " pdata;
Pinit=$(echo $pdata | cut -d" " -f2)
rosservice call /Push 0 $Pinit 
tdata=$(echo $pdata | sed -r 's/[.]+//g' | sed -r 's/[ ]+/_/g')
export tdata="$tdata"
read -p "Would you like to record the data (y/n): " Record_data;
if [ "$Record_data" = "y" ]; then
(xterm -hold -e 'rostopic echo -p /bigman/fall_data > /home/rajesh/catkin_ws/src/fall_detection/scripts/Oflow_data/falldata_$tdata.rtp')&
sleep 2;
fi
read -p "Apply disturbance (y/n): " text1;
if [ "$text1" = "y" ]; then
rosservice call /Push $pdata
fi
sleep 0.5;
read -p "Stop recording data and save the file (y/n): " Record_data;  
     if [ "$Record_data" = "y" ]; then
        (ps -u rajesh | grep rostopic | tr -d " " | cut -d" " -f1 | cut -d "p" -f1 | tail -n1 | xargs kill; sleep 0.5);
         #ps -u rajesh | grep xterm | tr -d " " | cut -d" " -f1 | cut -d "p" -f1 | tail -n1 | xargs kill
         pgrep -f 'xterm -hold -e rostopic' | xargs kill
     fi
read -p "Relaunch the fall detection node (y/n): " Rlaun_fall;
if [ "$Rlaun_fall" = "y" ]; then
(rosservice call /gazebo/reset_world; sleep 2);
        (rosnode kill /fall_detection_node; sleep 5);
        (pgrep -f 'fall_detection fall_detection_node' | xargs kill; sleep 5);        
(rosnode cleanup; sleep 2);
(rosservice call /gazebo/reset_world; sleep 2);
(rosnode cleanup; sleep 1);
(xterm -hold -e 'rosrun fall_detection fall_detection_node')&
sleep 2;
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
read -p "Image feature extracted successfully (y/n): " Feature_ext;
while [ "$Feature_ext" = "n" ]; do
        (rosnode kill /fall_detection_node; sleep 5);
        (pgrep -f 'fall_detection fall_detection_node' | xargs kill; sleep 5);      
(rosnode cleanup; sleep 1);
(xterm -hold -e 'rosrun fall_detection fall_detection_node')&
sleep 2;
read -p "Image feature extracted successfully (y/n): " Feature_ext;
done    
     fi
read -p "Apply different force (y/n): " Pcont;
#echo "Resetting the model state !"
#(rosservice call /gazebo/reset_world; sleep 2);
done
