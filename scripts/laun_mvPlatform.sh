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
# Launching fall prediction module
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
        (ps -u rajesh | grep fall_detection | tr -d " " | cut -d" " -f1 | cut -d "p" -f1 | tail -n1 | xargs kill; sleep 0.5);
         ps -u rajesh | grep xterm | tr -d " " | cut -d" " -f1 | cut -d "p" -f1 | tail -n1 | xargs kill
(rosnode cleanup; sleep 1);
(xterm -hold -e 'rosrun fall_detection fall_detection_node')&
sleep 2;
read -p "Image feature extracted successfully (y/n): " Feature_ext;
done     
read -p "Simulation complete, stop the controller: "; text2
