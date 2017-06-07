#!/bin/bash
Feature_ext="n"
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
read -p "Outside if loop" text4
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
