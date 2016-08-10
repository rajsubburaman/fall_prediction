#!/bin/sh
(xterm -hold -e roslaunch bigman_gazebo bigman_world.launch)&
echo -n "Update the scenario and start the process (ns) >"
read text1
while [ "$text1" = "ns" ]
do
echo -n "Update the scenario and run (y/n) >"
read text2;
#cat 'pushstruct_test.launch' | grep 'arg name="PusStruc" default="' | #cut -d'"' -f4
(xterm -hold -e 'gz stats') &
(sleep 2; xterm -hold -e 'roslaunch pushstruct_gazebo pushstruct_world.launch')&
(rosservice call /gazebo/reset_world; sleep 5);
echo -n "Start exerting force (y/n) > "
read text3;
(xterm -hold -e '/home/rajesh/catkin_ws/devel/lib/fall_detection/./fall_detection_node') &
echo -n "Pushing Start ? (p/e) > "
read text4
var1=$(cat /home/rajesh/catkin_ws/devel/lib/fall_detection/Fall_PredDetect_data.txt | wc -l)
while [ "$text4" = "p" ]
do    
    echo -n "Exert Pushing force > "
    read text5
    rosservice call /Push $text5
    echo -n "Continue Pushing? (p/e) > "
    read text4    
    var2=$(cat /home/rajesh/catkin_ws/devel/lib/fall_detection/Fall_PredDetect_data.txt | wc -l)
    if [ $var2 -gt $var1 ]
    then
       echo "$var1 $var2"
       var1=$var2
       break
    fi
done
echo -n "Scenario Completed !! ";
echo -n "Update the scenario and start the process (y/n) > "
read text6;
if [ "$text6" = "y" ]
then
(ps -u rajesh | grep roslaunch | tr -d " " | cut -d" " -f1 | cut -d "p" -f1 | tail -n1 | xargs kill; sleep 10);
ps -u rajesh | grep xterm | tr -d " " | cut -d" " -f1 | cut -d "p" -f1 | tail -n3 | xargs kill
rosservice call /gazebo/delete_model '{model_name: pushstruct}'
fi    
echo $text1
done
