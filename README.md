# Multi-sensor based Fall Prediction
A human inspired fall prediction method that fuses multiple sensor modules such as IMU, joint encoders, foot pressure sensors, and vision to predict the imminent
fall over of humanoids across various terrains has been proposed here.

## Fall Prediction Principle
The basic prediction principle has been inspired by the human balance sensory systems. Accordingly, the fusion of multiple sensors such as inertial measurement 
unit and gyroscope (IMU), foot pressure sensor (FPS), joint encoders, and stereo vision sensor, which are equivalent to the human’s vestibular, proprioception, and 
vision systems are considered. For the prediction process, we first define a set of feature-based fall indicator variables (FIVs) from the different sensors, 
introduce prediction window parameters, and the thresholds for the FIVs are extracted using those parameters for four major disturbance scenarios. Further, an 
online threshold interpolation technique and an impulse adaptive counter limit are proposed to manage more generic disturbances. Finally, an instantaneous integer 
value is computed for each FIVs using their respective thresholds and the cumulative sum of them are normalized to predict the fall over by setting a suitable 
value as the critical limit. To determine the best combination and the usefulness of multiple sensors, the prediction performance is evaluated on four different 
types of terrains, in three unique combinations: first, each feature individually with their respective FIVs; second, an intuitive performance-based (PF); and 
finally, Kalman filter based (KF) techniques, which involve the usage of multiple features.

## Folders and Files
* src/
     - dataFilter.cpp - defines a filter class with different filter implementations such as median, hampel, sliding window median, and hampel.
     - fall_detection_mod.cpp - defines fall detection class with various member functions to collect data from different sensors, filter them, generate different 
                                features, and fuse them using Kalman filter to predict fall over instantaneously.
     - fall_detection_node.cpp - creates a ros node for fall detection which creates a pointer for robot model, fall detection object and instantiates them. This 
                                 is the main class where in different member functions of the fall detection object are called to predict fall overs.
     - KalmanFilter.cpp - defines a Kalman filter class and declares its various member functions to fuse the different fall indicator variables extracted from 
                          various sensor modules and outputs the fall indicator value. The Kalman filter object is instantiated by the fall detection class.
     - Robot_Model.cpp - member functions of the robot model class are declared in this file. This class is used to carry out various model based kinematic and 
                         dynamic computations using the RBDL library.
     - fp_noise_param.txt - text file which contains the standard deviation of the different features obtained from various sensors.
     - max_Tlimit_xxxx.txt - contains maximum thresholds of fall indicator variables for different scenarios.
     - min_Tlimit_xxxx.txt - contains maximum thresholds of fall indicator variables for different scenarios.
* msg/ 
     - *.msg - includes custom ros message files for ros publishers and subscribers.
* srv/
     - *.srv - includes custom ros service files.
* include/
     - *.h - includes all the header files for the various class objects in src folder.
* launch/
     - fall_detection.launch - ros launch file to start the fall detection ros node in the ros server.
* scripts/
     - falldata*.rtp - various features extracted from different sensors and the fall detection results published over ros messages are stored in .rtp format
                       to process them further.
     - Scenario*/ - contains the fall detection simulation results collected in .rtp format for different pushing scenarios.
     - laun.sh - bash script that allows the user to control the fall detection simulations interactively via terminal. This script in particular allows the user
                 to control the following things:
                 
                  1. launch the simulator in pause mode with the chosen humanoid model.                 
                  2. load the pushing structure in gazebo and start a ros node that can control the disturbance magnitude and location.
                  3. launch the fall detection ros node with the options to close and relaunch it whenever required. 
                  4. check for features extraction and tracking.
                  5. choose the scenario for applying different disturbances.
                  6. record the fall detection data published over ros messages in .rtp format for further processing.
                  
     - laun2.sh - bash script that allows the user to carry out the following things:
                  
                  1. launch a simulation session on gazebo with the chosen humanoid.
                  2. load the custom made pushing mechanism at per the user chosen scenario.
                  3. get the desired pushing force and the location at which it has to be exerted as user inputs.
                  4. execute a range of pushing force iteratively and collect fall detection for each scenario automatically. 
                  
* bigman.urdf - urdf file of the humanoid model (WALK-MAN humanoid is used here).
     
       