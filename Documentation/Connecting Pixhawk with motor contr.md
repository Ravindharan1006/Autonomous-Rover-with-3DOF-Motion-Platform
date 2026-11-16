Connecting Pixhawk with motor controller



1\. Power servo output with the battery

2\. Enable safety switch which unblocks the PWM output signal

3\. Open mavproxy send the RC cmd for PWM signal and watch the servo output either in MissionPlanner or cmd watch SERVO\_OUTPUT\_RAW

4\. change parameter SERVO1\_FUNCTION = 73 (Throttle Left) \& SERVO3\_FUNCTION = 74 (Throttle Right) https://ardupilot.org/rover/docs/rover-motor-and-servo-configuration.html

5\. check the connections and validate each steps

&#x09;

&#x09;1) Speed cmd test (validates the connections, motor controller and the wheel) - [C:\\Users\\iitmd\\Documents\\Autonomous-Rover-with-6DOF-Motion-Platform\\Rover\\Speed\_input\_test\_oct28](C:\\\\Users\\\\iitmd\\\\Documents\\\\Autonomous-Rover-with-6DOF-Motion-Platform\\\\Rover\\\\Speed_input_test_oct28)

&#x09;2) PWM simulate and conversion test (sort the D2 and D9) - [C:\\Users\\iitmd\\Documents\\Autonomous-Rover-with-6DOF-Motion-Platform\\Rover\\PWM\_conversion\_test](C:\\\\Users\\\\iitmd\\\\Documents\\\\Autonomous-Rover-with-6DOF-Motion-Platform\\\\Rover\\\\PWM_conversion_test)

&#x09;3) Pixhawk to Arduino uno PWM test - [C:\\Users\\iitmd\\Documents\\Autonomous-Rover-with-6DOF-Motion-Platform\\Rover\\Pixhawk\_PWM\_test](C:\\\\Users\\\\iitmd\\\\Documents\\\\Autonomous-Rover-with-6DOF-Motion-Platform\\\\Rover\\\\Pixhawk_PWM_test)

&#x09;4) Pixhawk to motor controller test - [C:\\Users\\iitmd\\Documents\\Autonomous-Rover-with-6DOF-Motion-Platform\\Rover\\Pixhawk\_to\_Controller\_PWM](C:\\\\Users\\\\iitmd\\\\Documents\\\\Autonomous-Rover-with-6DOF-Motion-Platform\\\\Rover\\\\Pixhawk_to_Controller_PWM)







Connecting Pixhawk with the motor driver



1\. Power the drover with the battery 

2\. Wire the connection with the appropriate pins according to the Arduino uno code

3\. Connect Pixhawk and Arduino uno with logic converter

4\. Run both basic MAVLink connection code to check the connection

&#x09;

&#x09;Arduino: [C:\\Users\\iitmd\\Documents\\Autonomous-Rover-with-6DOF-Motion-Platform\\Rover\\Pixhawk\_to\_Controller\_PWM](C:\\\\Users\\\\iitmd\\\\Documents\\\\Autonomous-Rover-with-6DOF-Motion-Platform\\\\Rover\\\\Pixhawk_to_Controller_PWM)

&#x09;

&#x09;Pymavlink: [C:\\Users\\iitmd\\Documents\\Autonomous-Rover-with-6DOF-Motion-Platform\\Motion\_Platform\\Pymavlink\\Pixhawk\_connection.py](C:\\\\Users\\\\iitmd\\\\Documents\\\\Autonomous-Rover-with-6DOF-Motion-Platform\\\\Motion_Platform\\\\Pymavlink\\\\Pixhawk_connection.py)

&#x09;

&#x09;	  [C:\\Users\\iitmd\\Documents\\Autonomous-Rover-with-6DOF-Motion-Platform\\Motion\_Platform\\Pymavlink\\Platform\_basic\_command.py](C:\\\\Users\\\\iitmd\\\\Documents\\\\Autonomous-Rover-with-6DOF-Motion-Platform\\\\Motion_Platform\\\\Pymavlink\\\\Platform_basic_command.py)



5\. Run the mavlink controller code 



&#x09;Arduino: [C:\\Users\\iitmd\\Documents\\Autonomous-Rover-with-6DOF-Motion-Platform\\Motion\_Platform\\Arduino\\Platform\_Controller\_MAVLink](C:\\\\Users\\\\iitmd\\\\Documents\\\\Autonomous-Rover-with-6DOF-Motion-Platform\\\\Motion_Platform\\\\Arduino\\\\Platform_Controller_MAVLink)

&#x09;

&#x09;Pymavlink: [C:\\Users\\iitmd\\Documents\\Autonomous-Rover-with-6DOF-Motion-Platform\\Motion\_Platform\\Pymavlink\\Platform\_Controller\_MAVLink.py](C:\\\\Users\\\\iitmd\\\\Documents\\\\Autonomous-Rover-with-6DOF-Motion-Platform\\\\Motion_Platform\\\\Pymavlink\\\\Platform_Controller_MAVLink.py)



