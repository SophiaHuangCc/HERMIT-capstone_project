# 24-25 Robo Capstone Hermit Software Repos

## Architecture 
### Input Parse node
#### Descriptions
- take either joystick or keypad input, update parameter or publish desired moving direction 

#### Output 
- desired location ((x, y), r)

### Trajectory Planning node
#### Description 
- Mainly handle leg tip trajectory planning, such as which leg move to where. 
- Using 2 phase movement: leg movement and weight transfer. 
- Consider robot size and set step length and height. 
- will prepare a button to allow the crab to return to stand still position. 
- there also needs to be buttons handling crab dance or hello motions. 


#### Init 
- read urdf and set inital goal position to (abd, hip, knee) = (0, 0, pi/2) 
- need to prepare a set of init sequence: straight leg -> lift leg -> stand up. 
- may need to consider previous joint angle to prevent the legs suddenly movement

#### output 
 - 100hz 6 xyz point in base_link frame. 

### IK node 
#### Description
- translate 6 tip position to 18 joint angle and publish to joint_states
- may need to consider previous points and see which one is closer. Can use old joint_angle / old joint status as a reference.
- **joint and link name are hard coded**. 

#### Init
- send joint angle of all 0, where the robot is fully streched out. 

#### output 
- joint state with each joint name and status

### Controller node
### Description
- read from joint_states and send command with joint_group_positional_controller 
- may not need for first version 

## Message type
- when isJointState set to true, (x, y, z) -> (abd, hip, knee)


## potential compiling issues 
#### custom message can't compile, aka cant find message header: 
[link](https://robotics.stackexchange.com/questions/23171/creating-a-custom-msg-in-ros2)

#### vscode squiggly line 
add `--cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON` to `colcon build` and add `"compileCommands": "${workspaceFolder}/build/compile_commands.json"` to `c_cpp_properties.json`

#### Can't find node in node list 
`ros2 daemon stop && ros2 daemon start`