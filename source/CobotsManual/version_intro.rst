Version V4.0.3
-----------------

Date: 2026-12-29

- **Optimized Power-on DO Output Logic**: 
    Path: Initial Settings -> Basic -> I/O.

    Description: 1. Optimize DO output logic; 2. Works with adapted firmware;

- **Added WebApp Support for Dynamic Welding Current and Voltage Adjustment**: 
    Path: Initial Settings -> Peripherals -> Welder.

    Description: Manually modify welding current and voltage parameters in real time;

- **Added Segment Welding Support for Circular Arc Paths**: 
    Path: Teach Program -> Program Programming.

    Description: Segment welding capability extended from straight-line paths to circular arc paths;

- **Added Laser Seam Tracking Linear Weaving Function**: 
    Path: Teach Program -> Program Programming.

    Description: Supports synchronous operation of real-time linear laser tracking and linear weaving;

- **Added Azimuth and Tilt Angle Configuration for Circular Arc Weaving**: 
    Path: Teach Program -> Program Programming.

    Description: Under circular arc paths, triangular wave and sine wave weaving types support setting azimuth and tilt angle parameters;

- **Added Open FR Robot Grinding Peripheral SDK Function Interfaces**: 

    Description: Added grinding peripheral SDK function interfaces;

- **Added Loading/Unloading Cap Software Plugin Package v1.3.0**: 
    Path: Auxiliary Application -> tendingCap Plugin.

    Description: 1. Matrix movement commands now support single row/column mode and offset setting; 2. Added robot 3D Virtual Interface function; 3. Added camera vision offset correction function;

- **Added Support for Three-Position Enabling Button Box**: 
    Path: Initial Settings -> Safety.

    Description: The new button box features a three-position enabling button, start/stop button, point recording button, drag button, IP reset button and manual/auto switch button;

Version V4.0.2
-----------------

Date: 2026-11-27

- **Optimized Background Program Function**: 
    Path: Teach Program -> Program Programming -> Background Program.

    Description: 1. Restoring the robot to factory settings requires entering the safety password; if the password is entered incorrectly, the robot refuses to perform the factory reset; 2. CE-certified robots retain the original CE configuration parameters when restoring to factory settings;

- **Optimized Backup Package Import Function**: 
    Path: Auxiliary Application -> Tool Application -> Data Backup.

    Description: 1. When importing a data backup package, the robot can choose whether to overwrite safety parameters; 2. When a CE-certified robot imports safety configuration parameters from a data backup package, the configuration items mandatorily required by CE certification are skipped;

- **Optimized WebApp FRCap**: 
    Path: System Settings -> Plugin Configuration.

    Description: 1. Resolved the issue of redundant paths in the frcap-template compressed package; 2. A plugin can be set as the main page, so that accessing via a browser directly enters the plugin page; 3. The plugin import function supports upgrading an existing plugin with the same name and restricts illegal characters in the name; 4. CNC loading/unloading integrated Cap software encryption and implemented the plugin License function;

- **Added End 485 Vacuum Suction Cup Function**: 
    Path: Initial Settings -> Peripherals -> Suction Cup.

    Description: 1. Added an independent Web control interface for the end 485 suction cup; 2. The interface supports the generation of suction cup control commands while retaining the original open protocol interaction capability;

- **Added CI Configuration Safe Dual-Channel Three-Position Enabling Function**: 
    Path: Initial Settings -> Safety.

    Description: The page can configure a three-position enabling button via CI to control the robot's enabling and disabling;

- **Added Teach Pendant Three-Position Enabling Switch Button**: 
    Path: System Settings -> General Settings -> Teach Pendant.

    Description: The page can configure a three-position enabling button via the teach pendant to control the robot's enabling and disabling.

- **Added Miller Welder Adaptation Function**: 
    Path: Initial Settings -> Peripherals -> Welder.

    Description: Added welder type/manufacturer on the web side.

- **Added Spanish Language Pack**: 

    Description: Added Spanish language switching.
    
- **Added Grinding Product Process Package Interface Function**: 
    Path: Initial Settings -> Peripherals -> Grinding.

    Description: Adapted to Schnell and FAIR self-developed devices.

Version V4.0.1
-----------------

Date: 2026-10-27

- **Optimized background program function**: 
    Path: Teaching Program -> Program Programming -> Background Program.

    Description: 1. Background programs support socket communication, board bus communication, and extended IO interaction; 2. Background programs support the printmsg function; 3. Added DO output configuration for robot in-position.

- **Optimized physical speed display for Lin\Arc\Circle**: 

    Description: In the lin, arc, and circle command speed interfaces, corresponding command modification interfaces, and smarttool configuration interface, added unit conversion to display the current physical speed (cm/min).

- **Optimized Servo commands**: 
    Path: Teaching Program -> Program Programming -> Servo Motion Command.

    Description: 1. Global filtering settings enable adjustable filtering time during servoj (including servocart) motion; 2. Filtering and position gain parameters of servoj and servocart commands are open and adjustable.

- **Optimized gripper status query function**: 
    Path: Teaching Program -> Program Programming -> Gripper Command.

    Description: 1. The web interface adds a status monitoring switch for adapted gripper status; 2. Expanded the motion status of adapted grippers, adding detection of gripping object and object dropped status, supporting command query.

- **Added board function**: 

    Description: Added board FieldBusSlaveWaitDI and FieldBusSlaveWaitAI wait timeout main/sub fault code reporting function.

- **Added single-step running debugging function**: 
    Path: Teaching Program -> Program Programming -> Single-Step Debugging.

    Description: Program teaching lua programs support single-step debugging running in manual mode, and breakpoints can be added for debugging.

- **Added configurable safety stop signal pause/resume strategy function**: 
    Path: Initial Settings -> Safety -> Safety Stop.

    Description: Added configurable pause/resume strategy, allowing independent selection of manual or automatic resume running.

- **Added PLC automated complete machine factory function**: 
    Path: Auxiliary Application -> Tool Application -> Data Backup; Initial Settings -> Safety -> Network Security.

    Description: 1. Backup package upload; 2. Query full parameter upgrade progress; 3. Added restore factory settings, WebApp language settings, SN code settings, and button box status acquisition commands; 4. PLC acquires 1ms robot status; 5. DHCP and NTP enable configuration (LA version only), 8082 port enable configuration.

Version V4.0.0
-----------------

Date: 2026-09-23

- **Optimized speed reduction mode**: 

    Description: Optimized the global speed after exiting reduction mode.

- **Optimized Hilscher board remote mode communication**: 
    Path: Remote Mode -> Firmware Upgrade.

    Description: Improved communication real-time performance and stability.

- **Optimized current loop load identification issue**: 
    Path: Initial Settings -> Load -> Identification Motion.

    Description: The load identification for large models is hidden. The function for small models (FR3-FR16 and corresponding models) works normally. The standard load identification deviation for small models is about 30%.

- **Added real-time speed adjustment function based on physical speed during welding**: 

    Description: Real-time adjustment of the robot motion speed.

- **Added WebApp program file opening and tool model interaction function + welding JOB extension function**: 
    Path: Teaching Program -> Force Control Instruction.

    Description: 1. Open program function files are sorted by A-Z or time for easy searching; 2. Tool models are bound to tools for associated loading; 3. CO is extended from 3 JOB signal functions to 8, supporting 256 processes; 4. Welder UDP communication adds JOB process number configuration.

- **Added current loop drag lock model adaptation**: 
    Path: Auxiliary Application -> Tool Application -> Drag Lock.

    Description: Extended to four new models: FR20, FR30, FR3WML, FR3WMS.

- **Added network security function**: 
    Path: Initial Settings -> Safety -> Network Security.

    Description: 1. When accessing webApp via browser, the communication protocol automatically switches to HTTPS; 2. Client adds command protocol certificate function; 3. Integrity verification is added at software startup.

- **Added safety log export function**: 
    Path: Initial Settings -> Safety -> Safety Log.

    Description: Added safety log export and delete functions.

Version V3.9.9
-----------------

Date: 2026-09-01

- **Optimized force-controlled assembly process package**:
    Path: Teach Program -> Force Control Commands.

    Description: Improved process usability and reliability.

- **Optimized IGH master station dynamic slave configuration**:

    Description: Improved multi-model compatibility and maintenance convenience.

- **Added multi-model joint impedance drag function extension**:
    Path: Auxiliary Apps -> Drag Lock.

    Description: Added drag function support for FR3-WML, FR3-WMS, FR3-C, and FR5-C models.

- **Added safety configuration verification function**:
    Path: Initial Setup -> Safety.

    Description: Safety page refactoring, safety configuration password verification, configuration legality verification, and safety report PDF generation.

- **Added complete adaptation for Kaiwei six-axis force sensor**:
    Path: Initial Setup -> Peripherals -> Force Sensor.

    Description: Added KWL force sensor adaptation.

- **Added laser scanning replay support with weaving function**:
    Path: Program Programming -> Laser Recording -> Laser Tracking Replay Command.

    Description: Improved laser welding process adaptability and weld quality.

- **Added IGH protocol stack physical link health diagnosis**:

    Description: Added read function and interface display for rapid bus issue localization.

Version V3.9.8
-----------------

Date: 2026-07-27

- **Optimized conveyor belt tracking motion**:
    Path: Teach Program -> Conveyor Commands.

    Description: 1. Optimized IO trigger point and program initial point settings; 2. Optimized multiple triggering of IO signals during motion.

- **Optimized web loading for large LUA programs and subroutines**:
    Path: Teach Program -> Import Program.

    Description: Upload large LUA program files (over 50MB) for loading and execution.

- **Optimized setting/getting robot tool, workpiece coordinate systems, and load commands**:
    Path: Initial Setup -> Tools, Workpiece Coordinate Systems, Load.

    Description: Coordinate systems and load parameters can be normally set and retrieved via port 8080 command interface, SDK, and WebApp.

- **Added SmartTool related features**:
    Path: Initial Setup -> Peripherals -> Welding Handle.

    Description: 1. Reset IO button memory after clearing or creating a new program; 2. Added process number selection for the 3 arc start-related instruction generations, and removed the timeout limit for arc start; 3. Added global point clear function with sequence number reset after clearing; 4. Removed the restriction on repeated configuration of PTP, LIN, and ARC.

- **Added support for five-finger dexterous hand**:
    Path: Initial Setup -> Peripherals -> Dexterous Hand.

    Description: Added end-effector Lua adapter for five-finger dexterous hand.

- **Added FR3-WML joint impedance drag adaptation**:
    Path: Auxiliary Apps -> Tool Applications -> Drag Lock.

    Description: Adjusted six-axis force and joint impedance hybrid drag parameters for FR3-WML to enable drag functionality.

Version V3.9.7
-----------------

Date: 2026-06-25

- **Optimized Japanese language pack for the software**:

    Description: Optimized the translation content of the Japanese language pack.

- **Optimized path parameters for robot LUA programs**:

    Description: File input now only requires the name; the path is no longer needed.

- **Optimized the weaving function for new spline linear-arc transitions**:
    Path: Auxiliary Apps -> Process Package -> Welding Expert Library -> New Spline Weave Welding.

    Description: Adapted the weaving function for the new spline linear-arc transition feature.

- **Optimized the joint soft limit protection function**:
    Path: Initial Setup -> Basic -> Joints -> Soft Limits.

    Description: Optimized the stiffness and damping coefficients for each joint's soft limits.

- **Added print function for robot LUA programs**:
    Path: Teach Pendant Program -> Print Function.

    Description: Enables real-time viewing of custom print information from LUA programs.

- **Added end-effector Lua adapter for three-finger dexterous hand**:
    Path: Initial Setup -> Peripherals -> Suction Cup.

    Description: 1. Added adapter for end-effector suction cup and dexterous hand; 2. Optimized the existing end-effector Lua open protocol.

- **Added gripper drop detection error reporting function**:
    Path: Initial Setup -> Peripherals -> Gripper.

    Description: Added error reporting for workpiece drop from gripper; motion stops after the error is reported.

- **Added 24V short-circuit protection trigger feedback function for the wide-voltage control box DO module**:

    Description: Added short-circuit protection and error prompt.

Version V3.9.6
-----------------

Date: 2026-05-26

- **Optimized Matrix Movement Function**: 
    Path: Auxiliary Application -> Process Package -> Matrix Movement.
  
    Description: Optimized the matrix movement instruction set function.

- **Optimized DI Deceleration Function**: 
    Path: Initial Settings -> Basic -> I/O Settings.
  
    Description: 1. When DI signal is triggered, the speed adjustment process is smooth without impact or stuttering; 2. The robot end path remains unchanged before and after speed adjustment; 3. No error or pause when DI triggers speed adjustment; 4. Immediate execution without error when DI triggers stop.

- **Added Robot Laser Welder Communication Adaptation Function**: 
    Path: Initial Settings -> Peripherals -> Welding Machine.
  
    Description: 1. WebAPP adds laser welder related settings, debugging, and Lua program generation instructions; 2. Added laser welder related parameters; 3. PLC develops adaptation programs.
    
- **Added FRJ-PCIeN-EIP/CC/PN-RJ-V10 Board EIP/CClink-IE Protocol Adaptation**: 
    Path: Initial Settings -> Peripherals -> Board Communication.
  
    Description: 1. Supports configurable communication cycle; 2. Supports obtaining bus connection status; 3. Compatible with EIP and CC protocols.

Version V3.9.5
-----------------

Date: 2026-04-24

- **Optimized Controller Functions**: 
    Path: General Settings -> Network Settings; Teaching Program -> Program Programming.
  
    Description: 1. Added validation error when ETH0 and ETH1 are configured with the same IP address; 2. Optimized the color display of the currently running line number in the program.

- **Optimized FR30 Speed**: 
  
    Description: Improved operating speed.

- **Optimized Arc Swing Function**: 
    Path: Teaching Program -> Program Programming -> Arc Instruction.
  
    Description: Enables swing motion.

- **Optimized SetTrajectoryJSpeed Debugging for Smooth Operation**: 
  
    Description: During command speed adjustment, the robot speed does not drop to zero when switching speeds.

- **Optimized Lua Program Instruction Editing Mode Operation in Program Programming Module**: 
    Path: Teaching Program -> Program Programming.
  
    Description: Optimized so that instruction content can be accurately matched and displayed.

- **Added FRJ-PCIeN-EC-RJ-V20 Board Protocol Adaptation (PN/Ecat/EIP/cclink)**: 
    Path: Initial Settings -> Peripherals -> Board Communication.
  
    Description: 1. Supports online firmware upgrade/acquisition; 2. Supports configurable communication cycle; 3. Supports obtaining bus connection status.

- **Added Controller Instructions**: 
    Path: Teaching Program -> Program Programming; Initial Settings -> Safety -> Safety Stop.
  
    Description: 1. Added workpiece coordinate system offset type option to motion instructions; 2. Added safety stop function; 3. Added DO and AO read instructions for control box, end-effector, and extended I/O.

- **Added DO Signal Configuration Function After Control Box Emergency Stop**: 
    Path: Initial Settings -> Basic -> DO.
  
    Description: Added DO signal configuration function after control box emergency stop.

- **Added Portuguese Software Version Language Pack Adaptation**: 
  
    Description: Added Portuguese language switching.
    
Version V3.9.4
-----------------

Date: 2026-04-08

- **Optimized Robot Trajectory Teaching and Replay TPD Function**: 
    Path: Teaching Program -> Program Programming -> TPD Instruction.
  
    Description: 1. Automatically generate initial point Lua instructions 2. Fool-proof design for the start button.

- **Optimized Webapp Data Backup Function**: 
  
    Description: Improved and optimized the data backup function.

- **Optimized FR3WML Soft Limits and Packaging Posture**: 
  
    Description: Set the soft limit range for joint 3 to ±163°.

- **Optimized DH Full Parameter Compensation Function and Rapid Verification**: 
  
    Description: Compensated the full parameter model.
 
- **Added PTP Motion Impedance Control Function**: 
  
    Description: Improved safety during human-robot interaction.

- **Added Communication Protocol Function for Moxibustion Head End-Effector Device**: 
    Path: Initial Settings -> Peripherals -> End-Effector Transparent Transmission.
  
    Description: Added new end-effector device communication protocol adaptation.

- **Added German Software Version Language Pack Adaptation**: 
  
    Description: Added German language switching.

- **Added Safety Speed Setting to Take Effect on Servo Motion Instructions**: 
    Path: Initial Settings -> Safety -> Safety Speed.
  
    Description: Added safety strategy option to stop and report error with disable after overspeed.

- **Added LA Adaptation for TP-LINK AX3000 Wireless Router**: 
  
    Description: Resolved the issue of being unable to directly access the webApp wirelessly after power failure and restart.
    
- **Added Fixed-Point Swing Function**: 
    Path: Teaching Program -> Program Programming -> Weave Instruction.
  
    Description: Perform fixed-point swing function in conjunction with an external laser sensor.

Version V3.9.3
-----------------

Date: 2026-02-11

- **Optimized SmartTool Motion Command Speed Settings**:
    Path: Initial Setup -> Peripherals -> Welding Handle.
  
    Description: The speed setting range for PTP, LIN, and ARC commands has been adjusted to 0-100% (the original speed setting upper limit was 30%).

- **Optimized Force Sensorless External Force Observation and Improved Drag Experience**:
    Path: Auxiliary Applications -> Tool Applications -> Drag Lock.
  
    Description: Improved external force observation accuracy to ±0.5N.

- **Optimized Modbus TCP Master Reconnection Mechanism**:
    Path: Teach Program -> Program Programming -> Modbus TCP.
  
    Description: Added pause logic.

- **Added Extended Axis Debugging Command Function**:
    Path: Initial Setup -> Peripherals -> Extended Axis.
  
    Description: Implemented robot inverse kinematics solution in the extended axis coordinate system and ServoCart servo motion with extended axes.

- **Added Pause/Resume DO Reset State Configurable Function**:
    Path: Initial Setup -> Peripherals -> Welding Handle.
  
    Description: Option to choose whether the DO output state after resuming motion is consistent with the state before pause.
    
Version V3.9.2
-----------------

Date: 2026-01-26

- **Optimized Joint Torque Sensor Position Loop Drag Teaching**:
    Path: Auxiliary Applications -> Tool Applications -> Drag Lock.
  
    Description: Resolved insufficient point alignment accuracy within 2 seconds during joint-to-joint dragging.

- **Optimized Extended Board Card**:
  
    Description: Optimized the extended DO data synchronization mechanism.

- **Optimized Arc Tracking Function**:
    Path: Initial Settings -> Peripherals -> Welding Machine.
  
    Description: Added real-time welding current acquisition via the peripheral open protocol ModbusTCP.

- **Optimized Controller and Physical Teach Pendant IP Reset Function**:
    Path: System Settings -> Network.
  
    Description: ① Added a "Reset Controller IP" function in webrecovery, requiring secondary confirmation; ② Added an IP reset function to the physical teach pendant; ③ Added the ability for the physical teach pendant to reset its own IP via physical buttons when not connected. The teach pendant IP is 192.168.58.77.

- **Added New FR3C Robot Configuration**:
  
    Description: Joint operating range is consistent with the FR3 series, upper and lower arms are consistent with WMS, rated load is 3kg.

- **Added Cube Interference Function**:
    Path: Initial Settings -> Safety -> Interference Zone -> Cube Interference.
  
    Description: Implemented simultaneous interference checking for at least 4 cubes and configurable CO output corresponding to interference signals.

- **Added Slave_interpret Module Function Extension (PROFINET Protocol) and Web Full IO Display Function**:
    Path: Initial Settings -> Peripherals -> Board Communication -> Board Upgrade.
  
    Description: Added Jiyuan board EtherCAT firmware upgrade, PLC communication detection, configurable cycle, and Web full IO display function (PROFINET protocol).

- **Added Smarttool Open Protocol Functions**:
    Path: Initial Settings -> Peripherals -> Welding Handle.
  
    Description: ① Added program creation parsing and detection signal processing based on the open protocol, and added anti-misoperation function to the "Undo, Delete" keys. ② Added automatic generation function for smarttool open protocol key configuration.

- **Added QX and LA Software Version Backup Package Compatibility**:
    Path: Auxiliary Applications -> Tool Applications -> Data Backup.
  
    Description: ① QX supports and can fully import LA backup packages, LA supports and can fully import QX backup packages; ② Compatible with backup packages from version v3.8.7 onwards.

- **Added Configurable Parameters for End CI and Controller CI**:
    Path: Initial Settings -> Basic -> I/O Settings -> DI.
  
    Description: Enables configurable motion interruption for End CI and synchronization of some configurable controller CI functions to End CI.

- **Added Robot Laser Data Servo Tracking Function**:
    Path: Initial Settings -> Peripherals -> Line Laser Sensor.
  
    Description: Enables the robot to directly track using laser sensor data.

- **Added Teach Pendant Configuration Function**:
  
    Description: ① The F1-F4 keys on the teach pendant support configuring custom functions via the WEB interface; ② Key switching to custom mode can be configured as drag mode.

Version V3.9.1
-----------------

Date: 2025-12-30

- **Robot Background Logging of Fault and Alarm Events Function**: 
  
    Description: Capable of logging fault and alarm information during user interface logouts, viewable after re-login.

- **PTP and LIN Commands Add Current Position Relative Motion Function, WebApp Adds ServoJ Command Addition Function**: 
    Path: Teach Program -> Program Programming -> PTP/LIN Commands.
  
    Description: Solves the issue of complex command operations when the robotic arm lacks taught points but requires offset based on the current position. A single command input achieves the motion.

- **End-effector Lua Open Protocol Debug Switch and Syntax Verification Function**: 
    Path: Initial Setup -> Peripherals -> Gripper, Force Sensor, Welding Handle.
  
    Description: The controller's integrated system has now adapted to end-effector protocols (gripper, force sensor, welding handle). This optimization allows direct selection and application to the end-effector within the webAPP. The webServer now includes Lua syntax verification for protocols, reporting errors directly if verification fails. The webAPP adds an Lua open protocol debug switch, which, when enabled during debugging, runs the end-effector Lua while suppressing sensor communication timeout errors.

- **FRCap Palletizing Scenario Function Optimization**: 
    Path: Auxiliary Applications -> Process Package -> Palletizing.
  
    Description: Palletizing now supports two pick points. After materials arrive on two conveyor lines, the robot sequentially picks materials from the pick points on the two lines and places them onto two corresponding pallets.

- **Physical Teach Pendant Function Optimization**: 
    Path: System Settings -> General Settings -> Network
  
    Description: Previously, users had to switch to the webAPP first before accessing their host computer interface when using the teach pendant, which was cumbersome. After optimization, by rotating the physical key switch without logging into the teach interface, the robot can switch between manual/auto modes.

- **Collision Function Optimization**: 
    Path: Initial Setup -> Basic -> Joint -> Collision Level -> False Alarm Detection.
  
    Description: When the collision level is set to 1, the robot can run at any speed without false alarms due to high speed. Errors and stops occur only upon actual collision or squeezing.
    
- **Photoelectric Sensor TCP Calibration Function**:
    Path: Initial Setup -> Basic -> Tool Coordinates -> Photoelectric Auto Calibration.
  
    Description: Supports automatic calibration for straight shank welding torches and bent shank welding torches;

Version V3.9.0
-----------------

Date: 2025-11-27

- **DARU DFC Force Control Polishing Head Application**:
    Path: Initial Setup -> Peripherals -> Polishing -> DARU DFC Force Control Polishing Head.

    Description: The software component for the DFC intelligent flexible polishing force control peripheral has been adapted and tested, meeting the adaptation requirements of the DFC polishing system.

- **Parameter Calibration of Joint Torque Sensor on the Complete Machine**:
    Path: Auxiliary Applications -> Tool Applications -> Drag Lock -> Joint Torque Sensor Whole Machine Drag.

    Description: Run a predetermined trajectory to complete parameter calibration for the joint torque sensor's sensitivity, linearity, hysteresis error, and repeatability accuracy.

- **New Joint Torque Sensor-Based Guided Drag Teaching Function to Avoid Overshoot**:
    Path: Auxiliary Applications -> Tool Applications -> Drag Lock -> Joint Torque Sensor Whole Machine Drag.

    Description: Mitigates drag overshoot phenomena in the current loop. After enabling this function, drag-to-point operations can be performed conveniently.

- **Intersecting Line Welding Function**:
    Path: Teach Program -> Program Programming -> Intersecting Line Instruction.

    Description: Record 6 taught points on the cross-sections of the main pipe and branch pipe respectively, input parameters such as motion direction, speed, acceleration, and offset values. The robot can then generate the intersecting line trajectory formed by the intersection of the two circular pipes and perform welding.

- **Modbus Wait for Analog Input Setting Adds Equal Judgment Function**:
    Path: Teach Program -> Program Programming -> Modbus Instruction.

    Description: Added equal judgment for the slave station wait for analog input wait status.

- **Teach Point One-Click Update & LIN Single Point Execution Function**:
    Path: Teach Program -> Teach Points -> Teach Management.

    Description: On the teach point interface, update the current robot pose to the corresponding point via the robot body operation bar, with the option to sync the teach program. Added LIN single point execution method.

- **Optimized Point Recording Function in Point Table Mode**:
    Path: Teach Program -> Teach Points -> Teach Management.

    Description: Re-recording points in point table mode can synchronously update the Lua program. Optimized to resolve occasional overspeed in PTP reduction mode and occasional motion stop after arrival in LIN speed adjustment mode.

- **User Configuration File**:
    Description: Optimized handling of robot user configuration file loading failures. Added automatic restart backup configuration file and rollback backup configuration file functions.

- **Web Interface Version**:
    Description: Web interface version updated to 2.0, featuring updated and optimized software operation interface.

- **New V6.5 Robot Models**:
    Description: Through hardware (such as reducers) and algorithm optimizations, robot vibration is reduced and trajectory accuracy is improved. Added FR3, FR5, FR10, FR16, FR20 robot models.

- **New FR5C Robot Model Configuration**:
    Description: The LA version software adds FR5C robot model configuration functionality.

Version V3.8.7
-----------------

Date: 2025-10-21

- **Linear Rack Guideway Robot Collision Detection Function**:
    Path: Initial Setup -> Basic -> Joints -> Collision Level -> Linear Rack Guideway Robot Collision Detection.

    Description: Enables the guideway to perform an emergency stop upon collision during movement, thereby enhancing operational safety.

- **New Actual Physical Speed Setting Function for New Helix**:
    Path: Teach Program -> Program Programming -> New Helix N-Spiral Command.

    Description: Ensures the constant velocity segment of the robot end-effector's linear speed matches the set value.

- **Safety Stop Recovery Optional Auto Enable Function**:
    Path: Initial Setup -> Safety -> Emergency Stop.

    Description: Added configuration for enable strategy after Category 1b emergency stop reset.

- **Force Sensor Loaded Zeroing and Open Posture Compliance Admittance Parameters**:
    Path: Initial Setup -> Basic -> Load, Teach Program -> Program Programming -> F/T Control Command.

    Description: Added open posture compliance admittance parameters.

- **New Laser Tracking Function for Arcs and Full Circles**:

    Description: Enables real-time laser tracking functionality for arcs and full circles, with posture following changes during motion, allowing laser scanning reproduction for arcs and full circles.

- **Button Box Function**:

    Description: Optimized the Button Box Version 1.0 reset IP function.

Version V3.8.6
-----------------

Date: 2025-09-19

- **New Robot Impedance Control Function**:
    Path: Teach Program -> Program Programming -> F/T Command.

    Description: Through real-time detection of external forces, the robot actively complies with the external force and deviates from the motion trajectory when the set threshold is reached. It returns to the motion trajectory when the external force drops below the threshold, enabling better human-robot interaction.

- **New Torque Detection Function Before Dragging**:
    Path: Initial Setup -> Basic -> Collision Level.

    Description: Before entering drag mode, the difference between the torque command and feedback for each joint is calculated. If the load or installation method is incorrectly configured, causing the difference to exceed the threshold, entry into drag mode is prevented to avoid robot失控.

- **New Custom Oscillation Welding Function**:
    Path: Teach Program -> Program Programming -> Weave Command.

    Description: Users can design their own oscillation welding patterns to execute oscillation welding.

- **ModbusTCP**:
    Path: Teach Program -> Program Programming -> ModbusTCP.

    Description: Optimized the ModbusTCP master station timeout detection function.

- **Pneumatic Suction Cup**:
    Path: Initial Setup -> Peripherals -> Array Suction Cup.

    Description: Optimized the web page adaptation function for pneumatic suction cups.

- **Wire Feeding Search Position Fault Error**:

    Description: Optimized WebAPP wire feeding search position fault error reporting, which can be reset.

- **Configurable IO Function**:

    Description: Added configurable IO function for FR3C-FR3MT. Configurable inputs are CI0-CI4, and configurable outputs are CO0-CO4.

Version V3.8.5
-----------------

Date: 2025-08-19

- **Socket Network Debugging**:
    Path: Teach Program -> Program Programming -> Socket Network Debugging.

    Description: Allows adding, configuring, and deleting socket connection configurations, supporting up to 4 socket connections. Command modules can generate teach programming for opening connections, closing connections, sending data, and receiving data.

- **CAD to G-code to Robot Trajectory Planning Function**:
    Path: Auxiliary Applications -> Tool Applications -> G-code Conversion.

    Description: Generate G-code files for machining trajectories like lines, arcs, circles, and splines in CAM software such as Solidworks and FUSION360, then import the G-code files into the Web端.

- **Added Actual Physical Speed Function for Linear, Arc, and Full Circle Motion Commands**:
    Path: Teach Program -> Program Programming, Initial Setup -> Peripherals -> Welding Handle.

    Description: Allows direct definition of the actual running physical speed for the current motion command.

- **Optimized PTP Speed Adjustment Function**:

    Description: Ensures a smooth speed adjustment process and reduces speed fluctuations at the衔接 points of speed adjustments.

- **Robot Model Configuration**:

    Description: Added FR30L robot model configuration option.

- **Control Box Adaptation**:

    Description: Added control box adaptation for ETMP03E board (EtherCAT protocol).

Version V3.8.4.1
-----------------

Date: 2025-07-30

- **Control Box Adaptation for Ethernet Pass-Through Module and Suction Cup/Gripper Control Function**:
    Path: Initial Setup -> Peripherals -> Array Suction Cup.

    Description: Enables control of array suction cups (up to 20) via an Ethernet to 485 pass-through module, based on the page and peripheral open protocol.

- **Robot Look-ahead Trajectory Planning (Constant Velocity Look-ahead)**:
    Path: Teach Program -> Program Programming, Graphical Programming, Node Diagram Programming.

    Description: Added a constant velocity switch option. When enabled, the robot performs look-ahead motion at constant velocity.

- **Optimized Control Box Slave Mode Function**:
    Path: Initial Setup -> Peripherals -> Board Communication, Remote Mode.

    Description: Added control box adaptation for Ji Yuan ETMP03E board (EtherCAT protocol).

- **Laser Search Position Point Acquisition Function**:
    Path: Initial Setup -> Peripherals -> Line Laser Sensor.

    Description: After successful laser seam search, the position data stored in "seamPos" can be obtained using SDK or TCP protocol commands.

- **FR5 and FR10 Speed Opening Function**:

    Description: Increased FR5 linear speed from 1.0m/s to 1.7m/s; increased FR10 linear speed from 1.5m/s to 2.0m/s.

- **Robot Model Configuration**:

    Description: Added FR5-WML long-reach robot model configuration option.

- **Optimized Software Upgrade**:

    Description: Shortened upgrade time, compatible with downgrading from high versions to any lower version (3.7.6-3.8.4).

- **Optimized Factory Reset**:

    Description: Factory reset preserves robot model, stiffness, dynamics settings, button box version, etc.

Version V3.8.4
-----------------

Date: 2025-07-18

- **Implementation of Extension Axis Blending Smoothing Function**:
    Path: Teach Program -> Program Programming, Graphical Programming, Node Diagram Programming.

    Description: Achieves smooth motion between extension axis commands, improving work efficiency.

- **Optimized Control Box Slave Mode Function**:
    Path: Initial Setup -> Peripherals -> Board Communication, Remote Mode.

    Description: Added board IP configuration, interface LUA command issuance, and added self-start function for the controller slave protocol in remote mode.

- **Control Box N2L Board QX Adaptation (EtherCAT)**:
    Description: FaRo Industrial real-time bus communication board, miniPCIe board, supporting EtherCAT protocol communication.

- **Robot JOG Motion**:
    Description: Added robot JOG motion CO status output function.

Version V3.8.3
-----------------

Date: 2025-06-27

- **Control Box Slave Mode Function**:
    Path: Initial Setup -> Peripherals -> Board Communication.

    Description: Added board communication module configuration in the robot peripherals interface, enabling interaction with the robot slave station via EIP, CClink, PN protocols based on domestic expansion boards.

- **Added Collision Detection Function for Force Sensor Assisted Dragging in Manual Mode**:
    Path: Auxiliary Applications -> Tool Applications -> Drag Lock -> Force Sensor Assisted Lock.

    Description: When the force sensor assisted dragging function is enabled and the robot is in manual mode, the collision detection function is also triggered to avoid damage to the end equipment.

- **Added T-shaped Velocity Profile Trajectory Planning + Blending Smoothing Function**:
    Path: Teach Program -> Program Programming, Graphical Programming, Node Diagram Programming.

    Description: Achieves smooth motion between various motion commands, improving work efficiency.

- **WebApp Status Query Interface Function Optimization**:
    Path: Status Information -> Status Query.

    Description: Optimized status query parameters to 6, maximum waveform time to 30s, added data view display with copy capability, and added rename icon function.

- **FR Full Series Robot Drag Force Optimization**:
    Path: Initial Setup -> Basic -> Joint -> Friction Compensation -> Drag Force Compensation.

    Description: Makes dragging more energy-saving by providing compensation torque during the dragging process.

- **Web System Log Storage Function Optimization**:
    Description: Fixed system log file abnormality issues, set default log retention days to 7 days.

Version V3.8.2
-----------------

Date: 2025-05-29

- **End Lua Open Protocol Adaptation for Welding Handle Function**:
    Path: Initial Setup -> Peripherals -> Welding Handle.

    Description: Enables adaptation of the smarttool welding handle using the open protocol, with support for configuring all parameters.

- **Controller Peripheral Open Protocol Adds Welding Machine Open Protocol**:
    Path: Initial Setup -> Peripherals -> Welding Machine.

    Description: Enables communication with the welding machine for control via the controller peripheral open protocol (ModbusTCP).

- **Added LUA Program Pause Function**:
    Path: Teach Program -> Program Programming.

    Description: During teach program execution, pause can be clicked on any line, including wait-type instructions and communication-type instructions, without occupying timeout time when paused.

- **Added T-shaped Velocity Profiling + Blending Function**:
    Path: Teach Program -> Program Programming, Graphical Programming, Node Diagram Programming.

    Description: After enabling the T-shaped velocity profiling switch, the velocity curve becomes smooth. Currently supports blending types (PTP-PTP, LIN-LIN, ARC-ARC, LIN-ARC, ARC-LIN).

- **FIR Adaptive Parameter Function + FIR Pause/Resume Function**:
    Path: Teach Program -> Program Programming, Graphical Programming, Node Diagram Programming, Initial Setup -> Safety -> Motion Configuration.

    Description: Added global FIR enable and adaptive parameter switch to the FIR function. When enabled, running ordinary PTP/LIN/ARC instructions automatically converts them to FIR planning (cannot use blend radius).

- **Modbus RTU Function Optimization**:
    Path: Teach Program -> Program Programming, Graphical Programming, Node Diagram Programming, Teach Program -> Program Programming -> Modbus RTU Settings.

    Description: Allows configuring ModbusRTU master station, baud rate, parity mode, station number, etc., in WebApp. Enables monitoring of real-time ModbusRTU register values.

- **Joint Soft Limit Protection Function**:
    Path: Initial Setup -> Joint -> Soft Limits.

    Description: In drag mode, when a joint approaches the soft limit set in the interface, damping force is applied. After removing the external torque, the joint can return within the soft limit.

- **Robot Oscillation Roll Angle Function**:
    Path: Teach Program -> Program Programming, Graphical Programming, Node Diagram Programming.

    Description: Supports the robot end tool customizing the oscillation angle around the Rx direction of the oscillation coordinate system during oscillation motion.

- **Process Parameter Gradual Change Welding Function**:
    Path: Teach Program -> Program Programming, Graphical Programming, Node Diagram Programming.

    Description: Enables gradual change of travel speed, current, and voltage during the welding process.

- **Analog Arc Tracking Function**:
    Path: Initial Setup -> Basic -> I/O Settings -> AI.

    Description: Directly uses control box DI, DO, AI, AO to connect with the welding machine IO ports, achieving arc tracking based on analog current feedback.

- **FRCap Plugin System + Palletizing Plugin Package Function**:

    Description: Adapted FRCap plugin system and palletizing plugin package for QX x86 version. FRCap can interact with the robot controller through provided official interfaces, or customers can write custom interface commands and processing logic based on actual needs for personalized development.

- **Robot Model and Configuration**:

    Description: Added FR3-C robot model and configuration.

Version V3.8.1
-----------------

Date: 2025-04-14

- **T-shaped Velocity Function Optimization**:
    Path: Teach Program -> Program Programming, Graphical Programming, Node Diagram Programming, Initial Setup -> Basic Module.

    Description: Added trapezoidal velocity optimization mode in motion configuration, optimizing jerk during start/stop phases and increasing acceleration during the acceleration phase. Mainly applied to working conditions prone to collision reports during start/stop, and conditions with significant residual vibration during start/stop.

- **Conveyor Tracking Function Optimization**:
    Path: Auxiliary Applications -> Process Package -> Conveyor Tracking.

    Description: Added tracking inspection motion function in conveyor tracking motion mode, eliminating the need for motion teaching in the workpiece coordinate system, allowing custom trigger delay distance.

- **Added Impedance Callback Function for Axis Interference Zone**:
    Path: Initial Setup -> Safety -> Interference Zone.

    Description: Under force sensor assisted dragging, entering the interference zone can have an impedance callback effect.

- **Welding Handle Adaptation Function**:
    Description: Added welding handle adaptation: A welding handle installed on the robot end can be used for welding program writing and controlling robot start, stop program, manual/auto switching, dragging, etc.

- **WEB Interface Added Joint Limit Ring Display**:
    Description: Enabling the limit ring display function allows real-time display of the joint position.

- **SDK New Functions**:
    Description: SDK added functions for downloading controller logs, all data sources, and data backup packages.

- **Collision Pre/Post Joint Information Recording Function**:
    Description: Records joint position, velocity, acceleration, and torque information before and after a collision, facilitating direct analysis of the cause of collisions at the customer site.

Version V3.8.0
-----------------

Date: 2025-03-03

- **Offset and Amplitude Monotonic Gradual Change Arc Tracking Function**:
    Path: Teach Program -> Program Programming, Graphical Programming, Node Diagram Programming.

    Description: The oscillation width among oscillation parameters can gradually change during a welding motion, transitioning from the segment start amplitude parameter to the segment end amplitude parameter. The welding center can actively offset from the seam center.

- **Custom Collision Detection Torque Threshold Function**:
    Path: Teach Program -> Program Programming, Graphical Programming, Node Diagram Programming.

    Description: Allows setting the collision detection torque threshold during operation. The joint torque threshold or TCP side torque threshold can be selected as needed. After a collision, joint speed, acceleration, torque, and other information are printed to the log file.

- **Real-time Look-ahead Trajectory Planning Method Function**:
    Path: Teach Program -> Program Programming, Graphical Programming, Node Diagram Programming.

    Description: Achieves smooth connection of multiple trajectory points through fitting, with running speed adaptively adjusted according to path curvature.

- **FR Full Series Model Load Curve Drawing**:
    Description: Updated load curve charts for the FR full series models.

- **Reduced Mode Speed Switching Logic Optimization**:
    Description: Optimized and resolved the issue where occasionally the speed was far lower than the reduced mode speed when the reduced mode was triggered.

- **Teach Point Optimization**:
    Description: Optimized the prompt information added to teach points.

- **CNC Function Package Function Based on FOCAS**:
    Description: Added CNC function based on FOCAS.

- **Slave Command Adaptation Board**:
    Description: Slave command adaptation for EnTalk miniPCIe board (Profinet protocol, Ethernet/IP protocol, CC-Link IEF Basic protocol), adaptation for CIFX 9OE-RE/F/PNS miniPCIe board (Profinet protocol, Ethernet/IP protocol, Ethercat protocol, CC-Link IEF Basic protocol).

- **Checkpoint Timestamp Feedback Function**:
    Description: Servo J motion can receive timestamp results, including command number and issue, enqueue, dequeue, execution timestamps.

- **Laser Sensor Adaptation Controller Peripheral Open Protocol**:
    Description: Added laser peripheral open protocol communication function.

Version V3.7.8
-----------------

Date: 2025-01-20

- **Extension Axis Plus Laser Data No Transformation Fixed Point Tracking Function**:
    Path: Teach Program -> Program Programming, Graphical Programming, Node Diagram Programming, Initial Setup -> Peripherals -> Line Laser Sensor.

    Description: Mainly for real-time fixed-point tracking of positioners, compensating the workpiece deviation recorded by the laser at the robot tool end when the extension axis is moving.

- **Robot CI Configuration Addition and Optimization Function**:
    Path: Initial Setup -> Basic -> I/O Settings -> DI, Teach Program -> Program Programming, Graphical Programming, Node Diagram Programming.

    Description: 1. Configurable CI input added the function of switching robot manual/auto mode via high/low level. Configure the CI port as "Manual/Auto Switch (High/Low Level)". When the input signal of this port is valid, the robot automatically switches to auto mode; when invalid, it switches to manual mode. 2. After opening a LUA program in WebApp, starting the LUA program via configurable CI automatically runs the currently opened LUA program, not the last saved program.

- **WebApp Status Query Function Optimization**:
    Path: Status Information -> Status Query.

    Description: Changed the front-end and back-end data interaction method from front-end polling request to WebSocket active data sending, reducing CPU usage.

- **Control Box Firmware DO Power-on High/Low Level Configurable Function**:
    Path: Initial Setup -> Basic -> I/O Settings -> DO.

    Description: Added "Control Box DO Output During Power-on" configuration. Before the robot is enabled, the control box DO can be configured to the required high/low level state according to specific usage scenarios.

- **Real-time Look-ahead Trajectory Planning Method Function**:
    Path: Teach Program -> Program Programming, Graphical Programming, Node Diagram Programming.

    Description: Added "TrajectoryLA" instruction.

- **Strategy Function After Collision Based on Force Sensor**:
    Path: Initial Setup -> Joint -> Collision Level.

    Description: Added "Safe Speed" parameter to the collision rebound mode.

- **Automatic Lifting Function After Force Sensor Collision**:
    Description: Implemented automatic lifting function of the robot after collision detection based on the force sensor, with the ability to limit the speed during the lifting process.

- **FR Full Series Model Load Curve Drawing**:
    Description: Updated load curve charts for the FR full series models.

Version V3.7.7
-----------------

Date: 2024-12-30

- **Gripper Status Data Real-time Monitoring Function**:
    Path: Initial Setup -> Peripherals -> Gripper -> Status Monitoring.

    Description: Displays real-time gripper status information such as running speed, torque, and position.

- **Controller Fault Data Collection Function**:
    Path: System Settings -> General Settings -> Fault Data.

    Description: When collisions, command point errors, or other faults occur during robot operation, the controller automatically records the robot's status information (position, speed, etc.) for 15 seconds before and after the fault. WebApp can export fault information in .csv format to help troubleshoot and analyze the cause of the fault.

- **Singularity Avoidance and Traversal Function Based on Force Sensor Assisted Dragging**:
    Path: Auxiliary Applications -> Tool Applications -> Drag Lock -> Force Sensor Assisted Lock.

    Description: 1. In the force sensor assisted dragging interface, when the strategy is set to avoidance, a virtual force is generated when dragging the robot close to a singularity. 2. When the strategy is set to traversal, it switches to drag mode when approaching a singularity, and switches back to force sensor assisted dragging when moving away from the singularity.

- **Old Dynamics Adaptation for 360° Free Installation and Backup Package Import Adaptation Dynamics Function**:
    Path: Initial Setup -> Basic -> Installation, Auxiliary Applications -> Tool Applications -> Data Backup.

    Description: Added verification of robot type, installation method, installation angle, and dynamics configuration type during backup package import. If these parameters are inconsistent, import is prohibited with a prompt.

- **Singularity Traversal Function in Auto Mode**:
    Path: Teach Program -> Peripherals -> LIN/ARC Command.

    Description: Added "Singularity Traversal" motion protection configuration.

- **Function to Automatically Update Corresponding Point LUA Program After Recording Point with End Button**:
    Path: Teach Program -> Program Programming -> Teach Point.

    Description: Added function to automatically update the corresponding point LUA program after recording a point with the end button.

- **Status Query Interface Optimization**:
    Path: Status Information -> Status Query.

    Description: Optimized the UI and interaction of the status query interface.

- **WebApp, Teach Pendant Interface Optimization**:
    Description: WebApp and teach pendant added Russian and Traditional Chinese display interfaces.

- **WebApp Display Interface Optimization Function**:
    Description: Added software version and robot model display in the lower left corner of the WebApp interface.

- **Extension Axis Plus Laser Tracking Function**:
    Description: 1. Robot and external axis move synchronously, the laser achieves synchronous tracking in the external axis coordinate system. 2. Robot and external axis move asynchronously, the laser can track in the robot base coordinate system or the external axis coordinate system.

- **Tool Point Dragging Function Based on Force Sensor**:
    Description: In the web interface, set the FT reference coordinate system to a custom coordinate system. After enabling force sensor assisted dragging, the robot moves along the set tool coordinate system.

- **Robot CNDE Function**:
    Description: Clients can use CNDE to obtain robot status feedback and send control data to the robot (UDP communication). The status feedback cycle is configurable (1-200ms). The content of robot status feedback data and client input control data can be freely configured.

Version V3.7.6
-----------------

Date: 2024-11-18

- **Initial Setup Page Layout Optimization**:
    Path: Initial Setup.

    Description: Optimized the tool setting interface, load configuration interface, and display of some function icons.

- **WebApp Peripheral Extension Axis Configuration Function Interaction Optimization**:
    Path: Initial Setup -> Peripherals -> Extension Axis.

    Description: Optimized the layout and interaction of the extension axis interface.

- **System Log Function Optimization**:
    Path: Status Information -> System Log.

    Description: Added log pagination display and detailed log operation category distinction.

- **XY Direction Horizontal Constant Force Grinding Function**:
    Path: Teach Program -> Program Programming -> Force Control Set -> F/T_Control Command.

    Description: Added "Grinding Disc Radius" parameter, allowing repeated linear/curved motion along the workpiece surface.

- **Laser Point Acquisition Motion Function**:
    Path: Auxiliary Applications -> Tool Applications -> Intersection Point Generation.

    Description: Added the use of LUA script instructions for the three-point and four-point search to find intersection point coordinate function.

- **External Axis Configuration - Two-DOF Cart Function**:
    Path: Initial Setup -> Peripherals -> Extension Axis.

    Description: Added "Two-DOF Cart" extension axis solution. The robot communicates with the PLC via UDP, and then the PLC controls the two-DOF cart via EtherCat.

- **TCP Calibration Method Function Based on Flat Plate Tool**:
    Path: Initial Setup -> Coordinate System -> Tool Coordinate.

    Description: Added "Flat Plate Tool Calibration" coordinate system calibration method.

- **Robot Background Program Function**:
    Path: Teach Program -> Program Programming.

    Description: Background programs can normally obtain I/O interface data, including system I/O, modbus, and extended I/O.

- **Robot Trajectory Automatic Singularity Avoidance Function**:
    Path: Teach Program -> Program Programming -> Linear Lin/Arc Arc Command.

    Description: Added "Singularity Avoidance" motion protection configuration.

- **Rotary Gripper End Adaptation Function**:
    Path: Initial Setup -> Peripherals -> Gripper.

    Description: Added related function code configuration for rotary grippers.

- **Custom Protocol Slave Command**:
    Path: Remote Mode.

    Description: Added "Controller Slave Protocol" configuration.

- **UDP Communication Wire Feeding Search Position Function**:

    Description: The robot can control wire feeding search start/stop and obtain the wire feeding search success signal via UDP extended IO.

- **Backup Package Function Optimization**:

    Description: Supports import and use of old version data packages (QX 3.6.1 and later version data packages).

- **Factory Reset Function Optimization**: Added file verification, increased system factory reset stability.

    Description: Added file verification, increased system factory reset stability.

- **Upgrade Function Optimization**:

    Description: QX3.6.9 and later versions can be directly upgraded to QX3.7.6, retaining current version user data after upgrade.

- **Page Downgrade Function**:

    Description: WebApp page supports downgrade, can be downgraded to any version after QX3.6.9, retaining current version user data after downgrade.

Version V3.7.5
-----------------

Date: 2024-09-30

- **Wrap Angle Pose Transition Angular Speed Adjustable Function**:
    Path: Teach Program -> Program Programming -> Linear Lin Command.

    Description: Added "Transition Point Angular Speed Adjustable" motion protection configuration.

- **Arc Tracking Multi-layer Multi-pass Welding Function**:
    Path: Auxiliary Applications -> Process Package -> Welding Expert Library -> Multi-layer Multi-pass Welding.

    Description: Added "First Layer Welding Oscillation Function" and "Arc Tracking Function" configurations.

- **485 Extension Axis Configuration Function**:
    Path: Initial Setup -> Peripherals -> Extension Axis.

    Description: Added "Acceleration and Emergency Stop" configuration.

- **Robot Tool TCP Automatic Calibration Function (Self-made Fiber Optic Sensor Fixture)**:
    Path: Initial Setup -> Basic -> Tool Coordinate.

    Description: Added "Photoelectric Automatic Calibration" coordinate system calibration.

- **Teach Pendant Multi-language Setting Function**:
    Path: Login Page.

    Description: Added "Language Switch" configuration.

Version V3.7.4
-----------------

Date: 2024-08-09

- **Software Function Based on Lua End Open Protocol Adaptation (Gripper Part)**:
    Path: Initial Setup -> Peripherals -> Gripper.

    Description: Added "End Protocol Enable" configuration.

- **Oblique Zigzag Oscillation Function**:
    Path: Teach Program -> Program Programming -> Oscillation Weave Command.

    Description: Added "Oscillation Direction Azimuth Angle" parameter configuration.

- **Robot Welding Process Package Optimization Function**:
    Path: Initial Setup -> Peripherals -> Welding Machine -> Welding Machine Configuration.

    Description: Added "Welding Process Parameters" configuration.

- **Lin Command Joint Overspeed Handling Function**:
    Path: Teach Program -> Program Programming -> Linear Lin Command.

    Description: Added "Joint Overspeed Protection" motion protection configuration.

Version V3.7.3
-----------------

Date: 2024-06-28

- **Modbus Slave Control Robot Function**:
    Path: Teach Program -> Program Programming -> ModbusTCP.

    Description: Added "Slave Controller" configuration.

- **Emergency Stop Type Function**:
    Path: Initial Setup -> Safety -> Emergency Stop.

    Description: Added "Category 1a, Category 2a, Category 2" stop types to the stop type.

Version V3.7.2
-----------------

Date: 2024-06-07

- **Configuration Function Based on Lua End Open Protocol**:
    Path: Initial Setup -> Peripherals -> End Tool -> Open Protocol.

    Description: Added "Open Protocol" configuration.

- **Motion AO Control Command Function**:
    Path: Teach Program -> Program Programming.

    Description: Added "Motion AO Command".

- **Six-Axis Force and Joint Impedance Hybrid Dragging Function**:
    Path: Auxiliary Applications -> Tool Applications -> Drag Lock.

    Description: Added "Six-Axis Force and Joint Impedance Hybrid Dragging".

- **Post-Collision Response Strategy Function**:
    Path: Initial Setup -> Basic -> Joint -> Collision Level.

    Description: Added "Collision Strategy" configuration.

- **Robot First Activation Function**:
    Path: Login Settings.

    Description: Added robot first activation verification function.

Version V3.7.1
-----------------

Date: 2024-05-10

- **Web Interface Lock Function**:
    Path: System Settings -> Custom Information.

    Description: Added "Web Interface Lock Screen" configuration.

- **Search Position Three-Point and Four-Point Intersection Coordinate Function**:
    Path: Auxiliary Applications -> Tool Applications -> Intersection Point Generation.

    Description: Added "Search Position Three-Point and Four-Point Intersection Coordinate Function".

- **Segment Welding Motion Posture Optimization Function**:
    Path: Teach Program -> Program Programming -> Segment Welding Segment Command.

    Description: Added "Segment Welding Mode" configuration.

- **Virtual Wall Function Based on Force Sensor**:
    Path: Initial Setup -> Peripherals -> Force Sensor, Auxiliary Applications -> Tool Applications -> Drag Lock.

    Description: Added "Force Sensor" related configuration parameters to the end peripheral configuration. Added "Inertia Coefficient" configuration to force sensor assisted lock.

- **SmartTool + Force Sensor Combination New Functions**:
    Path: Initial Setup -> Peripherals -> Welding Handle.

    Description: Added key function configuration.