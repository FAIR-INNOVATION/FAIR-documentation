Peripherals
====================================

.. toctree::
    :maxdepth: 5

Configuration of jaws
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``SetGripperConfig(company,device,softversion=0,bus=0)``"
    "Description", "Configuration jaws"
    "Required Parameters","- ``company``: gripper claw manufacturer, 1-Robotiq, 2-Huiling, 3-Tianji, 4-Dahuan, 5-Knowledge;
    - ``device``: device number, Robotiq (0-2F-85 series), Huiling (0-NK series, 1-Z-EFG-100), Tianji (0-TEG-110), Dahuan (0-PGI-140), Zhixing (0-CTPM2F20)"
    "Default parameters", "- ``softversion``: software version number, not used for now, default is 0;
    - ``bus``: device mount end bus location, not used yet, default is 0;"
    "Return Value", "Error Code Success-0 Failure- errcode "

Get Jaw Configuration
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``GetGripperConfig()``"
    "Description", "Get Jaw Configuration"
    "Mandatory parameters", "NULL"
    "Default parameters", "NULL"
    "Return Value", "- errorcode Success-0 Failure- errcode 
    - ``[number,company,device,softversion]``: number, jaw number; company, jaw manufacturer, 1-Robotiq, 2-Huiling, 3-Tianji, 4-Dahuan, 5-Zhixing ;device, device number, Robotiq (0-2F-85 series), Huiling (0 -NK series,1-Z-EFG-100), Tianji(0-TEG-110), Dahuan(0-PGI-140), Zhixing(0-CTPM2F20) ;softvesion, software version number, not in use for the time being, default is 0."

Activate jaws
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``ActGripper(index,action)``"
    "Description", "Activate the jaws."
    "Mandatory parameter", "- ``index``: jaw number;
    - ``action``: 0-reset, 1-activate"
    "Default parameters", "NULL"
    "Return Value", "Error Code Success-0 Failure- errcode "

Control jaws
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``MoveGripper(index,pos,vel,force,maxtime,block,type,rotNum,rotVel,rotTorque)``"
    "Description", "Control jaws"
    "Mandatory parameter", "- ``index``: jaw number;
    - ``pos``: percentage of position, range [0~100];
    - ``vel``: percentage of speed, in the range [0 to 100]; ``vel``: percentage of speed, in the range [0 to 100].
    - ``force``: percentage of torque, range [0 to 100];
    - ``maxtime``: maximum wait time, range [0~30000], unit [ms];
    - ``block``: 0-blocking, 1-non-blocking;
    - ``type``: type of jaws, 0-parallel jaws; 1-rotary jaws;
    - ``rotNum``:rotNum The number of rotations;
    - ``rotVel``: Percentage of rotational velocity [0-100];
    - ``rotTorque``: percentage of rotational torque [0-100]."
    "Default parameters", "NULL"
    "Return Value", "Error Code Success-0 Failure- errcode "

Getting the jaw movement status
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``GetGripperMotionDone()``"
    "Description", "Get the gripper motion status (since version 401, the end-effector protocol and the gripper motion status feedback definition of adapted devices are unified)"
    "Required parameters", "None"
    "Default parameters", "None"
    "Return value", "- Error code Success-0  Failure- errcode 
    - ``[fault,status]``: Gripper motion status, fault: 0-No error, other-Error; status: 0-Motion not completed, 1-Motion completed but no object detected, 2-Motion completed and object detected, 3-Motion completed and object dropped detected"

Obtain the activated status of the gripper
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.1.2

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``GetGripperActivateStatus()``"
    "Description", "Obtain the activated status of the gripper"
    "Mandatory parameter", "NULL"
    "Default parameters", "NULL"
    "Return Value", "- errorcode Success-0 Failure- errcode 
    - ``fault``：0-correct，1-error
    - ``gripper_active``：bit0 to bit15 correspond to the claw numbers 0 to 15. bit=0 indicates not activated, and bit=1 indicates activated"

Obtain the position of the gripper
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.1.2

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``GetGripperCurPosition()``"
    "Description", "Obtain the position of the gripper"
    "Mandatory parameter", "NULL"
    "Default parameters", "NULL"
    "Return Value", "- errorcode Success-0 Failure- errcode 
    - ``fault``：0-correct，1-error
    - ``position``：Position percentage, ranging from 0 to 100%"

Obtain the gripper speed
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.1.2

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``GetGripperCurSpeed()``"
    "Description", "Obtain the gripper speed"
    "Mandatory parameter", "NULL"
    "Default parameters", "NULL"
    "Return Value", "- errorcode Success-0 Failure- errcode 
    - ``fault``：0-correct，1-error
    - ``speed``：Speed percentage, range 0 to 100%"

Obtain the gripper current
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.1.2

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``GetGripperCurCurrent()``"
    "Description", "Obtain the gripper current"
    "Mandatory parameter", "NULL"
    "Default parameters", "NULL"
    "Return Value", "- errorcode Success-0 Failure- errcode 
    - ``fault``：0-correct，1-error
    - ``current``：Current percentage, range 0 to 100%"

Obtain the gripper voltage
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.1.2

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``GetGripperVoltage()``"
    "Description", "Obtain the gripper voltage"
    "Mandatory parameter", "NULL"
    "Default parameters", "NULL"
    "Return Value", "- errorcode Success-0 Failure- errcode 
    - ``fault``：0-correct，1-error
    - ``voltage``：Voltage, unit: 0.1V"

Obtain the temperature of the gripper
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.1.2

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``GetGripperTemp()``"
    "Description", "Obtain the temperature of the gripper"
    "Mandatory parameter", "NULL"
    "Default parameters", "NULL"
    "Return Value", "- errorcode Success-0 Failure- errcode 
    - ``fault``：0-correct，1-error
    - ``temp``：Temperature, unit: 0.1V"

Calculate pre-capture point-visual
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``ComputePrePick(desc_pos, zlength, zangle)``"
    "Description", "Calculate pre-capture point-visual"
    "Mandatory parameter", "- ``desc_pos``: clip grab point Cartesian position.
    - ``zlength``: z-axis offset.
    - ``zangle``: rotational offset around the z-axis"
    "Default parameters", "NULL"
    "Return Value", "- errorcode Success-0 Failure- errcode 
    - ``pre_pos``: pre-grip point Cartesian position"

Calculate retreat point-visual
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``ComputePostPick(desc_pos, zlength, zangle)``"
    "Description", "Computing Retreat Point-Vision"
    "Mandatory parameters", "- ``desc_pos``: grab point Cartesian position;
    - ``zlength``: z-axis offset.
    - ``zangle``: rotational offset around the z-axis"
    "Default parameters", "NULL"
    "Return Value", "- errorcode Success-0 Failure- errcode 
    - ``post_pos``: retreat point Cartesian poses"

Robot claw operation code example
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: python
    :linenos:

    from fairino import Robot
    # Establish a connection with the robot controller and return a robot object if the connection is successful
    robot = Robot.RPC('192.168.58.2')
    company = 4
    device = 0
    softversion = 0
    bus = 2
    index = 2
    act = 0
    max_time = 30000
    block = 0
    status = 0
    fault = 0
    active_status = 0
    current_pos = 0
    current = 0
    voltage = 0
    temp = 0
    speed = 0
    robot.SetGripperConfig(company, device, softversion, bus)
    time.sleep(1)
    error,[company, device, softversion, bus] = robot.GetGripperConfig()
    print(f"gripper config:{company},{device},{softversion},{bus}")
    robot.ActGripper(index, act)
    time.sleep(1)
    act = 1
    robot.ActGripper(index, act)
    time.sleep(1)
    error = robot.MoveGripper(index, 90, 50, 50, max_time, block, 0, 0, 0, 0)
    print(f"MoveGripper retval is:{error}")
    time.sleep(1)
    error = robot.MoveGripper(index, 30, 50, 0, max_time, block, 0, 0, 0, 0)
    print(f"MoveGripper retval is:{error}")
    error, [fault, status] = robot.GetGripperMotionDone()
    print(f"motion status:{fault},{status}")
    error, [fault, active_status] = robot.GetGripperActivateStatus()
    print(f"gripper active fault is:{fault},status is:{active_status}")
    error, [fault, current_pos] = robot.GetGripperCurPosition()
    print(f"fault is:{fault},current position is:{current_pos}")
    error, [fault, current] = robot.GetGripperCurCurrent()
    print(f"fault is:{fault},current current is:{current}")
    error, [fault, voltage] = robot.GetGripperVoltage()
    print(f"fault is:{fault},current voltage is:{voltage}")
    error, [fault, temp] = robot.GetGripperTemp()
    print(f"fault is:{fault},current temperature is:{temp}")
    error, [fault, speed] = robot.GetGripperCurSpeed()
    print(f"fault is:{fault},current speed is:{speed}")
    retval = 0
    prepick_pose = [0.0]*6
    postpick_pose = [0.0]*6
    p1Desc = [-419.524, -13.000, 351.569, -178.118, 0.314, 3.833]
    p2Desc = [-321.222, 185.189, 335.520, -179.030, -1.284, -29.869]
    retval, prepick_pose = robot.ComputePrePick(p1Desc, 10, 0)
    print(f"ComputePrePick retval is:{retval}")
    print(f"xyz is:{prepick_pose[0]},{prepick_pose[1]},{prepick_pose[2]};rpy is:{prepick_pose[3]},{prepick_pose[4]},{prepick_pose[5]}")
    retval, postpick_pose = robot.ComputePostPick(p2Desc, -10, 0)
    print(f"ComputePostPick retval is:{retval}")
    print(f"xyz is:{postpick_pose[0]},{postpick_pose[1]},{postpick_pose[2]};rpy is:{postpick_pose[3]},{postpick_pose[4]},{postpick_pose[5]}")
    robot.CloseRPC()

Get the number of rotation turns of the rotary gripper
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.0.7

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``GetGripperRotNum()``"
    "Description", "Get the number of rotation turns of the rotary gripper"
    "Mandatory parameter", "NULL"
    "Default parameters", "NULL"
    "Return Value", "- errorcode Success-0 Failure- errcode 
    - ``fault``：0-correct，1-error
    - ``num``：Number of turns"

Gets the percentage of rotation speed of the rotating gripper
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.0.7

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``GetGripperRotSpeed()``"
    "Description", "Gets the percentage of rotation speed of the rotating gripper"
    "Mandatory parameter", "NULL"
    "Default parameters", "NULL"
    "Return Value", "- errorcode Success-0 Failure- errcode 
    - ``fault``：0-correct，1-error
    - ``speed``：Percent rotation speed"

Obtains the percentage of rotating torque of the rotating gripper
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.0.7

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``GetGripperRotTorque()``"
    "Description", "Obtains the percentage of rotating torque of the rotating gripper"
    "Mandatory parameter", "NULL"
    "Default parameters", "NULL"
    "Return Value", "- errorcode Success-0 Failure- errcode 
    - ``fault``：0-correct，1-error
    - ``torque``：Percent torque of rotation"

Get the rotary gripper status code example
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: python
    :linenos:

    from fairino import Robot
    # Establish a connection with the robot controller and return a robot object if the connection is successful
    robot = Robot.RPC('192.168.58.2')
    fault = 0
    rotNum = 0.0
    rotSpeed = 0
    rotTorque = 0
    error,fault, rotNum = robot.GetGripperRotNum()
    error,fault, rotSpeed = robot.GetGripperRotSpeed()
    error,fault, rotTorque = robot.GetGripperRotTorque()
    print(f"gripper rot num:{rotNum},gripper rotSpeed:{rotSpeed},gripper rotTorque:{rotTorque}")
    robot.CloseRPC()

Drive belt start and stop
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``ConveyorStartEnd(status)``"
    "Description", "Drive belt start, stop"
    "Mandatory parameters", "- ``status``: status of the drive belt, 1-start, 0-stop"
    "Default parameters", "NULL"
    "Return Value", "Error Code Success-0 Failure- errcode"

Record IO detection points
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``ConveyorPointIORecord()``"
    "Description", "Record IO detection points"
    "Mandatory parameters", "NULL"
    "Default parameters", "NULL"
    "Return Value", "Error Code Success-0 Failure- errcode"

Record point A
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``ConveyorPointARecord()``"
    "Description", "Record point A."
    "Mandatory parameters", "NULL"
    "Default parameters", "NULL"
    "Return Value", "Error Code Success-0 Failure- errcode"

Recording reference points
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``ConveyorRefPointRecord()``"
    "Description", "Record reference point"
    "Mandatory parameters", "NULL"
    "Default parameters", "NULL"
    "Return Value", "Error Code Success-0 Failure- errcode"

Record point B
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``ConveyorPointBRecord()``"
    "Description", "Record point B."
    "Mandatory parameters", "NULL"
    "Default parameters", "NULL"
    "Return Value", "Error Code Success-0 Failure- errcode"

Conveyorized workpiece IO inspection
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``ConveyorIODetect(max_t)``"
    "Description", "Conveyorized workpiece IO detection"
    "Mandatory parameter", "- ``max_t``: Maximum detection time in ms"
    "Default parameters", "NULL"
    "Return Value", "Error Code Success-0 Failure- errcode"

Get the current position of the object
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``ConveyorGetTrackData(mode)``"
    "Description", "Get the current position of the object."
    "Mandatory Parameters", "- ``mode``: 1-Tracking Capture 2-Tracking Motion 3-TPD Tracking"
    "Default parameters", "NULL"
    "Return Value", "Error Code Success-0 Failure- errcode"

Drive belt tracking started
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``ConveyorTrackStart(status)``"
    "Description", "Drive belt tracking started"
    "Mandatory parameters", "- ``status``: status, 1-start, 0-stop"
    "Default parameters", "NULL"
    "Return Value", "Error Code Success-0 Failure- errcode"

Belt tracking stop
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``ConveyorTrackEnd()``"
    "Description", "Drive belt tracking stop"
    "Mandatory parameters", "NULL"
    "Default parameters", "NULL"
    "Return Value", "Error Code Success-0 Failure- errcode"

Drive Belt Parameter Configuration
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``ConveyorSetParam(param, followType, startDis, endDis)``"
    "Description", "Configuration of drive belt parameters"
    "Mandatory parameters", "- ``param= [encChannel,resolution,lead,wpAxis,vision,speedRadio]``: 
                                - ``encChannel``: encoder channels 1-2
                                - ``resolution``: encoder resolution Number of pulses per encoder revolution
                                - ``lead``: Mechanical transmission ratio Distance traveled by the conveyor belt in one revolution of the encoder
                                - ``wpAxis``: Workpiece coordinate system number Select the coordinate system number of the workpiece for the tracking motion function, and set the tracking gripping and TPD tracking to 0.
                                - ``vision``: whether or not to match vision 0 - no 1 - match, 
                                - ``speedRadio``: speed ratio For conveyor tracking gripping speed range (1-100) Tracking motion, TPD tracking set to 1"
    "Return Value", "Error Code Success-0 Failure- errcode"

Belt Grip Point Compensation
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``ConveyorCatchPointComp(cmp)``"
    "Description", "Drive belt grip point compensation"
    "Mandatory parameters", "- ``cmp``: Compensate for position [x,y,z]"
    "Default parameters", "NULL"
    "Return Value", "Error Code Success-0 Failure- errcode"

linear motion
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "prototype","``ConveyorTrackMoveL(name,tool,wobj,vel=20,acc=100,ovl=100,blendR=-1.0)``"
    "Description", "Linear motion"
    "Mandatory parameters", "- ``name``: cvrCatchPoint or cvrRaisePoint
    - ``tool``: tool number
    - ``wobj``: workpiece number"
    "Default Parameters","- ``vel``: speed default 20
    - ``acc``: acceleration default 100
    - ``ovl``: velocity scaling factor default 100
    - ``blendR``: [-1.0]-motion in place (blocking), [0~1000]-smoothing radius (non-blocking) in [mm] default -1.0"
    "Return Value", "Error Code Success-0 Failure- errcode"

Conveyor communication input detection
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.1.1

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``ConveyorComDetect(timeout)``"
    "Description", "Conveyor communication input detection"
    "Mandatory parameters", "- ``timeout``: Wait timeout duration ms"
    "Default Parameters", "NULL"
    "Return Value", "Error Code Success-0 Failure- errcode"

Conveyor communication input detection triggered
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.1.1

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``ConveyorComDetectTrigger()``"
    "Description", "Conveyor communication input detection triggered"
    "Mandatory parameters", "NULL"
    "Default Parameters", "NULL"
    "Return Value", "Error Code Success-0 Failure- errcode"

Robot conveyor operation code example
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: python
    :linenos:

    from fairino import Robot
    import time
    import threading
    # Establish a connection with the robot controller and return a robot object if the connection is successful
    robot = Robot.RPC('192.168.58.2')
    retval = robot.ConveyorStartEnd(1)
    print(f"ConveyorStartEnd retval is:{retval}")
    retval = robot.ConveyorPointIORecord()
    print(f"ConveyorPointIORecord retval is:{retval}")
    retval = robot.ConveyorPointARecord()
    print(f"ConveyorPointARecord retval is:{retval}")
    retval = robot.ConveyorRefPointRecord()
    print(f"ConveyorRefPointRecord retval is:{retval}")
    retval = robot.ConveyorPointBRecord()
    print(f"ConveyorPointBRecord retval is:{retval}")
    retval = robot.ConveyorStartEnd(0)
    print(f"ConveyorStartEnd retval is:{retval}")
    param = [1.0, 10000.0, 200.0, 0.0, 0.0, 20.0]
    retval = robot.ConveyorSetParam(param,0)
    print(f"ConveyorSetParam retval is:{retval}")
    cmp = [0.0, 0.0, 0.0]
    retval = robot.ConveyorCatchPointComp(cmp)
    print(f"ConveyorCatchPointComp retval is:{retval}")
    index = 1
    max_time = 30000
    block = 0
    retval = 0
    p1Desc = [-419.524, -13.000, 351.569, -178.118, 0.314, 3.833]
    p2Desc = [-321.222, 185.189, 335.520, -179.030, -1.284, -29.869]
    retval = robot.MoveCart(p1Desc, 1, 0, 100.0)
    print(f"MoveCart retval is:{retval}")
    retval = robot.WaitMs(1)
    print(f"WaitMs retval is:{retval}")
    retval = robot.ConveyorIODetect(10000)
    print(f"ConveyorIODetect retval is:{retval}")
    retval = robot.ConveyorGetTrackData(1)
    print(f"ConveyorGetTrackData retval is:{retval}")
    retval = robot.ConveyorTrackStart(1)
    print(f"ConveyorTrackStart retval is:{retval}")
    retval = robot.ConveyorTrackMoveL("cvrCatchPoint", 1, 0, 100)
    print(f"TrackMoveL retval is:{retval}")
    retval = robot.MoveGripper(index, 51, 40, 30, max_time, block, 0, 0, 0, 0)
    print(f"MoveGripper retval is:{retval}")
    retval = robot.ConveyorTrackMoveL("cvrRaisePoint", 1, 0, 100)
    print(f"TrackMoveL retval is:{retval}")
    retval = robot.ConveyorTrackEnd()
    print(f"ConveyorTrackEnd retval is:{retval}")
    robot.MoveCart(p2Desc, 1, 0, 100.0, 100.0)
    retval = robot.MoveGripper(index, 100, 40, 10, max_time, block, 0, 0, 0, 0)
    print(f"MoveGripper retval is:{retval}")
    robot.CloseRPC()

Conveyor Belt In-Place Tracking Parameter Configuration
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-V3.9.8

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``SetStationaryTrackPara(self, trackMode, trackTime, trackDis)``"
    "Description", "Configure conveyor belt in-place tracking parameters"
    "Required Parameters", "
    - ``trackMode``: 0-time; 1-distance; 2-time and distance, either condition satisfied
    - ``trackTime``: Tracking time, unit s
    - ``trackDis``: Tracking distance
    "
    "Default Parameters", "None"
    "Return Value", "Error code, 0-success; non-zero-error"

Wait for In-Place Idle Motion to Complete
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-V3.9.8

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``WaitStationaryMotionDone(self)``"
    "Description", "Wait for in-place idle motion to complete"
    "Required Parameters", "None"
    "Default Parameters", "None"
    "Return Value", "Error code, 0-success; non-zero-error"

Conveyor Belt In-Place Tracking Motion Code Example
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-V3.9.8

.. code-block:: python
    :linenos: 

    from fairino import Robot
    import time


    def main():
        robot = Robot.RPC('192.168.58.2')
        time.sleep(0.5) 
        j1 = [-35.146, -102.684, 120.805, -100.401, -90.295, 150.105]
        d1 = [-121.814, -348.341, 209.978, -173.152, -3.585, -5.446]

        ex = [0.0, 0.0, 0.0, 0.0]
        zeroOff = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

        tool = 1
        workpiece = 1

        para = [0, 10000, 200, 0, 0, 10]
    
        rtn = robot.ConveyorSetParam(para= para)
        print(f"ConveyorSetParam rtn is {rtn}")

        robot.MoveJ(joint_pos=j1, desc_pos=d1, tool=tool, user=workpiece,
                    vel=100, acc=100, ovl=100, exaxis_pos=ex,
                    blendT=-1, offset_flag=0, offset_pos=zeroOff)

        print("--- Step 1: SetDO(6,1) ---")
        rtn = robot.SetDO(6, 1, 0, 0)
        print(f"  SetDO(6,1) rtn={rtn}")

        print("--- Step 2: ConveyorTrackStart(2) ---")
        rtn = robot.ConveyorTrackStart(2)
        print(f"  ConveyorTrackStart(2) rtn={rtn}")

        print("--- Step 3: ConveyorIODetect(10000) ---")
        rtn = robot.ConveyorIODetect(10000)
        print(f"  ConveyorIODetect(10000) rtn={rtn}")

        print("--- Step 4: ConveyorGetTrackData(2) ---")
        rtn = robot.ConveyorGetTrackData(2)
        print(f"  ConveyorGetTrackData(2) rtn={rtn}")

        print("--- Step 5: SetStationaryTrackPara(0,5,5) ---")
        rtn = robot.SetStationaryTrackPara(0, 5, 5)
        print(f"  SetStationaryTrackPara(0,5,5) rtn={rtn}")

        print("--- Step 6: MoveStationary() ---")
        rtn = robot.MoveStationary()
        print(f"  MoveStationary() rtn={rtn}")

        rtn = robot.WaitStationaryMotionDone()
        print(f"  WaitStationaryMotionDone() rtn={rtn}")

        print("--- Step 7: ConveyorTrackEnd() ---")
        rtn = robot.ConveyorTrackEnd()
        print(f"  ConveyorTrackEnd() rtn={rtn}")

        print("--- Step 8: SetDO(6,0) ---")
        rtn = robot.SetDO(6, 0, 0, 0)
        print(f"  SetDO(6,0) rtn={rtn}")

        robot.CloseRPC()


    if __name__ == "__main__":
        main()

End Sensor Configuration
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.0.5

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``AxleSensorConfig(idCompany, idDevice, idSoftware, idBus)``"
    "Description", "End Sensor Configuration"
    "Mandatory parameters", "
    - ``idCompany``: manufacturer, 18-Junkong; 25-Huide
    - ``idDevice``: type, 0-JUNKONG/RYR6T.V1.0
    - ``idSoftware``: software version, 0-J1.0/HuiDe1.0 (not yet available)
    - ``idBus``: mount location, 1-end port 1; 2-end port 2... ..8-end port 8 (not open yet)
    "
    "Default parameters", "NULL"
    "Return Value", "Error Code Success-0 Failure- errcode"
 
Get End Sensor Configuration
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.0.5

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``AxleSensorConfigGet()``"
    "Description", "Get end sensor configuration"
    "Mandatory parameters", "NULL"
    "Default parameters", "NULL"
    "Return Value", "- errorcode Success-0 Failure- errcode
    - ``idCompany``: manufacturer, 18-Junkong; 25-Huide
    - ``idDevice``: type, 0-JUNKONG/RYR6T.V1.0"
        
End sensor activation
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.0.5

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``AxleSensorActivate(actFlag)``"
    "Description", "End sensor activation"
    "Mandatory parameters", "``actFlag``: 0-reset; 1-activate"
    "Default parameters", "NULL"
    "Return Value", "- errorcode Success-0 Failure- errcode
    - ``coord``: coordinate system values [x,y,z,rx,ry,rz]"

End Sensor Register Write
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.0.5

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``AxleSensorRegWrite(devAddr, regHAddr, regLAddr, regNum, data1, data2, isNoBlock)``"
    "Description", "End Sensor Register Write"
    "Mandatory parameters", "- ``devAddr``: device address number 0-255
    - ``regHAddr``: register address high 8 bits
    - ``regLAddr``: register address lower 8 bits
    - ``regNum``: number of registers 0-255
    - ``data1``: write to register value 1
    - ``data2``: write register value 2
    - ``isNoBlock``: whether blocking 0 - blocking; 1 - non-blocking"
    "Default parameters", "NULL"
    "Return Value", "Error Code Success-0 Failure- errcode "

End sensor code example
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: python
    :linenos:

    from fairino import Robot
    import time
    import threading
    # Establish a connection with the robot controller and return a robot object if the connection is successful
    robot = Robot.RPC('192.168.58.2')
    robot.AxleSensorConfig(18, 0, 0, 1)
    error, company, type = robot.AxleSensorConfigGet()
    print(f"company is:{company},type is:{type}")
    rtn = robot.AxleSensorActivate(1)
    print(f"AxleSensorActivate rtn is:{rtn}")
    time.sleep(1)
    rtn = robot.AxleSensorRegWrite(1, 4, 6, 1, 0, 0, 0)
    print(f"AxleSensorRegWrite rtn is:{rtn}")
    robot.CloseRPC()

Obtaining Robot Peripheral Protocols
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.0.3

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``GetExDevProtocol()``"
    "Description", "Get robot peripheral protocol"
    "Mandatory parameters", "NULL"
    "Default parameters", "NULL"
    "Return Value", "- errorcode Success-0 Failure- errcode. 
    - ``protocol``: Robot peripheral protocol number 4096-Extended Axis Control Card; 4097-ModbusSlave; 4098-ModbusMaster"

Setting up robot peripheral protocols
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.0.3

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``SetExDevProtocol(protocol)``"
    "Description", "Setting the robot peripheral protocol"
    "Mandatory parameters", "- ``protocol``: robot peripheral protocol number 4096 - Extended Axis Control Card; 4097 - ModbusSlave; 4098 - ModbusMaster"
    "Default parameters", "NULL"
    "Return Value", "Error Code Success-0 Failure- errcode"

Example of setup robot peripheral protocol code
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: python
    :linenos: 

    from fairino import Robot
    # Establish a connection with the robot controller and return a robot object if the connection is successful
    robot = Robot.RPC('192.168.58.2')
    protocol = 4096
    rtn = robot.SetExDevProtocol(protocol)
    print(f"SetExDevProtocol rtn:{rtn}")
    rtn, protocol = robot.GetExDevProtocol()
    print(f"GetExDevProtocol rtn:{rtn},protocol is:{protocol}")
    robot.CloseRPC()

Getting end communication parameters
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.0.5

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``GetAxleCommunicationParam()``"
    "Description", "Get end communication parameters"
    "Mandatory parameters", "NULL"
    "Default parameters", "NULL"
    "Return Value", "- errorcode Success-0 Failure- errcode 
    - ``baudRate``: baud rate: support 1-9600, 2-14400, 3-19200, 4-38400, 5-56000, 6-67600, 7-115200, 8-128000
    - ``dataBit``: data bit: data bit support (8,9), currently commonly used 8
    - ``stopBit``: stop bit: 1-1, 2-0.5, 3-2, 4-1.5, currently 1 is commonly used.
    - ``verify``: check digit: 0-None, 1-Odd, 2-Even, currently 0.
    - ``timeout``: timeout time: 1~1000ms, this value needs to be combined with the peripheral with the setting of reasonable time parameters
    - ``timeoutTimes``: timeout times: 1~10, mainly for timeout retransmission, reduce occasional exceptions to improve user experience
    - ``period``: periodic instruction time interval:1~1000ms, mainly used for the time interval between each issuance of periodic instructions"

Setting the end communication parameters
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.0.5

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``SetAxleCommunicationParam(baudRate, dataBit, stopBit, verify, timeout, timeoutTimes, period)``"
    "description", "set end communication parameters"
    "Required Parameters","- ``baudRate``: baud rate: supports 1-9600, 2-14400, 3-19200, 4-38400, 5-56000, 6-67600, 7-115200, 8-128000
    - ``dataBit``: data bit: data bit support (8,9), currently commonly used 8
    - ``stopBit``: stop bit: 1-1, 2-0.5, 3-2, 4-1.5, currently 1 is commonly used.
    - ``verify``: check digit: 0-None, 1-Odd, 2-Even, currently 0.
    - ``timeout``: timeout time: 1~1000ms, this value needs to be combined with the peripheral with the setting of reasonable time parameters
    - ``timeoutTimes``: timeout times: 1~10, mainly for timeout retransmission, reduce occasional exceptions to improve user experience
    - ``period``: periodic instruction time interval:1~1000ms, mainly used for the time interval between each issuance of periodic instructions"
    "Default parameters", "NULL"
    "Return Value", "Error Code Success-0 Failure- errcode "

Setting the end file transfer type
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.0.5

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``SetAxleFileType(type)``"
    "Description", "Set the end file transfer type"
    "Mandatory parameters", "- ``type``: 1-MCU upgrade file, 2-LUA file"
    "Default parameters", "NULL"
    "Return Value", "Error Code Success-0 Failure- errcode "

Setting Enable End LUA Execution
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.0.5

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``SetAxleLuaEnable(enable)``"
    "Description", "Set Enable End LUA Enforcement"
    "Mandatory parameters", "- ``enable``: 0 - not enabled; 1 - enabled"
    "Default parameters", "NULL"
    "Return Value", "Error Code Success-0 Failure- errcode "

End LUA file exception error recovery
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.0.5

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``SetRecoverAxleLuaErr(enable)``"
    "Description", "End LUA File Exception Error Recovery"
    "Mandatory parameters", "- ``status``: 0 - no recovery; 1 - recovery"
    "Default parameters", "NULL"
    "Return Value", "Error Code Success-0 Failure- errcode "

Get end LUA execution enable status
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.0.5

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``GetAxleLuaEnableStatus()``"
    "description", "Get end LUA execution enable state"
    "Mandatory parameters", "NULL"
    "Default parameters", "NULL"
    "Return Value", "- errorcode Success-0 Failure- errcode 
    - ``enable``: 0-don't enable; 1-enable"

Set End LUA End Device Enable Type
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``SetAxleLuaEnableDeviceType(self, forceSensorEnable, gripperEnable, IOEnable, dexhandEnable, suckerEnable=-1)``"
    "Description", "Set the end LUA end device enable type"
    "Required Parameters", "
    - ``forceSensorEnable``: Force sensor enable status, 0-not enabled; 1-enabled
    - ``gripperEnable``: Gripper enable status, 0-not enabled; 1-enabled
    - ``IOEnable``: IO device enable status, 0-not enabled; 1-enabled
    - ``dexhandEnable``: Dexterous hand enable status, 0-not enabled; 1-enabled
    - ``suckerEnable``: End suction cup device enable status, 0-not enabled; 1-enabled; default -1: when not passed or passed as -1, it is sent with the original four parameters, compatible with unupgraded controllers
    "
    "Default Parameters", "None"
    "Return Value", "Error code Success-0  Failure-errcode "

Get End LUA End Device Enable Type
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``GetAxleLuaEnableDeviceType()``"
    "Description", "Get the end LUA end device enable type"
    "Required Parameters", "None"
    "Default Parameters", "None"
    "Return Value", "- Error code Success-0  Failure-errcode 
    - ``forceSensorEnable``: Force sensor enable status, 0-not enabled; 1-enabled
    - ``gripperEnable``: Gripper enable status, 0-not enabled; 1-enabled
    - ``IOEnable``: IO device enable status, 0-not enabled; 1-enabled
    - ``dexhandEnable``: Dexterous hand enable status, 0-not enabled; 1-enabled
    - ``suckerEnable``: End suction cup device enable status, 0-not enabled; 1-enabled;
    "

Get Currently Configured End Devices
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``GetAxleLuaEnableDevice()``"
    "Description", "Get the currently configured end devices"
    "Required Parameters", "None"
    "Default Parameters", "None"
    "Return Value", "- Error code Success-0  Failure-errcode 
    - ``forceSensorEnable[8]``: Force sensor enable status, 0-not enabled; 1-enabled
    - ``gripperEnable[8]``: Gripper enable status, 0-not enabled; 1-enabled
    - ``IOEnable[8]``: IO device enable status, 0-not enabled; 1-enabled
    - ``dexhandEnable``: Dexterous hand enable status, 0-not enabled; 1-enabled
    - ``suckerEnable``: End suction cup enabled device number, 0-not enabled; 1-enabled (items 40~47 of the comma string)
    "

Set the enabled gripper action control functions
++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.0.5

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``SetAxleLuaGripperFunc(id, func)``"
    "Description", "Set the enabled gripper action control functions"
    "Required Parameters", "
    - ``id``: Gripper device number
    - ``func``: 0-gripper enable; 1-gripper initialization; 2-position setting; 3-speed setting; 4-torque setting; 6-read gripper status; 7-read initialization status; 8-read fault code; 9-read position; 10-read speed; 11-read torque; 12-set rotation count for rotary gripper; 13-set rotation speed for rotary gripper; 14-set rotation torque for rotary gripper; 15-read rotary gripper status; 16-read rotary gripper initialization status; 17-read rotary gripper rotation count; 18-read rotary gripper speed; 19-read rotary gripper torque; 20-multi-axis synchronous motion setting; 21-fault clear command; 22-single-axis running status; 23-all-axis running status;"
    "Default Parameters", "None"
    "Return Value", "Error code, 0-success; non-zero-error"

Get the enabled gripper action control functions
+++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.0.5

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``GetAxleLuaGripperFunc(id)``"
    "Description", "Get the enabled gripper action control functions"
    "Required Parameters", "- ``id``: Gripper device number"
    "Default Parameters", "None"
    "Return Value", "- Error code, 0-success; non-zero-error
    - ``func``: 0-gripper enable; 1-gripper initialization; 2-position setting; 3-speed setting; 4-torque setting; 6-read gripper status; 7-read initialization status; 8-read fault code; 9-read position; 10-read speed; 11-read torque; 12-set rotation count for rotary gripper; 13-set rotation speed for rotary gripper; 14-set rotation torque for rotary gripper; 15-read rotary gripper status; 16-read rotary gripper initialization status; 17-read rotary gripper rotation count; 18-read rotary gripper speed; 19-read rotary gripper torque; 20-multi-axis synchronous motion setting; 21-fault clear command; 22-single-axis running status; 23-all-axis running status;"

The Ethercat slave file is written by the robot
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.0.5

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``SlaveFileWrite(type,slaveID,fileName)``"
    "Description", "The Ethercat slave file is written by the robot"
    "Mandatory parameter", "- ``type``：Slave file type, 1- Upgrade slave file; 2- Upgrade the slave station configuration file
    - ``slaveID``：From the station number
    - ``fileName``：Upload the file name"
    "Default parameters", "NULL"
    "Return Value", "errorcode Success-0 Failure- errcode"


Upload the end Lua open protocol file
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.0.5

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``AxleLuaUpload(filePath)``"
    "Description", "Upload the end Lua open protocol file"
    "Mandatory parameter", "- ``filePath``：Local lua file path name .../AXLE_LUA_End_DaHuan.lua"
    "Default parameters", "NULL"
    "Return Value", "errorcode Success-0 Failure- errcode"

The robot Ethercat enters boot mode from the station
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.0.5

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``SetSysServoBootMode(filePath)``"
    "Description", "The robot Ethercat enters boot mode from the station"
    "Mandatory parameter", "NULL"
    "Default parameters", "NULL"
    "Return Value", "errorcode Success-0 Failure- errcode"

Example of LUA file manipulation code at the end of the robot
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: python
    :linenos: 

    from fairino import Robot
    # Establish a connection with the robot controller and return a robot object if the connection is successful
    robot = Robot.RPC('192.168.58.2')
    robot.AxleLuaUpload("D://zUP/AXLE_LUA_End_DaHuan.lua")
    param = [7, 8, 1, 0, 5, 3, 1]  # 对应AxleComParam参数
    robot.SetAxleCommunicationParam(7, 8, 1, 0, 5, 3, 1)
    error,getParam0,getParam1,getParam2,getParam3,getParam4,getParam5,getParam6 = robot.GetAxleCommunicationParam()
    print(f"GetAxleCommunicationParam param is:{getParam0} {getParam1} {getParam2} {getParam3} {getParam4} {getParam5} {getParam6}")
    robot.SetAxleLuaEnable(1)
    error,luaEnableStatus = robot.GetAxleLuaEnableStatus()
    robot.SetAxleLuaEnableDeviceType(0, 1, 0)
    error,forceEnable, gripperEnable, ioEnable = robot.GetAxleLuaEnableDeviceType()
    print(f"GetAxleLuaEnableDeviceType param is:{forceEnable} {gripperEnable} {ioEnable}")
    func = [1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1]
    robot.SetAxleLuaGripperFunc(1, func)
    error,getFunc = robot.GetAxleLuaGripperFunc(1)
    error,getforceEnable, getgripperEnable, getioEnable = robot.GetAxleLuaEnableDevice()
    print("\ngetforceEnable status:", end=" ")
    for i in range(8):
        print(f"{getforceEnable[i]},", end="")
    print("\ngetgripperEnable status:", end=" ")
    for i in range(8):
        print(f"{getgripperEnable[i]},", end="")
    print("\ngetioEnable status:", end=" ")
    for i in range(8):
        print(f"{getioEnable[i]},", end="")
    print()
    robot.ActGripper(1, 0)
    time.sleep(2)
    robot.ActGripper(1, 1)
    time.sleep(2)
    robot.MoveGripper(1, 90, 10, 100, 50000, 0, 0, 0, 0, 0)
    while True:
        error,pkg = robot.GetRobotRealTimeState()
        print(f"gripper pos is:{pkg.gripper_position}")
        time.sleep(0.1)
    robot.CloseRPC()


Obtain the status of the SmartTool button
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.1.2

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``GetSmarttoolBtnState()``"
    "Description", "Obtain the status of the SmartTool button"
    "Mandatory parameters", "NULL"
    "Default parameters", "NULL"
    "Return Value", "- Error Code Success-0 Failure- errcode 
    - ``state``: SmartTool handle button status (bit0:0- Communication is normal; 1- Communication disconnection; bit1- Undo operation bit2- Clear the program; bit3-A key bit4-B key bit5-C key bit6-D key bit7-E key bit8-IO key bit9- Manual automatic Starting from bit10"

SmartTool button code example
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

.. code-block:: python
    :linenos:

    from fairino import Robot
    import time
    # Establish a connection with the robot controller and return a robot object if the connection is successful
    robot = Robot.RPC('192.168.58.2')
    while True:
        error,state = robot.GetSmarttoolBtnState()
        print(f"{state:016b}")
        time.sleep(0.1)
        
Set the load detection before drag is started
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.1.6

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``SetTorqueDetectionSwitch(flag)``"
    "Description", "Set the load detection before drag is started"
    "Mandatory parameters", "- ``flag``：0- closed; 1- On"
    "Default parameters", "NULL"
    "Return Value", "Error Code Success-0 Failure- errcode"

Laser peripheral open and close function
+++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.1.6

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``LaserTrackingLaserOnOff(OnOff, weldId)``"
    "Description", "Laser peripheral open and close function"
    "Mandatory parameters", "- ``OnOff``：0- closed; 1- On"
    "Default parameters", "- ``weldId``：The default weld ID is 0"
    "Return Value", "Error Code Success-0 Failure- errcode"

Laser tracking start-end function
+++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.1.6

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``LaserTrackingTrackOnOff(OnOff, coordId)``"
    "Description", "Laser tracking start-end function"
    "Mandatory parameters", "- ``OnOff``：0- closed; 1- On
    - ``coordId``：Laser peripheral tool coordinate system No"
    "Default parameters", "NULL"
    "Return Value", "Error Code Success-0 Failure- errcode"

Laser positioning - Fixed direction
+++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.1.6

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``LaserTrackingSearchStart_xyz(direction, vel, distance, timeout, posSensorNum)``"
    "Description", "Laser positioning - Fixed direction"
    "Mandatory parameters", "- ``direction``：0-x+ 1-x- 2-y+ 3-y- 4-z+ 5-z-
    - ``vel``：Unit of speed %
    - ``distance``：The maximum positioning distance unit is mm
    - ``timeout``：The unit of seek timeout time is ms
    - ``posSensorNum``：The coordinate number of the tool calibrated by laser"
    "Default parameters", "NULL"
    "Return Value", "Error Code Success-0 Failure- errcode"

Laser positioning - in any direction
+++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.1.6

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``LaserTrackingSearchStart_point(directionPoint, vel, distance, timeout, posSensorNum)``"
    "Description", "Laser positioning - in any direction"
    "Mandatory parameters", "- ``directionPoint``：To the left of the xyz of the input point for positioning,[x,y,z]
    - ``vel``：Unit of speed %
    - ``distance``：The maximum positioning distance unit is mm
    - ``timeout``：The unit of seek timeout time is ms
    - ``posSensorNum``：The coordinate number of the tool calibrated by laser"
    "Default parameters", "NULL"
    "Return Value", "Error Code Success-0 Failure- errcode"

Laser IP configuration
+++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.1.6

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``LaserTrackingSensorConfig(ip, port)``"
    "Description", "Laser IP configuration"
    "Mandatory parameters", "- ``ip``：The ip address of the laser peripheral
    - ``port``：The port number of the laser peripheral"
    "Default parameters", "NULL"
    "Return Value", "Error Code Success-0 Failure- errcode"

Configuration of sampling period for laser peripherals
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.1.6

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``LaserTrackingSensorSamplePeriod(period)``"
    "Description", "Configuration of sampling period for laser peripherals"
    "Mandatory parameters", "- ``period``：The unit of sampling period for laser peripherals is ms"
    "Default parameters", "NULL"
    "Return Value", "Error Code Success-0 Failure- errcode"

Laser peripheral driver loading
+++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.1.6

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``LoadPosSensorDriver(type)``"
    "Description", "Laser peripheral driver loading"
    "Mandatory parameters", "- ``type``：Protocol type of the laser device driver: 101-Ruineng 102-Chuangxiang 103-Quanshi 104-Tongzhou 105-Aotai"
    "Default parameters", "NULL"
    "Return Value", "Error Code Success-0 Failure- errcode"

Laser peripheral driver unloading
+++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.1.6

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``UnLoadPosSensorDriver()``"
    "Description", "Laser peripheral driver unloading"
    "Mandatory parameters", "NULL"
    "Default parameters", "NULL"
    "Return Value", "Error Code Success-0 Failure- errcode"

Laser weld seam trajectory recording
+++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.1.6

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``LaserSensorRecord1(status, delayTime)``"
    "Description", "Laser weld seam trajectory recording"
    "Mandatory parameters", "- ``status``：0- Stop recording 1- Real-time tracking 2- Start recording
    - ``delayTime``：The delay time unit is ms"
    "Default parameters", "NULL"
    "Return Value", "Error Code Success-0 Failure- errcode"

Laser weld seam trajectory reproduction
+++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.1.6

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``LaserSensorReplay(delayTime, speed)``"
    "Description", "Laser weld seam trajectory reproduction"
    "Mandatory parameters", "- ``delayTime``：The delay time unit is ms
    - ``speed``：Unit of speed %"
    "Default parameters", "NULL"
    "Return Value", "Error Code Success-0 Failure- errcode"
    
Laser tracking reproduction
+++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.1.6

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``MoveLTR()``"
    "Description", "Laser tracking reproduction"
    "Mandatory parameters", "NULL"
    "Default parameters", "NULL"
    "Return Value", "Error Code Success-0 Failure- errcode"

Laser weld seam trajectory reproduction
+++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.1.6

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``LaserSensorRecordandReplay(delayMode, delayTime, delayDisExAxisNum, delayDis, sensitivePara, int trackMode, int triggerMode, double runTime, speed)``"
    "Description", "Laser Weld Seam Trajectory Replay"
    "Required Parameters", "- ``delayMode``: Mode 0-Delay Time 1-Delay Distance
    - ``delayTime``: Delay time in milliseconds (ms)
    - ``delayDisExAxisNum``: Extended Axis Number
    - ``delayDis``: Delay distance in millimeters (mm)
    - ``sensitivePara``: Compensation Sensitivity Coefficient
    - ``trackMode``: Fixed-point Tracking Type. 0-Extended Axis Asynchronous Motion; 1-Robot
    - ``triggerMode``: Fixed-point Tracking Trigger Method. 0-Tracking Duration; 1-IO
    - ``runTime``: Robot Fixed-point Tracking Duration in seconds (s)
    - ``speed``: Speed in percentage (%)"
    "Default Parameters", "None"
    "Return Value", "Error Code. Success - 0, Failure - errcode"

Movement to the starting point of weld record
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.1.6

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``MoveToLaserRecordStart(moveType, ovl)``"
    "Description", "Movement to the starting point of weld record"
    "Mandatory parameters", "- ``moveType``：0-PTP 1-LIN
    - ``ovl``：Speed unit %"
    "Default parameters", "NULL"
    "Return Value", "Error Code Success-0 Failure- errcode"

Movement to the end of the weld record
+++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.1.6

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``MoveToLaserRecordEnd(moveType, ovl)``"
    "Description", "Movement to the end of the weld record"
    "Mandatory parameters", "- ``moveType``：0-PTP 1-LIN
    - ``ovl``：Speed unit %"
    "Default parameters", "NULL"
    "Return Value", "Error Code Success-0 Failure- errcode"

Move to the laser sensor to find the site
+++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.1.6

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``MoveToLaserSeamPos(moveFlag, ovl, dataFlag, plateType, trackOffectType, offset)``"
    "Description", "Move to the laser sensor to find the site"
    "Mandatory parameters", "- ``moveFlag``：Motion type: 0-PTP; 1-LIN
    - ``ovl``：Speed scaling factor, 0-100
    - ``dataFlag``：Weld cache data selection: 0-execution planning data; 1- Perform logging data
    - ``plateType``：Plate type: 0-corrugated plate; 1- Corrugated board; 2- Fence board; 3- oil barrel; 4- Corrugated shell steel
    - ``trackOffectType``：Laser sensor offset type: 0-no offset; 1-base coordinate shift; 2- Tool coordinate offset; 3-Laser sensor raw data offset
    - ``offset``：Offset value"
    "Default parameters", "NULL"
    "Return Value", "Error Code Success-0 Failure- errcode"

Obtain the coordinate information of the laser sensor location
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.1.6

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``GetLaserSeamPos(trackOffectType, offset)``"
    "Description", "Obtain the coordinate information of the laser sensor location"
    "Mandatory parameters", "- ``trackOffectType``：Laser sensor offset type: 0-no offset; 1-base coordinate shift; 2- Tool coordinate offset; 3-Laser sensor raw data offset
    - ``offset``：Offset value"
    "Default parameters", "NULL"
    "Return Value", "- Error Code Success-0 Failure- errcode
    - ``jPos``：Joint position[°]
    - ``descPos``：Cartesian position[mm]
    - ``tool``：Tool coordinate system
    - ``user``：Workpiece coordinate system
    - ``exaxis``：Extension axis position[mm]"

Example of laser peripheral sensor parameter configuration and debugging code
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: python
    :linenos: 

    from fairino import Robot
    # Establish a connection with the robot controller and return a robot object if the connection is successful
    robot = Robot.RPC('192.168.58.2')
    robot.LaserTrackingSensorConfig("192.168.58.20", 5020)
    robot.LaserTrackingSensorSamplePeriod(20)
    robot.LoadPosSensorDriver(101)
    robot.LaserTrackingLaserOnOff(0, 0)
    time.sleep(3)
    robot.LaserTrackingLaserOnOff(1, 0)
    robot.CloseRPC()

Code example of laser trajectory scanning and trajectory reproduction
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: python
    :linenos: 

    from fairino import Robot
    # Establish a connection with the robot controller and return a robot object if the connection is successful
    robot = Robot.RPC('192.168.58.2')
    robot.OpenLuaUpload("D://zUP/CtrlDev_laser_ruiniu-0117.lua")
    time.sleep(2)
    robot.SetCtrlOpenLUAName(0, "CtrlDev_laser_ruiniu-0117.lua")
    robot.UnloadCtrlOpenLUA(0)
    robot.LoadCtrlOpenLUA(0)
    time.sleep(8)
    i = 0
    while i<10:
        startjointPos = [56.205, -117.951, 141.872, -118.149, -94.217, -122.176]
        startdescPose = [-97.552, -282.855, 26.675, 174.182, -1.338, -91.707]
        exaxisPos = [0.0] * 4
        offdese = [0.0] * 6
        robot.MoveL(desc_pos=startdescPose,tool= 1,user= 0,vel= 100,acc= 100,ovl= 100,blendR= -1,exaxis_pos= exaxisPos,search= 0,offset_flag= 0, offset_pos= offdese,overSpeedStrategy= 1,speedPercent= 1)
        robot.LaserSensorRecord1(2, 10)
        endjointPos = [68.809, -87.100, 121.120, -127.233, -95.038, -109.555]
        enddescPose = [-103.555, -464.234, 13.076, 174.179, -1.344, -91.709]
        robot.MoveL(desc_pos=enddescPose,tool= 1,user= 0,vel= 50,acc= 100,ovl= 100,blendR= -1,exaxis_pos= exaxisPos,search= 0,offset_flag= 0, offset_pos= offdese,overSpeedStrategy= 1,speedPercent= 1)
        robot.LaserSensorRecord1(0, 10)
        robot.MoveToLaserRecordStart(1, 30)
        robot.LaserSensorReplay(10, 100)
        robot.MoveLTR()
        robot.LaserSensorRecord1(0, 10)
        i = i+1
    robot.CloseRPC()

Code examples for laser locating and real-time tracking
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: python
    :linenos: 

    from fairino import Robot
    # Establish a connection with the robot controller and return a robot object if the connection is successful
    robot = Robot.RPC('192.168.58.2')
    robot.OpenLuaUpload("D://zUP/CtrlDev_laser_ruiniu-0117.lua")
    time.sleep(2)
    robot.SetCtrlOpenLUAName(0, "CtrlDev_laser_ruiniu-0117.lua")
    robot.UnloadCtrlOpenLUA(0)
    robot.LoadCtrlOpenLUA(0)
    time.sleep(8)
    time.sleep(8)
    i = 0
    while i < 10:
        startjointPos = [56.205, -117.951, 141.872, -118.149, -94.217, -122.176]
        startdescPose = [-97.552, -282.855, 26.675, 174.182, -1.338, -91.707]
        exaxisPos = [0.0] * 4
        offdese = [0.0] * 6
        directionPoint = [0.0] * 3
        robot.MoveL(desc_pos=startdescPose,tool= 1,user= 0,vel= 100,acc= 100,ovl= 100,blendR= -1,exaxis_pos= exaxisPos,search= 0,offset_flag= 0, offset_pos= offdese,overSpeedStrategy= 1,speedPercent= 1)
        robot.LaserTrackingSearchStart_xyz(3, 100, 300, 1000, 3)
        robot.LaserTrackingSearchStop()
        robot.MoveToLaserSeamPos(1, 30, 0, 0, 0, offdese)
        robot.LaserTrackingTrackOnOff(1, 3)
        endjointPos = [68.809, -87.100, 121.120, -127.233, -95.038, -109.555]
        enddescPose = [-103.555, -464.234, 13.076, 174.179, -1.344, -91.709]
        robot.MoveL(desc_pos=enddescPose,tool= 1,user= 0,vel= 20,acc= 100,ovl= 100,blendR= -1,exaxis_pos= exaxisPos,search= 0,offset_flag= 0, offset_pos= offdese,overSpeedStrategy= 1,speedPercent= 1)
        robot.LaserTrackingTrackOnOff(0, 3)
        i = i + 1
        print(i)
    robot.CloseRPC()

Code example of the extended axis synchronized with the robot for laser tracking
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: python
    :linenos: 

    from fairino import Robot
    # Establish a connection with the robot controller and return a robot object if the connection is successful
    robot = Robot.RPC('192.168.58.2')
    startexaxisPos = [0.0, 0.0, 0.0, 0.0]
    seamexaxisPos = [-10.0, 0.0, 0.0, 0.0]
    endexaxisPos = [-30.0, 0.0, 0.0, 0.0]
    offdese = [0.0] * 6
    seamjointPos = [0.0] * 6
    seamdescPose = [0.0] * 6
    i=0
    while i < 10:
        startjointPos = [58.337, -119.628, 146.037, -116.358, -92.224, -117.654]
        startdescPose = [-53.375, -255.363, 0.919, 178.054, 1.077, -94.026]
        robot.ExtAxisSyncMoveJ(joint_pos=startjointPos, tool=1,user= 0,vel= 100,acc= 100, ovl=100,exaxis_pos= startexaxisPos,blendT= -1,offset_flag= 0,offset_pos= offdese)
        ret = robot.LaserTrackingSearchStart_xyz(3, 100, 300, 1000, 2)
        robot.LaserTrackingSearchStop()
        tool = 0
        user = 0
        rnte, seamjointPos, seamdescPose, tool, user, startexaxisPos = robot.GetLaserSeamPos(0, offdese)
        print(f"{seamjointPos[0]},{seamjointPos[1]},{seamjointPos[2]},{seamjointPos[3]},{seamjointPos[4]},{seamjointPos[5]},{seamdescPose[0]},{seamdescPose[1]},{seamdescPose[2]},{seamdescPose[3]},{seamdescPose[4]},{seamdescPose[5]}")
        if ret == 0:
            robot.ExtAxisSyncMoveJ(joint_pos=seamjointPos, tool=1,user= 0,vel= 100,acc= 100, ovl=100,exaxis_pos= seamexaxisPos,blendT= -1,offset_flag= 0,offset_pos= offdese)
            robot.LaserTrackingTrackOnOff(1, 2)
            endjointPos = [70.580, -90.918, 126.593, -125.154, -92.162, -105.403]
            enddescPose = [-53.375, -419.020, 0.920, 178.054, 1.076, -94.026]
            robot.ExtAxisSyncMoveL(desc_pos=enddescPose, tool=1,user= 0,vel= 20,acc= 100, ovl=100,blendR= -1,exaxis_pos= endexaxisPos,offset_pos= offdese)
            robot.LaserTrackingTrackOnOff(0, 2)
        i = i+1
        print(i)
    robot.CloseRPC()

Control Array Suction Cup
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.1.5

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``SetSuckerCtrl(slaveID, len, ctrlValue)``"
    "Description", "Control array suction cup"
    "Required Parameters", "- ``slaveID``: Slave station number
    - ``len``: Length
    - ``ctrlValue``: Control value 1-Suction at maximum vacuum 2-Suction at set vacuum 3-Stop suction"
    "Default Parameters", "None"
    "Return Value", "Error code Success-0 Failure-errcode"

Get Array Suction Cup Status
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.1.5

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``GetSuckerState(slaveID)``"
    "Description", "Get array suction cup status"
    "Required Parameters", "- ``slaveID``: Slave station number"
    "Default Parameters", "None"
    "Return Value", "- Error code Success-0 Failure-errcode
    - ``state``: Suction status 0-Object released 1-Workpiece suction successful 2-No object suctioned 3-Object detached
    - ``pressValue``: Current vacuum pressure unit kPa
    - ``error``: Current error code of the suction cup"

Wait for Suction Cup Status
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.1.5

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``WaitSuckerState(slaveID, state, ms)``"
    "Description", "Wait for suction cup status"
    "Required Parameters", "- ``slaveID``: Slave station number
    - ``state``: Suction status 0-Object released 1-Workpiece suction successful 2-No object suctioned 3-Object detached
    - ``ms``: Maximum waiting time"
    "Default Parameters", "None"
    "Return Value", "Error code Success-0 Failure-errcode"

Array Suction Cup Control Command Code Example
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.1.5

.. code-block:: python
    :linenos:

    from fairino import Robot
    # Establish connection with robot controller, returns a robot object upon successful connection
    robot = Robot.RPC('192.168.58.2')
    robot.OpenLuaUpload("C://Project/PeripheralSDK/CtrlDev_sucker.lua")
    time.sleep(2)
    robot.UnloadCtrlOpenLUA(1)
    robot.LoadCtrlOpenLUA(1)
    time.sleep(1)
    ctrl = bytearray(20)
    ctrl[0] = 1
    robot.SetSuckerCtrl(0, 1, ctrl)
    for i in range(100):
        rtn, state, press_value, error = robot.GetSuckerState(1)
        print(f"sucker1 state is {state}, pressValue is {press_value}, error num is {error}")
        rtn, state, press_value, error = robot.GetSuckerState(12)
        print(f"sucker12 state is {state}, pressValue is {press_value}, error num is {error}")
        time.sleep(0.1)
    ret = robot.WaitSuckerState(1, 1, 100)
    print(f"WaitSuckerState result is {ret}")
    ctrl[0] = 3
    robot.SetSuckerCtrl(1, 1, ctrl)
    robot.SetSuckerCtrl(12, 1, ctrl)
    robot.CloseRPC()

Upload Open Protocol Lua File
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.1.5

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``OpenLuaUpload(filePath)``"
    "Description", "Upload open protocol Lua file"
    "Required Parameters", "- ``filePath``: Local open protocol Lua file path name"
    "Default Parameters", "None"
    "Return Value", "Error code Success-0 Failure-errcode"

Get Slave Station Board Parameters
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.1.5

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``GetFieldBusConfig()``"
    "Description", "Get slave station board parameters"
    "Required Parameters", "None"
    "Default Parameters", "None"
    "Return Value", "- Error code Success-0 Failure-errcode
    - ``type``: 0-Ethercat, 1-CClink, 3-Ethercat, 4-EIP
    - ``version``: Protocol version
    - ``connState``: 0-Not connected 1-Connected"

Write Slave Station DO
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.1.5

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``FieldBusSlaveWriteDO(DOIndex, writeNum, status)``"
    "Description", "Write slave station DO"
    "Required Parameters", "- ``DOIndex``: DO number
    - ``writeNum``: Number to write
    - ``status``: Value to write, maximum 8"
    "Default Parameters", "None"
    "Return Value", "Error code Success-0 Failure-errcode"

Write Slave Station AO
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.1.5

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``FieldBusSlaveWriteAO(AOIndex, writeNum, status)``"
    "Description", "Write slave station AO"
    "Required Parameters", "- ``AOIndex``: AO number
    - ``writeNum``: Number to write
    - ``status``: Value to write, maximum 8"
    "Default Parameters", "None"
    "Return Value", "Error code Success-0 Failure-errcode"

Read Slave Station DI
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.1.5

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``FieldBusSlaveReadDI(DIIndex, readNum)``"
    "Description", "Read slave station DI"
    "Required Parameters", "- ``DIIndex``: DI number
    - ``readNum``: Number to read"
    "Default Parameters", "None"
    "Return Value", "- Error code Success-0 Failure-errcode
    - ``status[8]``: Read values, maximum 8"

Read Slave Station AI
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.1.5

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``FieldBusSlaveReadAI(AIIndex, readNum)``"
    "Description", "Read slave station AI"
    "Required Parameters", "- ``AIIndex``: AI number
    - ``readNum``: Number to read"
    "Default Parameters", "None"
    "Return Value", "- Error code Success-0 Failure-errcode
    - ``status[8]``: Read values, maximum 8"

Wait for Extended DI Input
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.1.5

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``FieldBusSlaveWaitDI(DIIndex, status, waitMs)``"
    "Description", "Wait for extended DI input"
    "Required Parameters", "- ``DIIndex``: DI number
    - ``status``: 0-Low level; 1-High level
    - ``waitMs``: Maximum waiting time (ms)"
    "Default Parameters", "None"
    "Return Value", "Error code Success-0 Failure-errcode"

Wait for Extended AI Input
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.1.5

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``FieldBusSlaveWaitAI(AIIndex, waitType, value, waitMs)``"
    "Description", "Wait for extended AI input"
    "Required Parameters", "- ``AIIndex``: AI number
    - ``waitType``: 0-Greater than; 1-Less than
    - ``value``: AI value
    - ``waitMs``: Maximum waiting time (ms)"
    "Default Parameters", "None"
    "Return Value", "Error code Success-0 Failure-errcode"

Slave Station Mode Related Interface Command Code Example
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: python SDK-v2.1.5

.. code-block:: python
    :linenos:

    from fairino import Robot
    # Establish connection with robot controller, returns a robot object upon successful connection
    robot = Robot.RPC('192.168.58.2')
    robot.OpenLuaUpload("D://zUP/Peripheral/CtrlDev_field.lua")
    time.sleep(2)
    robot.SetCtrlOpenLUAName(3,"CtrlDev_field.lua")
    robot.UnloadCtrlOpenLUA(3)
    robot.LoadCtrlOpenLUA(3)
    time.sleep(8)
    rtn,type, version, conn_state = robot.GetFieldBusConfig()
    print(f"type is {type}, version is {version}, connState is {conn_state}")
    # Write digital outputs
    ctrl = [1, 0, 1]  # DO0=1, DO1=0, DO2=1
    robot.FieldBusSlaveWriteDO(0, 3, ctrl)
    # Write analog output
    ctrl_ao = [0x1000]  # AO2 = 0x1000
    robot.FieldBusSlaveWriteAO(2, 1, ctrl_ao)
    for i in range(100):
        rtn,di = robot.FieldBusSlaveReadDI(0, 4)
        print(f"DI0 is {di[0]}, DI1 is {di[1]}, DI2 is {di[2]}, DI3 is {di[3]}")
        rtn, ai = robot.FieldBusSlaveReadAI(0, 3)
        print(f"AI0 is {ai[0]}, AI1 is {ai[1]}, AI2 is {ai[2]}")
        time.sleep(0.01)
    ret = robot.FieldBusSlaveWaitDI(0, 1, 100)
    print(f"FieldBusSlaveWaitDI result is {ret}")
    ret = robot.FieldBusSlaveWaitAI(0, 0, 400.00, 100)
    print(f"FieldBusSlaveWaitAI result is {ret}")
    robot.CloseRPC()

End-Effector Transparent Transmission Function Enable/Disable SDK Interface
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``SetAxleGenComEnable(mode)``"
    "Description", "Enable end-effector general transparent transmission function"
    "Required Parameters", "- ``mode``: Enable, 0-disable, 1-enable"
    "Default Parameters", "None"
    "Return Value", "Error code Success-0 Failure-errcode"

End-Effector Transparent Transmission Function Non-Periodic Data Transmission and Reception SDK Interface
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``SndRcvAxleGenComCmdData(len_snd, sndBuff, len_rcv)``"
    "Description", "End-effector sends non-periodic data and waits for response"
    "Required Parameters", "
    - ``len_snd``: Length of data to send;
    - ``sndBuff[]``: Data to send;
    - ``len_rcv``: Length of data to receive;
    - ``rcvBuff[]``: Response data;"
    "Default Parameters", "None"
    "Return Value", "Error code Success-0 Failure-errcode"

Code Example for Non-Periodic Data Communication of DIO Health Care Moxibustion Head Based on End-Effector Transparent Transmission Function
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: python
    :linenos: 

    from time import sleep
    from fairino import Robot
    from ctypes import sizeof
    # Establish connection with robot controller, returns a robot object upon successful connection
    robot = Robot.RPC('192.168.58.2')

    import time


    def testAxleGenCom(self):

        led_on = [0xAB, 0xBA, 0x12, 0x01, 0x01, 0x79]
        led_off = [0xAB, 0xBA, 0x12, 0x01, 0x00, 0x78]
        version = [0xAB, 0xBA, 0x11, 0x00, 0x76]
        state = [0xAB, 0xBA, 0x1B, 0x01, 0xAA, 0x2B]
        cycleState = [0xAB, 0xBA, 0x12, 0x01, 0x00, 0x78]
        cnt = 1

        p1Joint = [88.708, -86.178, 140.989, -141.825, -89.162, -49.879]
        p1Desc = [188.007, -377.850, 260.207, 178.715, 2.823, -131.466]
        p2Joint = [112.131, -75.554, 126.989, -139.027, -88.044, -26.477]
        p2Desc = [368.003, -377.848, 260.211, 178.715, 2.823, -131.465]

        exaxisPos = [0, 0, 0, 0]
        offdese = [0, 0, 0, 0, 0, 0]

        # Enable end-effector transparent transmission function
        robot.SetAxleGenComEnable(1)
        robot.SetAxleLuaEnable(1)

        while cnt <= 10000:
            # Read version number
            ret,rcvdata = robot.SndRcvAxleGenComCmdData(len_snd=5, sndBuff=version, len_rcv=10)
            print(ret)
            print(rcvdata)
            print(f"hard version : {rcvdata[4]},hard code:{rcvdata[5]}, soft version:{rcvdata[6]} {rcvdata[7]}, soft code:{rcvdata[8]}")
            if ret != 0:
                break
            time.sleep(1)
            # Read moxibustion head presence status
            ret,rcvdata = robot.SndRcvAxleGenComCmdData(6, state, 6)
            print(f"state : {rcvdata[4]} ")
            time.sleep(1)
            # Turn on moxibustion head laser
            ret,rcvdata = robot.SndRcvAxleGenComCmdData(6, led_on, 6)
            print(f"led on rcv data is: {rcvdata[0]}, {rcvdata[1]}, {rcvdata[2]}, {rcvdata[3]}, {rcvdata[4]}, {rcvdata[5]}")
            robot.MoveJ(joint_pos=p1Joint, tool=0, user=0, vel=100, acc=100, ovl=100, exaxis_pos=exaxisPos, blendT=-1,
                            offset_flag=0, offset_pos=offdese)
            time.sleep(4)
            # Turn off moxibustion head laser
            ret, rcvdata = robot.SndRcvAxleGenComCmdData(6, led_off, 6)
            print(f"led off rcv data is: {rcvdata[0]}, {rcvdata[1]}, {rcvdata[2]}, {rcvdata[3]}, {rcvdata[4]}, {rcvdata[5]}")
            robot.MoveJ(joint_pos=p2Joint, tool=0, user=0, vel=100, acc=100, ovl=100, exaxis_pos=exaxisPos, blendT=-1,offset_flag=0, offset_pos=offdese)
            time.sleep(1)
            print(f"***********************complate No. {cnt} SDK test*****************************")
            cnt = cnt + 1

        robot.CloseRPC()
        return 0

    testAxleGenCom(robot)
    
Download Open Protocol Lua File
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``OpenLuaDownload(fileName, savePath)``"
    "Description", "Download open protocol Lua file"
    "Required Parameters", "
    - ``fileName``: Open protocol file name `CtrlDev_XXX.lua`;
    - ``savePath``: Path to save the open protocol file;
    "
    "Default Parameters", "None"
    "Return Value", "Error code Success-0 Failure-errcode"
    
Delete Specified Open Protocol Lua File
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``OpenLuaDelete(fileName)``"
    "Description", "Delete specified open protocol Lua file"
    "Required Parameters", "
    - ``fileName``: Name of the open protocol Lua file to delete `CtrlDev_XXX.lua`
    "
    "Default Parameters", "None"
    "Return Value", "Error code Success-0 Failure-errcode"
    
Delete All Open Protocol Lua Files
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``AllOpenLuaDelete()``"
    "Description", "Delete all open protocol Lua files"
    "Required Parameters", "None"
    "Default Parameters", "None"
    "Return Value", "Error code Success-0 Failure-errcode"

Open Protocol Lua File Operation SDK Code Example
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: python
    :linenos: 

    from time import sleep
    import time
    from fairino import Robot

    # Establish connection with robot controller
    robot = Robot.RPC('192.168.58.2')


    def TestCtrlOpenLuaOperate(self):
        # Upload Lua file to robot
        rtn = robot.OpenLuaUpload("D://zUP/openlua/CtrlDev_WELDING_A.lua")
        print(f"OpenLuaUpload rtn is {rtn}")
        
        rtn = robot.OpenLuaUpload("D://zUP/openlua/CtrlDev_SWDPOLISH.lua")
        print(f"OpenLuaUpload rtn is {rtn}")
        
        # Download Lua file from robot
        rtn = robot.OpenLuaDownload("CtrlDev_WELDING_A.lua", "D://zDOWN/")
        print(f"OpenLuaDownload rtn is {rtn}")
        
        rtn = robot.OpenLuaDownload("CtrlDev_SWDPOLISH.lua", "D://zDOWN/")
        print(f"OpenLuaDownload rtn is {rtn}")
        
        # Set control open protocol Lua name
        rtn = robot.SetCtrlOpenLUAName(0, "CtrlDev_WELDING_A.lua")
        print(f"SetCtrlOpenLUAName rtn is {rtn}")
        
        rtn = robot.SetCtrlOpenLUAName(1, "CtrlDev_SWDPOLISH.lua")
        print(f"SetCtrlOpenLUAName rtn is {rtn}")
        
        # Get control open protocol Lua name
        rtn, name = robot.GetCtrlOpenLUAName()
        print(f"ctrl open lua names : {name[0]}, {name[1]}, {name[2]}, {name[3]}")
        
        # Load control open protocol Lua
        rtn = robot.LoadCtrlOpenLUA(1)
        print(f"LoadCtrlOpenLUA rtn is {rtn}")
        time.sleep(2)
        
        # Unload control open protocol Lua
        rtn = robot.UnloadCtrlOpenLUA(1)
        print(f"UnloadCtrlOpenLUA rtn is {rtn}")
        
        # Delete specified Lua file
        rtn = robot.OpenLuaDelete("CtrlDev_WELDING_A.lua")
        print(f"OpenLuaDelete rtn is {rtn}")
        
        # Delete all Lua files
        rtn = robot.AllOpenLuaDelete()
        print(f"AllOpenLuaDelete rtn is {rtn}")
        
        # Close connection
        robot.CloseRPC()
        time.sleep(1)


    # Call test function
    TestCtrlOpenLuaOperate(robot)

Control Dexterous Hand Motion
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``SetDexterousHandsMove(self, idstart, slaveNum, pos, speed, force, max_time)``"
    "Description", "Control dexterous hand motion"
    "Required Parameters", "
    - ``idstart``: Starting slave station number;
    - ``slaveNum``: Number of slaves;
    - ``pos[16]``: Position (-360~360);
    - ``speed[16]``: Speed percentage, range [0~100];
    - ``force[16]``: Torque percentage, range [0~100];
    - ``max_time``: Maximum wait time, range [0~30000], unit ms;"
    "Default Parameters", "None"
    "Return Value", "Error code, 0-success; non-zero-error"
        
Control Dexterous Hand Reset and Activation
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``SetDexterousHandsAct(self, id, act)``"
    "Description", "Control dexterous hand reset and activation"
    "Required Parameters", "
    - ``id``: Slave station number;
    - ``act``: 0-reset 1-activate"
    "Default Parameters", "None"
    "Return Value", "Error code, 0-success; non-zero-error"
        
Clear Dexterous Hand Error
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``ClearDexterousHandsError(self)``"
    "Description", "Clear dexterous hand error"
    "Required Parameters", "None"
    "Default Parameters", "None"
    "Return Value", "Error code, 0-success; non-zero-error"
    
Set Enabled Dexterous Hand Action Control Functions
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``SetDexterousHandsFunc(self, id, func)``"
    "Description", "Set enabled dexterous hand action control functions"
    "Required Parameters", "
    - ``id``: Dexterous hand slave station number;
    - ``func``: Function array, 32 elements
        0-grip trigger, 1-gripper initialization, 2-position setting, 3-speed setting, 4-torque setting,
        6-read gripper status, 7-read initialization status, 8-read fault code, 9-read position, 10-read speed,
        11-read torque, 12-rotation count setting, 13-rotation speed setting, 14-rotation torque setting,
        15-read rotary gripper status, 16-read rotary initialization status, 17-read rotation count, 18-read rotation speed,
        19-read rotation torque, 20-multi-axis synchronous motion setting, 21-fault clear command, 22-single-axis running status,
        23-all-axis running status"
    "Default Parameters", "None"
    "Return Value", "Error code, 0-success; non-zero-error"
    
Get Enabled Dexterous Hand Action Control Functions
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``GetDexterousHandsFunc(self, id)``"
    "Description", "Get enabled dexterous hand action control functions"
    "Required Parameters", "
    - ``id``: Dexterous hand slave station number;
    - ``func``: Function array, 32 elements
        0-grip trigger, 1-gripper initialization, 2-position setting, 3-speed setting, 4-torque setting,
        6-read gripper status, 7-read initialization status, 8-read fault code, 9-read position, 10-read speed,
        11-read torque, 12-rotation count setting, 13-rotation speed setting, 14-rotation torque setting,
        15-read rotary gripper status, 16-read rotary initialization status, 17-read rotation count, 18-read rotation speed,
        19-read rotation torque, 20-multi-axis synchronous motion setting, 21-fault clear command, 22-single-axis running status,
        23-all-axis running status"
    "Default Parameters", "None"
    "Return Value", "Error code, 0-success; non-zero-error"

End-Effector Dexterous Hand Configuration and Motion Code Example  
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: python
    :linenos:  
     
    from fairino import Robot
    import time
    robot = Robot.RPC('192.168.58.2')

    def main(self):

        id = 1                 
        slaveNum = 4         
        max_time = 8000      
        speed = [0] * 16     
        force = [0] * 16     

        for i in range(16):
            force[i] = 50 if i < 4 else 0

        def set_positions(v1, v2, v3, v4):
            pos = [0.0] * 16
            pos[0] = v1
            pos[1] = v2
            pos[2] = v3
            pos[3] = v4
            return pos

        j1 = [-53.426,-85.916,109.280,-86.236,-96.663,-28.560]
        j2 = [-91.877,-85.917,109.281,-86.236,-96.663,-28.560]
        epos = [0, 0, 0, 0]
        offset_pos = [0, 0, 0, 0, 0, 0]

        ret = robot.ClearDexterousHandsError()
        print(f"ClearDexterousHandsError -> {ret}")

        setFunc = [0] * 32
        setFunc[2] = 1   
        setFunc[4] = 1   
        setFunc[9] = 1   
        setFunc[10] = 1  
        setFunc[11] = 1  
        setFunc[22] = 1  

        ret = robot.SetDexterousHandsFunc(id, setFunc)
        print(f"SetDexterousHandsFunc(enable + init + position/torque functions enabled) -> {ret}")

        ret, getFunc = robot.GetDexterousHandsFunc(id)
        print(f"GetDexterousHandsFunc -> {ret}")
        if ret == 0:
            print("GetDexterousHandsFunc :")
            for i in range(len(getFunc)):
                print(f"  [{i}]={getFunc[i]}", end="")
                if (i + 1) % 8 == 0:
                    print()  
                elif i < len(getFunc) - 1:
                    print(", ", end="")
            if len(getFunc) % 8 != 0:

        ret = robot.SetDexterousHandsAct(id, 1)
        print(f"SetDexterousHandsAct() -> {ret}")
        if ret != 0:
            return
            pos = set_positions(20, 20, 20, 20)
        ret = robot.SetDexterousHandsMove(id, slaveNum, pos, speed, force, max_time)
        print(f"ret: {ret}")
        time.sleep(5)

        for iteration in range(1, 11):
            robot.MoveJ(joint_pos=j1, tool=1, user=0, vel=100, acc=100, ovl=100,
                        exaxis_pos=epos, blendT=-1, offset_flag=0, offset_pos=offset_pos)

            pos = set_positions(10, 10, 10, 10)
            ret = robot.SetDexterousHandsMove(id, slaveNum, pos, speed, force, max_time)
            time.sleep(1)

            robot.MoveJ(joint_pos=j2, tool=1, user=0, vel=100, acc=100, ovl=100,
                        exaxis_pos=epos, blendT=-1, offset_flag=0, offset_pos=offset_pos)

            pos = set_positions(50, 50, 50, 50)
            ret = robot.SetDexterousHandsMove(id, slaveNum, pos, speed, force, max_time)
            time.sleep(1)

    main(robot)    

Wait for Gripper Motion Status
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``GripperWaitMotionDone(self, status, timeout, strategy, type)``"
    "Description", "Wait for gripper motion status"
    "Required Parameters", "
    - ``status``：0-motion not completed, 1-motion completed with no object detected, 2-motion completed with object detected 3-Motion completed and object dropped detected
    - ``timeout``：Timeout (ms), -1 for infinite wait
    - ``strategy``：0-stop with error, 1-continue running
    - ``type``：0-parallel gripper, 1-rotary gripper
    "
    "Default Parameters", "None"
    "Return Value", "Error code, 0-success; non-zero-error"    

Wait for Gripper Motion Status Code Example    
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: python
    :linenos:  

    from fairino import Robot
    import time

    def main():
        # Establish connection with the robot controller
        robot = Robot.RPC('192.168.58.2')
        time.sleep(0.5)  # Wait for connection and data reception

        print("========== Gripper Motion Done Test ==========")

        # Open the gripper
        rtn = robot.MoveGripper(2, 50, 50, 100, 30000, 0, 0, 0, 0, 0)
        print(f"MoveGripper(open) ret={rtn}")
        time.sleep(2)
        rtn, pkg = robot.GetRobotRealTimeState()
        print(f"gripper_motiondone {pkg.gripper_motiondone}")

        # Close the gripper
        rtn = robot.MoveGripper(2, 90, 100, 100, 30000, 0, 0, 0, 0, 0)
        print(f"MoveGripper(close) ret={rtn}")
        time.sleep(2)
        rtn, pkg = robot.GetRobotRealTimeState()
        print(f"gripper_motiondone {pkg.gripper_motiondone}")

        # Wait for motion done, no object detected, timeout 5s, stop with error
        rtn = robot.GripperWaitMotionDone(2, 5000, 0, 0)
        print(f"GripperWaitMotionDone(no object detected) ret={rtn}")

        # Loop and query gripper motion status
        while True:
            rtn, status = robot.GetGripperMotionDone()
            print(f"motion status:{status[0]},{status[1]}\n")

            rtn, pkg = robot.GetRobotRealTimeState()
            print(f"error code {pkg.main_code},{pkg.sub_code}")

            time.sleep(0.5)

        # Close connection (never reached due to infinite loop)
        robot.CloseRPC()

    if __name__ == "__main__":
        main() 

Laser Recording Replay + Extended Axis Asynchronous Motion + Fixed-Point Weave Code Example    
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: python
    :linenos:         

    def test_laser_record_replay_exaxis_with_wave():
    print("\n========== Laser Recording Replay + Extended Axis Asynchronous Motion + Fixed-Point Weave ==========")

    startjointPos = [105.600,-65.393,-93.638,-79.687,79.175,134.046]
    startdescPose = [42.376,533.597,362.564,-34.957,-0.564,169.063]
    endjointPos = [105.600,-65.393,-93.638,-79.687,79.175,134.046]
    enddescPose = [42.376,533.597,362.564,-34.957,-0.564,169.063]
    offdese = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

    # MoveJ to safe point (Extended axis 0,134.296,0,0)
    rtn = robot.MoveJ(joint_pos=startjointPos, desc_pos=startdescPose, tool=5, user=0,
                        vel=100, acc=100, ovl=50, exaxis_pos=[0, 134.296, 0, 0],
                        blendT=-1, offset_flag=0, offset_pos=offdese)
    print(f"MoveJ start: {rtn}")

    # Extended axis asynchronous motion to start point 74.335
    rtn = robot.ExtAxisMove([0, 74.335, 0, 0], 50, -1)
    print(f"ExtAxisMove 74.335: {rtn}")
    time.sleep(3)

    # MoveL to start point
    rtn = robot.MoveL(joint_pos=endjointPos, desc_pos=enddescPose, tool=5, user=0,
                        vel=100, acc=100, ovl=50, blendR=-1, offset_flag=0,
                        exaxis_pos=[0, 74.335, 0, 0], search=0,
                        offset_pos=offdese)
    print(f"MoveL end: {rtn}")

    # Start laser recording
    rtn = robot.LaserSensorRecord1(2, 10)
    print(f"LaserSensorRecord start: {rtn}")

    # Extended axis moves to 134.296 during recording
    rtn = robot.ExtAxisMove([0, 134.296, 0, 0], 50, -1)
    print(f"ExtAxisMove 134.296: {rtn}")
    time.sleep(3)

    # Stop laser recording
    rtn = robot.LaserSensorRecord1(0, 10)
    print(f"LaserSensorRecord stop: {rtn}")

    # Extended axis returns to 74.335, MoveL back to start point
    rtn = robot.ExtAxisMove([0, 74.335, 0, 0], 50, -1)
    print(f"ExtAxisMove back: {rtn}")

    # MoveL to start point
    rtn = robot.MoveL(joint_pos=endjointPos, desc_pos=enddescPose, tool=5, user=0,
                        vel=100, acc=100, ovl=50, blendR=-1, offset_flag=0,
                        exaxis_pos=[0, 74.335, 0, 0], search=0,
                        offset_pos=offdese)
    print(f"MoveL back: {rtn}")

    # PTP move to laser record weld start point
    rtn = robot.MoveToLaserRecordStart(0, 30)
    print(f"MoveToLaserRecordStart: {rtn}")

    # Start replay
    rtn = robot.LaserSensorRecord1(3, 10)
    print(f"LaserSensorRecord replay: {rtn}")

    # Start fixed-point weave
    refPoint = [49.381,533.608,362.556,-34.961,-0.564,169.062]
    rtn = robot.OriginPointWeaveStart(0, 1, refPoint, 5)
    print(f"OriginPointWeaveStart: {rtn}")

    # Extended axis moves to 134.296 during weaving
    rtn = robot.ExtAxisMove([0, 134.296, 0, 0], 50, -1)
    print(f"ExtAxisMove replay: {rtn}")

    # Stop weave
    rtn = robot.OriginPointWeaveEnd()
    print(f"OriginPointWeaveEnd: {rtn}")

    # Stop replay
    rtn = robot.LaserSensorRecord1(0, 10)
    print(f"LaserSensorRecord stop: {rtn}") 

Laser Recording Replay + Normal Weave Code Example   
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: python
    :linenos:   

    def test_laser_reproduce_normal_weave():
    print("\n========== Laser Recording Replay + Normal Weave ==========")

    startjointPos = [68.930,-70.217,-121.821,-75.522,91.216,137.289]
    startdescPose = [216.097,304.517,34.164,-3.871,0.792,132.864]
    endjointPos = [58.092,-78.843,-115.569,-73.420,91.662,126.457]
    enddescPose = [296.276,307.453,34.803,-3.868,0.783,132.864]
    offdese = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

    time.sleep(1)

    # MoveL to start position (Extended axis 0,174.957,0,0)
    rtn = robot.MoveL(joint_pos=startjointPos, desc_pos=startdescPose, tool=5, user=0,
                        vel=100, acc=100, ovl=100, blendR=-1, offset_flag=0,
                        exaxis_pos=[0, 174.957, 0, 0], search=0,
                        offset_pos=offdese)
    print(f"MoveL start: {rtn}")

    # Start laser recording
    rtn = robot.LaserSensorRecord1(2, 10)
    print(f"LaserSensorRecord start: {rtn}")

    # MoveL to end position
    rtn = robot.MoveL(joint_pos=endjointPos, desc_pos=enddescPose, tool=5, user=0,
                        vel=100, acc=100, ovl=100, blendR=-1, offset_flag=0,
                        exaxis_pos=[0, 174.957, 0, 0], search=0,
                        offset_pos=offdese)
    print(f"MoveL end: {rtn}")

    # Stop laser recording
    rtn = robot.LaserSensorRecord1(0, 10)
    print(f"LaserSensorRecord stop: {rtn}")

    # MoveL back to start position
    rtn = robot.MoveL(joint_pos=startjointPos, desc_pos=startdescPose, tool=5, user=0,
                        vel=100, acc=100, ovl=100, blendR=-1, offset_flag=0,
                        exaxis_pos=[0, 174.957, 0, 0], search=0,
                        offset_pos=offdese)
    print(f"MoveL back: {rtn}")

    # LIN move to laser record weld start point
    rtn = robot.MoveToLaserRecordStart(1, 30)
    print(f"MoveToLaserRecordStart: {rtn}")

    # Start normal weave
    rtn = robot.WeaveStart(0)
    print(f"WeaveStart: {rtn}")

    # Start record replay
    rtn = robot.LaserSensorRecord1(3, 10)
    print(f"LaserSensorRecord replay: {rtn}")

    # Laser track replay motion
    rtn = robot.MoveLTR()
    print(f"MoveLTR: {rtn}")
    time.sleep(3)

    # Stop record replay
    rtn = robot.LaserSensorRecord1(0, 10)
    print(f"LaserSensorRecord stop: {rtn}")

    # Stop normal weave
    rtn = robot.WeaveEnd(0)
    print(f"WeaveEnd: {rtn}")        

Set Enable End Suction Cup Action Control Function Codes
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``SetAxleSuckerFunc(self, id, func)``"
    "Description", "Set enable end suction cup action control function codes"
    "Required Parameters", "
    - ``id``: Station number
    - ``func``: Function code array, length 16, indices 0~15 correspond to Bit0~Bit15, 0-suction cup initialization; 1-set channel 1 maximum vacuum; 2-set channel 1 minimum vacuum;
        3-set channel 2 maximum vacuum; 4-set channel 2 minimum vacuum; 5-read channel 1 status; 6-read channel 2 status;
        7-read initialization status; 8-read fault code; 9-read channel 1 actual vacuum; 10-read channel 2 actual vacuum;
        11-channel 1 control enable; 12-channel 2 control enable;
        Each item: 0-not enabled; 1-enabled"
    "Default Parameters", "None"
    "Return Value", "Error code Success-0  Failure-errcode"  

Get End Suction Cup Action Control Function Codes
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``GetAxleSuckerFunc(self, id)``"
    "Description", "Get end suction cup action control function codes"
    "Required Parameters", "None"
    "Default Parameters", "None"
    "Return Value", "Error code Success-0  Failure-errcode
    - ``id``: Station number
    - ``func``: Function code array, length 16, indices 0~15 correspond to Bit0~Bit15, meaning same as SetAxleSuckerFunc
    "  
  
Set End Suction Cup Control Parameters
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``SetAxleSuckerCtrl(self, id, channel, minPress, maxPress, time)``"
    "Description", "Set end suction cup control parameters"
    "Required Parameters", "
    - ``id``: Station number
    - ``channel``: Channel enable, length 4: channel[0]=1-enabled, 0-not enabled (indices 0-3 correspond to channel 1-channel 4)
    - ``minPress``: Minimum vacuum, length 4
    - ``maxPress``: Maximum vacuum (suction cup error code), length 4
    - ``time``: Timeout time (ms)
    "
    "Default Parameters", "None"
    "Return Value", "Error code Success-0  Failure-errcode"  

Activate/Reset Suction Cup
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``SetAxleSuckerAct(self, id, act)``"
    "Description", "Activate/reset suction cup"
    "Required Parameters", "
    - ``id``: Station number
    - ``act``: 1-activate; 0-reset
    "
    "Default Parameters", "None"
    "Return Value", "Error code Success-0  Failure-errcode"  

Get End Suction Cup Status
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``GetAxleSuckerState(self, channel)``"
    "Description", "Get end suction cup status"
    "Required Parameters", "
    - ``channel``: Suction cup channel; 0-3 (corresponding to channel 1-channel 4)
    "
    "Default Parameters", "None"
    "Return Value", "Error code Success-0  Failure-errcode
    - ``enable``: Activation status
    - ``done``: Suction completion status
    - ``vacuumValue``: Vacuum value
    - ``error``: Suction cup error code
    "  

Wait for End Suction Cup Suction Completion Signal
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``WaitAxleSuckerState(self, channel, timeout, state, strategy)``"
    "Description", "Wait for end suction cup suction completion signal"
    "Required Parameters", "
    - ``channel``: Suction cup channel; 0-3 (corresponding to channel 1-channel 4)
    - ``timeout``: Timeout time (ms), -1 means wait forever
    - ``state``: State: 0-no object suctioned; 1-object suctioned; 2-object detached
    - ``strategy``: Timeout strategy: 0-error stop; 1-continue running
    "
    "Default Parameters", "None"
    "Return Value", "Error code Success-0  Failure-errcode" 

End Suction Cup Interface Code Example
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: python
    :linenos:  

    from fairino import Robot
    import time


    def main():
        # Establish connection with the robot controller
        robot = Robot.RPC('192.168.58.2')
        time.sleep(0.5)  # Wait for connection and data reception

        print("========== End Sucker Interface Test ==========")

        # Define motion points
        j1 = [168.610, -49.414, 19.171, -59.520, -90.466, -9.516]
        j2 = [168.610, -53.606, 31.351, -67.508, -90.466, -9.516]
        d1 = [725.139, -42.866, 573.293, 179.690, -0.420, -91.872]
        d2 = [725.147, -42.866, 543.279, 179.689, -0.421, -91.872]
        ex = [0.0, 0.0, 0.0, 0.0]
        zeroOff = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

        id = 1  # Slave station number

        # ========== Enable end device: enable sucker and read back ==========
        rtn, forceEn, gripEn, ioEn, dexEn, suckEn = robot.GetAxleLuaEnableDeviceType()
        print(f"GetAxleLuaEnableDeviceType rtn={rtn}, force={forceEn}, gripper={gripEn}, io={ioEn}, dexhand={dexEn}, sucker={suckEn}")

        rtn = robot.SetAxleLuaEnableDeviceType(forceEn, gripEn, ioEn, dexEn, 1)
        print(f"SetAxleLuaEnableDeviceType(sucker=1): {rtn}")

        rtn, forceEn, gripEn, ioEn, dexEn, suckEn = robot.GetAxleLuaEnableDeviceType()
        print(f"GetAxleLuaEnableDeviceType(after set) rtn={rtn}, sucker={suckEn}")

        # ========== Get enable device arrays ==========
        rtn, forceArr, gripperArr, ioArr, dexArr, suckArr = robot.GetAxleLuaEnableDevice()
        print(f"GetAxleLuaEnableDevice rtn={rtn}, sucker={suckArr}")

        # ========== Set sucker function codes ==========
        # func[0]~func[12] correspond to Bit0~Bit12, all enabled
        # func[11]=Bit11-channel1 control enable, func[12]=Bit12-channel2 control enable
        suckerFunc = [0] * 16
        for i in range(13):
            suckerFunc[i] = 1

        rtn = robot.SetAxleSuckerFunc(id, suckerFunc)
        print(f"SetAxleSuckerFunc: {rtn}")

        # Read back 16 function codes
        rtn, funcValue = robot.GetAxleSuckerFunc(id)
        print(f"GetAxleSuckerFunc rtn={rtn}, value={funcValue}")

        # ========== Reset and activate sucker ==========
        rtn = robot.SetAxleSuckerAct(id, 0)  # 0-reset
        print(f"SetAxleSuckerAct(0): {rtn}")

        rtn = robot.SetAxleSuckerAct(id, 1)  # 1-activate
        print(f"SetAxleSuckerAct(1): {rtn}")

        time.sleep(2)

        # ========== Move to suction position ==========
        rtn = robot.MoveL(desc_pos=d2, tool=0, user=0, joint_pos=j2,
                        vel=100, acc=100, ovl=100, blendR=-1, blendMode=0,
                        exaxis_pos=ex, search=0, offset_flag=0, offset_pos=zeroOff,
                        oacc=100, config=0, velAccParamMode=0, overSpeedStrategy=0, speedPercent=10)
        print(f"moveL errcode:{rtn}")

        # ========== Set sucker control parameters ==========
        channel = [1, 1, 0, 0]     # 1-enable, 0-disable
        minPress = [60, 60, 0, 0]  # Minimum vacuum pressure
        maxPress = [70, 70, 0, 0]  # Maximum vacuum pressure
        rtn = robot.SetAxleSuckerCtrl(id, channel, minPress, maxPress, 6000)
        print(f"SetAxleSuckerCtrl: {rtn}")

        # Wait channel 1 (channel=0) to pick object
        rtn = robot.WaitAxleSuckerState(0, 6000, 1, 0)
        print(f"WaitAxleSuckerState ch0 pick: {rtn}")

        # Wait channel 2 (channel=1) to pick object
        rtn = robot.WaitAxleSuckerState(1, 6000, 1, 0)
        print(f"WaitAxleSuckerState ch1 pick: {rtn}")

        # ========== Query sucker state for 10 cycles ==========
        count = 10
        for i in range(count):
            # channel 0~3 correspond to channels 1~4, print first two channels
            for ch in range(2):
                rtn, enable, done, vacuumValue, error = robot.GetAxleSuckerState(ch)
                print(f"[{i + 1}/{count}] Channel{ch + 1}(channel={ch}) rtn={rtn}, "
                    f"enable={enable}, done={done}, vacuumValue={vacuumValue}, error={error}")
            time.sleep(0.5)
            print(f"00000: {rtn}")

        print(f"11111111: {rtn}")

        # ========== Move to lift position ==========
        rtn = robot.MoveL(desc_pos=d1, tool=0, user=0, joint_pos=j1,
                        vel=100, acc=100, ovl=100, blendR=-1, blendMode=0,
                        exaxis_pos=ex, search=0, offset_flag=0, offset_pos=zeroOff,
                        oacc=100, config=0, velAccParamMode=0, overSpeedStrategy=0, speedPercent=10)
        print(f"moveL errcode:{rtn}")

        # ========== Close all channels after waiting ==========
        channel = [0, 0, 0, 0]
        rtn = robot.SetAxleSuckerCtrl(id, channel, minPress, maxPress, 8000)
        print(f"SetAxleSuckerCtrl(close channels): {rtn}")

        # Wait channel 1 (channel=0) to release object
        rtn = robot.WaitAxleSuckerState(0, 6000, 0, 0)
        print(f"WaitAxleSuckerState ch0 release: {rtn}")

        # Wait channel 2 (channel=1) to release object
        rtn = robot.WaitAxleSuckerState(1, 6000, 0, 0)
        print(f"WaitAxleSuckerState ch1 release: {rtn}")

        # Close connection
        robot.CloseRPC()


    if __name__ == "__main__":
        main()

Set Polishing Tool Enable State
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``PolishingDeviceEnable(self, state)``"
    "Description", "Set the polishing tool enable state"
    "Required Parameters", "
    - ``state``:0-not enabled; 1-enabled
    "
    "Default Parameters", "None"
    "Return Value", "Error code Success-0  Failure-errcode" 

Clear Polishing Tool Error
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``PolishingClearError(self)``"
    "Description", "Clear the polishing tool error"
    "Required Parameters", "None"
    "Default Parameters", "None"
    "Return Value", "Error code Success-0  Failure-errcode" 

Reset Polishing Tool Torque Sensor
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``PolishingTorqueSensorReset(self)``"
    "Description", "Reset the polishing tool torque sensor"
    "Required Parameters", "None"
    "Default Parameters", "None"
    "Return Value", "Error code Success-0  Failure-errcode" 

Set Polishing Target Speed
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``PolishingSetTargetVelocity(self, vel)``"
    "Description", "Set the polishing target speed"
    "Required Parameters", "
    - ``vel``:Target speed value (pass-through, the unit is determined by the polishing head)
    "
    "Default Parameters", "None"
    "Return Value", "Error code Success-0  Failure-errcode" 

Set Target Polishing Contact Force
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``PolishingSetTargetTorque(self, torque)``"
    "Description", "Set the target polishing contact force"
    "Required Parameters", "
    - ``torque``:Target contact force (pass-through, the unit is determined by the polishing head)
    "
    "Default Parameters", "None"
    "Return Value", "Error code Success-0  Failure-errcode" 

Set Polishing Target Extension Distance
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30
    
    "Prototype", "``PolishingSetTargetPosition(self, pos)``"
    "Description", "Set the polishing target extension distance"
    "Required Parameters", "
    - ``pos``:Target position (pass-through, the unit is determined by the polishing head)
    "
    "Default Parameters", "None"
    "Return Value", "Error code Success-0  Failure-errcode" 
    
Set Polishing Head Control Mode
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30
    
    "Prototype", "``PolishingSetOperationMode(self, mode)``"
    "Description", "Set the polishing head control mode"
    "Required Parameters", "
    - ``mode``:Control mode (pass-through, the meaning of the value is determined by the polishing head)
    "
    "Default Parameters", "None"
    "Return Value", "Error code Success-0  Failure-errcode" 
    
Polishing Head Set Target Contact Force
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30
    
    "Prototype", "``PolishingSetTargetTouchForce(self, value)``"
    "Description", "Set the polishing head target contact force"
    "Required Parameters", "
    - ``value``:Target contact force (pass-through, the unit is determined by the polishing head)
    "
    "Default Parameters", "None"
    "Return Value", "Error code Success-0  Failure-errcode" 
    
Polishing Head Set Transition Time from Contact Force to Set Force
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30
    
    "Prototype", "``PolishingSetTargetTouchTime(self, value)``"
    "Description", "Set the polishing head transition time from contact force to set force"
    "Required Parameters", "
    - ``value``:Time (pass-through, the unit is determined by the polishing head)
    "
    "Default Parameters", "None"
    "Return Value", "Error code Success-0  Failure-errcode" 
    
Polishing Head Set Workpiece Weight
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30
    
    "Prototype", "``PolishingSetWorkPieceWeight(self, value)``"
    "Description", "Set the polishing head workpiece weight"
    "Required Parameters", "
    - ``value``:Workpiece weight (pass-through, the unit is determined by the polishing head)
    "
    "Default Parameters", "None"
    "Return Value", "Error code Success-0  Failure-errcode" 

Set Current Polishing Head Type
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30
    
    "Prototype", "``SetPolishType(self, polishType)``"
    "Description", "Set the current polishing head type"
    "Required Parameters", "
    - ``polishType``:Polishing head type 101-Saiweide; 102-Daru DFC; 103-SUHNER EFC; 104-FAIRINO EFC-200
    "
    "Default Parameters", "None"
    "Return Value", "Error code Success-0  Failure-errcode" 
   
Polishing Head Set Position Limit
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``SetPolishPosLimit(self, minPos, maxPos)``"
    "Description", "Set the polishing head position limit"
    "Required Parameters", "
    - ``minPos``:Minimum position limit (pass-through, the unit is determined by the polishing head)
    - ``maxPos``:Maximum position limit (pass-through, the unit is determined by the polishing head)
    "
    "Default Parameters", "None"
    "Return Value", "Error code Success-0  Failure-errcode" 
   
Polishing Head Set Speed Limit
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30
    
    "Prototype", "``SetPolishVelLimit(self, velLmt)``"
    "Description", "Set the polishing head speed limit"
    "Required Parameters", "
    - ``velLmt``:Speed limit (pass-through, the unit is determined by the polishing head)
    "
    "Default Parameters", "None"
    "Return Value", "Error code Success-0  Failure-errcode" 

Get Polishing Head Real-time Status Feedback
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

.. csv-table:: 
    :stub-columns: 1
    :widths: 10 30

    "Prototype", "``GetPolishingState(self)``"
    "Description", "Get the polishing head real-time status feedback"
    "Required Parameters", "None"
    "Default Parameters", "None"
    "Return Value", "Error code Success-0  Failure-errcode
    - ``polishType``:Currently effective type 101-Saiweide 102-Daru DFC 103-SUHNER EFC 104-FAIRINO EFC-200
    - ``errorCode``:Polishing head error code 0-no error, other-polishing head error code
    - ``actualTorque``:Currently fed back polishing torque (int16, the unit is determined by the polishing head)
    - ``actualPos``:Currently fed back polishing position (double, the unit is determined by the polishing head)
    " 

Polishing Head Code Example
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

.. code-block:: python
    :linenos:  

    from fairino import Robot
    import time
    import threading

    # Create a global lock to protect RPC calls
    rpc_lock = threading.Lock()

    def print_polishing_state_10(robot, prefix=""):
        """Helper function to print polishing state 10 times"""
        pType = 0
        pErr = 0
        pTorque = 0
        pPos = 0.0
        for i in range(10):
            stRtn, pType, pErr, pTorque, pPos = robot.GetPolishingState()
            print(f"[{prefix} state {i+1}/10] rtn={stRtn} type={pType} err={pErr} torque={pTorque} pos={pPos:.3f}")
            time.sleep(0.1)  # Small delay to avoid flooding


    def test_swd_polishing(robot):
        """SWD(101) Polishing Test"""
        print("\n========== SWD(101) Polishing Test ==========")
        print(f"SetPolishType(101) rtn={robot.SetPolishType(101)}")
        uploadRtn_SWD = robot.OpenLuaUpload("D://zUP/openlua/CtrlDev_SWDPOLISH.lua")
        print(f"OpenLuaUpload(CtrlDev_SWDPOLISH.lua) rtn={uploadRtn_SWD}")
        nameRtn_SWD = robot.SetCtrlOpenLUAName(1, "CtrlDev_SWDPOLISH.lua")
        print(f"SetCtrlOpenLUAName(1,CtrlDev_SWDPOLISH.lua) rtn={nameRtn_SWD}")
        unloadRtn_SWD = robot.UnloadCtrlOpenLUA(1)
        print(f"UnloadCtrlOpenLUA(1) rtn={unloadRtn_SWD}")
        loadRtn_SWD = robot.LoadCtrlOpenLUA(1)
        print(f"LoadCtrlOpenLUA(1) rtn={loadRtn_SWD}")
        time.sleep(2)
        print(f"PolishingDeviceEnable(1) rtn={robot.PolishingDeviceEnable(1)}")
        print(f"PolishingClearError rtn={robot.PolishingClearError()}")
        print(f"PolishingTorqueSensorReset rtn={robot.PolishingTorqueSensorReset()}")

        for i in range(10):
            vel = 20 + i * 10
            torque = 5 + i * 5
            pos = 1 + i * 1
            mode = i % 3
            touchForce = 5 + i * 5
            touchTime = 100 + i * 100
            weight = 1000 + i * 1000

            print(f"---- SWD cycle {i + 1}/10 ----")
            print(f"PolishingSetTargetVelocity({vel}) rtn={robot.PolishingSetTargetVelocity(vel)}")
            print(f"PolishingSetTargetTorque({torque}) rtn={robot.PolishingSetTargetTorque(torque)}")
            print(f"PolishingSetTargetPosition({pos}) rtn={robot.PolishingSetTargetPosition(pos)}")
            print(f"PolishingSetOperationMode({mode}) rtn={robot.PolishingSetOperationMode(mode)}")
            print(f"PolishingSetTargetTouchForce({touchForce}) rtn={robot.PolishingSetTargetTouchForce(touchForce)}")
            print(f"PolishingSetTargetTouchTime({touchTime}) rtn={robot.PolishingSetTargetTouchTime(touchTime)}")
            print(f"PolishingSetWorkPieceWeight({weight}) rtn={robot.PolishingSetWorkPieceWeight(weight)}")
            time.sleep(1)
            print_polishing_state_10(robot, "SWD")

        print(f"PolishingDeviceEnable(0) rtn={robot.PolishingDeviceEnable(0)}")


    def test_suhner_polishing(robot):
        """Suhner(103) Polishing Test"""
        print("\n========== SHUNER(103) Polishing Test ==========")
        print(f"SetPolishType(103) rtn={robot.SetPolishType(103)}")
        uploadRtn_SHUNER = robot.OpenLuaUpload("D://zUP/openlua/CtrlDev_SUHNERPOLISH.lua")
        print(f"OpenLuaUpload(CtrlDev_SHUNERPOLISH.lua) rtn={uploadRtn_SHUNER}")
        nameRtn_SHUNER = robot.SetCtrlOpenLUAName(1, "CtrlDev_SUHNERPOLISH.lua")
        print(f"SetCtrlOpenLUAName(1,CtrlDev_SHUNERPOLISH.lua) rtn={nameRtn_SHUNER}")
        unloadRtn_SHUNER = robot.UnloadCtrlOpenLUA(1)
        print(f"UnloadCtrlOpenLUA(1) rtn={unloadRtn_SHUNER}")
        loadRtn_SHUNER = robot.LoadCtrlOpenLUA(1)
        print(f"LoadCtrlOpenLUA(1) rtn={loadRtn_SHUNER}")
        time.sleep(2)

        for i in range(10):
            minPos = -50 - i * 10
            maxPos = 50 + i * 10
            torque = 5 + i * 5
            weight = 1000 + i * 1000

            print(f"---- SHUNER cycle {i + 1}/10 ----")
            print(f"SetPolishPosLimit({minPos},{maxPos}) rtn={robot.SetPolishPosLimit(minPos, maxPos)}")
            print(f"PolishingSetTargetTorque({torque}) rtn={robot.PolishingSetTargetTorque(torque)}")
            print(f"PolishingSetWorkPieceWeight({weight}) rtn={robot.PolishingSetWorkPieceWeight(weight)}")
            time.sleep(1)
            print_polishing_state_10(robot, "SHUNER")


    def test_fairino_polishing(robot):
        """Fairino(104) Polishing Test"""
        print("\n========== FAIRINO(104) Polishing Test ==========")
        print(f"SetPolishType(104) rtn={robot.SetPolishType(104)}")
        uploadRtn_FAIRINO = robot.OpenLuaUpload("D://zUP/openlua/CtrlDev_FAIRINOPOLISH.lua")
        print(f"OpenLuaUpload(CtrlDev_FAIRINOPOLISH.lua) rtn={uploadRtn_FAIRINO}")
        nameRtn_FAIRINO = robot.SetCtrlOpenLUAName(1, "CtrlDev_FAIRINOPOLISH.lua")
        print(f"SetCtrlOpenLUAName(1,CtrlDev_FAIRINOPOLISH.lua) rtn={nameRtn_FAIRINO}")
        unloadRtn_FAIRINO = robot.UnloadCtrlOpenLUA(1)
        print(f"UnloadCtrlOpenLUA(1) rtn={unloadRtn_FAIRINO}")
        loadRtn_FAIRINO = robot.LoadCtrlOpenLUA(1)
        print(f"LoadCtrlOpenLUA(1) rtn={loadRtn_FAIRINO}")
        time.sleep(2)
        print(f"PolishingDeviceEnable(1) rtn={robot.PolishingDeviceEnable(1)}")
        print(f"PolishingClearError rtn={robot.PolishingClearError()}")

        for i in range(5):
            mode = i % 3
            velLmt = 50 + i * 10
            minPos = i * 10
            maxPos = i * 1000
            torque = 5 + i * 5
            weight = 1000 + i * 1000

            print(f"---- FAIRINO cycle {i + 1}/5 ----")
            print(f"PolishingSetOperationMode({mode}) rtn={robot.PolishingSetOperationMode(mode)}")
            print(f"SetPolishVelLimit({velLmt}) rtn={robot.SetPolishVelLimit(velLmt)}")
            print(f"SetPolishPosLimit({minPos},{maxPos}) rtn={robot.SetPolishPosLimit(minPos, maxPos)}")
            print(f"PolishingSetTargetTorque({torque}) rtn={robot.PolishingSetTargetTorque(torque)}")
            print(f"PolishingSetWorkPieceWeight({weight}) rtn={robot.PolishingSetWorkPieceWeight(weight)}")
            time.sleep(1)
            print_polishing_state_10(robot, "FAIRINO")

        print(f"PolishingDeviceEnable(0) rtn={robot.PolishingDeviceEnable(0)}")


    def fr_polish_test(robot):
        """FR Polishing Linkage Test"""
        print("\n========== FR Polish Test (Fairino 104) ==========")
        with rpc_lock:
            print(f"SetPolishType(104) rtn={robot.SetPolishType(104)}")
            uploadRtn_FR = robot.OpenLuaUpload("D://zUP/openlua/CtrlDev_FAIRINOPOLISH.lua")
            print(f"OpenLuaUpload(CtrlDev_FAIRINOPOLISH.lua) rtn={uploadRtn_FR}")
            nameRtn_FR = robot.SetCtrlOpenLUAName(1, "CtrlDev_FAIRINOPOLISH.lua")
            print(f"SetCtrlOpenLUAName(1,CtrlDev_FAIRINOPOLISH.lua) rtn={nameRtn_FR}")
            unloadRtn_FR = robot.UnloadCtrlOpenLUA(1)
            print(f"UnloadCtrlOpenLUA(1) rtn={unloadRtn_FR}")
            loadRtn_FR = robot.LoadCtrlOpenLUA(1)
            print(f"LoadCtrlOpenLUA(1) rtn={loadRtn_FR}")

        time.sleep(2)

        with rpc_lock:
            print(f"PolishingSetOperationMode(2) rtn={robot.PolishingSetOperationMode(2)}")
            print(f"PolishingDeviceEnable(1) rtn={robot.PolishingDeviceEnable(1)}")
            print(f"PolishingClearError rtn={robot.PolishingClearError()}")
            print(f"PolishingSetWorkPieceWeight(2000) rtn={robot.PolishingSetWorkPieceWeight(2000)}")
            # Handle potential list parameter issue for SetPolishPosLimit based on previous error
            try:
                print(f"SetPolishPosLimit(0,30000) rtn={robot.SetPolishPosLimit([0, 30000])}")
            except Exception as e:
                print(f"SetPolishPosLimit failed: {e}")
            print(f"SetPolishVelLimit(500) rtn={robot.SetPolishVelLimit(500)}")

        exaxisPos = [0.0, 0.0, 0.0, 0.0]
        offdese = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

        startJoint = [-148.746, -86.272, -108.480, -68.658, 89.742, 102.035]
        startDesc = [-467.351, -130.931, 387.750, 178.872, 6.499, 19.140]

        with rpc_lock:
            print(
                f"MoveJ(start) rtn={robot.MoveJ(joint_pos=startJoint, desc_pos=startDesc, tool=0, user=0, vel=100, acc=100, ovl=100, exaxis_pos=exaxisPos, blendT=-1, offset_flag=0, offset_pos=offdese)}")
        time.sleep(1)

        jointA = [-146.636, -97.830, -111.163, -55.043, 89.964, 102.031]
        descA = [-502.134, -174.794, 292.532, 178.788, 5.840, 21.269]
        jointB = [-172.690, -94.246, -114.619, -57.090, 90.254, 75.999]
        descB = [-499.011, 66.706, 292.403, -179.266, 3.986, 21.345]

        cycleCount = 1000
        finishedCycles = [0]  # Use list to modify in thread
        is_running = [True]  # Flag to stop thread gracefully

        def motion_thread():
            for i in range(cycleCount):
                if not is_running[0]:
                    break

                print(f"---- FR cycle {i + 1}/{cycleCount} ----")

                try:
                    with rpc_lock:
                        rtn_torque = robot.PolishingSetTargetTorque(50)
                        print(f"PolishingSetTargetTorque(50) rtn={rtn_torque}")

                        rtn_moveA = robot.MoveL(desc_pos=descA, tool=0, user=0, joint_pos=jointA,
                                                vel=100, acc=100, ovl=100, blendR=-1, blendMode=-1,
                                                exaxis_pos=exaxisPos, search=0, offset_flag=0, offset_pos=offdese,
                                                oacc=100, config=0, velAccParamMode=0, overSpeedStrategy=0, speedPercent=10)
                        print(f"MoveL(A) rtn={rtn_moveA}")

                    time.sleep(0.1)  # Small gap to let main thread acquire lock

                    with rpc_lock:
                        rtn_torque2 = robot.PolishingSetTargetTorque(100)
                        print(f"PolishingSetTargetTorque(100) rtn={rtn_torque2}")

                        rtn_moveB = robot.MoveL(desc_pos=descB, tool=0, user=0, joint_pos=jointB,
                                                vel=100, acc=100, ovl=100, blendR=-1, blendMode=-1,
                                                exaxis_pos=exaxisPos, search=0, offset_flag=0, offset_pos=offdese,
                                                oacc=100, config=0, velAccParamMode=0, overSpeedStrategy=0, speedPercent=10)
                        print(f"MoveL(B) rtn={rtn_moveB}")

                    finishedCycles[0] = i + 1
                    time.sleep(0.1)

                except Exception as e:
                    print(f"Motion thread error: {e}")
                    time.sleep(0.5)  # Wait before retrying

        motion = threading.Thread(target=motion_thread)
        motion.daemon = True
        motion.start()

        # Main thread queries polishing state every 500ms
        while motion.is_alive():
            try:
                with rpc_lock:
                    stRtn, pType, pErr, pTorque, pPos = robot.GetPolishingState()
                print(
                    f"[state] cycle={finishedCycles[0]}/{cycleCount} rtn={stRtn} type={pType} err={pErr} torque={pTorque} pos={pPos:.3f}")
            except Exception as e:
                print(f"State query error: {e}")

            time.sleep(0.5)

        is_running[0] = False
        motion.join()

        print(f"FRpolishtest finished: cycles={finishedCycles[0]}/{cycleCount}")
        with rpc_lock:
            print(f"PolishingDeviceEnable(0) rtn={robot.PolishingDeviceEnable(0)}")


    def main():
        # Establish connection with the robot controller
        robot = Robot.RPC('192.168.58.2')
        time.sleep(0.5)  # Wait for connection and data reception

        # Run the desired test (uncomment one at a time)
        test_swd_polishing(robot)
        # test_suhner_polishing(robot)
        # test_fairino_polishing(robot)
        # fr_polish_test(robot)

        robot.CloseRPC()


    if __name__ == "__main__":
        main()