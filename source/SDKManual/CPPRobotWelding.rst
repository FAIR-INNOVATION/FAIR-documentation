Robot Welding
======================

.. toctree:: 
    :maxdepth: 5

Set Welding Process Curve Parameters
+++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v2.1.5.0
    
.. code-block:: c++
    :linenos:

    /**
     * @brief Set welding process curve parameters
     * @param [in] id Welding process ID (1-99)
     * @param [in] startCurrent Arc starting current (A)
     * @param [in] startVoltage Arc starting voltage (V)
     * @param [in] startTime Arc starting time (ms)
     * @param [in] weldCurrent Welding current (A)
     * @param [in] weldVoltage Welding voltage (V)
     * @param [in] endCurrent Arc ending current (A)
     * @param [in] endVoltage Arc ending voltage (V)
     * @param [in] endTime Arc ending time (ms)
     * @return Error code
     */
    errno_t WeldingSetProcessParam(int id, double startCurrent, double startVoltage, double startTime, double weldCurrent, double weldVoltage, double endCurrent, double endVoltage, double endTime);

Get Welding Process Curve Parameters
+++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v2.1.5.0
    
.. code-block:: c++
    :linenos:

    /**
     * @brief Get welding process curve parameters
     * @param [in] id Welding process ID (1-99)
     * @param [out] startCurrent Arc starting current (A)
     * @param [out] startVoltage Arc starting voltage (V)
     * @param [out] startTime Arc starting time (ms)
     * @param [out] weldCurrent Welding current (A)
     * @param [out] weldVoltage Welding voltage (V)
     * @param [out] endCurrent Arc ending current (A)
     * @param [out] endVoltage Arc ending voltage (V)
     * @param [out] endTime Arc ending time (ms)
     * @return Error code
     */
    errno_t WeldingGetProcessParam(int id, double& startCurrent, double& startVoltage, double& startTime, double& weldCurrent, double& weldVoltage, double& endCurrent, double& endVoltage, double& endTime);

Set Welding Current to Analog Output Relationship
+++++++++++++++++++++++++++++++++++++++++++++++++++++

.. versionadded:: C++SDK-v2.1.1.0

.. code-block:: c++
    :linenos:

    /**
    * @brief Set welding current to analog output relationship
    * @param [in] currentMin Current value at left point of linear relationship (A)
    * @param [in] currentMax Current value at right point of linear relationship (A)
    * @param [in] outputVoltageMin Analog output voltage at left point (V)
    * @param [in] outputVoltageMax Analog output voltage at right point (V)
    * @return Error code
    */
    errno_t WeldingSetCurrentRelation(double currentMin, double currentMax, double outputVoltageMin, double outputVoltageMax);

Set Welding Voltage to Analog Output Relationship
+++++++++++++++++++++++++++++++++++++++++++++++++++++

.. versionadded:: C++SDK-v2.1.1.0

.. code-block:: c++
    :linenos:

    /**
    * @brief Set welding voltage to analog output relationship
    * @param [in] weldVoltageMin Welding voltage at left point of linear relationship (A)
    * @param [in] weldVoltageMax Welding voltage at right point of linear relationship (A)
    * @param [in] outputVoltageMin Analog output voltage at left point (V)
    * @param [in] outputVoltageMax Analog output voltage at right point (V)
    * @return Error code
    */
    errno_t WeldingSetVoltageRelation(double weldVoltageMin, double weldVoltageMax, double outputVoltageMin, double outputVoltageMax);

Get Welding Current to Analog Output Relationship
+++++++++++++++++++++++++++++++++++++++++++++++++++++

.. versionadded:: C++SDK-v2.1.1.0

.. code-block:: c++
    :linenos:

    /**
    * @brief Get welding current to analog output relationship
    * @param [out] currentMin Current value at left point of linear relationship (A)
    * @param [out] currentMax Current value at right point of linear relationship (A)
    * @param [out] outputVoltageMin Analog output voltage at left point (V)
    * @param [out] outputVoltageMax Analog output voltage at right point (V)
    * @return Error code
    */
    errno_t WeldingGetCurrentRelation(double *currentMin, double *currentMax, double *outputVoltageMin, double *outputVoltageMax);

Get Welding Voltage to Analog Output Relationship
+++++++++++++++++++++++++++++++++++++++++++++++++++++

.. versionadded:: C++SDK-v2.1.1.0

.. code-block:: c++
    :linenos:

    /**
    * @brief Get welding voltage to analog output relationship
    * @param [out] weldVoltageMin Welding voltage at left point of linear relationship (A)
    * @param [out] weldVoltageMax Welding voltage at right point of linear relationship (A)
    * @param [out] outputVoltageMin Analog output voltage at left point (V)
    * @param [out] outputVoltageMax Analog output voltage at right point (V)
    * @return Error code
    */
    errno_t WeldingGetVoltageRelation(double *weldVoltageMin, double *weldVoltageMax, double *outputVoltageMin, double *outputVoltageMax);

Set Welding Current
+++++++++++++++++++++++++++++++++++++++++++++

.. versionadded:: C++SDK-v2.1.1.0

.. code-block:: c++
    :linenos:

    /**
    * @brief Set welding current
    * @param [in] ioType Control IO type 0-Control box IO; 1-Extension IO
    * @param [in] current Welding current value (A)
    * @param [in] AOIndex Welding current control box analog output port (0-1)
    * @param [in] blend Whether to smooth 0-Not smooth; 1-Smooth
    * @return Error code
    */
    errno_t WeldingSetCurrent(int ioType, double current, int AOIndex, int blend);

Set Welding Voltage
+++++++++++++++++++++++++++++++++++++++++++++

.. versionadded:: C++SDK-v2.1.1.0

.. code-block:: c++
    :linenos:

    /**
    * @brief Set welding voltage
    * @param [in] ioType Control IO type 0-Control box IO; 1-Extension IO
    * @param [in] voltage Welding voltage value (V)
    * @param [in] AOIndex Welding voltage control box analog output port (0-1)
    * @param [in] blend Whether to smooth 0-Not smooth; 1-Smooth
    * @return Error code
    */
    errno_t WeldingSetVoltage(int ioType, double voltage, int AOIndex, int blend);

Set Weaving Parameters
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

.. code-block:: c++
    :linenos:

    /**
    * @brief Set weaving parameters
    * @param [in] weaveNum Weaving parameter configuration number [0-7]
    * @param [in] weaveType Weaving type: 0-triangular wave weaving (LIN/ARC/Circle); 1-vertical L-shaped triangular wave weaving (LIN/ARC/Circle); 2-circular weaving-clockwise (LIN); 3-circular weaving-counterclockwise (LIN); 4-sine wave weaving (LIN/ARC/Circle); 5-vertical L-shaped sine wave weaving (LIN/ARC/Circle); 6-vertical welding triangular weaving [0-9]
    * @param [in] weaveFrequency Weaving frequency (Hz) [>0]
    * @param [in] weaveIncStayTime Weaving wait time: 0-cycle does not include wait time; 1-cycle includes wait time [0-1]
    * @param [in] weaveRange Weaving amplitude (mm) [>0]
    * @param [in] weaveLeftRange Left side length of vertical triangular weaving (mm) [>=0]
    * @param [in] weaveRightRange Right side length of vertical triangular weaving (mm) [>=]
    * @param [in] additionalStayTime Zero-point stay time of vertical triangular weaving (mm) [>=0]
    * @param [in] weaveLeftStayTime Left stay time of weaving (ms) [>=0]
    * @param [in] weaveRightStayTime Right stay time of weaving (ms) [>=0]
    * @param [in] weaveCircleRadio Circular weaving-feedback ratio (0-100%)
    * @param [in] weaveStationary Weaving position wait: 0-position continues to move during wait time; 1-position is stationary during wait time [0-1]
    * @param [in] weaveYawAngle Azimuth angle of weaving direction (rotation around weaving Z axis), unit ° [-180-180]
    * @param [in] weaveRotAngle Roll angle of weaving direction (deflection around weaving X axis), unit ° [-180-180]
    * @param [in] weavePendulumLength Pendulum length of pendulum weaving, unit mm 
    * @param [in] weavePendulumAngle Pendulum angle of pendulum weaving, unit °
    * @return Error code
    */
    errno_t WeaveSetPara(int weaveNum, int weaveType, double weaveFrequency, int weaveIncStayTime, double weaveRange, double weaveLeftRange, double weaveRightRange, int additionalStayTime, int weaveLeftStayTime,  int weaveRightStayTime, int weaveCircleRadio, int weaveStationary, double weaveYawAngle,  double weaveRotAngle = 0, double weavePendulumLength = 0, double weavePendulumAngle = 0);

Weave Direction Azimuth and Side Tilt Angle Test Code Example
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

.. code-block:: c++
    :linenos:

    int TestWeaveRotAngle()
    {
        FRRobot robot;
        robot.LoggerInit();
        robot.SetLoggerLevel(1);
        robot.SetReConnectParam(true, 30000, 500);
        int rtn = robot.RPC("192.168.58.2");
        if (rtn != 0)
        {
            return -1;
        }
        robot.WeaveSetPara(0, 0, 1.000000, 0, 5.000000, 0.000000, 0.000000, 0, 0, 0, 0, 0, 0.000000, 0.000000, 0.000000, 0.000000);
        robot.WeaveSetPara(1, 0, 1.000000, 0, 5.000000, 0.000000, 0.000000, 0, 0, 0, 0, 0, 30.000000, 30.000000, 0.000000, 0.000000);
        JointPos j1(-90.290, -102.484, 112.203, -99.719, -90.000, -0.290);
        JointPos j2(-79.122, -84.761, 95.701, -100.939, -90.000, 10.878);
        JointPos j3(-101.771, -90.013, 101.215, -101.202, -90.000, -11.771);
        DescPose desc_pos1(-100.002, 400.001, 300.004, -180.000, 0.000, 0.000);
        DescPose desc_pos2(-199.977, 499.972, 299.998, 179.999, 0.000, 0.000);
        DescPose desc_pos3(-0.026, 499.977, 300.000, -180.000, 0.000, -0.000);
        DescPose offset_pos(0, 0, 0, 0, 0, 0);
        ExaxisPos epos(0, 0, 0, 0);
        int tool = 1;
        int user = 0;
        float vel = 100.0;
        float acc = 100.0;
        float ovl = 20.0;
        float oacc = 100.0;
        float blendT = -1.0;
        float blendR = -1.0;
        uint8_t flag = 0;
        int velAccMode = 0;
        robot.SetSpeed(10);
        rtn = robot.MoveJ(&j1, &desc_pos1, tool, user, vel, acc, ovl, &epos, blendT, flag, &offset_pos);
        robot.WeaveStart(0);
        rtn = robot.MoveC(&j2, &desc_pos2, tool, user, vel, acc, &epos, flag, &offset_pos, &j3, &desc_pos3, tool, user, vel, acc, &epos, flag, &offset_pos, ovl, blendR, oacc, velAccMode);
        robot.WeaveEnd(0);
        rtn = robot.MoveJ(&j1, &desc_pos1, tool, user, vel, acc, ovl, &epos, blendT, flag, &offset_pos);
        robot.WeaveStart(1);
        rtn = robot.MoveC(&j2, &desc_pos2, tool, user, vel, acc, &epos, flag, &offset_pos, &j3, &desc_pos3, tool, user, vel, acc, &epos, flag, &offset_pos, ovl, blendR, oacc, velAccMode);
        robot.WeaveEnd(1);
        robot.CloseRPC();
        robot.Sleep(100);
        return 0;
    }

Pendulum Weaving Parameter Setting Code Example
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

.. code-block:: c++
    :linenos:

    int TestWeaveWithSwing()
    {
        ROBOT_STATE_PKG pkg = {};
        FRRobot robot;
        robot.LoggerInit();
        robot.SetLoggerLevel(1);
        robot.SetReConnectParam(true, 30000, 500);
        int rtn = robot.RPC("192.168.58.2");
        if (rtn != 0)
        {
            return -1;
        }
        JointPos j1(-72.561, -38.933, 92.047, -143.101, -90.000, 17.439);
        JointPos j2(-100.211, -44.358, 105.565, -151.192, -90.007, -10.211);
        DescPose desc_pos1(-300.008, 599.999, -199.999, -0.013, -0.004, 0.000);
        DescPose desc_pos2(-0.004, 599.977, -200.038, -0.017, -0.004, 0.000);
        DescPose offset_pos(0, 0, 0, 0, 0, 0);
        ExaxisPos epos(0, 0, 0, 0);
        int tool = 1;
        int user = 0;
        float vel = 100.0;
        float acc = 100.0;
        float ovl = 100.0;
        float oacc = 100.0;
        float blendT = -1.0;
        float blendR = -1.0;
        uint8_t flag = 0;
        uint8_t search = 0;
        int blendMode = 0;
        int velAccMode = 0;
        robot.SetSpeed(5);
        rtn = robot.WeaveSetPara(0, 10, 1.000000, 0, 2.000000, 0.000000, 0.000000, 0, 50, 80, 0, 1, 0.000000, 0.000000, 20, 15);
        cout << "rtn is: " << rtn << endl;
        rtn = robot.MoveJ(&j1, &desc_pos1, tool, user, vel, acc, ovl, &epos, blendT, flag, &offset_pos);
        printf("movej errcode:%d\n", rtn);
        robot.WeaveStart(0);
        rtn = robot.MoveL(&j2, &desc_pos2, tool, user, vel, acc, ovl, blendR, blendMode, &epos, search, flag, &offset_pos, oacc, velAccMode);
        printf("movel errcode:%d\n", rtn);
        robot.WeaveEnd(0);
        robot.Sleep(1000);
        robot.CloseRPC();
        robot.Sleep(1000);
        return 0;
    }

Welding Parameter Setup Code Example
++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    int TestSetWeldParam(void)
    {
        ROBOT_STATE_PKG pkg = {};
        FRRobot robot;
        robot.LoggerInit();
        robot.SetLoggerLevel(1);
        int rtn = robot.RPC("192.168.58.2");
        if (rtn != 0)
        {
            return -1;
        }
        robot.SetReConnectParam(true, 30000, 500);
        robot.WeldingSetProcessParam(1, 177, 27, 1000, 178, 28, 176, 26, 1000);
        robot.WeldingSetProcessParam(2, 188, 28, 555, 199, 29, 133, 23, 333);
        double startCurrent = 0;
        double startVoltage = 0;
        double startTime = 0;
        double weldCurrent = 0;
        double weldVoltage = 0;
        double endCurrent = 0;
        double endVoltage = 0;
        double endTime = 0;
        robot.WeldingGetProcessParam(1, startCurrent, startVoltage, startTime, weldCurrent, weldVoltage, endCurrent, endVoltage, endTime);
        cout << "the Num 1 process param is " << startCurrent << " " << startVoltage << " " << startTime << " " << weldCurrent << " " << weldVoltage << " " << endCurrent << " " << endVoltage << " " << endTime << endl;
        robot.WeldingGetProcessParam(2, startCurrent, startVoltage, startTime, weldCurrent, weldVoltage, endCurrent, endVoltage, endTime);
        cout << "the Num 2 process param is " << startCurrent << " " << startVoltage << " " << startTime << " " << weldCurrent << " " << weldVoltage << " " << endCurrent << " " << endVoltage << " " << endTime << endl;
        rtn = robot.WeldingSetCurrentRelation(0, 400, 0, 10, 0);
        cout << "WeldingSetCurrentRelation rtn is: " << rtn << endl;
        rtn = robot.WeldingSetVoltageRelation(0, 40, 0, 10, 1);
        cout << "WeldingSetVoltageRelation rtn is: " << rtn << endl;
        double current_min = 0;
        double current_max = 0;
        double vol_min = 0;
        double vol_max = 0;
        double output_vmin = 0;
        double output_vmax = 0;
        int curIndex = 0;
        int volIndex = 0;
        rtn = robot.WeldingGetCurrentRelation(&current_min, &current_max, &output_vmin, &output_vmax, &curIndex);
        cout << "WeldingGetCurrentRelation rtn is: " << rtn << endl;
        cout << "current min " << current_min << " current max " << current_max << " output vol min " << output_vmin << " output vol max " << output_vmax << endl;
        rtn = robot.WeldingGetVoltageRelation(&vol_min, &vol_max, &output_vmin, &output_vmax, &volIndex);
        cout << "WeldingGetVoltageRelation rtn is: " << rtn << endl;
        cout << "vol min " << vol_min << " vol max " << vol_max << " output vol min " << output_vmin << " output vol max " << output_vmax << endl;
        rtn = robot.WeldingSetCurrent(0, 100, 0, 0);
        cout << "WeldingSetCurrent rtn is: " << rtn << endl;
        this_thread::sleep_for(chrono::seconds(3));
        rtn = robot.WeldingSetVoltage(0, 10, 0, 0);
        cout << "WeldingSetVoltage rtn is: " << rtn << endl;
        rtn = robot.WeaveSetPara(0, 0, 2.000000, 0, 10.000000, 0.000000, 0.000000, 0, 0, 0, 0, 0, 60.000000);
        cout << "rtn is: " << rtn << endl;
        robot.WeaveOnlineSetPara(0, 0, 1, 0, 20, 0, 0, 0, 0);
        rtn = robot.WeldingSetCheckArcInterruptionParam(1, 200);
        printf("WeldingSetCheckArcInterruptionParam  %d\n", rtn);
        rtn = robot.WeldingSetReWeldAfterBreakOffParam(1, 5.7, 98.2, 0);
        printf("WeldingSetReWeldAfterBreakOffParam  %d\n", rtn);
        int enable = 0;
        double length = 0;
        double velocity = 0;
        int moveType = 0;
        int checkEnable = 0;
        int arcInterruptTimeLength = 0;
        rtn = robot.WeldingGetCheckArcInterruptionParam(&checkEnable, &arcInterruptTimeLength);
        printf("WeldingGetCheckArcInterruptionParam checkEnable %d  arcInterruptTimeLength %d\n", checkEnable, arcInterruptTimeLength);
        rtn = robot.WeldingGetReWeldAfterBreakOffParam(&enable, &length, &velocity, &moveType);
        printf("WeldingGetReWeldAfterBreakOffParam enable = %d, length = %lf, velocity = %lf, moveType = %d\n", enable, length, velocity, moveType);
        robot.SetWeldMachineCtrlModeExtDoNum(17);
        for (int i = 0; i < 5; i++)
        {
            int getCtrlMode = -1;
            robot.SetWeldMachineCtrlMode(0);
            robot.GetWeldMachineCtrlMode(getCtrlMode);
            printf("GetWeldMachineCtrlMode %d\n", getCtrlMode);
            robot.Sleep(1000);
            robot.SetWeldMachineCtrlMode(1);
            robot.GetWeldMachineCtrlMode(getCtrlMode);
            printf("GetWeldMachineCtrlMode %d\n", getCtrlMode);
            robot.Sleep(1000);
        }
        robot.CloseRPC();
        return 0;
    }

Instantaneously Set Weaving Parameters
+++++++++++++++++++++++++++++++++++++++++++++

.. versionadded:: C++SDK-v2.1.1.0

.. code-block:: c++
    :linenos:

    /**
    * @brief Instantly set weaving parameters
    * @param [in] weaveNum Weaving parameter configuration number
    * @param [in] weaveType Weaving type 0-Flat triangular wave; 1-Vertical L-shaped triangular wave; 2-Clockwise circular; 3-Counter-clockwise circular; 4-Flat sine wave; 5-Vertical L-shaped sine wave; 6-Vertical triangular wave; 7-Vertical sine wave
    * @param [in] weaveFrequency Weaving frequency (Hz)
    * @param [in] weaveIncStayTime Wait mode 0-Cycle excludes wait time; 1-Cycle includes wait time
    * @param [in] weaveRange Weaving amplitude (mm)
    * @param [in] weaveLeftStayTime Left dwell time (ms)
    * @param [in] weaveRightStayTime Right dwell time (ms)
    * @param [in] weaveCircleRadio Circular weaving - callback ratio (0-100%)
    * @param [in] weaveStationary Weaving position wait, 0-Position continues moving during wait; 1-Position remains stationary during wait
    * @return Error code
    */
    errno_t WeaveOnlineSetPara(int weaveNum, int weaveType, double weaveFrequency, int weaveIncStayTime, double weaveRange, int weaveLeftStayTime, int weaveRightStayTime, int weaveCircleRadio, int weaveStationary);

Set Robot Welding Arc Unexpected Interruption Detection Parameters
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v2.1.8-3.7.8

.. code-block:: c++
    :linenos:

    /**
	 * @brief Set robot welding arc unexpected interruption detection parameters
	 * @param [in] checkEnable Enable detection; 0-Disable; 1-Enable
	 * @param [in] arcInterruptTimeLength Arc interruption confirmation duration (ms)
	 * @return Error code
    */
	errno_t WeldingSetCheckArcInterruptionParam(int checkEnable, int arcInterruptTimeLength);

Get Robot Welding Arc Unexpected Interruption Detection Parameters
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v2.1.8-3.7.8

.. code-block:: c++
    :linenos:

    /**
	 * @brief Get robot welding arc unexpected interruption detection parameters
	 * @param [out] checkEnable Whether detection is enabled; 0-Disabled; 1-Enabled
	 * @param [out] arcInterruptTimeLength Arc interruption confirmation duration (ms)
	 * @return Error code
    */
	errno_t WeldingGetCheckArcInterruptionParam(int* checkEnable, int* arcInterruptTimeLength);

Set Robot Welding Interruption Recovery Parameters
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v2.1.8-3.7.8

.. code-block:: c++
    :linenos:

    /**
	 * @brief Set robot welding interruption recovery parameters
	 * @param [in] enable Whether to enable welding interruption recovery
	 * @param [in] length Weld overlap distance (mm)
	 * @param [in] velocity Robot return to re-arc point speed percentage (0-100)
	 * @param [in] moveType Robot movement to re-arc point method; 0-LIN; 1-PTP
	 * @return Error code
    */
	errno_t WeldingSetReWeldAfterBreakOffParam(int enable, double length, double velocity, int moveType);
    
Get Robot Welding Interruption Recovery Parameters
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v2.1.8-3.7.8

.. code-block:: c++
    :linenos:

    /**
	 * @brief Get robot welding interruption recovery parameters
	 * @param [out] enable Whether welding interruption recovery is enabled
	 * @param [out] length Weld overlap distance (mm)
	 * @param [out] velocity Robot return to re-arc point speed percentage (0-100)
	 * @param [out] moveType Robot movement to re-arc point method; 0-LIN; 1-PTP
	 * @return Error code
    */
	errno_t WeldingGetReWeldAfterBreakOffParam(int* enable, double* length, double* velocity, int* moveType);

Set Welder Control Mode Extended DO Port
++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v2.1.5.0
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Set welder control mode extended DO port
    * @param DONum Welder control mode DO port (0-127)
    * @return Error code
    */
    errno_t SetWeldMachineCtrlModeExtDoNum(int DONum);

Set Welder Control Mode
++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v2.1.5.0
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Set welding machine control mode
    * @param [in] mode Welding machine control mode; 0-DC one-knob mode; 1-Pulse one-knob mode; 2-JOB mode; 3-Local control mode; 4-Separate mode; 5-CC/CV mode; 6-TIG; 7-CMT; 8-Panasonic-Pulse mode, 9-Panasonic-No-pulse mode
    * @param [in] ioType Control type; 0-Control box IO; 1-Digital communication protocol (UDP); 2-Digital communication protocol (ModbusTCP)
    * @return Error code
    */
    errno_t SetWeldMachineCtrlMode(int mode, int ioType = 1);

Get Welding Machine Control Mode
++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-V3.9.8
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Get welding machine control mode
    * @param [out] mode Welding machine control mode; 0-DC one-knob mode; 1-pulse one-knob mode; 2-JOB mode; 3-local control mode; 4-separate mode; 5-CC/CV mode; 6-TIG; 7-CMT
    * @return Error code
    */
    errno_t GetWeldMachineCtrlMode(int& mode);    

Welding Start
++++++++++++++++++++++++++

.. versionadded:: C++SDK-v2.1.1.0

.. code-block:: c++
    :linenos:

    /**
    * @brief Welding start
    * @param [in] ioType IO type 0-Controller IO; 1-Extended IO
    * @param [in] arcNum Welder configuration file number
    * @param [in] timeout Arc ignition timeout
    * @return Error code
    */
    errno_t ARCStart(int ioType, int arcNum, int timeout);

Welding End
++++++++++++++++++++++++++

.. versionadded:: C++SDK-v2.1.1.0

.. code-block:: c++
    :linenos:

    /**
    * @brief Welding end
    * @param [in] ioType IO type 0-Controller IO; 1-Extended IO
    * @param [in] arcNum Welder configuration file number
    * @param [in] timeout Arc extinguishing timeout
    * @return Error code
    */
    errno_t ARCEnd(int ioType, int arcNum, int timeout);

Weaving Start
+++++++++++++++++++++++++++++++++++++++++++++

.. versionadded:: C++SDK-v2.1.1.0

.. code-block:: c++
    :linenos:

    /**
    * @brief Weaving start
    * @param [in] weaveNum Weaving parameter configuration number
    * @return Error code
    */
    errno_t WeaveStart(int weaveNum);

Weaving End
+++++++++++++++++++++++++++++++++++++++++++++

.. versionadded:: C++SDK-v2.1.1.0

.. code-block:: c++
    :linenos:

    /**
    * @brief Weaving end
    * @param [in] weaveNum Weaving parameter configuration number
    * @return Error code
    */
    errno_t WeaveEnd(int weaveNum);

Forward Wire Feeding
+++++++++++++++++++++++++++++++++++++++++++++

.. versionadded:: C++SDK-v2.1.1.0

.. code-block:: c++
    :linenos:

    /**
    * @brief Forward wire feeding
    * @param [in] ioType IO type 0-Controller IO; 1-Extended IO
    * @param [in] wireFeed Wire feed control 0-Stop feeding; 1-Feed wire
    * @return Error code
    */
    errno_t SetForwardWireFeed(int ioType, int wireFeed);

Reverse Wire Feeding
+++++++++++++++++++++++++++++++++++++++++++++

.. versionadded:: C++SDK-v2.1.1.0

.. code-block:: c++
    :linenos:

    /**
    * @brief Reverse wire feeding
    * @param [in] ioType IO type 0-Controller IO; 1-Extended IO
    * @param [in] wireFeed Wire feed control 0-Stop feeding; 1-Feed wire
    * @return Error code
    */
    errno_t SetReverseWireFeed(int ioType, int wireFeed);

Gas Feeding
+++++++++++++++++++++++++++++++++++++++++++++

.. versionadded:: C++SDK-v2.1.1.0

.. code-block:: c++
    :linenos:

    /**
    * @brief Gas feeding
    * @param [in] ioType IO type 0-Controller IO; 1-Extended IO
    * @param [in] airControl Gas feed control 0-Stop feeding; 1-Feed gas
    * @return Error code
    */
    errno_t SetAspirated(int ioType, int airControl);

Set Robot to Resume Welding After Interruption
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v2.1.8-3.7.8

.. code-block:: c++
    :linenos:

    /**
	 * @brief Set robot to resume welding after interruption
	 * @return Error code
    */
	errno_t WeldingStartReWeldAfterBreakOff();

Set Robot to Abort Welding After Interruption
+++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v2.1.8-3.7.8

.. code-block:: c++
    :linenos:

    /**
	 * @brief Set robot to abort welding after interruption
	 * @return Error code
	 */
	errno_t WeldingAbortWeldAfterBreakOff();

Robot Welding Control Code Example
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

.. code-block:: c++
    :linenos:

    int TestWelding(void)
    {
      ROBOT_STATE_PKG pkg = {};
      FRRobot robot;
      robot.LoggerInit();
      robot.SetLoggerLevel(1);
      int rtn = robot.RPC("192.168.58.2");
      if (rtn != 0)
      {
        return -1;
      }
      robot.SetReConnectParam(true, 30000, 500);
      robot.SetForwardWireFeed(0, 1);
      robot.Sleep(1000);
      robot.SetForwardWireFeed(0, 0);
      robot.SetReverseWireFeed(0, 1);
      robot.Sleep(1000);
      robot.SetReverseWireFeed(0, 0);
      robot.SetAspirated(0, 1);
      robot.Sleep(1000);
      robot.SetAspirated(0, 0);
      robot.WeldingSetCurrent(1, 230, 0, 0);
      robot.WeldingSetVoltage(1, 24, 0, 1);
      DescPose p1Desc(228.879, -503.594, 453.984, -175.580, 8.293, 171.267);
      JointPos p1Joint(102.700, -85.333, 90.518, -102.365, -83.932, 22.134);
      DescPose p2Desc(-333.302, -435.580, 449.866, -174.997, 2.017, 109.815);
      JointPos p2Joint(41.862, -85.333, 90.526, -100.587, -90.014, 22.135);
      ExaxisPos exaxisPos(0, 0, 0, 0);
      DescPose offdese(0, 0, 0, 0, 0, 0);
      robot.MoveJ(&p1Joint, &p1Desc, 13, 0, 20, 100, 100, &exaxisPos, -1, 0, &offdese);
      robot.ARCStart(1, 0, 10000);
      robot.WeaveStart(0);
      robot.MoveL(&p2Joint, &p2Desc, 13, 0, 20, 100, 100, -1, 0, &exaxisPos, 0, 0, &offdese);
      robot.ARCEnd(1, 0, 10000);
      robot.WeaveEnd(0);
      robot.WeldingStartReWeldAfterBreakOff();
      robot.WeldingAbortWeldAfterBreakOff();
      robot.CloseRPC();
      return 0;
    }


Segment Welding Start
+++++++++++++++++++++++++++++++++++++++++++++

.. versionadded:: C++SDK-v2.1.1.0

.. code-block:: c++
    :linenos:

    /**
    * @brief Segment welding start
    * @param [in] startDesePos Starting point Cartesian position
    * @param [in] endDesePos Ending point Cartesian pose
    * @param [in] startJPos Starting point joint pose
    * @param [in] endJPos Ending point joint pose
    * @param [in] weldLength Welding segment length (mm)
    * @param [in] noWeldLength Non-welding segment length (mm)
    * @param [in] weldIOType Welding IO type (0-Control box IO; 1-Extended IO)
    * @param [in] arcNum Welder configuration file number
    * @param [in] weldTimeout Arc ignition/extinguishing timeout
    * @param [in] isWeave Whether to weave
    * @param [in] weaveNum Weaving parameter configuration number
    * @param [in] tool Tool coordinate number, range [0~14]
    * @param [in] user Workpiece coordinate number, range [0~14]
    * @param [in] vel Speed percentage, range [0~100]
    * @param [in] acc Acceleration percentage, range [0~100], not currently open
    * @param [in] ovl Speed scaling factor, range [0~100]
    * @param [in] blendR [-1.0]-Move to position (blocking), [0~1000.0]-Smoothing radius (non-blocking), unit mm
    * @param [in] epos Extended axis position, unit mm
    * @param [in] search 0-No wire search, 1-Wire search
    * @param [in] offset_flag 0-No offset, 1-Offset in base/workpiece coordinate system, 2-Offset in tool coordinate system
    * @param [in] offset_pos Pose offset
    * @return Error code
    */
    errno_t SegmentWeldStart(DescPose *startDesePos, DescPose *endDesePos, JointPos *startJPos, JointPos *endJPos, double weldLength, double noWeldLength, int weldIOType, int arcNum, int weldTimeout, bool isWeave, int weaveNum, int tool, int user, float vel, float acc, float ovl, float blendR, ExaxisPos *epos, uint8_t search, uint8_t offset_flag, DescPose *offset_pos);

Robot Segment Welding Code Example
+++++++++++++++++++++++++++++++++++++++++++++
.. versionchanged:: C++SDK-v2.1.2.0

.. code-block:: c++
    :linenos:

    int TestSegWeld(void)
    {
      ROBOT_STATE_PKG pkg = {};
      FRRobot robot;
      robot.LoggerInit();
      robot.SetLoggerLevel(1);
      int rtn = robot.RPC("192.168.58.2");
      if (rtn != 0)
      {
        return -1;
      }
      robot.SetReConnectParam(true, 30000, 500);
      robot.WeldingSetCurrent(1, 230, 0, 0);
      robot.WeldingSetVoltage(1, 24, 0, 1);
      DescPose p1Desc(228.879, -503.594, 453.984, -175.580, 8.293, 171.267);
      JointPos p1Joint(102.700, -85.333, 90.518, -102.365, -83.932, 22.134);
      DescPose p2Desc(-333.302, -435.580, 449.866, -174.997, 2.017, 109.815);
      JointPos p2Joint(41.862, -85.333, 90.526, -100.587, -90.014, 22.135);
      ExaxisPos exaxisPos(0, 0, 0, 0);
      DescPose offdese(0, 0, 0, 0, 0, 0);
      rtn = robot.SegmentWeldStart(&p1Desc, &p2Desc, &p1Joint, &p2Joint, 20, 20, 0, 0, 5000, 0, 0, 0, 0, 100, 100, 100, -1, &exaxisPos, 0, 0, &offdese);
      printf("SegmentWeldStart rtn is %d\n", rtn);
      robot.CloseRPC();
      return 0;
    }


Simulation Weaving Start
++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v2.1.5.0
    
.. code-block:: c++
    :linenos:

    /**
     * @brief Simulation weaving start
     * @param [in] weaveNum Weaving parameter number
     * @return Error code
     */
    errno_t WeaveStartSim(int weaveNum);

Simulation Weaving End
++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v2.1.5.0
    
.. code-block:: c++
    :linenos:

    /**
     * @brief Simulation weaving end
     * @param [in] weaveNum Weaving parameter number
     * @return Error code
     */
    errno_t WeaveEndSim(int weaveNum);

Start Trajectory Detection Warning (No Movement)
+++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v2.1.5.0
    
.. code-block:: c++
    :linenos:

    /**
     * @brief Start trajectory detection warning (no movement)
     * @param [in] weaveNum  Weaving parameter number
     * @return Error code
     */
    errno_t WeaveInspectStart(int weaveNum);

End Trajectory Detection Warning (No Movement)
+++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v2.1.5.0
    
.. code-block:: c++
    :linenos:

    /**
     * @brief End trajectory detection warning (no movement)
     * @param [in] weaveNum  Weaving parameter number
     * @return Error code
     */
    errno_t WeaveInspectEnd(int weaveNum);

Weaving Gradual Change Start
++++++++++++++++++++++++++++++++++++++

.. code-block:: c++
    :linenos:

    /**
     * @brief Weaving gradual change start
     * @param [in] weaveChangeFlag 1-Change weaving parameters; 2-Change weaving parameters + welding speed
     * @param [in] weaveNum Weaving number 
     * @param [in] velStart Welding start speed (cm/min)
     * @param [in] velEnd Welding end speed (cm/min)
     * @return Error code
     */
     errno_t WeaveChangeStart(int weaveChangeFlag, int weaveNum, double velStart, double velEnd);

Robot Weaving Gradual Change Welding Code Example
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

.. code-block:: c++
    :linenos:
    
    int TestWeave(void)
    {
      ROBOT_STATE_PKG pkg = {};
      FRRobot robot;
      robot.LoggerInit();
      robot.SetLoggerLevel(1);
      int rtn = robot.RPC("192.168.58.2");
      if (rtn != 0)
      {
        return -1;
      }
      robot.SetReConnectParam(true, 30000, 500);
      DescPose p1Desc(228.879, -503.594, 453.984, -175.580, 8.293, 171.267);
      JointPos p1Joint(102.700, -85.333, 90.518, -102.365, -83.932, 22.134);
      DescPose p2Desc(-333.302, -435.580, 449.866, -174.997, 2.017, 109.815);
      JointPos p2Joint(41.862, -85.333, 90.526, -100.587, -90.014, 22.135);
      ExaxisPos exaxisPos(0, 0, 0, 0);
      DescPose offdese(0, 0, 0, 0, 0, 0);
      robot.MoveJ(&p1Joint, &p1Desc, 13, 0, 20, 100, 100, &exaxisPos, -1, 0, &offdese);
      robot.WeaveStartSim(0);
      robot.MoveL(&p2Joint, &p2Desc, 13, 0, 20, 100, 100, -1, 0, &exaxisPos, 0, 0, &offdese);
      robot.WeaveEndSim(0);
      robot.MoveJ(&p1Joint, &p1Desc, 13, 0, 20, 100, 100, &exaxisPos, -1, 0, &offdese);
      robot.WeaveInspectStart(0);
      robot.MoveL(&p2Joint, &p2Desc, 13, 0, 20, 100, 100, -1, 0, &exaxisPos, 0, 0, &offdese);
      robot.WeaveInspectEnd(0);
      robot.WeldingSetVoltage(1, 19, 0, 0);
      robot.WeldingSetCurrent(1, 190, 0, 0);
      robot.MoveL(&p1Joint, &p1Desc, 1, 1, 100, 100, 50, -1, &exaxisPos, 0, 0, &offdese);
      robot.ARCStart(1, 0, 10000);
      robot.ArcWeldTraceControl(1, 0, 1, 0.06, 5, 5, 60, 1, 0.06, 5, 5, 80, 0, 0, 4, 1, 10, 0, 0);
      robot.WeaveStart(0);
      robot.WeaveChangeStart(1, 0, 50, 30);
      robot.MoveL(&p2Joint, &p2Desc, 1, 1, 100, 100, 1, -1, &exaxisPos, 0, 0, &offdese);
      robot.WeaveChangeEnd();
      robot.WeaveEnd(0);
      robot.ArcWeldTraceControl(0, 0, 1, 0.06, 5, 5, 60, 1, 0.06, 5, 5, 80, 0, 0, 4, 1, 10, 0, 0);
      robot.ARCEnd(1, 0, 10000);
      robot.CloseRPC();
      return 0;
    }

Weaving Gradual Change End
+++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v2.2.0-3.8.0

.. code-block:: c++
    :linenos:

	/**
	 * @brief  Weaving gradual change end
	 * @return  Error code
	 */
    errno_t WeaveChangeEnd();

Extended IO-Configure Welder Gas Detection Signal
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v2.1.5.0
    
.. code-block:: c++
    :linenos:

    /**
     * @brief Extended IO-Configure welder gas detection signal
     * @param [in] DONum Gas detection signal extended DO number
     * @return Error code
     */
    errno_t SetAirControlExtDoNum(int DONum);

Extended IO-Configure Welder Arc Start Signal
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v2.1.5.0
    
.. code-block:: c++
    :linenos:

    /**
     * @brief Extended IO-Configure welder arc start signal
     * @param [in] DONum Welder arc start signal extended DO number
     * @return Error code
     */
    errno_t SetArcStartExtDoNum(int DONum);

Extended IO-Configure Welder Reverse Wire Feed Signal
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v2.1.5.0
    
.. code-block:: c++
    :linenos:

    /**
     * @brief Extended IO-Configure welder reverse wire feed signal
     * @param [in] DONum Reverse wire feed signal extended DO number
     * @return Error code
     */
    errno_t SetWireReverseFeedExtDoNum(int DONum);

Extended IO-Configure Welder Forward Wire Feed Signal
+++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v2.1.5.0
    
.. code-block:: c++
    :linenos:

    /**
     * @brief Extended IO-Configure welder forward wire feed signal
     * @param [in] DONum Forward wire feed signal extended DO number
     * @return Error code
     */
    errno_t SetWireForwardFeedExtDoNum(int DONum);

Extended IO-Configure Welder Arc Success Signal
+++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v2.1.5.0
    
.. code-block:: c++
    :linenos:

    /**
     * @brief Extended IO-Configure welder arc success signal
     * @param [in] DINum Arc success signal extended DI number
     * @return Error code
     */
    errno_t SetArcDoneExtDiNum(int DINum);

Extended IO-Configure Welder Ready Signal
++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v2.1.5.0
    
.. code-block:: c++
    :linenos:

    /**
     * @brief Extended IO-Configure welder ready signal
     * @param [in] DINum Welder ready signal extended DI number
     * @return Error code
     */
    errno_t SetWeldReadyExtDiNum(int DINum);

Extended IO-Configure Welding Interruption Recovery Signal
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v2.1.5.0
    
.. code-block:: c++
    :linenos:

    /**
     * @brief Extended IO-Configure welding interruption recovery signal
     * @param [in] reWeldDINum Resume welding after interruption signal extended DI number
     * @param [in] abortWeldDINum Abort welding after interruption signal extended DI number
     * @return Error code
     */
    errno_t SetExtDIWeldBreakOffRecover(int reWeldDINum, int abortWeldDINum);
    
Get Extended DI Function Configuration
++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-V3.9.8
    
.. code-block:: c++
    :linenos:

    /**
     * @brief Get extended DI function configuration
     * @param [out] DIConfig Extended DI input configuration; DIConfig[0]-welding machine ready extended DI port;
                                         DIConfig[1]-arc start success extended DI port;
                                            DIConfig[2]-welding interrupt resume extended DI port;
                                            DIConfig[3]-welding interrupt exit extended DI port;
                                            DIConfig[4]-wire search success extended DI port;
                                            DIConfig[5]-laser welding machine running status extended DI port;
                                            DIConfig[6]-laser welding machine fault status extended DI port;
                                            DIConfig[7-15]-reserved
    * @return  Error code
    */
    errno_t GetExtDIConfig(int DIConfig[16]);
    
Get Extended DO Function Configuration
++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-V3.9.8
    
.. code-block:: c++
    :linenos:

    /**
     * @brief Get extended DO function configuration
     * @param [out] DOConfig Extended DO output configuration; DOConfig[0]-welding machine arc start extended DO port;
                                            DOConfig[1]-gas detection extended DO port;
                                            DOConfig[2]-forward wire feed extended DO port;
                                            DOConfig[3]-reverse wire feed extended DO port;
                                            DOConfig[4]-wire search extended DO port;
                                            DOConfig[5]-welding machine control mode extended DO port;
                                            DOConfig[6]-laser welding machine enable extended DO port;
                                            DOConfig[7]-laser welding machine start (laser output) extended DO port;
                                            DOConfig[8]-laser welding machine reset extended DO port;
                                            DOConfig[9-15]-reserved
    * @return  Error code
    */
    errno_t GetExtDOConfig(int DOConfig[16]);    

Set Extended IO Welding Signal Code Example
+++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    int TestExtDIConfig(void)
    {
        ROBOT_STATE_PKG pkg = {};
        FRRobot robot;
        robot.LoggerInit();
        robot.SetLoggerLevel(1);
        int rtn = robot.RPC("192.168.58.2");
        if (rtn != 0)
        {
            return -1;
        }
        robot.SetReConnectParam(true, 30000, 500);
        robot.SetArcStartExtDoNum(10);
        robot.SetAirControlExtDoNum(20);
        robot.SetWireForwardFeedExtDoNum(30);
        robot.SetWireReverseFeedExtDoNum(40);
        robot.SetWeldReadyExtDiNum(50);
        robot.SetArcDoneExtDiNum(60);
        robot.SetExtDIWeldBreakOffRecover(70, 80);
        robot.SetWireSearchExtDIONum(0, 1);
        int DIConfig[16] = { 0 };
        int DOConfig[16] = { 0 };
        rtn = robot.GetExtDIConfig(DIConfig);
        printf("GetExtDIConfig rtn is %d\n welder ready %d\narc done %d\nreweld start %d\nabort reweld %d\nwiresearch done %d\nLaser welding State %d\nlaser welding error state %d\n",
            rtn, DIConfig[0], DIConfig[1], DIConfig[2], DIConfig[3], DIConfig[4], DIConfig[5], DIConfig[6]);
        rtn = robot.GetExtDOConfig(DOConfig);
        printf("GetExtDOConfig rtn is %d\n Arc Start %d\nAir Test %d\nWire forward %d\nWire Inverse %d\nwiresearch %d\nWeld Mode %d\nlaser Enable %d\nLaser On %d\nLaser Reset Error %d\n",
            rtn, DOConfig[0], DOConfig[1], DOConfig[2], DOConfig[3], DOConfig[4], DOConfig[5], DOConfig[6], DOConfig[7], DOConfig[8]);
        robot.CloseRPC();
        return 0;
    }

Arc Tracking Control
+++++++++++++++++++++++++++
.. versionadded:: C++SDK-v2.1.5.0
    
.. code-block:: c++
    :linenos:

      /**
      * @brief  Arc tracking control
   	  * @param  [in] flag Switch, 0-Off; 1-On
  	  * @param  [in] dalayTime Lag time, unit ms
  	  * @param  [in] isLeftRight Left-right deviation compensation
  	  * @param  [in] klr Left-right adjustment coefficient (sensitivity);
  	  * @param  [in] tStartLr Left-right start compensation time cyc
  	  * @param  [in] stepMaxLr Left-right maximum compensation per cycle mm
  	  * @param  [in] sumMaxLr Left-right total maximum compensation mm
  	  * @param  [in] isUpLow Up-down deviation compensation
  	  * @param  [in] kud Up-down adjustment coefficient (sensitivity);
  	  * @param  [in] tStartUd Up-down start compensation time cyc
  	  * @param  [in] stepMaxUd Up-down maximum compensation per cycle mm
  	  * @param  [in] sumMaxUd Up-down total maximum compensation
  	  * @param  [in] axisSelect Up-down coordinate system selection, 0-Weaving; 1-Tool; 2-Base
  	  * @param  [in] referenceType Up-down reference current setting method, 0-Feedback; 1-Constant
  	  * @param  [in] referSampleStartUd Up-down reference current sampling start count (feedback);, cyc
  	  * @param  [in] referSampleCountUd Up-down reference current sampling cycle count (feedback);, cyc
  	  * @param  [in] referenceCurrent Up-down reference current mA
  	  * @param  [in] offsetType Offset tracking type, 0-No offset; 1-Sampling; 2-Percentage
  	  * @param  [in] offsetParameter Offset parameter; Sampling (offset sampling start time, default one cycle); Percentage (offset percentage (-100 ~ 100))
  	  * @return  Error code
  	  */
	 errno_t ArcWeldTraceControl(int flag, double delaytime, int isLeftRight, double klr, double tStartLr, double stepMaxLr, double sumMaxLr, int isUpLow, double kud, double tStartUd, double stepMaxUd, double sumMaxUd, int axisSelect, int referenceType, double referSampleStartUd, double referSampleCountUd, double referenceCurrent, int offsetType = 0, int offsetParameter = 0);

Set Arc Tracking Input Signal Port
++++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v2.1.5.0
    
.. code-block:: c++
    :linenos:

     /**
      * @brief  Set arc tracking input signal port
      * @param  [in] channel Arc tracking AI channel selection,[0-3]
      * @return  Error code
      */
     errno_t ArcWeldTraceExtAIChannelConfig(int channel);


Arc Tracking + Multi-layer Multi-pass Compensation Start
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v2.1.5.0
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Arc tracking + multi-layer multi-pass compensation start
    * @return Error code
    */
    errno_t ArcWeldTraceReplayStart();

Arc Tracking + Multi-layer Multi-pass Compensation End
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v2.1.5.0
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Arc tracking + multi-layer multi-pass compensation end
    * @return Error code
    */
    errno_t ArcWeldTraceReplayEnd();

Offset Coordinate Transformation - Multi-layer Multi-pass Welding
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v2.1.5.0
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Offset coordinate transformation - multi-layer multi-pass welding
    * @return Error code
    */
    errno_t MultilayerOffsetTrsfToBase(DescTran pointO, DescTran pointX, DescTran pointZ, double dx, double dy, double db, DescPose& offset);

Multi-layer Multi-pass Welding Arc Tracking Code Example
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    int TestArcWeldTrace(void)
    {
      ROBOT_STATE_PKG pkg = {};
      FRRobot robot;
      robot.LoggerInit();
      robot.SetLoggerLevel(1);
      int rtn = robot.RPC("192.168.58.2");
      if (rtn != 0)
      {
        return -1;
      }
      robot.SetReConnectParam(true, 30000, 500);
      JointPos mulitilineorigin1_joint(-24.090, -63.501, 84.288, -111.940, -93.426, 57.669);
      DescPose mulitilineorigin1_desc(-677.559, 190.951, -1.205, 1.144, -41.482, -82.577);
      DescTran mulitilineX1_desc;
      mulitilineX1_desc.x = -677.556;
      mulitilineX1_desc.y = 211.949;
      mulitilineX1_desc.z = -1.206;
      DescTran mulitilineZ1_desc;
      mulitilineZ1_desc.x = -677.564;
      mulitilineZ1_desc.y = 190.956;
      mulitilineZ1_desc.z = 19.817;
      JointPos mulitilinesafe_joint(-25.734, -63.778, 81.502, -108.975, -93.392, 56.021);
      DescPose mulitilinesafe_desc(-677.561, 211.950, 19.812, 1.144, -41.482, -82.577);
      JointPos mulitilineorigin2_joint(-29.743, -75.623, 101.241, -116.354, -94.928, 55.735);
      DescPose mulitilineorigin2_desc(-563.961, 215.359, -0.681, 2.845, -40.476, -87.443);
      DescTran mulitilineX2_desc;
      mulitilineX2_desc.x = -563.965;
      mulitilineX2_desc.y = 220.355;
      mulitilineX2_desc.z = -0.680;
      DescTran mulitilineZ2_desc;
      mulitilineZ2_desc.x = -563.968;
      mulitilineZ2_desc.y = 215.362;
      mulitilineZ2_desc.z = 4.331;
      ExaxisPos epos(0, 0, 0, 0);
      DescPose offset(0, 0, 0, 0, 0, 0);
      robot.Sleep(10);
      int error = robot.MoveJ(&mulitilinesafe_joint, &mulitilinesafe_desc, 13, 0, 10, 100, 100, &epos, -1, 0, &offset);
      printf("MoveJ return: %d\n", error);
      error = robot.MoveL(&mulitilineorigin1_joint, &mulitilineorigin1_desc, 13, 0, 10, 100, 100, -1, &epos, 0, 0, &offset, 0, 100);
      printf("MoveL return: %d\n", error);
      error = robot.MoveJ(&mulitilinesafe_joint, &mulitilinesafe_desc, 13, 0, 10, 100, 100, &epos, -1, 0, &offset);
      printf("MoveJ return: %d\n", error);
      error = robot.MoveL(&mulitilineorigin2_joint, &mulitilineorigin2_desc, 13, 0, 10, 100, 100, -1, &epos, 0, 0, &offset, 0, 100);
      printf("MoveL return: %d\n", error);
      error = robot.MoveJ(&mulitilinesafe_joint, &mulitilinesafe_desc, 13, 0, 10, 100, 100, &epos, -1, 0, &offset);
      printf("MoveJ return: %d\n", error);
      error = robot.MoveL(&mulitilineorigin1_joint, &mulitilineorigin1_desc, 13, 0, 10, 100, 100, -1, &epos, 0, 0, &offset, 0, 100);
      printf("MoveL return: %d\n", error);
      error = robot.ARCStart(1, 0, 3000);
      printf("ARCStart return: %d\n", error);
      error = robot.WeaveStart(0);
      printf("WeaveStart return: %d\n", error);
      error = robot.ArcWeldTraceControl(1, 0, 1, 0.06, 5, 5, 50, 1, 0.06, 5, 5, 55, 0, 0, 4, 1, 10);
      printf("ArcWeldTraceControl return: %d\n", error);
      error = robot.MoveL(&mulitilineorigin2_joint, &mulitilineorigin2_desc, 13, 0, 1, 100, 100, -1, &epos, 0, 0, &offset, 0, 100);
      printf("MoveL return: %d\n", error);
      error = robot.ArcWeldTraceControl(0, 0, 1, 0.06, 5, 5, 50, 1, 0.06, 5, 5, 55, 0, 0, 4, 1, 10);
      printf("ArcWeldTraceControl return: %d\n", error);
      error = robot.WeaveEnd(0);
      printf("WeaveEnd return: %d\n", error);
      error = robot.ARCEnd(1, 0, 10000);
      printf("ARCEnd return: %d\n", error);
      error = robot.MoveJ(&mulitilinesafe_joint, &mulitilinesafe_desc, 13, 0, 10, 100, 100, &epos, -1, 0, &offset);
      printf("MoveJ return: %d\n", error);
      error = robot.MultilayerOffsetTrsfToBase(mulitilineorigin1_desc.tran, mulitilineX1_desc, mulitilineZ1_desc, 10.0, 0.0, 0.0, offset);
      printf("MultilayerOffsetTrsfToBase return: %d offect is %f %f %f \n", error, offset.tran.x, offset.tran.y, offset.tran.z);
      error = robot.MoveL(&mulitilineorigin1_joint, &mulitilineorigin1_desc, 13, 0, 10, 100, 100, -1, &epos, 0, 1, &offset, 0, 100);
      printf("MoveL return: %d\n", error);
      error = robot.ARCStart(1, 0, 3000);
      printf("ARCStart return: %d\n", error);
      error = robot.MultilayerOffsetTrsfToBase(mulitilineorigin2_desc.tran, mulitilineX2_desc, mulitilineZ2_desc, 10, 0, 0, offset);
      printf("MultilayerOffsetTrsfToBase return: %d offect is %f %f %f \n", error, offset.tran.x, offset.tran.y, offset.tran.z);
      error = robot.ArcWeldTraceReplayStart();
      printf("ArcWeldTraceReplayStart return: %d\n", error);
      error = robot.MoveL(&mulitilineorigin2_joint, &mulitilineorigin2_desc, 13, 0, 2, 100, 100, -1, &epos, 0, 1, &offset, 0, 100);
      printf("MoveL return: %d\n", error);
      error = robot.ArcWeldTraceReplayEnd();
      printf("ArcWeldTraceReplayEnd return: %d\n", error);
      error = robot.ARCEnd(1, 0, 10000);
      printf("ARCEnd return: %d\n", error);
      error = robot.MoveJ(&mulitilinesafe_joint, &mulitilinesafe_desc, 13, 0, 10, 100, 100, &epos, -1, 0, &offset);
      printf("MoveJ return: %d\n", error);
      error = robot.MultilayerOffsetTrsfToBase(mulitilineorigin1_desc.tran, mulitilineX1_desc, mulitilineZ1_desc, 0, 10, 0, offset);
      printf("MultilayerOffsetTrsfToBase return: %d offect is %f %f %f \n", error, offset.tran.x, offset.tran.y, offset.tran.z);
      error = robot.MoveL(&mulitilineorigin1_joint, &mulitilineorigin1_desc, 13, 0, 10, 100, 100, -1, &epos, 0, 1, &offset, 0, 100);
      printf("MoveL return: %d\n", error);
      error = robot.ARCStart(1, 0, 3000);
      printf("ARCStart return: %d\n", error);
      error = robot.MultilayerOffsetTrsfToBase(mulitilineorigin2_desc.tran, mulitilineX2_desc, mulitilineZ2_desc, 0, 10, 0, offset);
      printf("MultilayerOffsetTrsfToBase return: %d offect is %f %f %f \n", error, offset.tran.x, offset.tran.y, offset.tran.z);
      error = robot.ArcWeldTraceReplayStart();
      printf("MoveJ return: %d\n", error);
      error = robot.MoveL(&mulitilineorigin2_joint, &mulitilineorigin2_desc, 13, 0, 2, 100, 100, -1, &epos, 0, 1, &offset, 0, 100);
      printf("MoveL return: %d\n", error);
      error = robot.ArcWeldTraceReplayEnd();
      printf("ArcWeldTraceReplayEnd return: %d\n", error);
      error = robot.ARCEnd(1, 0, 3000);
      printf("ARCEnd return: %d\n", error);
      error = robot.MoveJ(&mulitilinesafe_joint, &mulitilinesafe_desc, 13, 0, 10, 100, 100, &epos, -1, 0, &offset);
      printf("MoveJ return: %d\n", error);
      robot.CloseRPC();
      return 0;
    }

Arc Tracking Welder Current Feedback AI Channel Selection
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: c++
    :linenos:

    /**
     * @brief Arc tracking welder current feedback AI channel selection
     * @param [in]  channel Channel; 0-Extended AI0; 1-Extended AI1; 2-Extended AI2; 3-Extended AI3; 4-Control box AI0; 5-Control box AI1
     * @return Error code
     */
     errno_t ArcWeldTraceAIChannelCurrent(int channel);

Arc Tracking Welder Voltage Feedback AI Channel Selection
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: c++
    :linenos:

    /**
     * @brief Arc tracking welder voltage feedback AI channel selection
     * @param [in]  channel Channel; 0-Extended AI0; 1-Extended AI1; 2-Extended AI2; 3-Extended AI3; 4-Control box AI0; 5-Control box AI1
     * @return Error code
     */
     errno_t ArcWeldTraceAIChannelVoltage(int channel);

Arc Tracking Welder Current Feedback Conversion Parameters
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: c++
    :linenos:

     /**
      * @brief Arc tracking welder current feedback conversion parameters
      * @param [in] AILow AI channel lower limit, default 0V, range [0-10V]
      * @param [in] AIHigh AI channel upper limit, default 10V, range [0-10V]
      * @param [in] currentLow AI channel lower limit corresponding welder current value, default 0V, range [0-200V]
      * @param [in] currentHigh AI channel upper limit corresponding welder current value, default 100V, range [0-200V]
      * @return Error code
      */
     errno_t ArcWeldTraceCurrentPara(float AILow, float AIHigh, float currentLow, float currentHigh);

Arc Tracking Welder Voltage Feedback Conversion Parameters
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: c++
    :linenos:

     /**
    * @brief Arc tracking welder voltage feedback conversion parameters
    * @param [in] AILow AI channel lower limit, default 0V, range [0-10V]
    * @param [in] AIHigh AI channel upper limit, default 10V, range [0-10V]
    * @param [in] voltageLow AI channel lower limit corresponding welder voltage value, default 0V, range [0-200V]
    * @param [in] voltageHigh AI channel upper limit corresponding welder voltage value, default 100V, range [0-200V]
    * @return Error code
    */
    errno_t ArcWeldTraceVoltagePara(float AILow, float AIHigh, float voltageLow, float voltageHigh);

Arc Tracking Code Example
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: c++
    :linenos:

    int WeldTraceControlWithCtrlBoxAI(FRRobot* robot)
    {
      DescPose startdescPose = { -473.86, 257.879, -20.849, -37.317, -42.021, 2.543 };
      JointPos startjointPos = { -43.487, -76.526, 95.568, -104.445, -89.356, 3.72 };

      DescPose enddescPose = { -499.844, 141.225, 7.72, -34.856, -40.17, 13.13 };
      JointPos endjointPos = { -31.305, -82.998, 99.401, -104.426, -89.35, 3.696 };

      DescPose safedescPose = { -504.043, 275.181, 40.908, -28.002, -42.025, -14.044 };
      JointPos safejointPos = { -39.078, -76.732, 87.227, -99.47, -94.301, 18.714 };

      ExaxisPos exaxisPos = { 0, 0, 0, 0 };
      DescPose offdese = { 0, 0, 0, 0, 0, 0 };

      robot->WeldingSetCurrentRelation(0, 495, 1, 10, 0);
      robot->WeldingSetVoltageRelation(10, 45, 1, 10, 1);

      robot->WeldingSetVoltage(0, 25, 1, 0);// ----Set voltage
      robot->WeldingSetCurrent(0, 260, 0, 0);// ----Set current

      int rtn = robot->ArcWeldTraceAIChannelCurrent(4);
      cout << "ArcWeldTraceAIChannelCurrent rtn is " << rtn << endl;
      rtn = robot->ArcWeldTraceAIChannelVoltage(5);
      cout << "ArcWeldTraceAIChannelVoltage rtn is " << rtn << endl;
      rtn = robot->ArcWeldTraceCurrentPara(0, 5, 0, 500);
      cout << "ArcWeldTraceCurrentPara rtn is " << rtn << endl;
      rtn = robot->ArcWeldTraceVoltagePara(1.018, 10, 0, 50);
      cout << "ArcWeldTraceVoltagePara rtn is " << rtn << endl;
      robot->MoveJ(&safejointPos, &safedescPose, 1, 0, 5, 100, 100, &exaxisPos, -1, 0, &offdese);
      robot->MoveJ(&startjointPos, &startdescPose, 1, 0, 5, 100, 100, &exaxisPos, -1, 0, &offdese);
      rtn = robot->ArcWeldTraceControl(1, 0, 1, 0.08, 5, 5, 300, 1, 0.06, 4, 4, 300, 1, 0, 4, 1, 10, 0, 0);
      cout << "ArcWeldTraceControl rtn is " << rtn << endl;
      robot->ARCStart(0, 0, 10000);
      robot->WeaveStart(0);
      robot->MoveL(&endjointPos, &enddescPose, 1, 0, 100, 100, 2, -1, &exaxisPos, 0, 0, &offdese);
      robot->ARCEnd(0, 0, 10000);
      robot->WeaveEnd(0);
      robot->ArcWeldTraceControl(0, 0, 1, 0.08, 5, 5, 300, 1, 0.06, 4, 4, 300, 1, 0, 4, 1, 10, 0, 0);
      return 0;
    }


Set Wire Search Extended IO Port
++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v2.1.5.0
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Set wire search extended IO port
    * @param searchDoneDINum  Wire search success DO port (0-127)
    * @param searchStartDONum  Wire search start/stop control DO port (0-127)
    * @return Error code
    */
    errno_t SetWireSearchExtDIONum(int searchDoneDINum, int searchStartDONum);

Example Program
+++++++++++++++
.. versionadded:: C++SDK-v2.1.5.0
    
.. code-block:: c++
    :linenos:

    void TestUDPWireSearch(FRRobot* robot)
    {
    robot->ExtDevSetUDPComParam("192.168.58.88", 2021, 2, 50, 5, 50, 1, 50, 10);
    robot->ExtDevLoadUDPDriver();

    robot->SetWireSearchExtDIONum(0, 0);

    int rtn0, rtn1, rtn2 = 0;
    ExaxisPos exaxisPos = { 0.0, 0.0, 0.0, 0.0 };
    DescPose offdese = { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 };
    
    DescPose descStart = { -158.767, -510.596, 271.709, -179.427, -0.745, -137.349 };
    JointPos jointStart = { 61.667, -79.848, 108.639, -119.682, -89.700, -70.985 };
    
    DescPose descEnd = { 0.332, -516.427, 270.688, 178.165, 0.017, -119.989 };
    JointPos jointEnd = { 79.021, -81.839, 110.752, -118.298, -91.729, -70.981 };

    robot->MoveL(&jointStart, &descStart, 1, 0, 100, 100, 100, -1, &exaxisPos, 0, 0, &offdese);
    robot->MoveL(&jointEnd, &descEnd, 1, 0, 100, 100, 100, -1, &exaxisPos, 0, 0, &offdese);
    
    DescPose descREF0A = { -66.106, -560.746, 270.381, 176.479, -0.126, -126.745 };
    JointPos jointREF0A = { 73.531, -75.588, 102.941, -116.250, -93.347, -69.689 };
    
    DescPose descREF0B = { -66.109, -528.440, 270.407, 176.479, -0.129, -126.744 };
    JointPos jointREF0B = { 72.534, -79.625, 108.046, -117.379, -93.366, -70.687 };
    
    DescPose descREF1A = { 72.975, -473.242, 270.399, 176.479, -0.129, -126.744 };
    JointPos jointREF1A = { 87.169, -86.509, 115.710, -117.341, -92.993, -56.034 };
    
    DescPose descREF1B = { 31.355, -473.238, 270.405, 176.480, -0.130, -126.745 };
    JointPos jointREF1B = { 82.117, -87.146, 116.470, -117.737, -93.145, -61.090 };

    rtn0 = robot->WireSearchStart(0, 10, 100, 0, 10, 100, 0);
    robot->MoveL(&jointREF0A, &descREF0A, 1, 0, 100, 100, 100, -1, &exaxisPos, 0, 0, &offdese); //Start point
    robot->MoveL(&jointREF0B, &descREF0B, 1, 0, 10, 100, 100, -1, &exaxisPos, 1, 0, &offdese); //Location point
    rtn1 = robot->WireSearchWait("REF0");
    rtn2 = robot->WireSearchEnd(0, 10, 100, 0, 10, 100, 0);

    rtn0 = robot->WireSearchStart(0, 10, 100, 0, 10, 100, 0);
    robot->MoveL(&jointREF1A, &descREF1A, 1, 0, 100, 100, 100, -1, &exaxisPos, 0, 0, &offdese); //Start point
    robot->MoveL(&jointREF1B, &descREF1B, 1, 0, 10, 100, 100, -1, &exaxisPos, 1, 0, &offdese); //Location point
    rtn1 = robot->WireSearchWait("REF1");
    rtn2 = robot->WireSearchEnd(0, 10, 100, 0, 10, 100, 0);

    rtn0 = robot->WireSearchStart(0, 10, 100, 0, 10, 100, 0);
    robot->MoveL(&jointREF0A, &descREF0A, 1, 0, 100, 100, 100, -1, &exaxisPos, 0, 0, &offdese); //Start point
    robot->MoveL(&jointREF0B, &descREF0B, 1, 0, 10, 100, 100, -1, &exaxisPos, 1, 0, &offdese); //Location point
    rtn1 = robot->WireSearchWait("RES0");
    rtn2 = robot->WireSearchEnd(0, 10, 100, 0, 10, 100, 0);

    rtn0 = robot->WireSearchStart(0, 10, 100, 0, 10, 100, 0);
    robot->MoveL(&jointREF1A, &descREF1A, 1, 0, 100, 100, 100, -1, &exaxisPos, 0, 0, &offdese); //Start point
    robot->MoveL(&jointREF1B, &descREF1B, 1, 0, 10, 100, 100, -1, &exaxisPos, 1, 0, &offdese); //Location point
    rtn1 = robot->WireSearchWait("RES1");
    rtn2 = robot->WireSearchEnd(0, 10, 100, 0, 10, 100, 0);

    vector <string> varNameRef = { "REF0", "REF1", "#", "#", "#", "#" };
    vector <string> varNameRes = { "RES0", "RES1", "#", "#", "#", "#" };
    int offectFlag = 0;
    DescPose offectPos = { 0, 0, 0, 0, 0, 0 };
    rtn0 = robot->GetWireSearchOffset(0, 0, varNameRef, varNameRes, offectFlag, offectPos);
    robot->PointsOffsetEnable(0, &offectPos);
    robot->MoveL(&jointStart, &descStart, 1, 0, 100, 100, 100, -1, &exaxisPos, 0, 0, &offdese);
    robot->MoveL(&jointEnd, &descEnd, 1, 0, 100, 100, 100, -1, &exaxisPos, 0, 0, &offdese);
    robot->PointsOffsetDisable();
    }

Wire Search Start
+++++++++++++++++++++++
.. versionadded:: C++SDK-v2.1.5.0

.. code-block:: c++
    :linenos:

    /**
    * @brief  Wire search start
    * @param  [in] refPos  1-Reference point 0-Contact point
    * @param  [in] searchVel   Search speed %
    * @param  [in] searchDis  Search distance mm
    * @param  [in] autoBackFlag Auto return flag, 0-No auto; -Auto
    * @param  [in] autoBackVel  Auto return speed %
    * @param  [in] autoBackDis  Auto return distance mm
    * @param  [in] offectFlag  1-Search with offset; 0-Teach point search
    * @return  Error code
    */
     errno_t WireSearchStart(int refPos, float searchVel, int searchDis, int autoBackFlag, float autoBackVel, int autoBackDis, int offectFlag);

Wire Search End
+++++++++++++++++++++++
.. versionadded:: C++SDK-v2.1.5.0

.. code-block:: c++
    :linenos:

     /**
      * @brief  Wire search end
      * @param  [in] refPos  1-Reference point 2-Contact point
      * @param  [in] searchVel   Search speed %
      * @param  [in] searchDis  Search distance mm
      * @param  [in] autoBackFlag Auto return flag, 0-No auto; -Auto
      * @param  [in] autoBackVel  Auto return speed %
      * @param  [in] autoBackDis  Auto return distance mm
      * @param  [in] offectFlag  1-Search with offset; 2-Teach point search
      * @return  Error code
      */
     errno_t WireSearchEnd(int refPos, float searchVel, int searchDis, int autoBackFlag, float autoBackVel, int autoBackDis, int offectFlag);

Calculate Wire Search Offset
++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v2.1.5.0

.. code-block:: c++
    :linenos:

     /**
      * @brief  Calculate wire search offset
      * @param  [in] seamType  Weld seam type
      * @param  [in] method   Calculation method
      * @param  [in] varNameRef Reference point 1-6, "#" means no point variable
      * @param  [in] varNameRes Contact point 1-6, "#" means no point variable
      * @param  [out] offectFlag 0-Offset directly added to command point; 1-Offset requires coordinate transformation of command point
      * @param  [out] offect Offset pose [x, y, z, a, b, c]
      * @return  Error code
      */
     errno_t GetWireSearchOffset(int seamType, int method, std::vector<std::string> varNameRef, std::vector<std::string> varNameRes, int& offectFlag, DescPose& offect);

Wait for Wire Search Completion
++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v2.1.5.0

.. code-block:: c++
    :linenos:

     /**
      * @brief  Wait for wire search completion
      * @return  Error code
      */
     errno_t WireSearchWait(std::string varName);

Write Wire Search Contact Point to Database
+++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v2.1.5.0
    
.. code-block:: c++
    :linenos:

     /**
      * @brief  Write wire search contact point to database
      * @param  [in] varName  Contact point name "RES0" ~ "RES99"
      * @param  [in] pos  Contact point data [x, y, x, a, b, c]
      * @return  Error code
      */
     errno_t SetPointToDatabase(std::string varName, DescPose pos);

Robot Wire Search Code Example
+++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v2.1.5.0
    
.. code-block:: c++
    :linenos:

    int TestWireSearch(void)
    {
      ROBOT_STATE_PKG pkg = {};
      FRRobot robot;
      robot.LoggerInit();
      robot.SetLoggerLevel(1);
      int rtn = robot.RPC("192.168.58.2");
      if (rtn != 0)
      {
        return -1;
      }
      robot.SetReConnectParam(true, 30000, 500);
      DescPose toolCoord(0, 0, 200, 0, 0, 0);
      robot.SetToolCoord(1, &toolCoord, 0, 0, 1, 0);
      DescPose wobjCoord(0, 0, 0, 0, 0, 0);
      robot.SetWObjCoord(1, &wobjCoord, 0);
      int rtn0, rtn1, rtn2 = 0;
      ExaxisPos exaxisPos = { 0, 0, 0, 0 };
      DescPose offdese = { 0, 0, 0, 0, 0, 0 };
      DescPose descStart = { 216.543, 445.175, 93.465, 179.683, 1.757, -112.641 };
      JointPos jointStart = { -128.345, -86.660, 114.679, -119.625, -89.219, 74.303 };
      DescPose descEnd = { 111.143, 523.384, 87.659, 179.703, 1.835, -97.750 };
      JointPos jointEnd = { -113.454, -81.060, 109.328, -119.954, -89.218, 74.302 };
      robot.MoveL(&jointStart, &descStart, 1, 1, 100, 100, 100, -1, &exaxisPos, 0, 0, &offdese);
      robot.MoveL(&jointEnd, &descEnd, 1, 1, 100, 100, 100, -1, &exaxisPos, 0, 0, &offdese);
      DescPose descREF0A = { 142.135, 367.604, 86.523, 179.728, 1.922, -111.089 };
      JointPos jointREF0A = { -126.794, -100.834, 128.922, -119.864, -89.218, 74.302 };
      DescPose descREF0B = { 254.633, 463.125, 72.604, 179.845, 2.341, -114.704 };
      JointPos jointREF0B = { -130.413, -81.093, 112.044, -123.163, -89.217, 74.303 };
      DescPose descREF1A = { 92.556, 485.259, 47.476, -179.932, 3.130, -97.512 };
      JointPos jointREF1A = { -113.231, -83.815, 119.877, -129.092, -89.217, 74.303 };
      DescPose descREF1B = { 203.103, 583.836, 63.909, 179.991, 2.854, -103.372 };
      JointPos jointREF1B = { -119.088, -69.676, 98.692, -121.761, -89.219, 74.303 };
      rtn0 = robot.WireSearchStart(0, 10, 100, 0, 10, 100, 0);
      robot.MoveL(&jointREF0A, &descREF0A, 1, 1, 100, 100, 100, -1, &exaxisPos, 0, 0, &offdese); //Start point
      robot.MoveL(&jointREF0B, &descREF0B, 1, 1, 100, 100, 100, -1, &exaxisPos, 1, 0, &offdese); //Direction point
      rtn1 = robot.WireSearchWait("REF0");
      rtn2 = robot.WireSearchEnd(0, 10, 100, 0, 10, 100, 0);
      rtn0 = robot.WireSearchStart(0, 10, 100, 0, 10, 100, 0);
      robot.MoveL(&jointREF1A, &descREF1A, 1, 1, 100, 100, 100, -1, &exaxisPos, 0, 0, &offdese); //Start point
      robot.MoveL(&jointREF1B, &descREF1B, 1, 1, 100, 100, 100, -1, &exaxisPos, 1, 0, &offdese); //Direction point
      rtn1 = robot.WireSearchWait("REF1");
      rtn2 = robot.WireSearchEnd(0, 10, 100, 0, 10, 100, 0);
      rtn0 = robot.WireSearchStart(0, 10, 100, 0, 10, 100, 0);
      robot.MoveL(&jointREF0A, &descREF0A, 1, 1, 100, 100, 100, -1, &exaxisPos, 0, 0, &offdese); //Start point
      robot.MoveL(&jointREF0B, &descREF0B, 1, 1, 100, 100, 100, -1, &exaxisPos, 1, 0, &offdese); //Direction point
      rtn1 = robot.WireSearchWait("RES0");
      rtn2 = robot.WireSearchEnd(0, 10, 100, 0, 10, 100, 0);
      rtn0 = robot.WireSearchStart(0, 10, 100, 0, 10, 100, 0);
      robot.MoveL(&jointREF1A, &descREF1A, 1, 1, 100, 100, 100, -1, &exaxisPos, 0, 0, &offdese); //Start point
      robot.MoveL(&jointREF1B, &descREF1B, 1, 1, 100, 100, 100, -1, &exaxisPos, 1, 0, &offdese); //Direction point
      rtn1 = robot.WireSearchWait("RES1");
      rtn2 = robot.WireSearchEnd(0, 10, 100, 0, 10, 100, 0);
      vector <string> varNameRef = { "REF0", "REF1", "#", "#", "#", "#" };
      vector <string> varNameRes = { "RES0", "RES1", "#", "#", "#", "#" };
      int offectFlag = 0;
      DescPose offectPos = { 0, 0, 0, 0, 0, 0 };
      rtn0 = robot.GetWireSearchOffset(0, 0, varNameRef, varNameRes, offectFlag, offectPos);
      robot.PointsOffsetEnable(0, &offectPos);
      robot.MoveL(&jointStart, &descStart, 1, 1, 100, 100, 100, -1, &exaxisPos, 0, 0, &offdese);
      robot.MoveL(&jointEnd, &descEnd, 1, 1, 100, 100, 100, -1, &exaxisPos, 1, 0, &offdese);
      robot.PointsOffsetDisable();
      robot.CloseRPC();
      return 0;

Set Welding Voltage Gradual Change Start
+++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

     /**
    * @brief Set welding voltage gradual change start
    * @param [in] IOType Control type; 0-Control box IO; 1-Digital communication protocol (UDP);2-Digital communication protocol (ModbusTCP)
    * @param [in] voltageStart Starting welding voltage (V)
    * @param [in] voltageEnd Ending welding voltage (V)
    * @param [in] AOIndex Control box AO port number (0-1)
    * @param [in] blend Whether to smooth 0-No smoothing; 1-Smooth
    * @return Error code
    */
    errno_t WeldingSetVoltageGradualChangeStart(int IOType, double voltageStart, double voltageEnd, int AOIndex, int blend);

Set Welding Voltage Gradual Change End
+++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

     /**
      * @brief Set welding voltage gradual change end
      * @return Error code
      */
     errno_t WeldingSetVoltageGradualChangeEnd();

Set Welding Current Gradual Change Start
+++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

     /**
      * @brief Set welding current gradual change start
      * @param [in] IOType Control type; 0-Control box IO; 1-Digital communication protocol (UDP);2-Digital communication protocol (ModbusTCP)
      * @param [in] voltageStart Starting welding current (A)
      * @param [in] voltageEnd Ending welding current (A)
      * @param [in] AOIndex Control box AO port number (0-1)
      * @param [in] blend Whether to smooth 0-No smoothing; 1-Smooth
      * @return Error code
      */
     errno_t WeldingSetCurrentGradualChangeStart(int IOType, double currentStart, double currentEnd, int AOIndex, int blend);

Set Welding Current Gradual Change End
+++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    /**
     * @brief Set welding current gradual change end
     * @return Error code
     */
    errno_t WeldingSetCurrentGradualChangeEnd();
    
Robot Welding Current Voltage Gradual Change Code Example
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    int WeldparamChange(FRRobot* robot)
    {
      DescPose startdescPose = { -484.707, 276.996, -14.013, -37.657, -40.508, -1.548 };
      JointPos startjointPos = { -45.421, -75.673, 93.627, -104.302, -87.938, 6.005 };
      
      DescPose enddescPose = { -508.767, 137.109, -13.966, -37.639, -40.508, -1.559 };
      JointPos endjointPos = { -32.768, -80.947, 100.254, -106.201, -87.201, 18.648 };

      DescPose safedescPose = { -484.709, 294.436, 13.621, -37.660, -40.508, -1.545 };
      JointPos safejointPos = { -46.604, -75.410, 89.109, -100.003, -88.012, 4.823 };
      ExaxisPos exaxisPos = { 0, 0, 0, 0 };
      DescPose offdese = { 0, 0, 0, 0, 0, 0 };

      robot->WeldingSetCurrentRelation(0, 495, 1, 10, 0);
      robot->WeldingSetVoltageRelation(10, 45, 1, 10, 1);
      robot->MoveJ(&safejointPos, &safedescPose, 1, 0, 5, 100, 100, &exaxisPos, -1, 0, &offdese);
      int rtn = robot->WeldingSetCurrentGradualChangeStart(0, 260, 220, 0, 0);
      cout << "WeldingSetCurrentGradualChangeStart rtn is " << rtn << endl;
      rtn = robot->WeldingSetVoltageGradualChangeStart(0, 25, 22, 1, 0);
      cout << "WeldingSetVoltageGradualChangeStart rtn is " << rtn << endl;
      rtn = robot->ArcWeldTraceControl(1, 0, 1, 0.08, 5, 5, 300, 1, 0.06, 4, 4, 300, 1, 0, 4, 1, 10, 0, 0);
      cout << "ArcWeldTraceControl rtn is " << rtn << endl;
      robot->MoveJ(&startjointPos, &startdescPose, 1, 0, 5, 100, 100, &exaxisPos, -1, 0, &offdese);
      
      robot->ARCStart(0, 0, 10000);
      robot->WeaveStart(0);
      robot->WeaveChangeStart(2, 1, 24, 36);
      robot->MoveL(&endjointPos, &enddescPose, 1, 0, 100, 100, 2, -1, &exaxisPos, 0, 0, &offdese);
      robot->ARCEnd(0, 0, 10000);
      robot->WeaveChangeEnd();
      robot->WeaveEnd(0);
      robot->ArcWeldTraceControl(0, 0, 1, 0.08, 5, 5, 300, 1, 0.06, 4, 4, 300, 1, 0, 4, 1, 10, 0, 0);
      robot->WeldingSetCurrentGradualChangeEnd();
      robot->WeldingSetVoltageGradualChangeEnd();
      return 0;
    }

Set Custom Weave Parameters
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v3.8.6
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Set Custom Weave Parameters
    * @param [in] id Custom weave ID: 0-2
    * @param [in] pointNum Number of weave points 0-10
    * @param [in] point Movement endpoint data x,y,z
    * @param [in] stayTime Weave dwell time (ms)
    * @param [in] frequency Weave frequency (Hz)
    * @param [in] incStayType Wait mode: 0- Cycle does not include wait time; 1- Cycle includes wait time
    * @param [in] stationary Weave position wait: 0- Continue motion during wait time; 1- Position stationary during wait time
    * @return Error code
    */
    errno_t CustomWeaveSetPara(int id, int pointNum, DescTran point[10], double stayTime[10], double frequency, int incStayType, int stationary);
                
Get Custom Weave Parameters
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v3.8.6
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Get Custom Weave Parameters
    * @param [in] id Custom weave ID: 0-2
    * @param [out] pointNum Number of weave points 0-10
    * @param [out] point Movement endpoint data x,y,z
    * @param [out] stayTime Weave dwell time (ms)
    * @param [out] frequency Weave frequency (Hz)
    * @param [out] incStayType Wait mode: 0- Cycle does not include wait time; 1- Cycle includes wait time
    * @param [out] stationary Weave position wait: 0- Continue motion during wait time; 1- Position stationary during wait time
    * @return Error code
    */
    errno_t CustomWeaveGetPara(int id, int& pointNum, DescTran point[10], double stayTime[10], double& frequency, int& incStayType, int& stationary);
                    
Custom Weave Parameters Code Example
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v3.8.6
    
.. code-block:: c++
    :linenos:

    int TestCustomWeaveSetPara()
    {
      ROBOT_STATE_PKG pkg = {};
      FRRobot robot;
      robot.LoggerInit();
      robot.SetLoggerLevel(1);
      int rtn = robot.RPC("192.168.58.2");
      if (rtn != 0)
      {
        return 0;
      }
      robot.SetReConnectParam(true, 30000, 500);
      DescTran point[10] = {}; 
      point[0].x = -3;
      point[0].y = -3;
      point[0].z = 0;
      point[1].x = -6;
      point[1].y = 0;
      point[1].z = 0;
      point[2].x = -3;
      point[2].y = 3;
      point[2].z = 0;
      point[3].x = 0;
      point[3].y = 0;
      point[3].z = 0;
      double stayTime[10] = { 0,0,0,0,0,0,0,0,0,0 };
      rtn = robot.CustomWeaveSetPara(2, 4, point, stayTime, 1.000, 0, 0);
      printf("CustomWeaveSetPara rtn is %d\n", rtn);
      robot.Sleep(1000);
      int pointNum = 0;
      double frequency;
      int incStayType;
      int stationary;
      robot.CustomWeaveGetPara(2, pointNum, point, stayTime, frequency, incStayType, stationary);
      printf("pointNum is %d\n", pointNum);
      for (int i = 0; i < pointNum; i++)
      {
        printf("point %d, point x y z %f %f %f\n", i, point[i].x, point[i].y, point[i].z);
      }
      printf("fre is %f, stay is %d %d \n", frequency, incStayType, stationary);
      robot.WeaveSetPara(0, 9, 1.000000, 1, 5.000000, 6.000000, 5.000000, 50, 100, 100, 0, 1, 0.000000, 0.000000);
      DescPose desc_p1 = { -288.650, 367.807, 288.404, 0.000, -0.001, 0.001 };
      DescPose desc_p2 = { -431.714, 367.815, 288.415, 0.001, 0.001, 0.000 };
      DescPose desc_p3 = { -348.666, 427.798, 288.404, -0.000, -0.000, 0.001 };
      JointPos j1 = { 140.656, -84.560, -91.707, -93.734, 90.000, 50.655 };
      JointPos j2 = { 149.873, -98.298, -77.599, -94.103, 90.000, 59.873 };
      JointPos j3 = { 139.773, -96.173, -80.014, -93.814, 90.000, 49.772 };
      ExaxisPos epos = {};
      DescPose offset_pos = {};
      robot.MoveJ(&j1, &desc_p1, 3, 0, 100, 100, 100, &epos, -1, 0, &offset_pos);
      robot.WeaveStart(0);
      robot.Circle(&j3, &desc_p3, 3, 0, 100, 100, &epos, &j2, &desc_p2, 3, 0, 100, 100, &epos, 10, -1, &offset_pos);
      robot.WeaveEnd(0);
      robot.MoveJ(&j1, &desc_p1, 3, 0, 100, 100, 100, &epos, -1, 0, &offset_pos);
      robot.WeaveStart(0);
      robot.MoveC(&j3, &desc_p3, 3, 0, 100, 100, &epos, 0, &offset_pos, &j2, &desc_p2, 3, 0, 100, 100, &epos, 0, &offset_pos, 10, -1); 
      robot.WeaveEnd(0);
      robot.MoveJ(&j1, &desc_p1, 3, 0, 100, 100, 100, &epos, -1, 0, &offset_pos);
      robot.WeaveStart(0);
      robot.MoveL(&j2, &desc_p2, 3, 0, 100, 100, 10, -1, &epos, 0, 0, &offset_pos, 0, 100);
      robot.WeaveEnd(0);
      robot.CloseRPC();
    }

Laser Welding Machine Parameter Configuration
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Laser welding machine parameter configuration
    * @param[in] io_type Communication type 0-IO 1-UDP
    * @param[in] num Group number to be set (1~10)
    * @param[in] scanSpeed Scanning speed
    * @param[in] scanWidth Scanning width
    * @param[in] peakPower Peak power
    * @param[in] dutyCycle Duty cycle
    * @param[in] freq Frequency
    * @return Error code
    */
    errno_t SetLaserWeldingParam(int io_type, int num, int scanSpeed, int scanWidth, int peakPower, int dutyCycle, int freq);
                        
Set Laser Welding Start/Stop
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Set laser welding start/stop
    * @param[in] io_type Communication type 0-IO 1-UDP
    * @param[in] status Control word 0-laser off 1-laser on
    * @param[in] max_waittime Maximum wait time, unit milliseconds, default 10000
    * @return Error code
    */
    errno_t SetLaserWeldingStartEnd(int io_type, int status, int max_waittime = 10000);
                        
Laser Welding Machine Enable/Disable
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Laser welding machine enable/disable
    * @param[in] io_type Communication type 0-IO 1-UDP
    * @param[in] status 0-disable 1-enable
    * @return Error code
    */
    errno_t SetLaserWeldingEnable(int io_type, int status);

Laser Welding Machine Fault Reset
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Laser welding machine fault reset
    * @param[in] io_type Communication type 0-IO 1-UDP
    * @param[in] status Control word 0-invalid 1-fault reset
    * @return Error code
    */
    errno_t ResetLaserWeldingErr(int io_type, int status);

Get Laser Welding Machine Running Status
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Get laser welding machine running status
    * @param[in] io_type Communication type 0-IO 1-UDP
    * @param[out] status Control word 0-stopped 1-running
    * @return Error code
    */
    errno_t GetLaserWeldingRunningState(int io_type, int& status);

Get Laser Welding Machine Fault Status
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Get laser welding machine fault status
    * @param[in] io_type Communication type 0-IO 1-UDP
    * @param[out] status 0-no fault 1-fault present
    * @return Error code
    */
    errno_t GetLaserWeldingErrState(int io_type, int& status);
    
Get Laser Welding Machine Configured Parameters
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Get laser welding machine configured parameters
    * @param[in] num Group number to be set (1~10)
    * @param[out] scanSpeed Scanning speed
    * @param[out] scanWidth Scanning width
    * @param[out] peakPower Peak power
    * @param[out] dutyCycle Duty cycle
    * @param[out] freq Frequency
    * @return Error code
    */
    errno_t GetLaserWeldingParamTarget(int num, int& scanSpeed, int& scanWidth, int& peakPower, int& dutyCycle, int& freq);

Get Currently Active Configuration Parameters of the Laser Welding Machine
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Get the currently active configuration parameters of the laser welding machine
    * @param[in] io_type Communication type 0-IO 1-UDP
    * @param[out] scanSpeed Scanning speed
    * @param[out] scanWidth Scanning width
    * @param[out] peakPower Peak power
    * @param[out] dutyCycle Duty cycle
    * @param[out] freq Frequency
    * @return Error code, 0 indicates success, non-zero indicates failure
    */
    errno_t GetLaserWeldingParamActual(int io_type, int& scanSpeed, int& scanWidth, int& peakPower, int& dutyCycle, int& freq);

Configure Laser Welding Machine Extended IO Enable DO Port
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Configure laser welding machine extended IO enable DO port
    * @param[in] ctrlModeDONum Extended DO port number for laser welding machine enable
    * @return Error code, 0 indicates success, non-zero indicates failure
    */
    errno_t SetLaserWeldingEnableExtDoNum(int ctrlModeDONum);

Configure Laser Welding Machine Extended IO Start DO Port
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Configure laser welding machine extended IO start DO port
    * @param[in] ctrlModeDONum Extended DO port number for laser welding machine start (laser on/off)
    * @return Error code, 0 indicates success, non-zero indicates failure
    */
    errno_t SetLaserWeldingStartExtDoNum(int ctrlModeDONum);

Configure Laser Welding Machine Extended IO Fault Reset DO Port
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Configure laser welding machine extended IO fault reset DO port
    * @param[in] ctrlModeDONum Extended DO port number for laser welding machine fault reset
    * @return Error code, 0 indicates success, non-zero indicates failure
    */
    errno_t SetLaserWeldingErrResetExtDoNum(int ctrlModeDONum);
    
Configure Laser Welding Machine Extended IO Running Status (Laser On Status) DI Port
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Configure laser welding machine extended IO running status (laser on status) DI port
    * @param[in] diNum Extended DI port number for laser welding machine running status (laser on status)
    * @return Error code, 0 indicates success, non-zero indicates failure
    */
    errno_t SetLaserWeldingRunningStateExtDiNum(int diNum);
    
Configure Laser Welding Machine Extended IO Fault Status DI Port
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Configure laser welding machine extended IO fault status DI port
    * @param[in] diNum Extended DI port number for laser welding machine fault status
    * @return Error code, 0 indicates success, non-zero indicates failure
    */
    errno_t SetLaserWeldingErrStateExtDiNum(int diNum);
        
Laser Welding Code Example
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    int TestLaserWeld()
    {
        ROBOT_STATE_PKG pkg = {};
        FRRobot robot;
        robot.LoggerInit();
        robot.SetLoggerLevel(1);
        robot.SetReConnectParam(true, 300000, 500);
        int rtn = robot.RPC("192.168.58.2");
        if (rtn != 0)
        {
            return -1;
        }
        rtn = robot.ExtDevLoadUDPDriver();
        if (rtn != 0) 
        {
            std::cout << "Failed to load UDP driver, error code: " << rtn << std::endl;
        }
        robot.Sleep(1000);
        rtn = robot.SetLaserWeldingParam(1, 3, 2000, 3, 1500, 100, 1000);
        if (rtn != 0) 
        {
            std::cout << "SetLaserWeldingParam failed, error code: " << rtn << std::endl;
        }
        else 
        {
            std::cout << "SetLaserWeldingParam success" << std::endl;
        }
        rtn = robot.SetLaserWeldingStartExtDoNum(1);
        if (rtn != 0) 
        {
            std::cout << "SetLaserWeldingStartExtDoNum failed, error code: " << rtn << std::endl;
        }
        rtn = robot.Mode(0);
        if (rtn != 0) 
        {
            std::cout << "Set mode 0 failed, error code: " << rtn << std::endl;
        }
        robot.Sleep(1000);
        DescPose desc_pos1(-303.721, -206.960, 297.105, 152.209, 19.857, 109.166);
        DescPose desc_pos2(-301.575, -254.888, 284.786, 155.919, 26.946, 111.629);
        DescPose desc_safe(-344.386, -280.830, 435.073, 173.835, 15.333, 124.931);
        JointPos jointPos1(9.827, -99.740, 120.088, -78.900, -77.241, -17.904);
        JointPos jointPos2(15.251, -96.456, 120.138, -84.664, -68.542, -17.843);
        JointPos jointSafe(19.142, -98.078, 101.493, -83.078, -77.070, -17.794);
        ExaxisPos exaxis(0.0, 0.0, 0.0, 0.0);
        DescPose offset(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        int error = robot.MoveL(&desc_pos1,0, 0, 100, 100, 100, -1, 0, &exaxis, 0, 0, &offset, -1, 0);
        std::cout << "MoveL to pos1 return: " << error << std::endl;
        rtn = robot.SetLaserWeldingStartEnd(1, 1, 10000);
        if (rtn != 0)
        {
            std::cout << "SetLaserWeldingStartEnd (start) failed, error code: " << rtn << std::endl;
        }
        else 
        {
            std::cout << "Laser started" << std::endl;
        }
        rtn = robot.MoveL(&desc_pos2,0, 0, 30, 100, 100, -1, 0, &exaxis, 0, 0, &offset, -1, 0);
        std::cout << "MoveL to pos2 return: " << rtn << std::endl;
        rtn = robot.SetLaserWeldingStartEnd(1, 0, 10000);
        if (rtn != 0)
        {
            std::cout << "SetLaserWeldingStartEnd (stop) failed, error code: " << rtn << std::endl;
        }
        else 
        {
            std::cout << "Laser stopped" << std::endl;
        }
        robot.Sleep(500);
        rtn = robot.MoveL(&desc_safe, 0, 0, 100, 100, 100, -1, 0, &exaxis, 0, 0, &offset, -1, 0);
        std::cout << "MoveL to safe_pos return: " << rtn << std::endl;
        rtn = robot.Mode(1);
        if (rtn != 0) 
        {
            std::cout << "Set mode 1 failed, error code: " << rtn << std::endl;
        }
        robot.Sleep(1000);
        robot.CloseRPC();
        robot.Sleep(1000);
        std::cout << "Test completed" << std::endl;
        return 0;
    }

Set Weave End Return to Cycle Zero Point
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Set whether to return to the cycle zero point at the end of weaving
    * @param [in] flag Whether to return to cycle zero point at weave end; 0-do not return; 1-return to cycle zero point
    * @return Error code
    */
    errno_t SetWeaveBackCenterConfig(int flag);
            
Get Weave End Return to Cycle Zero Point Parameters
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Get the weave end return to cycle zero point parameters
    * @param [out] flag Whether to return to cycle zero point at weave end; 0-do not return; 1-return to cycle zero point
    * @return Error code
    */
    errno_t GetWeaveBackCenterConfig(int& flag);
            
Weave End Return to Cycle Zero Point Code Example
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    int TestSplineWeaveBackCenter()
    {
    ROBOT_STATE_PKG pkg = {};
    FRRobot robot;
    robot.LoggerInit();
    robot.SetLoggerLevel(1);
    robot.SetReConnectParam(true, 30000, 500);
    int rtn = robot.SetCmdRpyCallback(UDPFrameCallBack);
    printf("SetCmdRpyCallback rtn is %d\n", rtn);
    rtn = robot.RPC("192.168.58.2");
    if (rtn != 0)
    {
        return -1;
    }
    JointPos j1(9.000, -66.067, 67.706, -103.217, -90.151, 100.669);
    JointPos j2(-4.660, -107.973, 103.734, -76.214, -89.999, 90.886);
    JointPos j3(-36.762, -77.380, 91.364, -127.159, -90.024, 54.833);
    JointPos j4(-62.875, -89.460, 86.437, -77.030, -90.012, 31.539);
    DescPose desc_pos1(-654.129, -235.344, 246.543, 6.010, -11.535, -176.787);
    DescPose desc_pos2(-273.710, -100.871, 280.935, 5.692, 9.522, 179.512);
    DescPose desc_pos3(-566.093, 311.278, 215.008, -10.453, -17.486, -174.209);
    DescPose desc_pos4(-246.558, 328.240, 292.173, 13.912, 4.437, -179.067);
    DescPose offset_pos(0, 0, 0, 0, 0, 0);
    ExaxisPos epos(0, 0, 0, 0);
    int tool = 2;
    int user = 0;
    float vel = 100.0;
    float acc = 100.0;
    float ovl = 20;
    float oacc = 100.0;
    float blendT = 0.0;
    float blendR = 0.0;
    uint8_t flag = 0;
    uint8_t search = 0;
    int blendMode = 0;
    int velAccMode = 0;
    robot.SetSpeed(1);
    robot.SetWeaveBackCenterConfig(1);
    int weaveBackConfig = 0;
    robot.GetWeaveBackCenterConfig(weaveBackConfig);
    printf("GetWeavebackCenterConfig %d: \n", weaveBackConfig);
    rtn = robot.MoveJ(&j1, &desc_pos1, tool, user, vel, acc, 100.0, &epos, blendT, flag, &offset_pos);
    robot.WeaveStart(0);
    robot.NewSplineStart(0, 6000);
    robot.NewSplinePoint(&j1, &desc_pos1, tool, user, vel, acc, ovl, -1, 0);
    robot.NewSplinePoint(&j2, &desc_pos2, tool, user, vel, acc, ovl, -1, 0);
    robot.NewSplinePoint(&j3, &desc_pos3, tool, user, vel, acc, ovl, -1, 0);
    robot.NewSplinePoint(&j4, &desc_pos4, tool, user, vel, acc, ovl, -1, 1);
    robot.NewSplineEnd();
    }

Set Real-Time Weave Offset
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Set real-time weave offset
    * @param [in] offset Real-time offset [mm, °]
    * @return Error code
    */
    errno_t SetWeaveOffsetRT(DescPose offset);

Real-Time Weave Speed and Offset Code Example
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    int TestWeaveSpeedAndOffset()
    {
    ROBOT_STATE_PKG pkg = {};
    FRRobot robot;
    robot.LoggerInit();
    robot.SetLoggerLevel(1);
    robot.SetReConnectParam(true, 30000, 500);
    int rtn = robot.RPC("192.168.58.2");
    if (rtn != 0)
    {
        return 0;
    }
        std::cout << "============================================================" << std::endl;
    std::cout << " Weave Speed and Offset Test" << std::endl;
    std::cout << "============================================================" << std::endl;
    ExaxisPos epos(0, 0, 0, 0);
    DescPose offset_pos(0, 0, 0, 0, 0, 0);
    JointPos j1(5.027, -84.331, -75.139, -103.690, 86.379, 20.794);
    DescPose d1(324.752, -83.339, 366.314, -172.321, -0.936, -106.047);
    JointPos j2(-35.335, -117.598, -57.174, -95.234, 90.001, -19.560);
    DescPose d2(324.999, -355.439, 260.000, 179.995, 0.003, -105.775);
    JointPos j3(59.787, -117.594, -57.183, -95.222, 90.006, 75.562);
    DescPose d3(324.998, 355.441, 260.002, 179.995, 0.003, -105.775);
    // ---- Step 1: MoveJ to start point ----
    std::cout << "\nStep 1: MoveJ to start point" << std::endl;
    rtn = robot.MoveJ(&j1, &d1, 1, 0, 100, 100, 50, &epos, -1, 0, &offset_pos);
    std::cout << " MoveJ(j1) rtn=" << rtn << std::endl;
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    // ---- Step 2: MoveJ to weave entry point ----
    std::cout << "\nStep 2: MoveJ to weave entry point" << std::endl;
    rtn = robot.MoveJ(&j2, &d2, 1, 0, 100, 100, 50, &epos, -1, 0, &offset_pos);
    std::cout << " MoveJ(j2) rtn=" << rtn << std::endl;
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    // ---- Step 3: WeaveStart, launch weave MoveL thread ----
    std::cout << "\nStep 3: WeaveStart + MoveL in background thread" << std::endl;
    robot.WeaveStart(0);
    std::atomic<bool> weaveRunning(true);
    std::thread weaveThread([&]() {
        rtn = robot.MoveL(&j3, &d3, 1, 0, 100, 100, 5, -1, 0, &epos, 0, 0, &offset_pos, 5, 0, 0, 10);
        std::cout << " MoveL(weave) thread finished, rtn=" << rtn << std::endl;
        weaveRunning = false;
        });
    weaveThread.detach(); // Run in background
    std::this_thread::sleep_for(std::chrono::milliseconds(500)); // Wait for motion to start
    // ---- Step 4: Speed test (main thread, weave MoveL in background) ----
    std::cout << "\nStep 4: SetSpeed test during weaving" << std::endl;
    std::vector<int> speedValues = { 20, 50, 80, 30, 60, 10 };
    for (int speed : speedValues)
    {
        if (!weaveRunning.load()) break;
        rtn = robot.SetSpeedInstant(speed);
        robot.GetRobotRealTimeState(&pkg);
        std::cout << " SetSpeed(" << speed << ") -> rtn=" << rtn
        << ", TCP_CmpSpeed=" << pkg.target_TCP_CmpSpeed << std::endl;
        std::this_thread::sleep_for(std::chrono::milliseconds(5000));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5000));
    // ---- Step 5: SetWeaveOffsetRT offset test (main thread, weave MoveL in background) ----
    std::cout << "\nStep 5: SetWeaveOffsetRT test (50 iterations, delta=0.1)" << std::endl;
    double accumOffset = 0.0;
    for (int i = 0; i < 50 && weaveRunning.load(); i++)
    {
        accumOffset += 1;
        DescPose weaveOffset(0, 0, accumOffset, 0, 0, 0);
        rtn = robot.SetWeaveOffsetRT(weaveOffset);
        robot.GetRobotRealTimeState(&pkg);
        std::cout << " [" << (i + 1) << "/50] SetWeaveOffsetRT(x=" << accumOffset << ") -> rtn=" << rtn
        << ", TCP_pos=(" << pkg.tl_cur_pos[0] << "," << pkg.tl_cur_pos[1] << "," << pkg.tl_cur_pos[2] << ")"
        << std::endl;
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
    // ---- Step 6: Wait for weave MoveL, then WeaveEnd ----
    std::cout << "\nStep 6: Wait for weave MoveL, then WeaveEnd" << std::endl;
    // Since detach is used, wait for weaveRunning to become false
    while (weaveRunning.load()) 
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    robot.WeaveEnd(0);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    // ---- Step 7: MoveL back to start point ----
    std::cout << "\nStep 7: MoveL back to start" << std::endl;
    rtn = robot.MoveL(&j1, &d1, 1, 0, 100, 100, 50, -1, 0, &epos, 0, 0, &offset_pos, 50, 0, 0, 10);
    std::cout << " MoveL(back) rtn=" << rtn << std::endl;
    robot.GetRobotRealTimeState(&pkg);
    std::cout << "\n Final robot state: main_code=" << pkg.main_code
        << ", sub_code=" << pkg.sub_code << std::endl;
    std::cout << "============================================================" << std::endl;
    std::cout << " Weave Speed and Offset Test Complete" << std::endl;
    std::cout << "============================================================" << std::endl;
    }

Set Motion Real-Time Offset
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Set motion real-time offset
    * @param [in] mode Weaving coordinate system; 0-workpiece coordinate system; 1-base coordinate system; 2-tool coordinate system; 3-weaving coordinate system
    * @param [in] offset Real-time offset [mm, °]
    * @return Error code
    */
    errno_t SetCartOffsetRT(int mode, DescPose offset);

Set Motion Real-Time Offset Code Example
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    void cartOffsetPos(FRRobot* pRobot)
    {
        double inputVal = 0.0;
        while (true)
        {
            std::cout << "Please input offset y value: ";
            if (std::cin >> inputVal)
            {
                DescPose offsetPos = {};
                offsetPos.tran.y = inputVal;
                pRobot->SetCartOffsetRT(1, offsetPos);
            }
            else
            {
                // Input error, clear cin state
                std::cin.clear();
                std::cin.ignore();
                std::cout << "Invalid number!" << std::endl;
            }
        }
    }
    int TestSetCartOffsetRT()
    {
        ROBOT_STATE_PKG pkg = {};
        FRRobot robot;
        robot.LoggerInit();
        robot.SetLoggerLevel(1);
        robot.SetReConnectParam(true, 30000, 500);
        int rtn = robot.RPC("192.168.58.2");
        if (rtn != 0)
        {
            return -1;
        }
        std::thread th(cartOffsetPos, &robot);
        JointPos j1(-72.561, -38.933, 92.047, -143.101, -90.000, 17.439);
        JointPos j2(-100.211, -44.358, 105.565, -151.192, -90.007, -10.211);
        DescPose d1(-300.008, 599.999, -199.999, -0.013, -0.004, 0.000);
        DescPose d2(-0.004, 599.977, -200.038, -0.017, -0.004, 0.000);
        ExaxisPos ex(0.0, 0.0, 0.0, 0.0);
        DescPose zeroOff(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        while (true)
        {
            rtn = robot.MoveL(&j1, &d1, 1, 0, 100, 100, 100, -1, 0, &ex, 0, 0, &zeroOff, 100, 0, 0, 10);
            rtn = robot.MoveL(&j2, &d2, 1, 0, 100, 100, 100, -1, 0, &ex, 0, 0, &zeroOff, 100, 0, 0, 10);
        }
        robot.CloseRPC();
        robot.Sleep(1000);
        return 0;
    }

Set Welding Type
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Set welding type
    * @param [in] type 0-arc welding; 1-laser welding
    * @return Error code
    */
    errno_t SetWeldType(int type);

Set Welder Manufacturer
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Set welder manufacturer
    * @param [in] value 101-Megmeet; 102-OTC; 103-Panasonic; 104-Miller; 1001-everlast laser welding
    * @return Error code
    */
    errno_t SetWeldCompany(int value);

Set Wire Feed Speed
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Set wire feed speed
    * @param [in] io_type 0-IO; 1-UDP; 2-modbusTCP
    * @param [in] status Wire feed speed value
    * @return Error code
    */
    errno_t SetWeldWFS(int io_type, double status);

Set Welding Arc Length
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:
    
    /**
    * @brief Set welding arc length
    * @param [in] io_type 0-IO; 1-UDP; 2-modbusTCP
    * @param [in] status Arc length
    * @return Error code
    */
    errno_t SetWeldArcLen(int io_type, int status);

Set Arc Control Value
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Set arc control value
    * @param [in] io_type 0-IO; 1-UDP; 2-modbusTCP
    * @param [in] status Arc control value
    * @return Error code
    */
    errno_t SetWeldArcCtrl(int io_type, int status);

Set Program Slot Number
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Set program slot number
    * @param [in] io_type 0-IO; 1-UDP; 2-modbusTCP
    * @param [in] status Program slot number value
    * @return Error code
    */
    errno_t SetWeldSlot(int io_type, int status);

Set "Welding Prohibition" DO
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Set the "welding prohibition" DO
    * @param [in] io_type 0-IO; 1-UDP; 2-modbusTCP
    * @param [in] status 0-turn off "welding prohibition"; 1-turn on "welding prohibition"
    * @return Error code
    */
    errno_t SetWeldDisable(int io_type, int status);

Set Wire Feed Speed UDP Custom Control Word Sequence Number
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Set the wire feed speed UDP custom control word sequence number
    * @param [in] udpNum UDP custom control word sequence number, default 44
    * @return Error code
    */
    errno_t SetweldWFSUdpNum(int udpNum);

Set Arc Length UDP Custom Control Word Sequence Number
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Set the arc length UDP custom control word sequence number
    * @param [in] udpNum UDP custom control word sequence number, default 45
    * @return Error code
    */
    errno_t SetWeldArcLenUdpNum(int udpNum);

Set Arc Control UDP Custom Control Word Sequence Number
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Set the arc control UDP custom control word sequence number
    * @param [in] udpNum UDP custom control word sequence number, default 46
    * @return Error code
    */
    errno_t SetWeldArcCtrlUdpNum(int udpNum);

Set Program Slot Number UDP Custom Control Word Sequence Number
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Set the program slot number UDP custom control word sequence number
    * @param [in] udpNum UDP custom control word sequence number, default 47
    * @return Error code
    */
    errno_t SetWeldSlotUdpNum(int udpNum);

Set "Welding Prohibition" UDP Extended DO Sequence Number
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Set the "welding prohibition" UDP extended DO sequence number
    * @param [in] DONum UDP extended DO sequence number, default 18
    * @return Error code
    */
    errno_t SetWeldDisableExtDoNum(int DONum);

Set "Synergic Status" UDP Extended DI Sequence Number
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Set the "synergic status" UDP extended DI sequence number
    * @param [in] DINum UDP extended DI sequence number, default -1 not enabled
    * @return Error code
    */
    errno_t SetWeldSynStateExtDINum(int DINum);

Welder Setting Code Example
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    int TestWeldSetParam()
    {
        ROBOT_STATE_PKG pkg = {};
        FRRobot robot;
        robot.LoggerInit();
        robot.SetLoggerLevel(1);
        robot.SetReConnectParam(true, 300000, 500);
        robot.AddRobotRealtimeState(RobotState::WeldVoltage);
        robot.AddRobotRealtimeState(RobotState::WeldCurrent);
        int rtn = robot.RPC("192.168.58.2");
        if (rtn != 0)
        {
            return -1;
        }
        JointPos j1(-115.844, -49.503, 92.747, -133.077, -89.998, -25.868);
        JointPos j2(-149.585, -45.684, 82.489, -126.665, -90.092, -59.608);
        DescPose d1(198.357, 643.556, 103.910, 179.851, 0.075, 0.023);
        DescPose d2(565.183, 449.906, 118.825, 179.849, 0.074, 0.023);
        ExaxisPos ex(0.0f, 0.0f, 0.0f, 0.0f);
        DescPose zeroOff(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        // 1) Select arc welding and Miller welder; afterwards io_type=1 sends via the UDP link
        rtn = robot.SetWeldType(0);                 // 0-arc welding; 1-laser welding
        printf("SetWeldType(arc welding): %d\n", rtn);
        rtn = robot.SetWeldCompany(104);            // 104-Miller
        printf("SetWeldCompany(Miller): %d\n", rtn);
        rtn = robot.ExtDevLoadUDPDriver();          // Establish robot UDP peripheral communication
        printf("ExtDevLoadUDPDriver: %d\n", rtn);
        robot.Sleep(2000);
        rtn = robot.MoveL(&j1, &d1, 0, 0, 100, 100, 100, -1, 0, &ex, 0, 0, &zeroOff, 100, 0, 0, 10);
        printf("moveL errcode:%d\n", rtn);
        // 2) Default control words 44~47 → D242~D245
        rtn = robot.SetweldWFSUdpNum(44);
        printf("SetweldWFSUdpNum(44): %d\n", rtn);
        rtn = robot.SetWeldArcLenUdpNum(45);
        printf("SetWeldArcLenUdpNum(45): %d\n", rtn);
        rtn = robot.SetWeldArcCtrlUdpNum(46);
        printf("SetWeldArcCtrlUdpNum(46): %d\n", rtn);
        rtn = robot.SetWeldSlotUdpNum(47);
        printf("SetWeldSlotUdpNum(47): %d\n", rtn);
        robot.Sleep(3000);
        rtn = robot.SetWeldWFS(1, 300.0);           // Wire feed speed 300 (double)
        printf("SetWeldWFS(300): %d\n", rtn);
        rtn = robot.SetWeldArcLen(1, 0);            // Arc length 0 (500 is the median)
        printf("SetWeldArcLen(0): %d\n", rtn);
        rtn = robot.SetWeldArcCtrl(1, 25);          // Arc control 25 (default value)
        printf("SetWeldArcCtrl(25): %d\n", rtn);
        rtn = robot.SetWeldSlot(1, 1);              // Program slot number 1
        printf("SetWeldSlot(1): %d\n", rtn);
        printf(">>> Please confirm that PLC D242~D245 have been updated to 300/0/25/1\n");
        robot.Sleep(3000);
        rtn = robot.MoveL(&j2, &d2, 0, 0, 100, 100, 100, -1, 0, &ex, 0, 0, &zeroOff, 100, 0, 0, 10);
        printf("moveL errcode:%d\n", rtn);
        // 3) Change custom control words to 48~51 → D246~D249
        rtn = robot.SetweldWFSUdpNum(48);
        printf("SetweldWFSUdpNum(48): %d\n", rtn);
        rtn = robot.SetWeldArcLenUdpNum(49);
        printf("SetWeldArcLenUdpNum(49): %d\n", rtn);
        rtn = robot.SetWeldArcCtrlUdpNum(50);
        printf("SetWeldArcCtrlUdpNum(50): %d\n", rtn);
        rtn = robot.SetWeldSlotUdpNum(51);
        printf("SetWeldSlotUdpNum(51): %d\n", rtn);
        robot.Sleep(3000);
        // 4) Write the same group of control words (48~51) for 10 consecutive cycles: each of the 4 values +1 per cycle, 2-second interval, convenient for the PLC to observe D246~D249
        for (int i = 1; i <= 10; i++)
        {
            double wfs = 350.0 + i;
            int arcLen = 10 + i;
            int arcCtrl = 30 + i;
            int slot = 1 + (i - 1) % 8;             // Slot number range 1~8, wraps around when exceeded
            rtn = robot.SetWeldWFS(1, wfs);
            rtn = robot.SetWeldArcLen(1, arcLen);
            rtn = robot.SetWeldArcCtrl(1, arcCtrl);
            rtn = robot.SetWeldSlot(1, slot);
            printf(">>> [%d/10] D246~D249 should be updated to %.2f/%d/%d/%d\n", i, wfs, arcLen, arcCtrl, slot);
            robot.Sleep(500);
        }
        rtn = robot.MoveL(&j1, &d1, 0, 0, 100, 100, 100, -1, 0, &ex, 0, 0, &zeroOff, 100, 0, 0, 10);
        printf("moveL errcode:%d\n", rtn);
        // 5) Welding prohibition: extended DO sequence number defaults to 18, corresponding to bit 2 of D257
        rtn = robot.SetWeldDisableExtDoNum(18);
        printf("SetWeldDisableExtDoNum(18): %d\n", rtn);
        rtn = robot.SetWeldDisable(1, 1);
        printf("SetWeldDisable(1): %d\n", rtn);
        printf(">>> Please confirm that PLC D257.2 is set to 1 and will automatically return to 0 after 5 seconds\n");
        robot.Sleep(1500);
        rtn = robot.SetWeldDisable(1, 0);
        printf("SetWeldDisable(0): %d\n", rtn);
        rtn = robot.MoveL(&j2, &d2, 0, 0, 100, 100, 100, -1, 0, &ex, 0, 0, &zeroOff, 100, 0, 0, 10);
        printf("moveL errcode:%d\n", rtn);
        robot.Sleep(1000);
        robot.CloseRPC();
        robot.Sleep(1000);
    }

Get "Synergic Status"
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Get the "synergic status"
    * @param [in] io_type 0-IO; 1-UDP; 2-modbusTCP
    * @param [out] synState 0-non-synergic; 1-synergic
    * @return Error code
    */
    errno_t GetWeldSynState(int io_type, int& synState);

Set "Wire Feed Speed" UDP Custom Status Word Sequence Number
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Set the "wire feed speed" UDP custom status word sequence number
    * @param [in] udpNum UDP custom status word sequence number, default 47
    * @return Error code
    */
    errno_t SetWeldWfsFeedbackUdpNum(int udpNum);

Get Current "Wire Feed Speed" Value
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Get the current "wire feed speed" value
    * @param [in] io_type 0-IO; 1-UDP; 2-modbusTCP
    * @param [out] weldWfsFdbk Current wire feed speed
    * @return Error code
    */
    errno_t GetWeldWfsFeedback(int io_type, double& weldWfsFdbk);

Welder Feedback Printing Code Example
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    int TestWeldFeedback()
    {
        ROBOT_STATE_PKG pkg = {};
        FRRobot robot;
        robot.LoggerInit();
        robot.SetLoggerLevel(1);
        robot.SetReConnectParam(true, 300000, 500);
        robot.AddRobotRealtimeState(RobotState::WeldVoltage);
        robot.AddRobotRealtimeState(RobotState::WeldCurrent);
        int rtn = robot.RPC("192.168.58.2");
        if (rtn != 0)
        {
            return -1;
        }
        rtn = robot.SetWeldType(0);                 // 0-arc welding; 1-laser welding
        printf("SetWeldType(arc welding): %d\n", rtn);
        rtn = robot.SetWeldCompany(104);            // 104-Miller
        printf("SetWeldCompany(Miller): %d\n", rtn);
        rtn = robot.ExtDevLoadUDPDriver();          // Establish robot UDP peripheral communication
        printf("ExtDevLoadUDPDriver: %d\n", rtn);
        rtn = robot.SetWeldSynStateExtDINum(0);     // Set the DI for synergic status
        printf("SetWeldSynStateExtDINum: %d\n", rtn);
        rtn = robot.SetWeldWfsFeedbackUdpNum(47);   // Set the UDP status word sequence number for wire feed speed feedback
        printf("SetWeldWfsFeedbackUdpNum(47): %d\n", rtn);
        robot.Sleep(3000);
        int count = 1800;
        for (int i = 0; i < count; i++)
        {
            int stateRtn = robot.GetRobotRealTimeState(&pkg);
            double wfs = 0.0;
            int wfsRtn = robot.GetWeldWfsFeedback(1, wfs);      // io_type=1 UDP
            int synState = -1;
            int synRtn = robot.GetWeldSynState(1, synState);    // io_type=1 UDP
            int mainCode = 0;
            int subCode = 0;
            int errRtn = robot.GetRobotErrorCode(&mainCode, &subCode);
            printf("[%d] Voltage=%.2fV Current=%.2fA WireFeedSpeed=%.2f(rtn=%d) Synergic=%d(rtn=%d) MainFault=%d SubFault=%d(rtn=%d) StateRtn=%d\n",
                i, pkg.weldVoltage, pkg.weldCurrent, wfs, wfsRtn, synState, synRtn, mainCode, subCode, errRtn, stateRtn);
            robot.Sleep(500);
        }
        robot.Sleep(1000);
        robot.CloseRPC();
        robot.Sleep(1000);
    }    