Status query
=====================

.. toctree:: 
    :maxdepth: 5

Get Current Joint Positions (Degrees)
+++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: c++
    :linenos:

    /**
    * @brief  Get current joint positions (degrees)
    * @param  [in] flag 0-Blocking, 1-Non-blocking
    * @param  [out] jPos Six joint positions, unit deg
    * @return  Error code
    */
    errno_t  GetActualJointPosDegree(uint8_t flag, JointPos *jPos);

Get Joint Feedback Speed
+++++++++++++++++++++++++++++++++
.. code-block:: c++
    :linenos:

    /**
     * @brief  Get joint feedback speed - deg/s
     * @param  [in] flag 0-Blocking, 1-Non-blocking
     * @param  [out] speed Six joint speeds
     * @return  Error code 
     */ 
    errno_t  GetActualJointSpeedsDegree(uint8_t flag, float speed[6]);

Get Joint Feedback Acceleration
+++++++++++++++++++++++++++++++++
.. code-block:: c++
    :linenos:

    /**
     * @brief  Get joint feedback acceleration - deg/s^2
     * @param  [in] flag 0-Blocking, 1-Non-blocking
     * @param  [out] acc Six joint accelerations
     * @return  Error code 
     */ 
    errno_t  GetActualJointAccDegree(uint8_t flag, float acc[6]);   

Get TCP Command Composite Speed
+++++++++++++++++++++++++++++++++
.. code-block:: c++
    :linenos:

    /**
     * @brief  Get TCP command composite speed
     * @param  [in] flag 0-Blocking, 1-Non-blocking
     * @param  [out] tcp_speed Linear speed
     * @param  [out] ori_speed Orientation speed
     * @return  Error code 
     */
    errno_t  GetTargetTCPCompositeSpeed(uint8_t flag, float *tcp_speed, float *ori_speed);

Get TCP Feedback Composite Speed
+++++++++++++++++++++++++++++++++
.. code-block:: c++
    :linenos:

    /**
     * @brief  Get TCP feedback composite speed
     * @param  [in] flag 0-Blocking, 1-Non-blocking
     * @param  [out] tcp_speed Linear speed
     * @param  [out] ori_speed Orientation speed
     * @return  Error code 
     */ 
    errno_t  GetActualTCPCompositeSpeed(uint8_t flag, float *tcp_speed, float *ori_speed);

Get TCP Command Speed
+++++++++++++++++++++++++++++++++
.. code-block:: c++
    :linenos:

    /**
     * @brief  Get TCP command speed
     * @param  [in] flag 0-Blocking, 1-Non-blocking
     * @param  [out] speed [x,y,z,rx,ry,rz] speed
     * @return  Error code 
     */ 
    errno_t  GetTargetTCPSpeed(uint8_t flag, float speed[6]);

Get TCP Feedback Speed
+++++++++++++++++++++++++++++++++
.. code-block:: c++
    :linenos:

    /**
     * @brief  Get TCP feedback speed
     * @param  [in] flag 0-Blocking, 1-Non-blocking
     * @param  [out] speed [x,y,z,rx,ry,rz] speed
     * @return  Error code 
     */ 
    errno_t  GetActualTCPSpeed(uint8_t flag, float speed[6]);

Get Current Tool Pose
+++++++++++++++++++++++++++++++++
.. code-block:: c++
    :linenos:

    /**
    * @brief  Get current tool pose
    * @param  [in] flag  0-Blocking, 1-Non-blocking
    * @param  [out] desc_pos  Tool pose
    * @return  Error code
    */
    errno_t  GetActualTCPPose(uint8_t flag, DescPose *desc_pos);

Get Current Tool Frame Number
+++++++++++++++++++++++++++++++++
.. code-block:: c++
    :linenos:

    /**
    * @brief  Get current tool frame number
    * @param  [in] flag  0-Blocking, 1-Non-blocking
    * @param  [out] id  Tool frame number
    * @return  Error code
    */
    errno_t  GetActualTCPNum(uint8_t flag, int *id);

Get Current Work Object Frame Number
++++++++++++++++++++++++++++++++++++++++++
.. code-block:: c++
    :linenos:

    /**
    * @brief  Get current work object frame number
    * @param  [in] flag  0-Blocking, 1-Non-blocking
    * @param  [out] id  Work object frame number
    * @return  Error code
    */
    errno_t  GetActualWObjNum(uint8_t flag, int *id);  

Get Current End Flange Pose
+++++++++++++++++++++++++++++++++
.. code-block:: c++
    :linenos:

    /**
    * @brief  Get current end flange pose
    * @param  [in] flag  0-Blocking, 1-Non-blocking
    * @param  [out] desc_pos  Flange pose
    * @return  Error code
    */
    errno_t  GetActualToolFlangePose(uint8_t flag, DescPose *desc_pos);  

Get Current Joint Torque
++++++++++++++++++++++++++++++++++++
.. code-block:: c++
    :linenos:

    /**
    * @brief Get current joint torque
    * @param  [in] flag 0-Blocking, 1-Non-blocking
    * @param  [out] torques Joint torque
    * @return  Error code
    */
    errno_t  GetJointTorques(uint8_t flag, float torques[6]);

Get System Time
++++++++++++++++++++++++++++++++++++
.. code-block:: c++
    :linenos:

    /**
    * @brief  Get system time
    * @param  [out] t_ms Unit ms
    * @return  Error code
    */
    errno_t  GetSystemClock(float *t_ms);

Synchronize System Time to Robot
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: c++
    :linenos:

    /**
    * @brief Get the current host system time and send it to the robot to synchronize the system time (due to QNX system limitations, synchronization accuracy is at the minute level)
    * @return Error code
    */
    errno_t SetRobotTime();

Code Example for Setting and Getting Robot System Time
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: c++
    :linenos:

    void TestSetAndGetRobotTime() 
    {
    ROBOT_STATE_PKG pkg = {};
    FRRobot robot;
    robot.LoggerInit();
    robot.SetLoggerLevel(1);
    robot.SetReConnectParam(true, 30000, 500);
    int rtn = robot.RPC("192.168.58.2");
    if (rtn != 0) {
        return;
    }
    float t_ms = 0.0f;
    int ret = robot.GetSystemClock(&t_ms);
    if (ret == 0) {
        constexpr int64_t OFFSET_8H_MS = 8LL * 3600LL * 1000LL;
        int64_t rawMs = static_cast<int64_t>(t_ms);
        int64_t fixedMs = rawMs - OFFSET_8H_MS;
        std::time_t sec = static_cast<std::time_t>(fixedMs / 1000LL);
        std::tm utcTm {};
        #if defined (_WIN32) || defined (_WIN64)
            localtime_s(&utcTm, &sec);
        #else
            localtime_r(&sec, &utcTm);
        #endif
            char utcBuf[64] = { 0 };
            strftime(utcBuf, sizeof(utcBuf), "%Y-%m-%d %H:%M:%S", &utcTm);
            printf("system clock : %.0f\n", t_ms);
            printf("BEFORE UTC Time : %s\n", utcBuf);
        }
        else {
            printf("GetSystemClock failed, ret:%d\n", ret);
        }

        robot.SetRobotTime();
        robot.Sleep(1000);
        float t_ms_after = 0.0f;
        ret = robot.GetSystemClock(&t_ms_after);
        if (ret == 0) {
            printf("system clock : %.0f\n", t_ms_after);

            constexpr int64_t OFFSET_8H_MS = 8LL * 3600LL * 1000LL;
            int64_t robotMs = static_cast<int64_t>(t_ms_after);
            int64_t robotMsFixed = robotMs - OFFSET_8H_MS;

            auto nowSys = std::chrono::system_clock::now();
            int64_t pcMs = std::chrono::duration_cast<std::chrono::milliseconds>(nowSys.time_since_epoch()).count();
            constexpr int64_t MS_PER_MINUTE = 60LL * 1000LL;
            bool isConsistent = ((robotMsFixed / MS_PER_MINUTE) == (pcMs / MS_PER_MINUTE));

            std::time_t robotSec = robotMsFixed / 1000LL;
            std::tm robotTm {};
        #if defined (_WIN32) || defined (_WIN64)
            localtime_s(&robotTm, &robotSec);
        #else
            localtime_r(&robotSec, &robotTm);
        #endif

            std::time_t pcSec = pcMs / 1000LL;
            std::tm pcTm {};
        #if defined (_WIN32) || defined (_WIN64)
            localtime_s(&pcTm, &pcSec);
        #else
            localtime_r(&pcSec, &pcTm);
        #endif

        char pcBuf[64] = { 0 };
        char robotBuf[64] = { 0 };
        strftime(pcBuf, sizeof(pcBuf), "%Y-%m-%d %H:%M", &pcTm);
        strftime(robotBuf, sizeof(robotBuf), "%Y-%m-%d %H:%M", &robotTm);
        if (isConsistent) {
        printf("Consistent | PC time: %s | Robot time: %s\n", pcBuf, robotBuf);
        }
        else {
        printf("[Inconsistent] | PC time: %s | Robot time: %s\n", pcBuf, robotBuf);
        }
    }
    else {
        printf("GetSystemClock failed, ret:%d\n", ret);
    }
    robot.Sleep(1000);
    robot.CloseRPC();
    robot.Sleep(1000);
    }    

Check If Robot Motion Is Complete
++++++++++++++++++++++++++++++++++++
.. code-block:: c++
    :linenos:

    /**
    * @brief  Check if robot motion is complete
    * @param  [out]  state  0-Not complete, 1-Complete
    * @return  Error code
    */   
    errno_t  GetRobotMotionDone(uint8_t *state);

Query Robot Motion Queue Length
++++++++++++++++++++++++++++++++++++
.. code-block:: c++
    :linenos:

    /**
     * @brief  Query robot motion queue length
     * @param  [out]  len  Queue length
     * @return  Error code
     */ 
    errno_t  GetMotionQueueLength(int *len);

Get Robot Emergency Stop Status
+++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: c++
    :linenos:

    /**
    * @brief Get robot emergency stop status
    * @param [out] state Emergency stop status, 0-Normal, 1-Emergency stop
    * @return Error code 
    */
    errno_t GetRobotEmergencyStopState(uint8_t *state);

Get SDK-Robot Communication Status
+++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: c++
    :linenos:

    /**
    * @brief Get SDK-robot communication status
    * @param [out] state Communication status, 0-Normal, 1-Abnormal
    */
    errno_t GetSDKComState(int *state);

Get Safety Stop Signal
+++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: c++
    :linenos:

    /**
    * @brief Get safety stop signal
    * @param [out] si0_state Safety stop signal SI0, 0-Invalid, 1-Valid
    * @param [out] si1_state Safety stop signal SI1, 0-Invalid, 1-Valid
    */
    errno_t GetSafetyStopState(uint8_t *si0_state, uint8_t *si1_state);

Get Robot Joint Driver Temperature(℃)
++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v2.1.5.0
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Get robot joint driver temperature(℃)
    * @return Error code
    */
    errno_t GetJointDriverTemperature(double temperature[]);

Get Robot Joint Driver Torque(Nm)
++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v2.1.5.0
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Get robot joint driver torque(Nm)
    * @return Error code
    */
    errno_t GetJointDriverTorque(double torque[]);
        
Get Robot Real-time Status Structure
+++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v2.1.3.0

.. code-block:: c++
    :linenos:

    /**
    * @brief Get robot real-time status structure
    * @param [out] pkg Robot real-time status structure
    * @return Error code
    */
    errno_t GetRobotRealTimeState(ROBOT_STATE_PKG *pkg);

Robot Status Query Code Example
+++++++++++++++++++++++++++++++++++++++++++
.. code-block:: c++
    :linenos: 

    int TestGetStatus(void)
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
      float yangle, zangle;
      robot.GetRobotInstallAngle(&yangle, &zangle);
      printf("yangle:%f,zangle:%f\n", yangle, zangle);
      JointPos j_deg = {};
      robot.GetActualJointPosDegree(0, &j_deg);
      printf("joint pos deg:%f,%f,%f,%f,%f,%f\n", j_deg.jPos[0], j_deg.jPos[1], j_deg.jPos[2], j_deg.jPos[3], j_deg.jPos[4], j_deg.jPos[5]);
      float jointSpeed[6] = { 0.0 };
      robot.GetActualJointSpeedsDegree(0, jointSpeed);
      printf("joint speeds deg:%f,%f,%f,%f,%f,%f\n", jointSpeed[0], jointSpeed[1], jointSpeed[2], jointSpeed[3], jointSpeed[4], jointSpeed[5]);
      float jointAcc[6] = { 0.0 };
      robot.GetActualJointAccDegree(0, jointAcc);
      printf("joint acc deg:%f,%f,%f,%f,%f,%f\n", jointAcc[0], jointAcc[1], jointAcc[2], jointAcc[3], jointAcc[4], jointAcc[5]);
      float tcp_speed = 0.0;
      float ori_speed = 0.0;
      robot.GetTargetTCPCompositeSpeed(0, &tcp_speed, &ori_speed);
      printf("GetTargetTCPCompositeSpeed tcp %f; ori %f\n", tcp_speed, ori_speed);
      robot.GetActualTCPCompositeSpeed(0, &tcp_speed, &ori_speed);
      printf("GetActualTCPCompositeSpeed tcp %f; ori %f\n", tcp_speed, ori_speed);
      float targetSpeed[6] = { 0.0 };
      robot.GetTargetTCPSpeed(0, targetSpeed);
      printf("GetTargetTCPSpeed %f,%f,%f,%f,%f,%f\n", targetSpeed[0], targetSpeed[1], targetSpeed[2], targetSpeed[3], targetSpeed[4], targetSpeed[5]);
      float actualSpeed[6] = { 0.0 };
      robot.GetActualTCPSpeed(0, actualSpeed);
      printf("GetTargetTCPSpeed %f,%f,%f,%f,%f,%f\n", actualSpeed[0], actualSpeed[1], actualSpeed[2], actualSpeed[3], actualSpeed[4], actualSpeed[5]);
      DescPose tcp = {};
      robot.GetActualTCPPose(0, &tcp);
      printf("tcp pose:%f,%f,%f,%f,%f,%f\n", tcp.tran.x, tcp.tran.y, tcp.tran.z, tcp.rpy.rx, tcp.rpy.ry, tcp.rpy.rz);
      DescPose flange = {};
      robot.GetActualToolFlangePose(0, &flange);
      printf("flange pose:%f,%f,%f,%f,%f,%f\n", flange.tran.x, flange.tran.y, flange.tran.z, flange.rpy.rx, flange.rpy.ry, flange.rpy.rz);
      int id = 0;
      robot.GetActualTCPNum(0, &id);
      printf("tcp num:%d\n", id);
      robot.GetActualWObjNum(0, &id);
      printf("wobj num:%d\n", id);
      float jtorque[6] = { 0.0 };
      robot.GetJointTorques(0, jtorque);
      printf("torques:%f,%f,%f,%f,%f,%f\n", jtorque[0], jtorque[1], jtorque[2], jtorque[3], jtorque[4], jtorque[5]);
      float t_ms = 0.0;
      robot.GetSystemClock(&t_ms);
      printf("system clock:%f\n", t_ms);
      int config = 0;
      robot.GetRobotCurJointsConfig(&config);
      printf("joint config:%d\n", config);
      uint8_t motionDone = 0;
      robot.GetRobotMotionDone(&motionDone);
      printf("GetRobotMotionDone :%d\n", motionDone);
      int len = 0;
      robot.GetMotionQueueLength(&len);
      printf("GetMotionQueueLength :%d\n", len);
      uint8_t emergState = 0;
      robot.GetRobotEmergencyStopState(&emergState);
      printf("GetRobotEmergencyStopState :%d\n", emergState);
      int comstate = 0;
      robot.GetSDKComState(&comstate);
      printf("GetSDKComState :%d\n", comstate);
      uint8_t si0_state, si1_state;
      robot.GetSafetyStopState(&si0_state, &si1_state);
      printf("GetSafetyStopState :%d %d\n", si0_state, si1_state);
      double temp[6] = { 0.0 };
      robot.GetJointDriverTemperature(temp);
      printf("Temperature:%f,%f,%f,%f,%f,%f\n", temp[0], temp[1], temp[2], temp[3], temp[4], temp[5]);
      double torque[6] = { 0.0 };
      robot.GetJointDriverTorque(torque);
      printf("torque:%f,%f,%f,%f,%f,%f\n", torque[0], torque[1], torque[2], torque[3], torque[4], torque[5]);
      robot.GetRobotRealTimeState(&pkg);
      robot.CloseRPC();
      return 0;
    }

Inverse Kinematics Calculation
+++++++++++++++++++++++++++++++++
.. code-block:: c++
    :linenos:

    /**
    * @brief  Inverse kinematics calculation
    * @param  [in] type 0-Absolute pose (base frame), 1-Incremental pose (base frame), 2-Incremental pose (tool frame)
    * @param  [in] desc_pos Cartesian pose
    * @param  [in] config Joint space configuration, [-1]-Calculate based on current joint position, [0~7]-Solve according to specific joint space configuration
    * @param  [out] joint_pos Joint position
    * @return  Error code
    */
    errno_t  GetInverseKin(int type, DescPose *desc_pos, int config, JointPos *joint_pos);

Inverse Kinematics Calculation (Reference Position)
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: c++
    :linenos:

    /**
    * @brief  Inverse kinematics calculation, solve based on specified joint position
    * @param  [in] type 0-Absolute pose (base frame), 1-Incremental pose (base frame), 2-Incremental pose (tool frame)
    * @param  [in] desc_pos Cartesian pose
    * @param  [in] joint_pos_ref Reference joint position
    * @param  [out] joint_pos Joint position
    * @return  Error code
    */   
    errno_t  GetInverseKinRef(int type, DescPose *desc_pos, JointPos *joint_pos_ref, JointPos *joint_pos);

Inverse Kinematics Solution, Cartesian Space Including Extended Axis Position
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: c++
    :linenos:

    /**
    * @brief Inverse kinematics solution, Cartesian space including extended axis position
    * @param [in] type 0-absolute pose (base coordinate system), 1-incremental pose (base coordinate system), 2-incremental pose (tool coordinate system)
    * @param [in] desc_pos Cartesian pose
    * @param [in] exaxis Extended axis position
    * @param [in] tool Tool number
    * @param [in] workPiece Workpiece number
    * @param [out] joint_pos Joint position
    * @param [in] config Joint space configuration, [-1] - solve based on the current joint position reference, [0~7] - solve according to specific joint space configuration
    * @return Error code
    */
    errno_t GetInverseKinExaxis(int type, DescPose desc_pos, ExaxisPos exaxis, int tool, int workPiece, JointPos& joint_pos, int config = -1);

Example Code for Inverse Kinematics Solution Including Extended Axis Position
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: c++
    :linenos:

    int TestInverseKinExaxis()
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
        DescPose desc(99.957, -0.002, 29.994, -176.569, -6.757, -167.462);
        ExaxisPos exaxis(100.0, 0.0, 0.0, 0.0);
        JointPos jointPos = {};
        DescPose offsetPos = {};
        robot.GetRobotRealTimeState(&pkg);
        int toolnum = pkg.tool;
        int workPcsNum = pkg.user;
        robot.GetInverseKinExaxis(0, desc, exaxis, toolnum, workPcsNum, jointPos);
        printf("GetInverseKinExaxis joint is %f, %f, %f, %f, %f, %f\n", jointPos.jPos[0], jointPos.jPos[1], jointPos.jPos[2], jointPos.jPos[3], jointPos.jPos[4], jointPos.jPos[5]);
        robot.ExtAxisMove(exaxis, 100, -1);
        robot.MoveJ(&jointPos, &desc, toolnum, workPcsNum, 100.0, 100.0, 100.0, &exaxis, -1, 0, &offsetPos);
        robot.CloseRPC();
        robot.Sleep(9999999);
        return 0;
    }

Check If Inverse Kinematics Has Solution
++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: c++
    :linenos:

    /**
    * @brief  Inverse kinematics calculation, check if solution exists based on specified joint position
    * @param  [in] type 0-Absolute pose (base frame), 1-Incremental pose (base frame), 2-Incremental pose (tool frame)
    * @param  [in] desc_pos Cartesian pose
    * @param  [in] joint_pos_ref Reference joint position
    * @param  [out] result 0-No solution, 1-Solution exists
    * @return  Error code
    */   
    errno_t  GetInverseKinHasSolution(int type, DescPose *desc_pos, JointPos *joint_pos_ref, uint8_t *result);

Get 8 Sets of Inverse Kinematics Solutions for the Robot
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: c++
    :linenos:

    /**
    * @brief Get 8 sets of inverse kinematics solutions for the robot
    * @param [in] tcfPose Cartesian pose
    * @param [in] tool Tool coordinate system
    * @param [in] workpiece Workpiece coordinate system
    * @param [in] exPos Extension axis position
    * @param [out] jointPos Output 8 sets of joint angles
    * @return Error code
    */
    errno_t TCFToAllJoint(DescPose tcfPose, int tool, int workpiece, ExaxisPos exPos, std::vector<JointPos>& jointPos);

Code Example for Getting 8 Sets of Inverse Kinematics Solutions for the Robot
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: c++
    :linenos:

    int TestTCFToAllJoint()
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
        DescPose curTcp(0, 0, 0, 0, 0, 0);
        rtn = robot.GetActualTCPPose(1, &curTcp);
        if (rtn != 0)
        {
            return rtn;
        }
        std::cout << std::fixed << std::setprecision(3);
        std::cout << "cur TCF: x=" << curTcp.tran.x << ", y=" << curTcp.tran.y << ", z=" << curTcp.tran.z << ", "
            << "a=" << curTcp.rpy.rx << ", b=" << curTcp.rpy.ry << ", c=" << curTcp.rpy.rz << std::endl;
        ExaxisPos exPos(0, 0, 0, 0);
        std::vector<JointPos> allJoints(8, JointPos(0, 0, 0, 0, 0, 0));
        rtn = robot.TCFToAllJoint(curTcp, 0, 0, exPos, allJoints);
        if (rtn != 0)
        {
            return rtn;
        }
        for (int i = 0; i < 8; i++)
        {
            JointPos joint = allJoints[i];
            std::cout << "JOINT" << (i + 1) << ": "
                << "j1=" << joint.jPos[0] << ", j2=" << joint.jPos[1] << ", j3=" << joint.jPos[2] << ", "
                << "j4=" << joint.jPos[3] << ", j5=" << joint.jPos[4] << ", j6=" << joint.jPos[5] << std::endl;
            DescPose pos(0, 0, 0, 0, 0, 0);
            rtn = robot.GetForwardKin(&joint, &pos);
            if (rtn != 0)
            {
                continue;
            }
            std::cout << "POS" << (i + 1) << ": "
                << "x=" << pos.tran.x << ", y=" << pos.tran.y << ", z=" << pos.tran.z << ", "
                << "a=" << pos.rpy.rx << ", b=" << pos.rpy.ry << ", c=" << pos.rpy.rz << std::endl;
        }
        return 0;
    }

Forward Kinematics Calculation
++++++++++++++++++++++++++++++++++++
.. code-block:: c++
    :linenos:

    /**
    * @brief  Forward kinematics calculation
    * @param  [in] joint_pos Joint position
    * @param  [out] desc_pos Cartesian pose
    * @return  Error code
    */
    errno_t  GetForwardKin(JointPos *joint_pos, DescPose *desc_pos);

Robot Kinematics Calculation Code Example
++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: c++
    :linenos:

    int TestInverseKin(void)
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
      JointPos j1(-11.904, -99.669, 117.473, -108.616, -91.726, 74.256);
      DescPose desc_pos1(-419.524, -13.000, 351.569, -178.118, 0.314, 3.833);
      JointPos inverseRtn = {};
      robot.GetInverseKin(0, &desc_pos1, -1, &inverseRtn);
      printf("dcs1 GetInverseKin rtn is %f %f %f %f %f %f \n", inverseRtn.jPos[0], inverseRtn.jPos[1], inverseRtn.jPos[2], inverseRtn.jPos[3], inverseRtn.jPos[4], inverseRtn.jPos[5]);
      robot.GetInverseKinRef(0, &desc_pos1, &j1, &inverseRtn);
      printf("dcs1 GetInverseKinRef rtn is %f %f %f %f %f %f \n", inverseRtn.jPos[0], inverseRtn.jPos[1], inverseRtn.jPos[2], inverseRtn.jPos[3], inverseRtn.jPos[4], inverseRtn.jPos[5]);
      uint8_t hasResut = 0;
      robot.GetInverseKinHasSolution(0, &desc_pos1, &j1, &hasResut);
      printf("dcs1 GetInverseKinRef result %d\n", hasResut);
      DescPose forwordResult = {};
      robot.GetForwardKin(&j1, &forwordResult);
      printf("jpos1 forwordResult rtn is %f %f %f %f %f %f \n", forwordResult.tran.x, forwordResult.tran.y, forwordResult.tran.z, forwordResult.rpy.rx, forwordResult.rpy.ry, forwordResult.rpy.rz);
      robot.CloseRPC();
      return 0;
    }

Query Robot Teaching Point Data
++++++++++++++++++++++++++++++++++++
.. code-block:: c++
    :linenos:

    /**
     * @brief  Query robot teaching point data
     * @param  [in]  name  Point name
     * @param  [out]  data   Point data
     * @return  Error code
     */ 
    errno_t  GetRobotTeachingPoint(char name[64], float data[20]);

Get Robot DH Parameter Compensation Values
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

.. versionadded:: C++SDK-v2.1.1.0

.. code-block:: c++
    :linenos:

    /**
    * @brief Get robot DH parameter compensation values
    * @param [out] dhCompensation Robot DH parameter compensation values(mm) [cmpstD1,cmpstA2,cmpstA3,cmpstD4,cmpstD5,cmpstD6]
    * @return Error code
    */
    errno_t GetDHCompensation(double dhCompensation[6]);

Get Controller SN Code
+++++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v2.2.1-3.8.1

.. code-block:: c++
    :linenos:

    /**
    * @brief Get controller SN code
    * @param [out] SNCode Controller SN code
    * @return Error code
    */
    errno_t GetRobotSN(std::string& SNCode);

Query Robot Teaching Point Data Code Example
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: c++
    :linenos:

    int TestGetTeachPoint(void)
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
      char name[64] = "P1";
      float data[20] = { 0 };
      rtn = robot.GetRobotTeachingPoint(name, data);
      printf(" %d name is: %s \n", rtn, name);
      for (int i = 0; i < 20; i++)
      {
        printf("data is: %f \n", data[i]);
      }
      int que_len = 0;
      rtn = robot.GetMotionQueueLength(&que_len);
      printf("GetMotionQueueLength rtn is: %d, queue length is: %d \n", rtn, que_len);
      double dh[6] = { 0 };
      int retval = 0;
      retval = robot.GetDHCompensation(dh);
      cout << "retval is: " << retval << endl;
      cout << "dh is: " << dh[0] << " " << dh[1] << " " << dh[2] << " " << dh[3] << " " << dh[4] << " " << dh[5] << endl;
      string SN = "";
      robot.GetRobotSN(SN);
      cout << "robot SN is " << SN << endl;
      robot.CloseRPC();
      return 0;
    }

Get Tool Coordinate System by ID
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionchanged:: C++SDK-v3.9.8
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Get tool coordinate system by ID
    * @param [in] id Tool coordinate system number
    * @param [out] coord Coordinate system values
    * @param [out] type Tool type: 0-tool; 1-sensor
    * @param [out] install Installation position: 0-robot end; 1-external to robot
    * @param [out] toolID Tool ID
    * @param [out] loadNo Load number
    * @return Error code
    */
    errno_t GetToolCoordWithID(int id, DescPose& coord, int& type, int& install, int& toolID, int& loadNo);

Get Workpiece Coordinate System by ID
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionchanged:: C++SDK-v3.9.8
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Get workpiece coordinate system by ID
    * @param [in] id Workpiece coordinate system number
    * @param [out] coord Coordinate system values
    * @param [out] refFrame Reference coordinate system
    * @return Error code
    */
    errno_t GetWObjCoordWithID(int id, DescPose& coord, int& refFrame);
    
Get External Tool Coordinate System by ID
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionchanged:: C++SDK-v3.9.8
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Get external tool coordinate system by ID
    * @param [in] id External tool coordinate system number, 20-39 correspond to external tool coordinate systems 0-19
    * @param [out] coord TCP pose of the fixed external tool on the robot
    * @param [out] tcoord Workpiece coordinate system pose mounted on the robot end
    * @return Error code
    */
    errno_t GetExToolCoordWithID(int id, DescPose& coord, DescPose& tcoord);
    
Get Extended Axis Coordinate System by ID
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionchanged:: C++SDK-v3.9.8
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Get extended axis coordinate system by ID
    * @param [in] id External tool coordinate system number
    * @param [out] coord Coordinate system values
    * @param [out] axisCoordNum Extended axis number; bit0-bit3 correspond to extended axis 1-extended axis 4; e.g., axisCoordNum value 3 corresponds to extended axes [1, 2]
    * @param [out] calibFlag Calibration flag; 0-not calibrated; 1-calibrated
    * @return Error code
    */
    errno_t GetExAxisCoordWithID(int id, DescPose& coord, int& axisCoordNum, int& calibFlag);

Get Payload Mass and Center of Gravity by ID
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v3.8.6
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Get Payload Mass and Center of Gravity by ID
    * @param [in] id Payload ID
    * @param [out] weight Payload mass
    * @param [out] cog Payload center of gravity
    * @return Error code
    */
    errno_t GetTargetPayloadWithID(int id, double& weight, DescTran& cog);
    
Get Current Tool Coordinate System
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v3.8.6
    
.. code-block:: c++
    :linenos:
    
    /**
    * @brief Get Current Tool Coordinate System
    * @param [out] coord Coordinate system values
    * @return Error code
    */
    errno_t GetCurToolCoord(DescPose& coord);
        
Get Current Work Object Coordinate System
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v3.8.6
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Get Current Work Object Coordinate System
    * @param [out] coord Coordinate system values
    * @return Error code
    */
    errno_t GetCurWObjCoord(DescPose& coord);
            
Get Current External Tool Coordinate System
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v3.8.6
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Get Current External Tool Coordinate System
    * @param [out] coord Coordinate system values
    * @return Error code
    */
    errno_t GetCurExToolCoord(DescPose& coord);
                
Get Current Extended Axis Coordinate System
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v3.8.6
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Get Current Extended Axis Coordinate System
    * @param [out] coord Coordinate system values
    * @return Error code
    */
    errno_t GetCurExAxisCoord(DescPose& coord);

Get Robot Coordinate Systems and Payload Code Example
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: C++SDK-v3.8.6
    
.. code-block:: c++
    :linenos:

    int TestCoord()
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
        robot.Sleep(2000);
        int id = 1;
        DescPose toolCoord = {};
        DescPose extoolCoord = {};
        DescPose exworkpieceCoord = {};
        DescPose wobjCoord = {};
        DescPose exAxisCoord = {};
        int type = 0, install = 0, toolID = 0, loadNo = 0;
        robot.GetToolCoordWithID(id, toolCoord, type, install, toolID, loadNo);
        printf("GetToolCoordWithID %d, %f %f %f %f %f %f,  type = %d, install = %d, toolID = %d, loadNo = %d\n", id,
            toolCoord.tran.x, toolCoord.tran.y, toolCoord.tran.z,
            toolCoord.rpy.rx, toolCoord.rpy.ry, toolCoord.rpy.rz, type, install, toolID, loadNo);
        int refFrame = 0;
        robot.GetWObjCoordWithID(id, wobjCoord, refFrame);
        printf("GetWObjCoordWithID %d, %f %f %f %f %f %f, refFrame = %d\n", id,
            wobjCoord.tran.x, wobjCoord.tran.y, wobjCoord.tran.z,
            wobjCoord.rpy.rx, wobjCoord.rpy.ry, wobjCoord.rpy.rz, refFrame);
        robot.GetExToolCoordWithID(21, extoolCoord, exworkpieceCoord);
        printf("GetExToolCoordWithID %d, %f %f %f %f %f %f\n", id,
            extoolCoord.tran.x, extoolCoord.tran.y, extoolCoord.tran.z,
            extoolCoord.rpy.rx, extoolCoord.rpy.ry, extoolCoord.rpy.rz,
            exworkpieceCoord.tran.x, exworkpieceCoord.tran.y, exworkpieceCoord.tran.z,
            exworkpieceCoord.rpy.rx, exworkpieceCoord.rpy.ry, exworkpieceCoord.rpy.rz);
        int axisCoordNum = 0, calibFlag = 0;
        robot.GetExAxisCoordWithID(id, exAxisCoord, axisCoordNum, calibFlag);
        printf("GetExAxisCoordWithID %d, %f %f %f %f %f %f, axisCoordNum = %d, calibFlag = %d\n", id,
            exAxisCoord.tran.x, exAxisCoord.tran.y, exAxisCoord.tran.z,
            exAxisCoord.rpy.rx, exAxisCoord.rpy.ry, exAxisCoord.rpy.rz, axisCoordNum, calibFlag);
        double weight = 0.0;
        DescTran cog = {};
        robot.GetTargetPayloadWithID(id, weight, cog);
        printf("GetTargetPayloadWithID %d, %f %f %f %f\n", id, weight,
            cog.x, cog.y, cog.z);
        robot.GetCurToolCoord(toolCoord);
        printf("GetCurToolCoord %f %f %f %f %f %f\n",
            toolCoord.tran.x, toolCoord.tran.y, toolCoord.tran.z,
            toolCoord.rpy.rx, toolCoord.rpy.ry, toolCoord.rpy.rz);
        robot.GetCurWObjCoord(wobjCoord);
        printf("GetCurWObjCoord %f %f %f %f %f %f\n",
            wobjCoord.tran.x, wobjCoord.tran.y, wobjCoord.tran.z,
            wobjCoord.rpy.rx, wobjCoord.rpy.ry, wobjCoord.rpy.rz);
        robot.GetCurExToolCoord(extoolCoord);
        printf("GetExToolCoordWithID %f %f %f %f %f %f\n",
            extoolCoord.tran.x, extoolCoord.tran.y, extoolCoord.tran.z,
            extoolCoord.rpy.rx, extoolCoord.rpy.ry, extoolCoord.rpy.rz);
        robot.GetCurExAxisCoord(exAxisCoord);
        printf("GetCurExAxisCoord %f %f %f %f %f %f\n",
            exAxisCoord.tran.x, exAxisCoord.tran.y, exAxisCoord.tran.z,
            exAxisCoord.rpy.rx, exAxisCoord.rpy.ry, exAxisCoord.rpy.rz);
        float weightT = 0.0;
        DescTran cogT = {};
        robot.GetTargetPayload(0, &weightT);
        robot.GetTargetPayloadCog(0, &cogT);
        printf("GetTargetPayload %f %f %f %f\n", weightT,
            cogT.x, cogT.y, cogT.z);
        DescPose coordSet(0, 1, 2, 3, 4, 5);
        robot.SetToolCoord(1, &coordSet, 0, 0, 1, 0);
        robot.SetWObjCoord(1, &coordSet, 0);
        robot.SetLoadWeight(1, 1.3);
        //DescTran cog = {};
        cog.x = 10;
        cog.y = 20;
        cog.z = 30;
        robot.SetLoadCoord(1, &cog);
        DescPose etcp(0, 0, 100, 0, 0, 0);
        DescPose etool(0, 0, 50, 0, 0, 0);
        rtn = robot.SetExToolCoord(21, &etcp, &etool);
        printf("SetExToolCoord rtn is %d\n", rtn);
        robot.ExtAxisActiveECoordSys(1, 1, coordSet, 1);
        robot.CloseRPC();
        return 0;
    }

Get Robot DH Compensation Model
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Get the robot DH compensation model
    * @param [out] mode 0-DH1.0; 1-DH2.0
    * @return Error code
    */
    errno_t GetDHCompenMode(int& mode);

Get Robot DH2.0 Parameters
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    /**
    * @brief Get robot DH2.0 parameters
    * @param [out] d Link offset (mm)
    * @param [out] a Link length (mm)
    * @param [out] alpha Link twist angle (°)
    * @param [out] beta Link deflection angle (°)
    * @param [out] theta Joint zero position (°)
    * @return Error code
    */
    errno_t GetDHAllParam(double d[6], double a[6], double alpha[6], double beta[6], double theta[6]);

Code Example for Getting Robot DH Compensation Model and DH2.0 Parameters
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    
.. code-block:: c++
    :linenos:

    int TestGetRobotDHParam()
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
        int compenMode = 0;
        robot.GetDHCompenMode(compenMode);
        printf("GetDHCompenMode %d\n", compenMode);
        if (compenMode == 0)
        {
            double dh[6] = { 0 };
            int retval = 0;
            retval = robot.GetDHCompensation(dh);
            cout << "retval is: " << retval << endl;
            cout << "dh is: " << dh[0] << " " << dh[1] << " " << dh[2] << " " << dh[3] << " " << dh[4] << " " << dh[5] << endl;
        }
        else if (compenMode == 1)
        {
            double d[6] = { 0.0 }, a[6] = { 0.0 }, alpha[6] = { 0.0 }, beta[6] = { 0.0 }, theta[6] = { 0.0 };
            robot.GetDHAllParam(d, a, alpha, beta, theta);
            printf("GetDHAllParam d   %f %f %f %f %f %f\n", d[0], d[1], d[2], d[3], d[4], d[5]);
            printf("GetDHAllParam a   %f %f %f %f %f %f\n", a[0], a[1], a[2], a[3], a[4], a[5]);
            printf("GetDHAllParam alpha   %f %f %f %f %f %f\n", alpha[0], alpha[1], alpha[2], alpha[3], alpha[4], alpha[5]);
            printf("GetDHAllParam beta   %f %f %f %f %f %f\n", beta[0], beta[1], beta[2], beta[3], beta[4], beta[5]);
            printf("GetDHAllParam theta   %f %f %f %f %f %f\n", theta[0], theta[1], theta[2], theta[3], theta[4], theta[5]);
        }
        robot.Sleep(1000);
        robot.CloseRPC();
        robot.Sleep(1000);
        return 0;
    }    