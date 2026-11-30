Robot status inquiry  
=========================  

.. toctree::  
    :maxdepth: 5  

Get current joint positions (degrees)  
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++  
.. code-block:: Java  
    :linenos:  

    /**  
    * @brief  Get current joint positions (degrees)  
    * @param  [out] jPos Six joint positions in deg  
    * @return  Error code  
    */  
    int GetActualJointPosDegree(JointPos jPos);  

Get joint feedback speed (deg/s)  
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++  
.. code-block:: Java  
    :linenos:  

    /**  
    * @brief Get joint feedback speed (deg/s)  
    * @param [out] speed Six joint speeds  
    * @return Error code  
    */  
    int GetActualJointSpeedsDegree(Object[] speed);  

Get joint feedback acceleration  
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++  
.. code-block:: Java  
    :linenos:  

    /**  
    * @brief  Get joint feedback acceleration (deg/s^2)  
    * @param  [in] flag 0-Blocking, 1-Non-blocking  
    * @param  [out] acc Six joint accelerations  
    * @return  Error code  
    */  
    public int GetActualJointAccDegree(int flag, Object[] acc)  

Get TCP command composite speed  
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++  
.. code-block:: Java  
    :linenos:  

    /**  
    * @brief  Get TCP command speed  
    * @param  [in] flag 0-Blocking, 1-Non-blocking  
    * @param  [out] tcp_speed Linear speed  
    * @param  [out] ori_speed Orientation speed  
    * @return  Error code  
    */  
    public int GetTargetTCPCompositeSpeed(int flag, double tcp_speed, double ori_speed)  

Get TCP feedback composite speed  
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++  
.. code-block:: Java  
    :linenos:  

    /**  
    * @brief  Get TCP feedback composite speed  
    * @param  [in] flag 0-Blocking, 1-Non-blocking  
    * @param  [out] tcp_speed Linear speed  
    * @param  [out] ori_speed Orientation speed  
    * @return  Error code  
    */  
    public int GetActualTCPCompositeSpeed(int flag, double tcp_speed, double ori_speed)  

Get TCP command speed  
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++  
.. code-block:: Java  
    :linenos:  

    /**  
    * @brief  Get TCP command speed  
    * @param  [in] flag 0-Blocking, 1-Non-blocking  
    * @param  [out] speed [x,y,z,rx,ry,rz] speed  
    * @return  Error code  
    */  
    public int GetTargetTCPSpeed(int flag, Object[] speed)  

Get TCP feedback speed  
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++  
.. code-block:: Java  
    :linenos:  

    /**  
    * @brief  Get TCP feedback speed  
    * @param  [in] flag 0-Blocking, 1-Non-blocking  
    * @param  [out] speed [x,y,z,rx,ry,rz] speed  
    * @return  Error code  
    */  
    public int GetActualTCPSpeed(int flag, Object[] speed)  

Get current tool pose  
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++  
.. code-block:: Java  
    :linenos:  

    /**  
    * @brief  Get current tool pose  
    * @param  [out] desc_pos  Tool pose  
    * @return  Error code  
    */  
    int GetActualTCPPose(DescPose desc_pos);  

Get current tool coordinate system number  
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++  
.. code-block:: Java  
    :linenos:  

    /**  
    * @brief  Get current tool coordinate system number  
    * @param  [in] flag  0-Blocking, 1-Non-blocking  
    * @param  [out] id  Tool coordinate system number  
    * @return  Error code  
    */  
    int GetActualTCPNum(int flag, int[] id)  

Get current workpiece coordinate system number  
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++  
.. code-block:: Java  
    :linenos:  

    /**  
    * @brief  Get current workpiece coordinate system number  
    * @param  [in] flag  0-Blocking, 1-Non-blocking  
    * @param  [out] id  Workpiece coordinate system number  
    * @return  Error code  
    */  
    public int GetActualWObjNum(int flag, int[] id)  

Get current end flange pose  
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++  
.. code-block:: Java  
    :linenos:  

    /**  
    * @brief  Get current end flange pose  
    * @param  [in] flag  0-Blocking, 1-Non-blocking  
    * @param  [out] desc_pos  Flange pose  
    * @return  Error code  
    */  
    public int GetActualToolFlangePose(int flag, DescPose desc_pos)  

Get current joint torque  
+++++++++++++++++++++++++++++++++++++++++  
.. code-block:: Java  
    :linenos:  

    /**  
    * @brief Get current joint torque  
    * @param  [in]  flag 0-Blocking, 1-Non-blocking  
    * @param  [out]  torques Joint torques  
    * @return  Error code  
    */  
    int GetJointTorques(int flag, Object[] torques);  

Get system time  
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++  
.. code-block:: Java  
    :linenos:  

    /**  
    * @brief  Get system time  
    * @return  List[0]:int Error code; List[1]:double t_ms in ms  
    */  
    List<Number> GetSystemClock();  

Synchronize System Time to Robot
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: Java
    :linenos:

    /**
    * @brief Get the current host system time and send it to the robot to synchronize the system time (due to QNX system limitations, synchronization accuracy is at the minute level)
    * @return Error code
    */
    public int SetRobottime()

Synchronize System Time to Robot Code Example
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: Java
    :linenos:

    public static void testSetAndGetRobotTime(Robot robot) 
    {
        // 1. Get time before setting
        List<Number> resultBefore = robot.GetSystemClock();
        int retBefore = (int) resultBefore.get(0);
        
        if (retBefore == 0) {
            double t_ms = (double) resultBefore.get(1);
            System.out.println("system clock : " + t_ms);
            
            // Convert millisecond timestamp to DateTime (UTC time)
            java.time.Instant instant = java.time.Instant.ofEpochMilli((long) t_ms);
            java.time.LocalDateTime utcTime = java.time.LocalDateTime.ofInstant(instant, java.time.ZoneOffset.UTC);
            System.out.println("BEFORE UTC Time   : " + 
                utcTime.format(java.time.format.DateTimeFormatter.ofPattern("yyyy-MM-dd HH:mm:ss")));
        } else {
            System.out.println("GetSystemClock failed, ret:" + retBefore);
        }

        // 2. Set robot time
        int retSet = robot.SetRobotTime();
        if (retSet != 0) {
            System.out.println("SetRobotTime failed, ret:" + retSet);
            return;
        }

        // 3. Get time after setting
        List<Number> resultAfter = robot.GetSystemClock();
        int retAfter = (int) resultAfter.get(0);
        
        if (retAfter == 0) {
            double t_ms_after = (double) resultAfter.get(1);
            System.out.println("system clock after: " + t_ms_after);
            
            // Convert to UTC time
            java.time.Instant instantAfter = java.time.Instant.ofEpochMilli((long) t_ms_after);
            java.time.LocalDateTime robotTimeAfter = java.time.LocalDateTime.ofInstant(instantAfter, java.time.ZoneOffset.UTC);

            // Get current PC time (as expected value)
            java.time.LocalDateTime pcTimeBefore = java.time.LocalDateTime.now(java.time.ZoneOffset.UTC);

            // Truncate to minute level for comparison (due to QNX system limitations, synchronization accuracy is at the minute level)
            java.time.LocalDateTime pcMinute = pcTimeBefore.withSecond(0).withNano(0);
            java.time.LocalDateTime robotMinute = robotTimeAfter.withSecond(0).withNano(0);

            // Compare consistency
            boolean isConsistent = pcMinute.equals(robotMinute);
            if (isConsistent) {
                System.out.println("Consistent     | PC time: " + 
                    pcMinute.format(java.time.format.DateTimeFormatter.ofPattern("yyyy-MM-dd HH:mm")) + 
                    "  | Robot time: " + 
                    robotMinute.format(java.time.format.DateTimeFormatter.ofPattern("yyyy-MM-dd HH:mm")));
            } else {
                System.out.println("[Inconsistent | PC time: " + 
                    pcMinute.format(java.time.format.DateTimeFormatter.ofPattern("yyyy-MM-dd HH:mm")) + 
                    "  | Robot time: " + 
                    robotMinute.format(java.time.format.DateTimeFormatter.ofPattern("yyyy-MM-dd HH:mm")));
            }
        } else {
            System.out.println("GetSystemClock failed, ret:" + retAfter);
        }
    }

Check if robot motion is completed  
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++  
.. code-block:: Java  
    :linenos:  

    /**  
    * @brief  Check if robot motion is completed  
    * @param   [out] state  0-Not completed, 1-Completed  
    * @return  Error code  
    */  
    public int GetRobotMotionDone(int[] state)  

Query robot motion queue buffer length  
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++  
.. code-block:: Java  
    :linenos:  

    /**  
    * @brief  Query robot motion queue buffer length  
    * @param   [out] len  Buffer length  
    * @return  Error code  
    */  
    public int GetMotionQueueLength(int[] len)  

Get robot emergency stop state  
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++  
.. code-block:: Java  
    :linenos:  

    /**  
    * @brief Get robot emergency stop state  
    * @param [out] state Emergency stop state, 0-Normal, 1-Emergency stop  
    * @return Error code  
    */  
    public int GetRobotEmergencyStopState(int[] state)  

Get SDK-robot communication state  
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++  
.. code-block:: Java  
    :linenos:  

    /**  
    * @brief Get SDK-robot communication state  
    * @return state Communication state, 0-Normal, 1-Abnormal  
    */  
    public int GetSDKComState()  

Get safety stop signal  
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++  
.. code-block:: Java  
    :linenos:  

    /**  
    * @brief Get safety stop signal  
    * @param  [out] si0_state Safety stop signal SI0, 0-Invalid, 1-Valid  
    * @param  [out] si1_state Safety stop signal SI1, 0-Invalid, 1-Valid  
    * @return Error code  
    */  
    public int GetSafetyStopState(int[] si0_state, int[] si1_state)  

Get robot joint driver temperature (°C)  
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++  
.. code-block:: Java  
    :linenos:  

    /**  
    * @brief Get robot joint driver temperature (°C)  
    * @param  [out] temperature Temperature  
    * @return Error code  
    */  
    public int GetJointDriverTemperature(double[] temperature)  

Get robot joint driver torque (Nm)  
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++  
.. code-block:: Java  
    :linenos:  

    /**  
    * @brief Get robot joint driver torque (Nm)  
    * @param  [out] torque Torque  
    * @return Error code  
    */  
    public int GetJointDriverTorque(double[] torque)  

Get robot real-time state structure  
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++  
.. code-block:: Java  
    :linenos:  

    /**  
    * @brief Get robot real-time state structure  
    * @return Real-time state structure  
    */  
    public ROBOT_STATE_PKG GetRobotRealTimeState()  

Robot status inquiry code example  
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++  
.. code-block:: Java  
    :linenos:  

    public static int TestGetStatus(Robot robot)  
    {  
        List<Number> angle=new ArrayList<>();  
        angle=robot.GetRobotInstallAngle();  
        System.out.println("yangle:"+angle.get(1)+",zangle:"+angle.get(2));  

        JointPos j_deg =new JointPos(){};  
        robot.GetActualJointPosDegree( j_deg);  

        Object[] jointSpeed =new Object[] { 0,0,0,0,0,0 };  
        robot.GetActualJointSpeedsDegree(jointSpeed);  

        Object[] jointAcc = new Object[]{0,0,0,0,0,0 };  
        robot.GetActualJointAccDegree(0, jointAcc);  

        double tcp_speed = 0.0;  
        double ori_speed = 0.0;  
        robot.GetTargetTCPCompositeSpeed(0, tcp_speed, ori_speed);  

        robot.GetActualTCPCompositeSpeed(0, tcp_speed, ori_speed);  

        Object[] targetSpeed =new Object[] { 0,0,0,0,0,0 };  
        robot.GetTargetTCPSpeed(0, targetSpeed);  

        Object[] actualSpeed =new Object[] {0,0,0,0,0,0 };  
        robot.GetActualTCPSpeed(0, actualSpeed);  

        DescPose tcp = new DescPose(){};  
        robot.GetActualTCPPose(tcp);  

        DescPose flange = new DescPose(){};  
        robot.GetActualToolFlangePose(0, flange);  

        int[] id = {};  
        robot.GetActualTCPNum(0, id);  

        robot.GetActualWObjNum(0, id);  

        List<Number> jtorque=new ArrayList<>();  
        jtorque=robot.GetJointTorques(0);  

        List<Number> t_ms = new ArrayList<>();  
        t_ms=robot.GetSystemClock();  

        List<Integer> config = new ArrayList<>();  
        config=robot.GetRobotCurJointsConfig();  

        int motionDone = 0;  
        robot.GetRobotMotionDone(motionDone);  

        int[] len ={0 };  
        robot.GetMotionQueueLength(len);  

        int[] emergState = {0};  
        robot.GetRobotEmergencyStopState(emergState);  

        int comstate = 0;  
        comstate=robot.GetSDKComState();  

        int[] si0_state=new int[]{0}, si1_state=new int[]{0};  
        robot.GetSafetyStopState(si0_state, si1_state);  

        double[] temp =new double[] { 0,0,0,0,0,0 };  
        robot.GetJointDriverTemperature(temp);  

        double[] torque = new double[]{ 0,0,0,0,0,0 };  
        robot.GetJointDriverTorque(torque);  

        ROBOT_STATE_PKG pkg=new ROBOT_STATE_PKG();  
        pkg=robot.GetRobotRealTimeState();  

        return 0;  
    }  

Inverse kinematics calculation  
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++  
.. code-block:: Java  
    :linenos:  

    /**  
    * @brief  Inverse kinematics calculation  
    * @param  [in] type 0-Absolute pose (base frame), 1-Incremental pose (base frame), 2-Incremental pose (tool frame)  
    * @param  [in] desc_pos Cartesian pose  
    * @param  [in] config Joint space configuration, [-1]-Solve with reference to current joint position, [0~7]-Solve with specific joint space configuration  
    * @param  [out] joint_pos Joint position  
    * @return  Error code  
    */  
    int GetInverseKin(int type, DescPose desc_pos, int config, JointPos joint_pos);  

Inverse kinematics calculation (reference position)  
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: Java  
    :linenos:  

    /**  
    * @brief  Inverse kinematics calculation with reference joint position  
    * @param  [in] posMode 0-Absolute pose, 1-Relative pose-base frame, 2-Relative pose-tool frame  
    * @param  [in] desc_pos Cartesian pose  
    * @param  [in] joint_pos_ref Reference joint position  
    * @param  [out] joint_pos Joint position  
    * @return  Error code  
    */  
    int GetInverseKinRef(int posMode, DescPose desc_pos, JointPos joint_pos_ref, JointPos joint_pos);  

Inverse Kinematics Solution, Cartesian Space Includes Extended Axis Position
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: Java
    :linenos:

    /**
    * @brief Inverse kinematics solution, Cartesian space includes extended axis position
    * @param  type 0-Absolute pose (base coordinate system), 1-Incremental pose (base coordinate system), 2-Incremental pose (tool coordinate system)
    * @param  desc_pos Cartesian pose
    * @param  exaxis Extended axis position
    * @param  tool Tool number
    * @param  workPiece Workpiece number
    * @param  joint_pos Joint position
    * @param  config -1: automatic solution, 0-7 correspond to eight sets of solutions
    * @return Error code
    */
    public int GetInverseKinExaxis(int type, DescPose desc_pos, ExaxisPos exaxis, int tool, int workPiece, JointPos joint_pos, int config)
    
Inverse Kinematics Solution Including Extended Axis Position Code Example
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: Java
    :linenos:

    public static void  TestInverseKinExaxis(Robot robot)
    {
        DescPose desc=new DescPose(99.957, -0.002, 29.994, -176.569, -6.757, -167.462);
        ExaxisPos exaxis=new ExaxisPos(100.0, 0.0, 0.0, 0.0);
        JointPos jointPos =new JointPos();
        DescPose offsetPos =new DescPose();

        ROBOT_STATE_PKG pkg=robot.GetRobotRealTimeState();
        int toolnum = pkg.tool;
        int workPcsNum = pkg.user;
        robot.GetInverseKinExaxis(0, desc, exaxis, toolnum, workPcsNum, jointPos, 0);
        System.out.printf("GetInverseKinExaxis joint is %f, %f, %f, %f, %f, %f\n", jointPos.J1, jointPos.J2, jointPos.J3, jointPos.J4, jointPos.J5, jointPos.J6);

        robot.ExtAxisMove(exaxis, 100, -1);
        robot.MoveJ(jointPos, desc, toolnum, workPcsNum, 100.0, 100.0, 100.0, exaxis, -1, 0, offsetPos);

    }

Check if inverse kinematics has solution  
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: Java  
    :linenos:  

    /**  
    * @brief  Check if inverse kinematics has solution with reference joint position  
    * @param  [in] posMode 0-Absolute pose, 1-Relative pose-base frame, 2-Relative pose-tool frame  
    * @param  [in] desc_pos Cartesian pose  
    * @param  [in] joint_pos_ref Reference joint position  
    * @return  Error code  List[0]:Error code; List[1]: int hasResult 0-No solution, 1-Solution exists  
    */  
    List<Integer> GetInverseKinHasSolution(int posMode, DescPose desc_pos, JointPos joint_pos_ref);  

Get 8 Sets of Inverse Kinematics Solutions for the Robot
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: Java
    :linenos:

    /**
     * @brief  Get 8 sets of inverse solutions
     * @param [in] tcp_pose Cartesian pose
     * @param [in] tool Tool coordinate system
     * @param [in] workpiece Workpiece coordinate system
     * @param [in] exPos Extension axis position
     * @param [out] jPos Output 8 sets of joint angles
     * @return Error code
     */
    public int TCFToAllJoint(DescPose tcp_pose, int tool, int workpiece, ExaxisPos exPos, JointPos[] jPos)

Code Example for Getting 8 Sets of Inverse Kinematics Solutions for the Robot
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: Java
    :linenos:

    public static int TestTCFToAllJoint(Robot robot)
    {
        DescPose curTcp = new DescPose(0, 0, 0, 0, 0, 0);
        int rtn = robot.GetActualTCPPose(curTcp);
        if (rtn != 0)
        {
            return rtn;
        }
        ExaxisPos exPos = new ExaxisPos(0, 0, 0, 0);

        JointPos[] allJoints = new JointPos[8];

        rtn = robot.TCFToAllJoint(curTcp, 0, 0, exPos, allJoints);
        if (rtn != 0)
        {
            return rtn;
        }

        for (int i = 0; i < 8; i++)
        {
            JointPos joint = allJoints[i];

            System.out.printf("JOINT%d: j1=%.3f, j2=%.3f, j3=%.3f, j4=%.3f, j5=%.3f, j6=%.3f\n",
                    i + 1, joint.J1, joint.J2, joint.J3, joint.J4, joint.J5, joint.J6);

            DescPose pos = new DescPose(0, 0, 0, 0, 0, 0);
            rtn = robot.GetForwardKin(joint, pos);
            if (rtn != 0)
            {
                continue;
            }

            System.out.printf("POS%d: x=%.3f, y=%.3f, z=%.3f, a=%.3f, b=%.3f, c=%.3f\n",
                    i + 1, pos.tran.x, pos.tran.y, pos.tran.z,
                    pos.rpy.rx, pos.rpy.ry, pos.rpy.rz);
        }

        return 0;
    }

Forward kinematics calculation  
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: Java  
    :linenos:  

    /**  
    * @brief  Forward kinematics calculation  
    * @param  [in] joint_pos Joint position  
    * @param  [out] desc_pos Cartesian pose  
    * @return  Error code  
    */  
    int GetForwardKin(JointPos joint_pos, DescPose desc_pos);  

Robot forward/inverse kinematics calculation code example  
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: Java  
    :linenos:  

    public static int TestInverseKin(Robot robot)  
    {  
        JointPos j1=new JointPos(-11.904, -99.669, 117.473, -108.616, -91.726, 74.256);  
        DescPose desc_pos1=new DescPose(-419.524, -13.000, 351.569, -178.118, 0.314, 3.833);  

        JointPos inverseRtn = new JointPos(){};  

        robot.GetInverseKin(0, desc_pos1, -1, inverseRtn);  
        robot.GetInverseKinRef(0, desc_pos1, j1, inverseRtn);  

        int hasResut = 0;  
        robot.GetInverseKinHasSolution(0, desc_pos1, j1);  

        DescPose forwordResult = new DescPose(){};  
        robot.GetForwardKin(j1, forwordResult);  

        return 0;  
    }  

Query robot teaching management point data  
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: Java  
    :linenos:   

    /**  
    * @brief Query robot teaching management point data  
    * @param [in]  name  Point name  
    * @return  List[0]:Error code; List[1] - List[20] : Point data double[20]{x,y,z,rx,ry,rz,j1,j2,j3,j4,j5,j6,tool,wobj,speed,acc,e1,e2,e3,e4}  
    */  
    List<Number> GetRobotTeachingPoint(String name);  

Get robot DH parameter compensation values  
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: Java  
    :linenos:  

    /**  
    * @brief Get robot DH parameter compensation values  
    * @param dhCompensation Robot DH parameter compensation values (mm) [cmpstD1,cmpstA2,cmpstA3,cmpstD4,cmpstD5,cmpstD6]  
    * @return Error code  
    */  
    public int GetDHCompensation(Object[] dhCompensation)  

Get controller SN code
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: Java SDK-v1.0.4-3.8.1

.. code-block:: Java  
    :linenos:   

    /**  
    * @brief Get controller SN code  
    * @param [out] SNCode Controller SN code  
    * @return Error code  
    */  
    int GetRobotSN(String[] SNCode);  

Query robot teaching management point data code example  
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: Java  
    :linenos:  

    public static int TestGetTeachPoint(Robot robot)  
    {  
        String name = "P1";  
        List<Number> data=new ArrayList<>();  
        data = robot.GetRobotTeachingPoint(name);  
        System.out.println(name+" name is: "+data.get(0));  
        for (int i = 0; i < 20; i++)  
        {  
            System.out.println("data is: "+ data.get(i+1));  
        }  

        int[] que_len = {0};  
        int rtn = robot.GetMotionQueueLength(que_len);  
        System.out.println("GetMotionQueueLength rtn is:"+rtn+", queue length is:"+ que_len[0]);  

        Object[] dh = new Object[]{ 0,0,0,0,0,0 };  
        int retval = 0;  
        retval = robot.GetDHCompensation(dh);  
        System.out.println("retval is: "+retval);  

        String[] SN = new String[]{""};  
        robot.GetRobotSN(SN);  
        System.out.println("robot SN is "+SN[0]);  
        return 0;  
    }  

Get Tool Coordinate System by ID
++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionchanged:: Java SDK-V3.9.8

.. code-block:: Java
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
    int GetToolCoordWithID(int id, DescPose coord, int[] type, int[] install, int[] toolID, int[] loadNo)

Get Workpiece Coordinate System by ID
++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionchanged:: Java SDK-V3.9.8

.. code-block:: Java
    :linenos:

    /**
    * @brief Get workpiece coordinate system by ID
    * @param [in] id Workpiece coordinate system number
    * @param [out] coord Coordinate system values
    * @param [out] refFrame Reference coordinate system
    * @return Error code
    */
    public int GetWObjCoordWithID(int id, DescPose coord, int[] refFrame)

Get External Tool Coordinate System by ID
++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionchanged:: Java SDK-V3.9.8

.. code-block:: Java
    :linenos:

    /**
    * @brief Get external tool coordinate system by ID
    * @param [in] id External tool coordinate system number, 20-39 correspond to external tool coordinate systems 0-19
    * @param [out] coord TCP pose of the fixed external tool on the robot
    * @param [out] tcoord Workpiece coordinate system pose mounted on the robot end
    * @return Error code
    */
    public int GetExToolCoordWithID(int id, DescPose coord, DescPose tcoord)

Get Extended Axis Coordinate System by ID
++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionchanged:: Java SDK-V3.9.8

.. code-block:: Java
    :linenos:

    /**
    * @brief Get extended axis coordinate system by ID
    * @param [in] id External tool coordinate system number
    * @param [out] coord Coordinate system values
    * @param [out] axisCoordNum Extended axis number; bit0-bit3 correspond to extended axis 1-extended axis 4; e.g., axisCoordNum value 3 corresponds to extended axes [1, 2]
    * @param [out] calibFlag Calibration flag; 0-not calibrated; 1-calibrated
    * @return Error code
    */
    public int GetExAxisCoordWithID (int id, DescPose coord, int[] axisCoordNum, int[] calibFlag)

Get Current Tool Coordinate System
++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: Java SDK-v1.0.9-3.8.6

.. code-block:: Java
    :linenos:

    /**
     * @brief Get Current Tool Coordinate System
     * @param [out] coord Coordinate system value
     * @return Error code
     */
    public int GetCurToolCoord(DescPose coord)

Get Current Work Object Coordinate System
++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: Java SDK-v1.0.9-3.8.6

.. code-block:: Java
    :linenos:

    /**
     * @brief Get Current Work Object Coordinate System
     * @param [out] coord Coordinate system value
     * @return Error code
     */
    public int GetCurWObjCoord(DescPose coord)

Get Current External Tool Coordinate System
++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: Java SDK-v1.0.9-3.8.6

.. code-block:: Java
    :linenos:

    /**
     * @brief Get Current External Tool Coordinate System
     * @param  [out] coord Coordinate system value
     * @return Error code
     */
    public int GetCurExToolCoord(DescPose coord)

Get Current Extended Axis Coordinate System
++++++++++++++++++++++++++++++++++++++++++++++++++++
.. versionadded:: Java SDK-v1.0.9-3.8.6

.. code-block:: Java
    :linenos:

    /**
     * @brief Get Current Extended Axis Coordinate System
     * @param [out] coord Coordinate system value
     * @return Error code
     */
    public int GetCurExAxisCoord(DescPose coord)

Get Robot Coordinate System and Payload Code Example
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: Java
    :linenos:

    public static int TestCoord(Robot robot)
    {
        int id = 1;
        DescPose toolCoord = new DescPose();
        DescPose extoolCoord = new DescPose();
        DescPose exworkpieceCoord = new DescPose();
        DescPose wobjCoord = new DescPose();
        DescPose exAxisCoord = new DescPose();
        int[] type = new int[1];
        int[] install = new int[1];
        int[] toolID = new int[1];
        int[] loadNo = new int[1];
        robot.GetToolCoordWithID(id, toolCoord, type, install, toolID, loadNo);
        System.out.printf("GetToolCoordWithID %d, %f %f %f %f %f %f,  type = %d, install = %d, toolID = %d, loadNo = %d\n", id,
            toolCoord.tran.x, toolCoord.tran.y, toolCoord.tran.z,
            toolCoord.rpy.rx, toolCoord.rpy.ry, toolCoord.rpy.rz, type[0], install[0], toolID[0], loadNo[0]);
        int[] refFrame = new int[1];
        robot.GetWObjCoordWithID(id, wobjCoord, refFrame);
        System.out.printf("GetWObjCoordWithID %d, %f %f %f %f %f %f, refFrame = %d\n", id,
            wobjCoord.tran.x, wobjCoord.tran.y, wobjCoord.tran.z,
            wobjCoord.rpy.rx, wobjCoord.rpy.ry, wobjCoord.rpy.rz, refFrame[0]);


        robot.GetExToolCoordWithID(21, extoolCoord, exworkpieceCoord);
        System.out.printf("GetExToolCoordWithID %d, %f %f %f %f %f %f\n", id,
            extoolCoord.tran.x, extoolCoord.tran.y, extoolCoord.tran.z,
            extoolCoord.rpy.rx, extoolCoord.rpy.ry, extoolCoord.rpy.rz,
            exworkpieceCoord.tran.x, exworkpieceCoord.tran.y, exworkpieceCoord.tran.z,
            exworkpieceCoord.rpy.rx, exworkpieceCoord.rpy.ry, exworkpieceCoord.rpy.rz);

        int[] axisCoordNum = new int[1];
        int[] calibFlag = new int[1];
        robot.GetExAxisCoordWithID(id, exAxisCoord, axisCoordNum, calibFlag);
        System.out.printf("GetExAxisCoordWithID %d, %f %f %f %f %f %f, axisCoordNum = %d, calibFlag = %d\n", id,
            exAxisCoord.tran.x, exAxisCoord.tran.y, exAxisCoord.tran.z,
            exAxisCoord.rpy.rx, exAxisCoord.rpy.ry, exAxisCoord.rpy.rz, axisCoordNum[0], calibFlag[0]);

        double[] weight = new double[1];
        DescTran cog = new DescTran();
        robot.GetTargetPayloadWithID(id, weight, cog);
        System.out.println("GetTargetPayload is " + weightT.get(0) + " cogT is  " + cogT.x + "  " + cogT.y + "  " + cogT.z);
        robot.GetCurToolCoord(toolCoord);
        System.out.printf("GetCurToolCoord %f %f %f %f %f %f\n",
            toolCoord.tran.x, toolCoord.tran.y, toolCoord.tran.z,
            toolCoord.rpy.rx, toolCoord.rpy.ry, toolCoord.rpy.rz);
        robot.GetCurWObjCoord(wobjCoord);
        System.out.printf("GetCurWObjCoord %f %f %f %f %f %f\n",
            wobjCoord.tran.x, wobjCoord.tran.y, wobjCoord.tran.z,
            wobjCoord.rpy.rx, wobjCoord.rpy.ry, wobjCoord.rpy.rz);
        robot.GetCurExToolCoord(extoolCoord);
        System.out.printf("GetExToolCoordWithID %f %f %f %f %f %f\n",
            extoolCoord.tran.x, extoolCoord.tran.y, extoolCoord.tran.z,
            extoolCoord.rpy.rx, extoolCoord.rpy.ry, extoolCoord.rpy.rz);
        robot.GetCurExAxisCoord(exAxisCoord);
        System.out.printf("GetCurExAxisCoord %f %f %f %f %f %f\n",
            exAxisCoord.tran.x, exAxisCoord.tran.y, exAxisCoord.tran.z,
            exAxisCoord.rpy.rx, exAxisCoord.rpy.ry, exAxisCoord.rpy.rz);
        DescTran cogT = new DescTran();
        List<Number> weightT = robot.GetTargetPayload(0);
        robot.GetTargetPayloadCog(0, cogT);
        System.out.printf("GetTargetPayload %f %f %f %f\n", weightT.get(0),
            cogT.x, cogT.y, cogT.z);
        DescPose coordSet = new DescPose(0, 1, 2, 3, 4, 5);
        robot.SetToolCoord(1, coordSet, 0, 0, 1, 0);
        robot.SetWObjCoord(1, coordSet, 0);
        robot.SetLoadWeight(1, 1.3);
        cog.x = 10;
        cog.y = 20;
        cog.z = 30;
        robot.SetLoadCoord(1, cog);
        DescPose etcp = new DescPose(0, 0, 100, 0, 0, 0);
        DescPose etool = new DescPose(0, 0, 50, 0, 0, 0);
        int rtn = robot.SetExToolCoord(21, etcp, etool);
        System.out.printf("SetExToolCoord rtn is %d\n", rtn);
        robot.ExtAxisActiveECoordSys(1, 1, coordSet, 1);
        return 0;
    }

Get Robot DH Compensation Model
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: Java
    :linenos:

    /**
    * @brief Get the robot DH compensation model
    * @param [out] mode 0-DH1.0; 1-DH2.0
    * @return Error code
    */
    public int GetDHCompenMode(int[] mode)

Get Robot DH2.0 Parameters
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: Java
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
    public int GetDHAllParam(double[] d, double[] a, double[] alpha, double[] beta, double[] theta)

Code Example for Getting Robot DH Compensation Model and DH2.0 Parameters
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
.. code-block:: Java
    :linenos:

    public static int TestGetRobotDHParam(Robot robot)
    {
        int[] compenMode = new int[]{0};
        robot.GetDHCompenMode(compenMode);
        System.out.printf("GetDHCompenMode %d%n", compenMode[0]);
        if (compenMode[0] == 0)
        {
            Object[] dh = new Object[6];
            int retval = 0;
            retval = robot.GetDHCompensation(dh);
            System.out.println("retval is: " + retval);
            System.out.println("dh is: " + dh[0] + " " + dh[1] + " " + dh[2] + " "
                    + dh[3] + " " + dh[4] + " " + dh[5]);
        }
        else if (compenMode[0] == 1)
        {
            double[] d = new double[6];
            double[] a = new double[6];
            double[] alpha = new double[6];
            double[] beta = new double[6];
            double[] theta = new double[6];
            robot.GetDHAllParam(d, a, alpha, beta, theta);
            System.out.printf("GetDHAllParam d   %f %f %f %f %f %f%n",
                    d[0], d[1], d[2], d[3], d[4], d[5]);
            System.out.printf("GetDHAllParam a   %f %f %f %f %f %f%n",
                    a[0], a[1], a[2], a[3], a[4], a[5]);
            System.out.printf("GetDHAllParam alpha   %f %f %f %f %f %f%n",
                    alpha[0], alpha[1], alpha[2], alpha[3], alpha[4], alpha[5]);
            System.out.printf("GetDHAllParam beta   %f %f %f %f %f %f%n",
                    beta[0], beta[1], beta[2], beta[3], beta[4], beta[5]);
            System.out.printf("GetDHAllParam theta   %f %f %f %f %f %f%n",
                    theta[0], theta[1], theta[2], theta[3], theta[4], theta[5]);
        }

        robot.Sleep(1000);
        
        return 0;
    }