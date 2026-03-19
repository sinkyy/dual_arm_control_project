#include <thread>
#include <chrono>
#include "MyThread.h"


// 定义模糊控制规则
//#define NB_input -10.0
//#define NM_input -6.667
//#define NS_input -3.334
//#define ZO_input 0.0
//#define PS_input 3.334
//#define PM_input 6.667
//#define PB_input 10.0

#define NB_input -5.0
#define NM_input -3.333
#define NS_input -1.667
#define ZO_input 0.0
#define PS_input 1.667
#define PM_input 3.333
#define PB_input 5.0


#define NB_output 0.0
#define NM_output 0.1033
#define NS_output 0.2066
#define ZO_output 0.31
#define PS_output 0.4133
#define PM_output 0.5167
#define PB_output 0.62


int b_isLeftMotion = 0; // 左臂运动
int b_isRightMotion = 0; // 右臂运动

bool b_isLeftFinish = 0; // 左臂轨迹完毕
bool b_isRightFinish = 0; // 右臂轨迹完成

bool b_isLeftCollcetFinish = 0; // 左臂采集完毕
bool b_isRightCollcetFinish = 0; // 右臂采集完毕

bool b_leftCollect = 1;
bool b_rightCollect = 1;

int b_outerType = 0;
int b_innerType = 0;


std::mutex ik_mtx; // 逆解锁

std::mutex data_mtx; // 数据锁
std::condition_variable data_var; // 数据变量

std::mutex g_motion_mtx; // 同步锁
std::condition_variable g_motion_var; // 同步变量

bool teach_id = false;

bool b_dataReady = 0;


void dualArmMotion(const char* force_path, const char* traj_path, const int motion_type, const int inner_type, const int outer_type)
{
	switch (motion_type)
	{
	case 0:
		robotMotionTraj(traj_path);
		break;
	case 1:
		armControl(traj_path);
		b_innerType = inner_type;
		break;
	case 2:
		realMotion(force_path, traj_path);
		b_outerType = outer_type;
		b_innerType = inner_type;
		break;
	case 3:
		dragTeach();
		break;
	case 4:
		testControl(force_path);
		break;
	}
}


void synMotion(const int n)
{
	std::unique_lock<std::mutex> lck(g_motion_mtx);

	for (int i = 1; i < n; i++) {
		if (b_isLeftFinish == 1 || b_isRightFinish == 1)
			break;
		g_motion_var.wait(lck, [] { return b_isLeftMotion == b_isRightMotion; });
		g_motion_var.notify_all();
		b_isLeftMotion = 0;
		b_isRightMotion = 0;
	}
}

void synSafetyMotion(const int n, const float l_f[6], const float r_f[6])
{
	std::unique_lock<std::mutex> lck(g_motion_mtx);

	for (int i = 1; i < n; i++) {
		if (b_isLeftFinish == 1 && b_isRightFinish == 1)
			break;

		// 保护机械臂  没起到作用？不能保证实时，没标志位，没加锁
		if (l_f[0] > 80.0 || l_f[1] > 80.0 || l_f[2] > 80.0 || l_f[3] > 4.0 || l_f[4] > 4.0 || l_f[5] > 4.0 ||
			r_f[0] > 80.0 || r_f[1] > 80.0 || r_f[2] > 80.0 || r_f[3] > 4.0 || r_f[4] > 4.0 || r_f[5] > 4.0)
			while (true) {}

		g_motion_var.wait(lck, [] { return b_isLeftMotion == b_isRightMotion; });
		g_motion_var.notify_all();
		b_isLeftMotion = 0;
		b_isRightMotion = 0;
	}
}


void leftGetForce(RobotOperation* robot, float f[6])
{
	float(*force)[6] = new float[10000][6];
	int i = 0;

	// 对初始值进行一次归零处理
	float init_force[6] = { 0 };
	float curr_force[6] = { 0 };

	robot->getForceData(init_force);

	while (true)
	{
		if (b_isLeftFinish == 1)
			break;

		robot->getForceData(curr_force);
		//对原始力数据进行校准（消除零漂）和坐标系转换（调整轴对应关系和方向）
		f[0] = curr_force[0] - init_force[0];
		f[3] = curr_force[3] - init_force[3];
		f[1] = curr_force[2] - init_force[2];
		f[4] = curr_force[5] - init_force[5];
		f[2] = -(curr_force[1] - init_force[1]);
		f[5] = -(curr_force[4] - init_force[4]);

		// 力映射改变力的方向
		for (int j = 0; j < 6; j++)
			force[i][j] = f[j];

		i++;
	}

	SaveForceTxt(0, force, i);
}

void rightGetForce(RobotOperation* robot, float f[6])
{
	float(*force)[6] = new float[10000][6];
	int i = 0; 

	// 对初始值进行一次归零处理()
	float init_force[6] = { 0 };
	float curr_force[6] = { 0 };

	robot->getForceData(init_force);

	while (true)
	{
		if (b_isRightFinish == 1 || b_isLeftFinish == 1)
			break;

		robot->getForceData(curr_force);

		// 力映射改变力的方向
		f[0] = curr_force[0] - init_force[0];
		f[3] = curr_force[3] - init_force[3];

		f[1] = -(curr_force[2] - init_force[2]);
		f[4] = -(curr_force[5] - init_force[5]);

		f[2] = curr_force[1] - init_force[1];
		f[5] = curr_force[4] - init_force[4];

		for (int j = 0; j < 6; j++)
			force[i][j] = f[j];

		i++;
	}

	SaveForceTxt(1, force, i);
}

void leftUpdateForce(RobotOperation* robot, float f[6])
{
	int i = 0;
	float l_init_f[6] = { 0 };
	float(*force)[6] = new float[10000][6];

	robot->clearForceData();

	while (true)// 无限循环，持续采集
	{
		if (b_isLeftFinish == 1)
			break;

		robot->getForceData(l_init_f);

		f[0] =  l_init_f[0]; f[1] =  l_init_f[1];  f[2] = l_init_f[2];
		f[3] = -l_init_f[3]; f[4] = -l_init_f[4]; f[5] = l_init_f[5];

		for (int j = 0; j < 6; j++) 
			force[i][j] = f[j];
		i++;
	}

	SaveForceTxt(0, force, i);
}

void rightUpdateForce(RobotOperation* robot, float f[6])
{
	int i = 0;
	float r_init_f[6] = { 0 };
	float(*force)[6] = new float[10000][6];
	
	robot->clearForceData();

	while (true)
	{
		if (b_isRightFinish == 1)
			break;

		robot->getForceData(r_init_f);

		f[0] =  r_init_f[0]; f[1] =  r_init_f[1]; f[2] = r_init_f[2];
		f[3] = -r_init_f[3]; f[4] = -r_init_f[4]; f[5] = r_init_f[5];

		for (int j = 0; j < 6; j++) 
			force[i][j] = f[j];
		i++;
	}

	SaveForceTxt(1, force, i);
}

void robotMotionTraj(const char* traj_path)
{

	double(*Tw_o)[16] = new double[10000][16];

	int numpoints = getDesiredTransformTxt(traj_path, Tw_o);

	float(*xd)[6] = new float[10000][6];
	float(*dxd)[6] = new float[10000][6];
	float(*ddxd)[6] = new float[10000][6];
	float(*l_xd)[6] = new float[10000][6];
	float(*l_dxd)[6] = new float[10000][6];
	float(*l_ddxd)[6] = new float[10000][6];
	float(*r_xd)[6] = new float[10000][6];
	float(*r_dxd)[6] = new float[10000][6];
	float(*r_ddxd)[6] = new float[10000][6];

	calculateTrajectory(Tw_o, numpoints, xd, dxd, ddxd, l_xd, l_dxd, l_ddxd, r_xd, r_dxd, r_ddxd);

	Sleep(1000);

	RobotOperation left_arm, right_arm;
	
	// 初始化
	left_arm.robotInitAPI(1);
	right_arm.robotInitAPI(0);

	// 回到初始点
	left_arm.robotMovePose(l_xd[0], 0);
	right_arm.robotMovePose(r_xd[0], 0);

	std::cout << "开始运行轨迹！！！" << std::endl;
	// 科学计时
	LARGE_INTEGER frq, time0, time1;
	QueryPerformanceFrequency(&frq);
	QueryPerformanceCounter(&time0);

	std::thread leftArmTraj(leftRobotMotion, &left_arm, l_xd, numpoints);
	std::thread rightArmTraj(rightRobotMotion, &right_arm, r_xd, numpoints);
	std::thread syn(synMotion, numpoints);

	syn.join();
	leftArmTraj.join();
	rightArmTraj.join();

	// 科学计时
	QueryPerformanceCounter(&time1);
	double run_time = double(time1.QuadPart - time0.QuadPart) / double(frq.QuadPart) * 1000.0;

	printf_s("回放完毕，总计耗时：%.3fms\n", run_time);
	std::cout << "运行完成！！！" << std::endl;

	delete[]xd;
	delete[]dxd;
	delete[]ddxd;
	delete[]l_xd;
	delete[]l_dxd;
	delete[]l_ddxd;
	delete[]r_xd;
	delete[]r_dxd;
	delete[]r_ddxd;

	left_arm.robotUnintAPI();
	right_arm.robotUnintAPI();

}

void leftRobotMotion(RobotOperation* robot, const float(*xd)[6], const int n)
{
	float(*l_joint)[7] = new float[10000][7];
	float p[6] = { 0 };

	robot->getCurrentState(l_joint[0], p);

	for (int i = 1; i < n; i++){

		ik_mtx.lock();
		int l_ret = robot->robotInverseKinematics(l_joint[i - 1], xd[i], l_joint[i]);
		ik_mtx.unlock();

		std::unique_lock<std::mutex> lck(g_motion_mtx);//前面左臂获取锁，阻塞等待必须获取锁才能执行下面代码，从而实现同步
		b_isLeftMotion = i;
		g_motion_var.notify_all();
		robot->robotMoveJoint(l_joint[i], 1);
		Sleep(20);//50Hz

	}
	b_isLeftFinish = 1;

	delete[]l_joint;
}

void rightRobotMotion(RobotOperation* robot, const float(*xd)[6], const int n)
{
	float(*r_joint)[7] = new float[10000][7];
	float p[6] = { 0 };

	robot->getCurrentState(r_joint[0], p);

	for (int i = 1; i < n; i = i++) {

		ik_mtx.lock();
		int r_ret = robot->robotInverseKinematics(r_joint[i - 1], xd[i], r_joint[i]);
		ik_mtx.unlock();

		std::unique_lock<std::mutex> lck(g_motion_mtx);
		b_isRightMotion = i;
		g_motion_var.notify_all();
		robot->robotMoveJoint(r_joint[i], 1);
		Sleep(20);

	}
	b_isRightFinish = 1;
	delete[]r_joint;
}

void realMotion(const char* force_path, const char* traj_path)
{
	double(*T)[16] = new double[10000][16];

	float(*xd)[6] = new float[10000][6];
	float(*dxd)[6] = new float[10000][6];
	float(*ddxd)[6] = new float[10000][6];

	float(*desried_object_f)[6] = new float[10000][6];


	int numpoints = getDesiredTransformTxt(traj_path, T);

	getDesiredForceTxt(force_path, desried_object_f);

	calculateObjectTrajectory(T, numpoints, xd, dxd, ddxd);

	float l_x0[6] = { 0 };
	float r_x0[6] = { 0 };
	closedChain(xd[0], l_x0, r_x0);

	RobotOperation left_arm, right_arm;

	// 初始化
	left_arm.robotInitAPI(1);
	right_arm.robotInitAPI(0);

	// 回到初始点
	left_arm.robotMovePose(l_x0, 0);
	right_arm.robotMovePose(r_x0, 0);

	float left_x[6] = { 0 };
	float right_x[6] = { 0 };

	float left_f[6] = { 0 };
	float right_f[6] = { 0 };

 	std::cout << "开始运动！！！" << std::endl;

	std::thread left_get_force(leftGetForce, &left_arm, left_f);
	std::thread right_get_force(rightGetForce, &right_arm, right_f);

	// 用于采集初始力
	Sleep(20);

	std::thread syn_motion(synSafetyMotion, numpoints, left_f, right_f);
	std::thread object_control(collaborationControl, desried_object_f, numpoints, xd, dxd, ddxd, left_f, right_f, left_x, right_x);
	std::thread left_arm_move(leftRobotMove, &left_arm, left_x, numpoints);
	std::thread right_arm_move(rightRobotMove, &right_arm, right_x, numpoints);

	left_get_force.join();
	right_get_force.join();
	object_control.join();

	syn_motion.join();
	left_arm_move.join();
	right_arm_move.join();
}

void collaborationControl(const float(*object_f)[6], const int n,
	const float(*xd)[6], const float(*dxd)[6], const float(*ddxd)[6],
	const float l_f[6], const float r_f[6], float left_x[6], float right_x[6])
{
	// 导入力
	float(*real_object_f)[6] = new float[10000][6]; //物体实际所受外力
	float(*desried_object_f)[6] = new float[10000][6];

	float(*l_desried_external_f)[6] = new float[10000][6];// 左臂期望外力
	float(*r_desried_external_f)[6] = new float[10000][6];

	float(*l_real_external_f)[6] = new float[10000][6];// 左臂实际外力
	float(*r_real_external_f)[6] = new float[10000][6];

	float(*l_internal_f)[6] = new float[10000][6]; // 左臂内力（双臂间相互作用力）
	float(*r_internal_f)[6] = new float[10000][6];

	float desried_internal_f[6] = { 0 };// 期望内力（通常设为0，避免双臂相互拉扯）

	float(*x)[6] = new float[10000][6];// 物体实际位姿
	float(*dx)[6] = new float[10000][6];

	float(*l_x)[6] = new float[10000][6];
	float(*l_dx)[6] = new float[10000][6];

	float(*r_x)[6] = new float[10000][6];
	float(*r_dx)[6] = new float[10000][6];

	float(*l_xd)[6] = new float[10000][6];
	float(*l_dxd)[6] = new float[10000][6];
	float(*l_ddxd)[6] = new float[10000][6];

	float(*r_xd)[6] = new float[10000][6];
	float(*r_dxd)[6] = new float[10000][6];
	float(*r_ddxd)[6] = new float[10000][6];
	float(*update)[6] = new float[10000][6];// 模糊控制输出的参数更新量

	// 针对B改进
	float(*fei)[6] = new float[10000][6];// 用于改进阻尼B的补偿项（如误差积分或滤波项）
	for (int j = 0; j < 6; j++)
		fei[0][j] = 0;// 初始时刻补偿项为0

	// 定义初始位置
	closedChain(xd[0], l_xd[0], r_xd[0]);

	//初始状态量初始化（第 0 时刻）
	for (int i = 0; i < 6; i++) {
		// 左右臂初始期望速度、加速度设为0（控制开始时静止）
		l_dxd[0][i] = 0;
		r_dxd[0][i] = 0;
		l_ddxd[0][i] = 0;
		r_ddxd[0][i] = 0;

		// 初始力相关量设为0（未受力或初始校准后）
		desried_object_f[0][i] = 0;
		l_internal_f[0][i] = 0;
		r_internal_f[0][i] = 0;
		real_object_f[0][i] = 0;
		l_desried_external_f[0][i] = 0;
		r_desried_external_f[0][i] = 0;
		l_real_external_f[0][i] = 0;
		r_real_external_f[0][i] = 0;
		update[0][i] = 0.1;// 初始参数更新量（模糊控制初始值）

	}

	//物体与双臂的初始实际状态初始化
	for (int i = 0; i < 6; i++) {
		x[0][i] = xd[0][i];// 物体实际位姿初始等于期望位姿
		dx[0][i] = dxd[0][i];// 物体实际速度初始等于期望速度

		l_x[0][i] = l_xd[0][i];
		l_dx[0][i] = l_dxd[0][i];

		r_x[0][i] = r_xd[0][i];
		r_dx[0][i] = r_dxd[0][i];
	}

	ImpendanceControl obj_impendance(0, 0), left_impendance(0, 1), right_impendance(0, 2);

	// ****************************** 模糊控制(obj) ***************************** // 

	//核心作用：定义一个存储FuzzyControl（模糊控制器类）对象的动态数组（向量），用于管理 6 个自由度的独立模糊控制逻辑。
	// std::vector：C++ 标准库中的动态数组容器，支持动态扩容，这里用于存储多个模糊控制器实例，方便按索引（对应 6 个自由度）访问。
	// 设计逻辑：双机械臂协作控制中，6 个自由度（x/y/z 方向的力和力矩）的力控特性可能不同（如 x 方向刚度需求与 z 方向不同），因此需要为每个自由度单独设计模糊控制器，实现参数的独立自适应调节。
	// 初始化6个模糊控制对象
	std::vector<FuzzyControl> fuzzy;
	for (int i = 0; i < 6; i++) {
		// 直接对FuzzyControl创建的对象初始化
		//fuzzy.emplace_back(15, 15, 0.62)：在fuzzy容器尾部直接构造一个FuzzyControl对象（避免临时对象拷贝，比push_back更高效），构造函数参数为(15, 15, 0.62)。
		//15：可能表示模糊控制器输入变量的范围  0.62：可能表示模糊控制器输出变量的最大调整量（如阻抗参数 K 的最大步长）
		fuzzy.emplace_back(15, 15, 0.62); //15 butaixing
	}
	// 隶属度函数类型
	const std::string str_function_type = "triangular";

	// emax = 5;
	//  -6.665, -5, -3.333, -5, -3.33, 0.004, -5, -1.817, 1.366, -3.335, 0, 3.335,-1.637, 1.697, 5.018, -0.004, 3.333, 5, 3.33, 5, 6.67

	// 范围在8内；
	// -10.66, -8, -5.33, -8, -5.33, 0.0064,  -8, -2.907, 2.185, -5.336, 0, 5.336, -2.619. 2.715. 8.032, -0.0064, 5.333, 8, 5.328, 8 10.67

	// 范围在15内；
	// -20, -15, -10,-15, -10, 0.012,-15, -5.45, 4.098,-10, 0, 10,-4.91, 5.09, 15.06,-0.012, 10, 15,9.99, 15, 20.01

	// 力误差(e)的隶属度函数参数（范围在±20内，共21个点定义三角形隶属度函数）
	float para_e[21] = { -20, -15, -10,-15, -10, 0.012,-15, -5.45, 4.098,-10, 0, 10,-4.91, 5.09, 15.06,-0.012, 10, 15,9.99, 15, 20.01 };
	// 力误差变化率(de)的隶属度函数参数（与e相同，对称设计）
	float para_de[21] = { -20, -15, -10,-15, -10, 0.012,-15, -5.45, 4.098,-10, 0, 10,-4.91, 5.09, 15.06,-0.012, 10, 15,9.99, 15, 20.01 };
	// 模糊控制输出(y)的隶属度函数参数（参数更新量范围，共21个点）
	float para_y[21] = { -0.1033, 0, 0.1033, 0, 0.1033, 0.3103, 0, 0.2066, 0.3946, 0.1011, 0.3078, 0.5145,
						0.207, 0.413, 0.62, 0.3097, 0.5166, 0.62, 0.5166, 0.62, 0.7237 };

	// 自己写的规则表
	float ruler_matrix[7][7] = {
		{PB_output, PB_output, PM_output, PM_output, PS_output, PS_output, ZO_output},
		{PB_output, PM_output, PM_output, PS_output, PS_output, ZO_output, NS_output},
		{PM_output, PS_output, ZO_output, NS_output, NS_output, NM_output, NM_output},
		{ZO_output, NS_output, NM_output, NB_output, NM_output, NS_output, ZO_output},
		{NM_output, NM_output, NS_output, NS_output, ZO_output, PS_output, PM_output},
		{NS_output, ZO_output, PS_output, PS_output, PM_output, PM_output, PB_output},
		{ZO_output, PS_output, PS_output, PM_output, NM_output, PB_output, PB_output}
	};
	
	for (int j = 0; j < 6; j++) {
		fuzzy[j].setRule(ruler_matrix); // 制定规则
		fuzzy[j].setParameterMF(str_function_type, str_function_type, str_function_type, para_e, para_de, para_y); // 给定隶属函数参数
	}
	// ****************************************************************************** // 

	// 针对B、K进行修改
	float(*fei_B)[6] = new float[10000][6];
	float(*fei_K)[6] = new float[10000][6];
	float(*left_fei)[6] = new float[10000][6];
	float(*right_fei)[6] = new float[10000][6];
	float(*current_k)[6] = new float[10000][6];
	for (int j = 0; j < 6; j++) {
		fei_B[0][j] = 0;
		fei_K[0][j] = 0;
		left_fei[0][j] = 0;
		right_fei[0][j] = 0;
		current_k[0][j] = 1200;
	}

	// ******************************* 选择内外环所合适的参数 ********************************** //
	// 0: 定导纳； 1： 对K改进；  2：模糊K改进；  
	// 3：B+K改进；4： 对B改进；  5：包含位置控制 

	// 0: 不改进； 1：对K改进 2：对B改进
	//int b_innerType = 0;

	// 开始运行
	for (int i = 1; i < n; i++) {
		// 采集好 给出信号 开始执行

		if (b_isRightFinish == 1)
			break;
		// 力分解
		// 只用了l_intf[6] / r_intf[6]（左臂 / 右臂的实际内力）；object_desriedf[6] / object_realf[6]（作用于踝关节的期望总外力 / 实际总外力）；
		forceDecompose(object_f[i], l_f, r_f, l_internal_f[i], r_internal_f[i], desried_object_f[i], real_object_f[i],
			l_desried_external_f[i], r_desried_external_f[i], l_real_external_f[i], r_real_external_f[i]);

		// ******************************** 外环阻抗采用改进方法 ****************************** //
		//获取实际的dx[i] x[i]
		if (b_outerType == 0) {
			//  定阻抗控制：不改进参数  定参数B K
			obj_impendance.getRealPose(ddxd[i], dx[i - 1], dxd[i], x[i - 1], xd[i], desried_object_f[i], real_object_f[i], dx[i], x[i]);
		}
		else if (b_outerType == 1){
			// 改进刚度K（固定更新量update）
			float update1[6] = { 0 };
			for (int j = 0; j < 6; j++)
				update1[j] = 0.3;  // K的固定更新量
			obj_impendance.getRealPoseImproveK(ddxd[i], dx[i - 1], dxd[i], x[i - 1], xd[i], desried_object_f[i], real_object_f[i], fei[i - 1], update1, dx[i], x[i], fei[i]);
		}
		else if (b_outerType == 2) {

			//float update[6] = { 0.2,0.2,0.2,0.2,0.2,0.2 };
			// 针对update进行修改
			// 模糊控制改进刚度K（动态更新量update）
			for (int j = 0; j < 6; j++)
				// 用模糊控制计算K的更新量：力误差系数（输入：期望与实际物体力的误差）
				//fuzzy[j]力的六个方向
				update[i][j] = fuzzy[j].fuzzyControlRealize(desried_object_f[i][j], real_object_f[i][j]);

			// 控制那个方向使用改进算法进行计算(力位混合控制)
			// 应用模糊更新量调节K
			obj_impendance.getRealPoseImproveK(ddxd[i], dx[i - 1], dxd[i], x[i - 1], xd[i], desried_object_f[i], real_object_f[i], fei[i - 1], update[i], dx[i], x[i], fei[i]);
		}
		else if (b_outerType == 3) {
			// 同时改进刚度K和阻尼B 定参数update
			obj_impendance.getRealPoseImproveBK(ddxd[i], dx[i - 1], dxd[i], x[i - 1], xd[i], desried_object_f[i], real_object_f[i], fei_B[i - 1], fei_K[i - 1], dx[i], x[i], fei_B[i], fei_K[i]);
		}
		else if (b_outerType == 4) {
			// 改进阻尼B 定参数update
			obj_impendance.getRealPoseImproveB(ddxd[i], dx[i - 1], dxd[i], x[i - 1], xd[i], desried_object_f[i], real_object_f[i], fei[i - 1], dx[i], x[i], fei[i]);
		}
		else {
			//  定阻抗控制：不改进参数  x y z  阻抗 rx ry rz 位置
			obj_impendance.getRealPosePostion(ddxd[i], dx[i - 1], dxd[i], x[i - 1], xd[i], desried_object_f[i], real_object_f[i], dx[i], x[i]);
		}


		// *********************************************************************************** //

		// 获取当前的K
		float obj_M[6] = { 0 };
		float obj_B[6] = { 0 };
		//记录实时刚度参数current_k，用于后续分析或调试（如验证模糊控制对 K 的调节效果）。
		obj_impendance.getCurrentParameter(obj_M, obj_B, current_k[i]);

		// 根据物体当前实际位姿x[i]，计算左右臂当前期望位姿
		closedChain(x[i], l_xd[i], r_xd[i]);

		// 消除旋转自由度突变（防冲击）
		// 消除突变值
		for (int j = 3; j < 6; j++) {
			// 左臂旋转角度变化过大（>±6度）时，强制前一时刻值等于当前值（平滑突变）
			if (l_xd[i][j] - l_xd[i - 1][j] > 6.00 || l_xd[i][j] - l_xd[i - 1][j] < -6.00) {
				l_xd[i - 1][j] = l_xd[i][j];
				l_x[i - 1][j] = l_xd[i][j];
			}

			if (r_xd[i][j] - r_xd[i - 1][j] > 6.00 || r_xd[i][j] - r_xd[i - 1][j] < -6.00) {
				r_xd[i - 1][j] = r_xd[i][j];
				r_x[i - 1][j] = r_xd[i][j];
			}
		}

		// 计算速度 l_dxd[i]、加速度l_ddxd[i]
		calculateDualArmTraj(l_xd[i], l_xd[i - 1], l_dxd[i - 1], l_dxd[i], l_ddxd[i]);
		calculateDualArmTraj(r_xd[i], r_xd[i - 1], r_dxd[i - 1], r_dxd[i], r_ddxd[i]);

		// ************************* 内环阻抗 ******************** // 
		//获取l_x[i]、r_x[i]
		if (b_innerType == 0) {
			//  定阻抗控制：不改进参数  定参数B K
			left_impendance.getRealPose(l_ddxd[i], l_dx[i - 1], l_dxd[i], l_x[i - 1], l_xd[i], desried_internal_f, l_internal_f[i], l_dx[i], l_x[i]);
			right_impendance.getRealPose(r_ddxd[i], r_dx[i - 1], r_dxd[i], r_x[i - 1], r_xd[i], desried_internal_f, r_internal_f[i], r_dx[i], r_x[i]);
		}
		else if (b_innerType == 1) {
			// 改进刚度K（固定更新量update）
			float inner_update[6] = { 0.15, 0.15, 0.15, 0.15, 0.15, 0.15 };
			left_impendance.getRealPoseImproveK(l_ddxd[i], l_dx[i - 1], l_dxd[i], l_x[i - 1], l_xd[i], desried_internal_f, l_internal_f[i], left_fei[i-1],inner_update,l_dx[i], l_x[i], left_fei[i]);
			right_impendance.getRealPoseImproveK(r_ddxd[i], r_dx[i - 1], r_dxd[i], r_x[i - 1], r_xd[i], desried_internal_f, r_internal_f[i], right_fei[i-1], inner_update, r_dx[i], r_x[i], right_fei[i]);
		}
		else if (b_innerType == 2) {
			// 改进阻尼B 定参数update
			left_impendance.getRealPoseImproveB(l_ddxd[i], l_dx[i - 1], l_dxd[i], l_x[i - 1], l_xd[i], desried_internal_f, l_internal_f[i], left_fei[i - 1],  l_dx[i], l_x[i], left_fei[i]);
			right_impendance.getRealPoseImproveB(r_ddxd[i], r_dx[i - 1], r_dxd[i], r_x[i - 1], r_xd[i], desried_internal_f, r_internal_f[i], right_fei[i - 1],  r_dx[i], r_x[i], right_fei[i]);

		}

		for (int j = 0; j < 6; j++) {
			left_x[j] = l_x[i][j];// 左臂当前目标位姿输出
			right_x[j] = r_x[i][j];// 右臂当前目标位姿输出
		}


		std::unique_lock<std::mutex> data(data_mtx);// 获取数据锁，保护共享变量
		data_var.wait(data, [] {return !b_dataReady; });// 等待数据就绪标志（b_dataReady为false时继续）
		b_dataReady = true;// 标记当前数据已准备好（供其他线程读取）
		//data.unlock();
		data_var.notify_one();// 通知等待的线程（如执行线程）数据已更新

		//Sleep(20);

		std::cout << "计算成功！" << i << std::endl;
	}

	// 保存位姿
	SavePoseTxt(0, l_xd, n);
	SavePoseTxt(1, l_x, n);
	SavePoseTxt(2, r_xd, n);
	SavePoseTxt(3, r_x, n);
	SavePoseTxt(4, xd, n);
	SavePoseTxt(5, x, n);

	// 保存受力
	SaveForceTxt(2, l_internal_f, n);
	SaveForceTxt(3, r_internal_f, n);
	SaveForceTxt(4, l_desried_external_f, n);
	SaveForceTxt(5, l_real_external_f, n);
	SaveForceTxt(6, r_desried_external_f, n);
	SaveForceTxt(7, r_real_external_f, n);

	//// 保存其他数据 保存阻抗刚度参数K
	//const char* update_path = "F:\\C++_code\\RobotControl\\data\\1\\update.txt";
	const char* obj_K_path = "A:\\dualarmcontrol\\control\\RobotControl\\RobotControl\\data\\K\\objectK1.txt";

	//saveDataTxt(update, update_path, n);
	saveDataTxt(current_k, obj_K_path, n);


	delete[]update;
	delete[]current_k;

	delete[]x;
	delete[]dx;

	delete[]l_x;
	delete[]l_dx;

	delete[]r_x;
	delete[]r_dx;

	delete[]l_xd;
	delete[]l_dxd;
	delete[]l_ddxd;

	delete[]r_xd;
	delete[]r_dxd;
	delete[]r_ddxd;

	delete[]desried_object_f;
	delete[]real_object_f;
	delete[]l_internal_f;
	delete[]r_internal_f;

	delete[]l_desried_external_f;
	delete[]r_desried_external_f;
	delete[]l_real_external_f;
	delete[]r_real_external_f;

	std::cout << "运行完成！！" << std::endl;
}

void leftRobotMove(RobotOperation* robot, const float l_x[6], const int n)
{
	float(*l_q)[7] = new float[10000][7];
	float x0[6] = { 0 };
	robot->getCurrentState(l_q[0], x0);

	for (int i = 1; i < n; i++) {
		//核心逻辑：与轨迹计算线程（如collaborationControl函数）同步，确保当前轨迹点的目标位姿l_x已更新为最新值。
		//设计目的：轨迹计算线程需要时间生成l_x（目标位姿），运动控制线程必须等待数据就绪后才能计算关节角，避免使用旧数据导致运动错误。
		{// 代码块：限制锁的作用范围 
		//创建unique_lock对象data，自动锁定互斥锁data_mtx（data_mtx是保护轨迹数据的全局锁，防止数据读写冲突）。unique_lock的优势是可灵活解锁（超出作用域自动解锁）。
			std::unique_lock<std::mutex> data(data_mtx);
			//  调用条件变量data_var的wait方法，让当前线程进入阻塞状态，直到：
			//	被其他线程唤醒（调用notify_one或notify_all）；
			//	lambda 表达式返回true（即全局标志b_dataReady为true，表示新的轨迹数据已准备好）。
			data_var.wait(data, [] {return b_dataReady; });//线程被唤醒后，线程会按顺序执行代码块外的后续代码，代码块不会阻止后续逻辑的执行。
		} // 离开代码块，data自动销毁，解锁data_mtx

		// ik同步锁 逆运动学计算（位姿→关节角）
		ik_mtx.lock();// 锁定逆运动学互斥锁
		robot->robotInverseKinematics(l_q[i - 1], l_x, l_q[i]);// 计算当前关节角
		ik_mtx.unlock();// 解锁

		// 同步运动
		{
			std::unique_lock<std::mutex> lck(g_motion_mtx);//锁定全局运动互斥锁g_motion_mtx
			//更新左臂运动状态标志（全局变量），记录当前运动到第i个轨迹点，用于与右臂的状态（b_isRightMotion）同步（参考之前的synSafetyMotion函数）。
			b_isLeftMotion = i; // 防止其他线程对其进行改变
			//唤醒所有等待g_motion_var条件变量的线程（如同步安全线程），告知左臂已更新运动状态。
			g_motion_var.notify_all();
			//调用关节运动接口
			robot->robotMoveJoint(l_q[i], 1);
		}

		std::cout << "左臂运动" << i << std::endl;
		Sleep(20);
		//标记数据处理完成（通知计算线程）
		b_dataReady = false;// 标记当前轨迹点数据已处理，计算线程可更新下一个数据
		//data_mtx.unlock();
		data_var.notify_one(); // 通知等待的轨迹计算线程（唤醒计算线程生成下一个l_x）
	}
	b_isLeftFinish = 1;// 全局标志设为1，表示左臂所有轨迹点运动完成
}

void rightRobotMove(RobotOperation* robot, const float l_x[6], const int n)
{
	float(*r_q)[7] = new float[10000][7];
	float x0[6] = { 0 };
	robot->getCurrentState(r_q[0], x0);

	for (int i = 1; i < n; i++) {
		
		// ik同步锁
		ik_mtx.lock();
		robot->robotInverseKinematics(r_q[i - 1], l_x, r_q[i]);
		ik_mtx.unlock();

		// 同步运动（标识符置1）
		{
			std::unique_lock<std::mutex> lck(g_motion_mtx);
			b_isRightMotion = i;
			g_motion_var.notify_all();
			robot->robotMoveJoint(r_q[i], 1);
		}
		
		std::cout << "右臂运动" << i << std::endl;
		Sleep(20);
	}
	b_isRightFinish = 1;
}

void armControl(const char* traj_path)
{
	double(*Tw_o)[16] = new double[10000][16];

	int numpoints = getDesiredTransformTxt(traj_path, Tw_o);

	float(*xd)[6] = new float[10000][6];
	float(*dxd)[6] = new float[10000][6];
	float(*ddxd)[6] = new float[10000][6];
	float(*l_xd)[6] = new float[10000][6];
	float(*l_dxd)[6] = new float[10000][6];
	float(*l_ddxd)[6] = new float[10000][6];
	float(*r_xd)[6] = new float[10000][6];
	float(*r_dxd)[6] = new float[10000][6];
	float(*r_ddxd)[6] = new float[10000][6];

	calculateTrajectory(Tw_o, numpoints, xd, dxd, ddxd, l_xd, l_dxd, l_ddxd, r_xd, r_dxd, r_ddxd);

	delete[]Tw_o;

	// 初始化末端力数组
	float left_workForce[6] = { 0 };
	float right_workForce[6] = { 0 };

	std::cout << "回到初始位置！！！" << std::endl;

	RobotOperation left_arm, right_arm;

	// 初始化
	left_arm.robotInitAPI(1);
	right_arm.robotInitAPI(0);

	// 回到初始点
	left_arm.robotMovePose(l_xd[0], 0);
	right_arm.robotMovePose(r_xd[0], 0);

	std::cout << "开始阻抗运动！！！" << std::endl;

	std::thread left_get_force(leftUpdateForce, &left_arm, left_workForce);
	std::thread right_get_force(rightUpdateForce, &right_arm, right_workForce);

	std::thread syn_motion(synSafetyMotion, numpoints, left_workForce, right_workForce);

	std::thread leftArmMotion(leftImpedanceControl, &left_arm, l_xd, l_dxd, l_ddxd, left_workForce, numpoints);
	std::thread rightArmMotion(rightImpedanceControl, &right_arm, r_xd, r_dxd, r_ddxd, right_workForce, numpoints);

	syn_motion.join();
	left_get_force.join();
	leftArmMotion.join();
	right_get_force.join();
	rightArmMotion.join();

}

void leftImpedanceControl(RobotOperation* robot, float(*l_xd)[6], float(*l_dxd)[6], float(*l_ddxd)[6],
	const float f[6], const int numpoints)
{
	// 初始化初始关节、位姿
	float initalJoint[7] = { 0 };
	float initalPose[6] = { 0 };
	robot->getCurrentState(initalJoint, initalPose);

	// 定义关节角度数组
	float(*l_joint)[7] = new float[10000][7];
	float(*l_dx)[6] = new float[10000][6];
	float(*l_x)[6] = new float[10000][6];

	for (int i = 0; i < 7; i++)
		l_joint[0][i] = initalJoint[i];
	for (int i = 0; i < 6; i++) {
		l_dx[0][i] = l_dxd[0][i];
		l_x[0][i] = l_xd[0][i];
	}

	ImpendanceControl left_impendance(1,1);

	float d_f[6] = { 0 };// 期望内力（通常设为0，避免双臂相互拉扯）

	// 开始运动
	for (int i = 1; i < numpoints; i++) {

		// 消除突变值
		// 针对位姿的后3维（通常是旋转部分：rx, ry, rz）
		for (int j = 3; j < 6; j++) {
			// 若当前期望旋转角度与上一时刻的差值绝对值超过6（单位可能为度），判定为突变
			if (l_xd[i][j] - l_xd[i - 1][j] > 6.00 || l_xd[i][j] - l_xd[i - 1][j] < -6.00) {
				l_xd[i - 1][j] = l_xd[i][j]; // 修正上一时刻期望角度为当前值（消除突变）
				l_x[i - 1][j] = l_xd[i][j]; // 同步修正上一时刻实际角度为当前期望角度（避免突变影响）
			}
		}

		calculateDualArmTraj(l_xd[i], l_xd[i - 1], l_dxd[i - 1], l_dxd[i], l_ddxd[i]);

		// 计算得到实际位置、数组
		left_impendance.getRealPose(l_ddxd[i], l_dx[i - 1], l_dxd[i], l_x[i - 1], l_xd[i], d_f, f, l_dx[i], l_x[i]);

		// 逆解得到关节角度
		ik_mtx.lock();
		robot->robotInverseKinematics(l_joint[i - 1], l_x[i], l_joint[i]);
		ik_mtx.unlock();

		// 机械臂运动
		std::unique_lock<std::mutex> lck(g_motion_mtx);
		b_isLeftMotion = i;
		g_motion_var.notify_all();
		robot->robotMoveJoint(l_joint[i], 1);

		//std::cout << "左臂运动结束！" << i << std::endl;
		Sleep(20);
	}

	// 运动结束置1停止力采集
	b_isLeftFinish = 1;

	SavePoseTxt(1, l_x, numpoints);
	SavePoseTxt(0, l_xd, numpoints);

	delete[]l_x;
	delete[]l_dx;
	delete[]l_joint;
	std::cout << "左臂运行结束" << std::endl;

}

void rightImpedanceControl(RobotOperation* robot, float(*r_xd)[6], float(*r_dxd)[6], float(*r_ddxd)[6],
	const float f[6], const int numpoints)
{
	// 初始化初始关节、位姿
	float initalJoint[7] = { 0 };
	float initalPose[6] = { 0 };
	robot->getCurrentState(initalJoint, initalPose);

	// 定义关节角度数组
	float(*r_joint)[7] = new float[10000][7];
	float(*r_dx)[6] = new float[10000][6];
	float(*r_x)[6] = new float[10000][6];

	for (int i = 0; i < 7; i++)
		r_joint[0][i] = initalJoint[i];

	for (int i = 0; i < 6; i++) {
		r_dx[0][i] = r_dxd[0][i];
		r_x[0][i] = r_xd[0][i];
	}

	ImpendanceControl right_impendance(1, 2);
	//right_impendance.initParameter(1, 2);

	float d_f[6] = { 0 };

	// 开始运动
	for (int i = 1; i < numpoints; i++) {

		// 消除姿态的突变值
		for (int j = 3; j < 6; j++) {
			if (r_xd[i][j] - r_xd[i - 1][j] > 6.00 || r_xd[i][j] - r_xd[i - 1][j] < -6.00) {
				r_xd[i - 1][j] = r_xd[i][j];
				r_x[i - 1][j] = r_xd[i][j];
			}
		}

		calculateDualArmTraj(r_xd[i], r_xd[i - 1], r_dxd[i - 1], r_dxd[i], r_ddxd[i]);

		// 计算得到实际位置、数组
		right_impendance.getRealPose(r_ddxd[i], r_dx[i - 1], r_dxd[i], r_x[i - 1], r_xd[i], d_f, f, r_dx[i], r_x[i]);

		// 逆解得到关节角度
		ik_mtx.lock();
		robot->robotInverseKinematics(r_joint[i - 1], r_x[i], r_joint[i]);
		ik_mtx.unlock();

		// 机械臂运动
		std::unique_lock<std::mutex> lck(g_motion_mtx);
		b_isRightMotion = i;
		g_motion_var.notify_all();
		robot->robotMoveJoint(r_joint[i], 1);

		Sleep(20);
	}
	// 运动结束置1停止力采集
	b_isRightFinish = 1;

	SavePoseTxt(3, r_x, numpoints);
	SavePoseTxt(2, r_xd, numpoints);

	delete[]r_x;
	delete[]r_dx;
	delete[]r_joint;

	std::cout << "右臂运行结束" << std::endl;

}

void testControl(const char* strFilePathForce)
{
	float(*d_f)[6] = new float[10000][6];
	getDesiredForceTxt(strFilePathForce, d_f);
	
	// 初始化末端力数组
	float workForce[6] = { 0 };

	RobotOperation left_arm;

	// 初始化
	left_arm.robotInitAPI(1);
	// float init_pose[6] = { 0.35, 0.0, 0.15, 3.14, 0, 0 };
	float init_pose[6] = { 0.35, -0.1, 0.135, 3.14, 0, 0 };
	left_arm.robotMovePose(init_pose, 0);

	std::cout << "开始运动！！！" << std::endl;

	std::thread left_get_force(leftUpdateForce, &left_arm, workForce);
	std::thread leftArmMotion(variableImpedanceControl, &left_arm,  d_f, workForce, 1000);

	left_get_force.join();
	leftArmMotion.join();
}

void variableImpedanceControl(RobotOperation* robot, const float(*d_f)[6], const float f[6], const int numpoints)
{
	// 初始化初始关节、位姿
	float initalJoint[7] = { 0 };
	float initalPose[6] = { 0 };
	robot->getCurrentState(initalJoint, initalPose);

	// 初始化
	float(*force)[6] = new float[5000][6];
	float(*l_joint)[7] = new float[5000][7];
	float(*l_dx)[6] = new float[5000][6];
	float(*l_x)[6] = new float[5000][6];
	float(*fei)[6] = new float[5000][6];
	float(*l_ddxd)[6] = new float[5000][6];
	float(*l_dxd)[6] = new float[5000][6];
	float(*l_xd)[6] = new float[5000][6];

	for (int i = 0; i < 7; i++)
		l_joint[0][i] = initalJoint[i];
		
	for (int i = 0; i < 6; i++) {
		l_dx[0][i] = 0;
		l_xd[0][i] = initalPose[i];
		l_x[0][i] = initalPose[i];
		fei[0][i] = 0;
		force[0][i] = 0;
	}

	// 0：定点实验；1：斜面实验；2：曲面实验；
	static int motion_type = 1;

	switch (motion_type) {
		case 0: {
			for (int i = 0; i < 1000; i++) {// 遍历1000步
				for (int j = 0; j < 6; j++) {// 遍历6个自由度
					l_ddxd[i][j] = 0;// 所有步、所有轴的期望加速度设为0（无加速度）
					l_dxd[i][j] = 0;// 所有步、所有轴的期望速度设为0（静止）
					l_xd[i][j] = initalPose[j]; // 所有步、所有轴的期望位置保持初始姿态
				}
			}
			break;
		}
		case 1: {
			for (int i = 1; i < 1000; i++) {
				// 在x方向每步走0.001米
				for (int j = 0; j < 6; j++) {
					l_ddxd[i][j] = 0;  // 所有轴的期望加速度设为0（匀速运动）
					if (j == 1) { // 仅第1个自由度（通常对应Y方向）运动，其他轴不动
						if (i < 500) { // 前499步（i=1到499）：前进阶段
							l_dxd[i][j] = 0.00025;// Y方向期望速度为0.00025（单位取决于系统，如m/步或m/s）
							// 当前Y方向期望位置 = 上一步Y方向位置 + 速度（因加速度为0，位移=速度×1步）
							// (递推式）：强依赖前序状态。适合需要衔接前序运动的场景（如往复运动、变向运动）。
							l_xd[i][j] = l_xd[i - 1][j] + 0.00025;
						}
						else { // 后退
							l_dxd[i][j] = -0.00025;
							// 当前Y方向期望位置 = 上一步Y方向位置 - 速度（反向位移）
							l_xd[i][j] = l_xd[i - 1][j] - 0.00025;
						}
							
						
					}  // 非Y方向（j≠1）的轴保持静止
					else {
						l_dxd[i][j] = 0;// 速度为0
						l_xd[i][j] = initalPose[j];// 位置保持初始姿态
					}
				}
			}
			break;
		}
		case 2: {
			for (int i = 0; i < 1000; i++) {// 遍历1000步（从第0步到第999步）
				// 在x方向每步走0.002米
				for (int j = 0; j < 6; j++) {// 遍历6个自由度
					l_ddxd[i][j] = 0;// 所有轴的期望加速度设为0（匀速运动）
					if (j == 0) {  // 仅第0个自由度（通常对应X方向）运动，其他轴不动
						l_dxd[i][j] = 0.0002;// X方向期望速度为0.0002（单位同上）
						// 离散时间下的匀速直线运动位置公式
						// 设第j个自由度（此处j=0，对应 X 方向）的期望位置为x(i)，初始位置为x₀，每步的位移量为k，步数为i，则x(i) = x₀ + k*i
						// 当前X方向期望位置 = 初始X位置 + 速度×步数（因匀速，位移=速度×总步数）
						//（显式表达式）：无依赖前序状态。适合单向、固定轨迹的运动（如持续前进 / 后退，无需变向）。
						l_xd[i][j] = initalPose[j] + 0.0002 * i;
					}
					else {// 其他方向不变
						l_dxd[i][j] = 0;
						l_xd[i][j] = initalPose[j];
					}
				}
			}
			break;
		}

	}

	ImpendanceControl left_impendance(3, 1);

	// ****************************** 模糊控制 ***************************** // 
	
	// 初始化6个模糊控制对象
	std::vector<FuzzyControl> fuzzy;
	for (int i = 0; i < 6; i++) {
		// 直接对FuzzyControl创建的对象初始化
		fuzzy.emplace_back(5, 5, 0.6); 
	}
	// 隶属度函数类型
	const std::string str_function_type = "triangular";

	// -20 - 20
	//float para_e[21] = { -20, -15, -10,-15, -10, 0.012,-15, -5.45, 4.098,-10, 0, 10,-4.91, 5.09, 15.06, -0.012, 10, 15,9.99, 15, 20.01 };
	//float para_de[21] = { -20, -15, -10,-15, -10, 0.012,-15, -5.45, 4.098,-10, 0, 10,-4.91, 5.09, 15.06, -0.012, 10, 15,9.99, 15, 20.01 };
	//float para_y[21] = { -0.1033, 0, 0.1033, 0, 0.1033, 0.3103, 0, 0.2066, 0.3946, 0.1011, 0.3078, 0.5145, 0.207, 0.413, 0.62, 0.3097, 0.5166, 0.62, 0.5166, 0.62, 0.7237 };

	// -5 - 5
	float para_e[21] = { -6.667, -5, -3.333, -5, -3.333, 0.004, -5, -1.667, 1.366, -3.333, 0, 3.333, -1.654, 1.667, 5, -0.004, 3.333, 3.343, 5.017, 6.683 };
	float para_de[21] = { -6.667, -5, -3.333, -5, -3.333, 0.004, -5, -1.667, 1.366, -3.333, 0, 3.333, -1.654, 1.667, 5, -0.004, 3.333, 3.343, 5.017, 6.683 };
	
	// 增益系数变换区间
	// float para_y[21] = { -0.03332, 0, 0.03332, 0, 0.03332, 0.1001, 0, 0.06668, 0.1273, 0.03332, 0.1, 0.1667, 0.0669, 0.1333, 0.2, 0.0999, 0.1667, 0.2, 0.1667, 0.2, 0.2334 }; // 0 - 0.2
	// float para_y[21] = { -0.08796, 0, 0.08796, 0, 0.08796, 0.2643, 0, 0.176, 0.3361, 0.08796, 0.264, 0.4401, 0.1766, 0.3519, 0.528, 0.2637, 0.4401, 0.528, 0.4401, 0.528, 0.6162 }; // 0 - 0.528
	// float para_y[21] = { -0.09995, 0, 0.09995, 0, 0.09995, 0.3003, 0, 0.2, 0.3819, 0.09995, 0.3, 0.5001, 0.2007, 0.3999, 0.6, 0.3, 0.5, 0.6, 0.5001, 0.6, 0.7002 }; // 0 - 0.6
	float para_y[21] = { -0.1086, 0, 0.1086, 0, 0.1086, 0.3263, 0, 0.2173, 0.415, 0.1086, 0.326, 0.5434, 0.2181, 0.4346, 0.652, 0.3257, 0.5434, 0.652, 0.5434, 0.652, 0.7609 }; // 0 - 0.528


	float ruler_matrix[7][7] = {
		{PB_output, PB_output, PM_output, PM_output, PS_output, PS_output, ZO_output},
		{PB_output, PM_output, PM_output, PS_output, PS_output, ZO_output, NS_output},
		{PM_output, PS_output, ZO_output, NS_output, NS_output, NM_output, NM_output},
		{ZO_output, NS_output, NM_output, NB_output, NM_output, NS_output, ZO_output},
		{NM_output, NM_output, NS_output, NS_output, ZO_output, PS_output, PM_output},
		{NS_output, ZO_output, PS_output, PS_output, PM_output, PM_output, PB_output},
		{ZO_output, PS_output, PS_output, PM_output, NM_output, PB_output, PB_output}
	};

	for (int j = 0; j < 6; j++) {
		fuzzy[j].setRule(ruler_matrix); // 制定规则
		fuzzy[j].setParameterMF(str_function_type, str_function_type, str_function_type, para_e, para_de, para_y); // 给定隶属函数参数
	}
	
	float update[6] = { 0.1, 0.1, 0.1, 0.1, 0.1, 0.1 };

	// 0：定导纳控制；1：变导纳控制；2：模糊变导纳控制；3：变B导纳控制；
	static int control_type = 1;
	
	// 开始运动
	for (int i = 1; i < numpoints; i++) {

		switch (control_type)
		{
			case 0: {
				left_impendance.getRealPose(l_ddxd[i], l_dx[i - 1], l_dxd[i], l_x[i - 1], l_xd[i], d_f[i], f, l_dx[i], l_x[i]);

				break;
			}
			case 1: {
				// 赋值
				for (int j = 0; j < 6; j++)
					update[j] = 0.3;

				left_impendance.getRealPoseImproveK(l_ddxd[i], l_dx[i - 1], l_dxd[i], l_x[i - 1], l_xd[i], d_f[i], f, fei[i - 1], update, l_dx[i], l_x[i], fei[i]);
				break;
			}
			case 2: {
				// 模糊控制
				for (int j = 0; j < 6; j++) {
					update[j] = fuzzy[j].fuzzyControlRealize(d_f[i][j], f[j]);
					// update[j] = update[j] * 0.2;
				}
					

				left_impendance.getRealPoseImproveK(l_ddxd[i], l_dx[i - 1], l_dxd[i], l_x[i - 1], l_xd[i], d_f[i], f, fei[i - 1], update, l_dx[i], l_x[i], fei[i]);
				break;
			}
			case 3: {
				left_impendance.getRealPoseImproveB(l_ddxd[i], l_dx[i - 1], l_dxd[i], l_x[i - 1], l_xd[i], d_f[i], f, fei[i - 1], l_dx[i], l_x[i], fei[i]);
			}
		}

		// 只针对z轴考虑导纳控制
		for (int j = 0; j < 6; j++) {
			if (j != 2)
				l_x[i][j] = l_xd[i][j];
		}

		robot->robotInverseKinematics(l_joint[i - 1], l_x[i], l_joint[i]);
		robot->robotMoveJoint(l_joint[i], 1);

		// 保存力 内存拷贝函数
		memcpy(force[i], f, 6 * sizeof(float));

		Sleep(20);
	}
	// 运动结束置1停止力采集
	b_isLeftFinish = 1;

	Sleep(20);

	SaveForceTxt(0, force, numpoints);
	SavePoseTxt(1, l_x, numpoints);

	delete[]l_x;
	delete[]l_dx;
	delete[]l_joint;
}

void dragTeach()
{
	// 机械臂初始化
	RobotOperation left_arm, right_arm;
	left_arm.robotInitAPI(1);
	right_arm.robotInitAPI(0);

	// 	// 初始化末端力数组
	float left_workForce[6] = { 0 };
	float right_workForce[6] = { 0 };

	std::cout << "示教开始" << std::endl;

	std::thread left_get_force(leftUpdateForce, &left_arm, left_workForce);
	std::thread right_get_force(rightUpdateForce, &right_arm, right_workForce);

	Sleep(20);
	std::thread left_teach(leftTeach, &left_arm, left_workForce);
	std::thread right_teach(rightTeach, &right_arm, right_workForce);

	std::thread stop_teach(stopTeach);

	left_get_force.join();
	right_get_force.join();

	left_teach.join();
	right_teach.join();

	stop_teach.join();

}

void stopTeach()
{
	int id = 0;
	std::cin >> id;
	if (id != 0)
		teach_id = 1;
}

void leftTeach(RobotOperation* robot, float f[6])
{
	// 初始化初始关节、位姿
	float l_pose[6] = { 0 };
	float l_joint0[7] = { 0 };
	float l_joint1[7] = { 0 };

	robot->getCurrentState(l_joint0, l_pose);
	
	float l_dx[6] = { 0 };

	ImpendanceControl left_impendance(2, 1);
	left_impendance.initPose(l_pose, l_dx);

	while (true) {
		if (teach_id == 1)
			break;

		left_impendance.getTeachPose(f, l_pose);

		// 逆解得到关节角度
		ik_mtx.lock();
		robot->robotInverseKinematics(l_joint0, l_pose, l_joint1);
		ik_mtx.unlock();

		// 机械臂运动
		robot->robotMoveJoint(l_joint1, 1);
		Sleep(20);
	}

}

void rightTeach(RobotOperation* robot, float f[6])
{
	// 初始化初始关节、位姿
	float r_pose[6] = { 0 };
	float r_joint0[7] = { 0 };
	float r_joint1[7] = { 0 };

	robot->getCurrentState(r_joint0, r_pose);

	float r_dx[6] = { 0 };

	ImpendanceControl right_impendance(2, 2);
	right_impendance.initPose(r_pose, r_dx);

	while (true) {
		if (teach_id == 1)
			break;

		right_impendance.getTeachPose(f, r_pose);

		// 逆解得到关节角度
		ik_mtx.lock();
		robot->robotInverseKinematics(r_joint0, r_pose, r_joint1);
		ik_mtx.unlock();

		// 机械臂运动
		robot->robotMoveJoint(r_joint1, 1);
		Sleep(20);
	}

}

void testSpaceConstraint()
{
	RobotOperation left_arm;

	float init_joint[7] = { 0 };
	float init_pose[6] = { 0 };
	float curr_pose[6] = { 0 };
	float left_workForce[6] = { 0 };

	// 初始化
	left_arm.robotInitAPI(1);
	left_arm.getCurrentState(init_joint, init_pose);


	std::cout << "开始运动！！！" << std::endl;
	std::thread left_get_force(leftUpdateForce, &left_arm, left_workForce);

	Sleep(20);
	std::thread left_teach(LeftSafetyTeach, &left_arm, left_workForce);
	std::thread stop_teach(stopTeach);

	left_get_force.join();
	left_teach.join();
	stop_teach.join();
}

void LeftSafetyTeach(RobotOperation* robot, float f[6])
{
	// 初始化初始关节、位姿
	float l_pose0[6] = { 0 };
	float l_pose[6] = { 0 };
	float l_pose1[6] = { 0 };
	float l_joint0[7] = { 0 };
	float l_joint1[7] = { 0 };

	robot->getCurrentState(l_joint0, l_pose0);

	float l_dx[6] = { 0 };

	ImpendanceControl left_impendance(2, 1);
	left_impendance.initPose(l_pose0, l_dx);

	while (true) {
		if (teach_id == 1)
			break;

		left_impendance.getTeachPose(f, l_pose);

		// 安全约束添加
		safetyMotionConstraint(l_pose0, l_pose, l_pose1);

		robot->robotInverseKinematics(l_joint0, l_pose1, l_joint1);

		// 机械臂运动
		robot->robotMoveJoint(l_joint1, 1);
		Sleep(20);
	}

	b_isLeftFinish = 1;

}

void test()
{
	RobotOperation left_arm;

	// 初始化
	left_arm.robotInitAPI(1);

	double jacobian[6][7] = { 0 };
	double inv_jaco[7][6] = { 0 };

	float q[7] = { 0 };
	left_arm.getCurrentJoint(q);

	// 科学计时
	LARGE_INTEGER frq, time0, time1;
	QueryPerformanceFrequency(&frq);
	QueryPerformanceCounter(&time0);

	for (int i = 0; i < 100; i++) {
		q[1] += 0.1;
		//left_arm.getJacobian(q, jacobian);
		//getInvJacobian(jacobian, inv_jaco);
	}

	QueryPerformanceCounter(&time1);
	double run_time = double(time1.QuadPart - time0.QuadPart) / double(frq.QuadPart) * 1000.0;

	printf_s("回放完毕，总计耗时：%.3fms\n", run_time);

	for (int i = 0; i < 7; i++) {
		for (int j = 0; j < 6; j++)
			std::cout << inv_jaco[i][j] << " ";
		std::cout << std::endl;
	}

	
}


void testJacobian()
{
	// 初始化末端力数组
	float workForce[6] = { 0 };

	// 机械臂初始化
	RobotOperation left_arm;
	left_arm.robotInitAPI(1);

	float init_pose[6] = { 0.35, -0.1, 0.135, 3.14, 0, 0 };
	left_arm.robotMovePose(init_pose, 0);

	std::cout << "开始运动！！！" << std::endl;

	std::thread left_get_force(leftUpdateForce, &left_arm, workForce);
	std::thread left_arm_motion(JacobianControl, &left_arm, workForce);

	left_get_force.join();
	left_arm_motion.join();
}

void JacobianControl(RobotOperation* robot, const float f[6])
{
	// 初始化初始关节、位姿
	float d_f[6] = { 0 };
	float initalJoint[7] = { 0 };
	float initalPose[6] = { 0 };
	robot->getCurrentState(initalJoint, initalPose);

	// ***************** 轨迹规划 ******************//
	
	// 初始化
	double jac[6][7] = { 0 };
	double inv_jac[7][6] = { 0 };

	float(*l_q)[7] = new float[5000][7];
	float(*l_dq)[7] = new float[5000][7];

	float(*l_dx)[6] = new float[5000][6];
	float(*l_x)[6] = new float[5000][6];
	float(*l_ddxd)[6] = new float[5000][6];
	float(*l_dxd)[6] = new float[5000][6];
	float(*l_xd)[6] = new float[5000][6];

	for (int i = 0; i < 7; i++) {
		l_q[0][i] = initalJoint[i];
		l_dq[0][i] = 0;
	}
		

	for (int i = 0; i < 6; i++) {
		l_dx[0][i] = 0;
		l_xd[0][i] = initalPose[i];
		l_x[0][i] = initalPose[i];
	}


	for (int i = 1; i < 1000; i++) {
		// 在x方向每步走0.001米
		for (int j = 0; j < 6; j++) {
			l_ddxd[i][j] = 0;
			if (j == 2) {
				if (i < 500) {
					l_dxd[i][j] = 0.0001;
					l_xd[i][j] = l_xd[i - 1][j] + 0.0001;
				}
				else {
					l_dxd[i][j] = -0.0001;
					l_xd[i][j] = l_xd[i - 1][j] - 0.0001;
				}
			}
			else {
				l_dxd[i][j] = 0;
				l_xd[i][j] = initalPose[j];
			}
		}
	}

	// 阻抗控制
	ImpendanceControl left_impendance(3, 1);
	
	for (int i = 1; i < 1000; i++) {
		left_impendance.getRealPose(l_ddxd[i], l_dx[i - 1], l_dxd[i], l_x[i - 1], l_xd[i], d_f, f, l_dx[i], l_x[i]);

		// 利用雅可比矩阵计算关节
		robot->getJacobian(l_q[i - 1], jac);
		getInvJacobian(jac, inv_jac);
		getDotJoint(inv_jac, l_dx[i], l_dq[i]);

		for (int j = 0; j < 7; j++)
			l_q[i][j] = l_q[i - 1][j] + l_dq[i][j] * 0.01;

		// 机械臂正解
		robot->robotForwardKinematics(l_q[i], l_x[i]);
		robot->robotMoveJoint(l_q[i], 1);
		Sleep(10);
	}
}