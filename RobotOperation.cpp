#include "RobotOperation.h"

RobotOperation::RobotOperation()
{
	// 初始化DH参数表
	//        d               a           alpha
	MDH[0][0] = 0.2405; MDH[0][1] = 0; MDH[0][2] =         0;
	MDH[1][0] =      0; MDH[1][1] = 0; MDH[1][2] = -M_PI / 2;
	MDH[2][0] =  0.256; MDH[2][1] = 0; MDH[2][2] =  M_PI / 2;
	MDH[3][0] =      0; MDH[3][1] = 0; MDH[3][2] = -M_PI / 2;
	MDH[4][0] =  0.210; MDH[4][1] = 0; MDH[4][2] =  M_PI / 2;
	MDH[5][0] =      0; MDH[5][1] = 0; MDH[5][2] = -M_PI / 2;
	MDH[6][0] = 0.1725; MDH[6][1] = 0; MDH[6][2] =  M_PI / 2;
}



int RobotOperation::robotInitAPI(bool b_isleftrobot)
{
	RM_API_Init(ARM_75, NULL);
	
	if (b_isleftrobot == 1) {
		armSockhand = Arm_Socket_Start((char*)"192.168.1.17", 8080, 200);
		int b_isConnect = Arm_Socket_State(armSockhand);

		if (b_isConnect != 0) {
			std::cout << "左臂连接失败" << std::endl;
			return -1;
		}
		else {
			std::cout << "左臂连接成功" << std::endl;
			
		}
			
	}
	else {
		armSockhand = Arm_Socket_Start((char*)"192.168.1.18", 8080, 200);
		int b_isConnect = Arm_Socket_State(armSockhand);

		if (b_isConnect != 0) {
			std::cout << "右臂连接失败" << std::endl;
			return -1;
		}
		else {
			std::cout << "右臂连接成功" << std::endl;
		}

	}

	// 清楚机械臂关节报错
	for (int i = 0; i < 7; i++)
		Set_Joint_Err_Clear(armSockhand, i, RM_BLOCK);

	//Change_Work_Frame(armSockhand, "Base", RM_BLOCK);

	

	return 0;
}

void RobotOperation::robotUnintAPI()
{
	Arm_Socket_Close(armSockhand);
}

void RobotOperation::getCurrentState(float q[7], float x[6])
{
	Pose pose = { 0 };

	uint16_t Arm_Err;
	uint16_t Sys_Err;

	//Get_Current_Arm_State函数定义用值传递float joint（即传递变量的副本），函数内部对参数（形参）的修改只会影响副本，不会改变外部实际变量（实参）的值。
	//用指针传递float *joint让函数Get_Current_Arm_State能修改外部变量（实参），且避免大量数据拷贝。

	//参数 q 是 float q[7]（数组），在 C/C++ 中，数组名本身会隐式转换为指向数组首元素的指针。
	//&（取地址运算符）：作用是 “获取变量的内存地址”，结果是一个指针（地址值）。
	//*（解引用运算符）：作用是 “访问指针所指向的变量”，需要作用于一个指针变量。
	Get_Current_Arm_State(armSockhand, q, &pose, &Arm_Err, &Sys_Err); 
	
	x[0] = pose.position.x;
	x[1] = pose.position.y;
	x[2] = pose.position.z;

	x[3] = pose.euler.rx;
	x[4] = pose.euler.ry;
	x[5] = pose.euler.rz;

	//// test
	//Euler e1;
	//e1.rx = x[3]; e1.ry = x[4]; e1.rz = x[5];
	//Matrix m;
	//m = Algo_Euler2Matrix(e1);
	//
	//for (int i = 0; i < 4; i++) {
	//	for (int j = 0; j < 4; j++) {
	//		std::cout << m.data[i][j] << std::endl;
	//	}
	//	std::cout << std::endl;
	//}
}

//运动学计算用rad
void RobotOperation::getCurrentJoint(float q[7])
{
	Get_Joint_Degree(armSockhand, q);
	for (int i = 0; i < 7; i++) {
		q[i] = q[i] / 180.0 * M_PI;
	}
}

//值不变用const
void RobotOperation::robotMovePose(const float x[6], const int b_isCANFD)
{
	Pose pose;
	pose.position.x = x[0];
	pose.position.y = x[1];
	pose.position.z = x[2];

	pose.euler.rx = x[3];
	pose.euler.ry = x[4];
	pose.euler.rz = x[5];

	if (b_isCANFD == 1)
		Movep_CANFD(armSockhand, pose, false);
	else
		Movej_P_Cmd(armSockhand, pose, 5, 0, RM_BLOCK);
}

void RobotOperation::robotMoveJoint(const float q[7], const int b_isCANFD)
{
	if (b_isCANFD == 1)
		Movej_CANFD(armSockhand, q, false, 0);
	else
		Movej_Cmd(armSockhand, q, 10, 0, RM_BLOCK);
}


int RobotOperation::robotInverseKinematics(const float last_q[7], const float x[6], float real_q[7])
{
	Pose pose;

	pose.position.x = x[0];
	pose.position.y = x[1];
	pose.position.z = x[2];

	pose.euler.rx = x[3];
	pose.euler.ry = x[4];
	pose.euler.rz = x[5];

	int ret = Algo_Inverse_Kinematics(last_q, &pose, real_q, 1);

	return ret;
}


void RobotOperation::robotForwardKinematics(const float q[7], float x[6])
{
	Pose pose;
	pose = Algo_Forward_Kinematics(q);

	x[0] = pose.position.x;
	x[1] = pose.position.y;
	x[2] = pose.position.z;

	x[3] = pose.euler.rx;
	x[4] = pose.euler.ry;
	x[5] = pose.euler.rz;
}


void RobotOperation::getForceData(float f[6])
{
	float origal_force[6] = { 0 };
	float zeros_force[6] = { 0 };
	//float work_force[6] = { 0 };
	float tool_force[6] = { 0 };

	// 当前工作坐标系下的力
	Get_Force_Data(armSockhand, origal_force, zeros_force, f, tool_force);
}


void RobotOperation::clearForceData()
{
	Clear_Force_Data(armSockhand, RM_BLOCK);
}


void RobotOperation::startTeachMode()
{
	Start_Drag_Teach(armSockhand, RM_BLOCK);
}


void RobotOperation::closeTeachMode()
{
	Stop_Drag_Teach(armSockhand, RM_BLOCK);
}


void RobotOperation::calculateCurrentTransform(const float q[7])
{
	//float q[7] = { 0 };

	//getCurrentJoint(q);
	
	double t[4][4] = { 0 };
	for (int i = 0; i < 7; i++) {
		t[0][0] =                  cos(q[i]); t[0][1] =                 -sin(q[i]); t[0][2] =               0; t[0][3] =  MDH[i][1];
		t[1][0] = sin(q[i]) * cos(MDH[i][2]); t[1][1] = cos(q[i]) * cos(MDH[i][2]); t[1][2] = -sin(MDH[i][2]); t[1][3] = -MDH[i][0] * sin(MDH[i][2]);
		t[2][0] = sin(q[i]) * sin(MDH[i][2]); t[2][1] = cos(q[i]) * sin(MDH[i][2]); t[2][2] =  cos(MDH[i][2]); t[2][3] =  MDH[i][0] * cos(MDH[i][2]);
		t[3][0] =                          0; t[3][1] =                          0; t[3][2] =               0; t[3][3] =                           1;

		// 对齐次变换矩阵赋值
		switch (i) {
			case 0: {
				for (int j = 0; j < 4; j++) {
					for (int k = 0; k < 4; k++)
						T01[j][k] = t[j][k];
				}
				break;
			}
			case 1: {
				for (int j = 0; j < 4; j++) {
					for (int k = 0; k < 4; k++)
						T12[j][k] = t[j][k];
				}
				break;
			}
			case 2: {
				for (int j = 0; j < 4; j++) {
					for (int k = 0; k < 4; k++)
						T23[j][k] = t[j][k];
				}
				break;
			}
			case 3: {
				for (int j = 0; j < 4; j++) {
					for (int k = 0; k < 4; k++)
						T34[j][k] = t[j][k];
				}
				break;
			}
			case 4: {
				for (int j = 0; j < 4; j++) {
					for (int k = 0; k < 4; k++)
						T45[j][k] = t[j][k];
				}
				break;
			}
			case 5: {
				for (int j = 0; j < 4; j++) {
					for (int k = 0; k < 4; k++)
						T56[j][k] = t[j][k];
				}
				break;
			}
			case 6: {
				for (int j = 0; j < 4; j++) {
					for (int k = 0; k < 4; k++)
						T67[j][k] = t[j][k];
				}
				break;
			}
		}
	}
}


void RobotOperation::getJacobian(const float q[7], double jac[6][7])
{
	// 计算齐次变换矩阵
	calculateCurrentTransform(q);

	// 定义所需矩阵
	double T77[4][4] = { {1,0,0,0}, {0,1,0,0}, {0,0,1,0}, {0,0,0,1} };

	double T57[4][4] = { 0 }; double T47[4][4] = { 0 }; double T37[4][4] = { 0 };
	double T27[4][4] = { 0 }; double T17[4][4] = { 0 }; double T07[4][4] = { 0 };

	// 计算转置雅可比矩阵所需的齐次矩阵
	T_X_T_T(T56, T67, T57);
	T_X_T_T(T45, T57, T47);
	T_X_T_T(T34, T47, T37);
	T_X_T_T(T23, T37, T27);
	T_X_T_T(T12, T27, T17);
	T_X_T_T(T01, T17, T07);


	// 计算转置雅可比矩阵的线速度
	double z[3] = { 0, 0, 1 };

	double p17[3] = { T17[0][3], T17[1][3], T17[2][3] };
	double p27[3] = { T27[0][3], T27[1][3], T27[2][3] };
	double p37[3] = { T37[0][3], T37[1][3], T37[2][3] };
	double p47[3] = { T47[0][3], T47[1][3], T47[2][3] };
	double p57[3] = { T57[0][3], T57[1][3], T57[2][3] };
	double p67[3] = { T67[0][3], T67[1][3], T67[2][3] };
	double p77[3] = { T77[0][3], T77[1][3], T77[2][3] };

	double n17[3] = { T17[0][0], T17[1][0], T17[2][0] };
	double n27[3] = { T27[0][0], T27[1][0], T27[2][0] };
	double n37[3] = { T37[0][0], T37[1][0], T37[2][0] };
	double n47[3] = { T47[0][0], T47[1][0], T47[2][0] };
	double n57[3] = { T57[0][0], T57[1][0], T57[2][0] };
	double n67[3] = { T67[0][0], T67[1][0], T67[2][0] };
	double n77[3] = { T77[0][0], T77[1][0], T77[2][0] };

	double o17[3] = { T17[0][1], T17[1][1], T17[2][1] };
	double o27[3] = { T27[0][1], T27[1][1], T27[2][1] };
	double o37[3] = { T37[0][1], T37[1][1], T37[2][1] };
	double o47[3] = { T47[0][1], T47[1][1], T47[2][1] };
	double o57[3] = { T57[0][1], T57[1][1], T57[2][1] };
	double o67[3] = { T67[0][1], T67[1][1], T67[2][1] };
	double o77[3] = { T77[0][1], T77[1][1], T77[2][1] };

	double a17[3] = { T17[0][2], T17[1][2], T17[2][2] };
	double a27[3] = { T27[0][2], T27[1][2], T27[2][2] };
	double a37[3] = { T37[0][2], T37[1][2], T37[2][2] };
	double a47[3] = { T47[0][2], T47[1][2], T47[2][2] };
	double a57[3] = { T57[0][2], T57[1][2], T57[2][2] };
	double a67[3] = { T67[0][2], T67[1][2], T67[2][2] };
	double a77[3] = { T77[0][2], T77[1][2], T77[2][2] };

	double pn1[3] = { 0 }; double po1[3] = { 0 }; double pa1[3] = { 0 };
	double pn2[3] = { 0 }; double po2[3] = { 0 }; double pa2[3] = { 0 };
	double pn3[3] = { 0 }; double po3[3] = { 0 }; double pa3[3] = { 0 };
	double pn4[3] = { 0 }; double po4[3] = { 0 }; double pa4[3] = { 0 };
	double pn5[3] = { 0 }; double po5[3] = { 0 }; double pa5[3] = { 0 };
	double pn6[3] = { 0 }; double po6[3] = { 0 }; double pa6[3] = { 0 };
	double pn7[3] = { 0 }; double po7[3] = { 0 }; double pa7[3] = { 0 };

	// 叉乘
	crossProduct(p17, n17, pn1);
	crossProduct(p17, o17, po1);
	crossProduct(p17, a17, pa1);

	crossProduct(p27, n27, pn2);
	crossProduct(p27, o27, po2);
	crossProduct(p27, a27, pa2);

	crossProduct(p37, n37, pn3);
	crossProduct(p37, o37, po3);
	crossProduct(p37, a37, pa3);

	crossProduct(p47, n47, pn4);
	crossProduct(p47, o47, po4);
	crossProduct(p47, a47, pa4);

	crossProduct(p57, n57, pn5);
	crossProduct(p57, o57, po5);
	crossProduct(p57, a57, pa5);

	crossProduct(p67, n67, pn6);
	crossProduct(p67, o67, po6);
	crossProduct(p67, a67, pa6);

	crossProduct(p77, n77, pn7);
	crossProduct(p77, o77, po7);
	crossProduct(p77, a77, pa7);


	double tool_jac[6][7] = { 0 };

	// 点乘(线速度计算)
	tool_jac[0][0] = pointProduct(pn1, z);
	tool_jac[1][0] = pointProduct(po1, z);
	tool_jac[2][0] = pointProduct(pa1, z);

	tool_jac[0][1] = pointProduct(pn2, z);
	tool_jac[1][1] = pointProduct(po2, z);
	tool_jac[2][1] = pointProduct(pa2, z);

	tool_jac[0][2] = pointProduct(pn3, z);
	tool_jac[1][2] = pointProduct(po3, z);
	tool_jac[2][2] = pointProduct(pa3, z);

	tool_jac[0][3] = pointProduct(pn4, z);
	tool_jac[1][3] = pointProduct(po4, z);
	tool_jac[2][3] = pointProduct(pa4, z);

	tool_jac[0][4] = pointProduct(pn5, z);
	tool_jac[1][4] = pointProduct(po5, z);
	tool_jac[2][4] = pointProduct(pa5, z);

	tool_jac[0][5] = pointProduct(pn6, z);
	tool_jac[1][5] = pointProduct(po6, z);
	tool_jac[2][5] = pointProduct(pa6, z);

	tool_jac[0][6] = pointProduct(pn7, z);
	tool_jac[1][6] = pointProduct(po7, z);
	tool_jac[2][6] = pointProduct(pa7, z);

	// 角速度计算
	tool_jac[3][0] = T17[2][0];
	tool_jac[4][0] = T17[2][1];
	tool_jac[5][0] = T17[2][2];

	tool_jac[3][1] = T27[2][0];
	tool_jac[4][1] = T27[2][1];
	tool_jac[5][1] = T27[2][2];

	tool_jac[3][2] = T37[2][0];
	tool_jac[4][2] = T37[2][1];
	tool_jac[5][2] = T37[2][2];

	tool_jac[3][3] = T47[2][0];
	tool_jac[4][3] = T47[2][1];
	tool_jac[5][3] = T47[2][2];

	tool_jac[3][4] = T57[2][0];
	tool_jac[4][4] = T57[2][1];
	tool_jac[5][4] = T57[2][2];

	tool_jac[3][5] = T67[2][0];
	tool_jac[4][5] = T67[2][1];
	tool_jac[5][5] = T67[2][2];

	tool_jac[3][6] = T77[2][0];
	tool_jac[4][6] = T77[2][1];
	tool_jac[5][6] = T77[2][2];

	// 计算基座标系下的雅可比矩阵
	double R07[3][3] = { 0 };

	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++) {
			R07[i][j] = T07[i][j];
		}
	}

	jacToolTransWorld(tool_jac, R07, jac);
}

