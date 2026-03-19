#pragma once
#include "rm_base.h"
#include "MatrixComputation.h"

#include <iostream>


class RobotOperation
{
public:
	RobotOperation();
	// 机器人连接
	int robotInitAPI(bool b_isleftrobot);

	// 机器人断开连接
	void robotUnintAPI();

	// 获取机械臂当前姿态
	// q[7]            : 当前关节角
	// x[6]            : 当前姿态
	void getCurrentState(float q[7], float x[6]);

	//  获取机械臂当前关节角 单位（rad）
	void getCurrentJoint(float q[7]);

	// 机械臂笛卡尔空间运动
	// x[6]      : 目标位姿
	// b_isCANFD :  1 : 透传; 
	void robotMovePose(const float x[6], const int b_isCANFD);

	// 机械臂关节空间运动
	// q[7]      : 目标关节角度
	// b_isCANFD : 1 : 透传;
	void robotMoveJoint(const float q[7], const int b_isCANFD);

	// 机械臂逆解
	// last_q[7] : 当前关节角度 
	// x[6]      : 目标位姿     
	// real_q[7] : 目标角度     
	int robotInverseKinematics(const float last_q[7], const float x[6], float real_q[7]);

	// 机械臂正解
	void robotForwardKinematics(const float q[7], float x[6]);

	// 获取当前工作坐标系下的力
	// f[6]       : 采集基于工作表坐标系下的力 
	void getForceData(float f[6]);

	// 力数据置零
	void clearForceData();

	// 开启拖动示教模式
	void startTeachMode();

	// 关闭拖动示教模式
	void closeTeachMode();

	// 获取雅可比矩阵
	void getJacobian(const float q[7], double jac[6][7]);

private:

	// 获取齐次变换矩阵
	void calculateCurrentTransform(const float q[7]);



private:

	SOCKHANDLE armSockhand;

	// DH参数 不包含关节角度(d  a  alpha)
	double MDH[7][3] = { 0 };

	double T01[4][4] = { 0 };
	double T12[4][4] = { 0 };
	double T23[4][4] = { 0 };
	double T34[4][4] = { 0 };
	double T45[4][4] = { 0 };
	double T56[4][4] = { 0 };
	double T67[4][4] = { 0 };

};