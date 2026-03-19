#pragma once

#include "MatrixComputation.h"
#include "ImpendanceControl.h"
#include "BasicFunction.h"
#include "CollaborativeConstraints.h"
#include "RobotOperation.h"
#include "FuzzyControl.h"

#include <mutex>
#include <condition_variable>


// 双臂运行函数
// force_path：  力文档  6*n    (n表示数据个数)
//  traj_path：轨迹文档 16*n
//motion_type：控制类型 0：位置控制； 1：内环导纳控制；2：内外环导纳控制； 3：拖动示教模式； 4：算法验证；
// inner_type: 控制类型 0: 定导纳控制;1: 变k导纳控制； 2：变b导纳控制；
// outer_type: 控制类型 0: 定导纳控制;1: 变k导纳控制； 2：变b导纳控制； 4：模糊变k导纳控制； 5；变b变k导纳控制；
void dualArmMotion(const char* force_path, const char* traj_path, const int motion_type, const int inner_type, const int outer_type);

// 同步运行标志
void synMotion(const int n);

// 安全同步
void synSafetyMotion(const int n, const float l_f[6], const float r_f[6]);

// 获取力（(仅内外环阻抗控制可用)）
void leftGetForce(RobotOperation* robot, float f[6]);
void rightGetForce(RobotOperation* robot, float f[6]);

// 实时采集末端力(内环阻抗使用)
void leftUpdateForce(RobotOperation* robot, float f[6]);
void rightUpdateForce(RobotOperation* robot, float f[6]);

// 机械臂运动整个轨迹
void leftRobotMotion(RobotOperation* robot, const float(*xd)[6], const int n);
void rightRobotMotion(RobotOperation* robot, const float(*xd)[6], const int n);

// 机械臂单次运动
void leftRobotMove(RobotOperation* robot, const float l_x[6], const int n);
void rightRobotMove(RobotOperation* robot, const float r_x[6], const int n);

// **************** 双臂运动demo ********************** //
void robotMotionTraj(const char* traj_path);

// **************** 内外环阻抗控制demo ********************* //
void realMotion(const char* force_path, const char* traj_path);

void collaborationControl(const float(*object_f)[6], const int n, 
						  const float(*xd)[6], const float(*dxd)[6],const float(*ddxd)[6], 
						  const float l_f[6], const float r_f[6],float left_x[6], float right_x[6]);

// **************** 内环阻抗控制demo ********************* //
void armControl(const char* traj_path);

void leftImpedanceControl(RobotOperation* robot, float(*l_xd)[6], float(*l_dxd)[6], float(*l_ddxd)[6],
	 const float f[6], const int numpoints);

void rightImpedanceControl(RobotOperation* robot, float(*r_xd)[6], float(*r_dxd)[6], float(*r_ddxd)[6],
	 const float f[6], const int numpoints);


// ***************** test变阻抗控制(单臂实验)demo ****************** //
void testControl(const char* strFilePathForce);

void variableImpedanceControl(RobotOperation* robot, const float(*d_f)[6], const float f[6], const int numpoints);


// ********************** 拖动示教 ************************* // 
void dragTeach();
void stopTeach();

void leftTeach(RobotOperation* robot, float f[6]);
void rightTeach(RobotOperation* robot, float f[6]);


// ********************** 空间约束设置 ************************* // 
void testSpaceConstraint();

void LeftSafetyTeach(RobotOperation* robot, float f[6]);


// ***************** 采用雅可比矩阵代替逆解demo ****************** //
void testJacobian();

void JacobianControl(RobotOperation* robot, const float f[6]);


void test();


