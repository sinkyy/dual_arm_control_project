#pragma once
#include "MatrixComputation.h"

// 计算双臂和脚踝轨迹
void calculateTrajectory(const double(*Tw_o)[16], const int n,
	float(*xd)[6], float(*dxd)[6], float(*ddxd)[6],
	float(*l_xd)[6], float(*l_dxd)[6], float(*l_ddxd)[6],
	float(*r_xd)[6], float(*r_dxd)[6], float(*r_ddxd)[6]);

// 通过当前脚踝的位姿计算双臂当前位姿
void closedChain(const float x[6], float l_x[6], float r_x[6]);

// 计算脚踝轨迹
void calculateObjectTrajectory(const double(*Tw_o)[16], const int n, float(*xd)[6], float(*dxd)[6], float(*ddxd)[6]);

// 计算双臂的速度和加速度
void calculateDualArmTraj(const float xd1[6], const float xd0[6], const float dxd0[6], float dxd1[6], float ddxd1[6]);

// 力分解
// object_f : 物体移动所需力； l_totalf ： 左臂采集力； r_totalf ：右臂采集力
// l_intf   ：左臂内力；       r_intf   ： 右臂内力；   object_desriedf ：物体运动给双臂的期望力； object_realf ： 物体运动转化为双臂的实际力；
// l_def    ： 左臂的期望外力；  r_def    ： 右臂的期望外力； l_ref  ： 左臂的实际外力；  r_ref  ： 右臂的实际外力
void forceDecompose(const float object_f[6], const float l_totalf[6], const float r_totalf[6],
	float l_intf[6], float r_intf[6], float object_desriedf[6], float object_realf[6],
	float l_def[6], float r_def[6], float l_ref[6], float r_ref[6]);


// 笛卡尔空间安全约束
void safetyMotionConstraint(const float init_x[6], const float current_x[6], float x1[6]);
