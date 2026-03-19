#pragma once

#include <iostream>
#include <vector>
#include <string>

#include "FuzzyControl.h"



// ************************************************************************************************//
// *********************************** 点位每隔20ms采集一次 ***************************************//
// ************************************************************************************************//

// 7.14修改
class ImpendanceControl
{
public:
	// 构造函数
	// method = 0 :内外环阻抗; method = 1 :内环阻抗; method = 2 :拖动示教; method = 3 :算法测试;
	// device = 0 :object; device = 1 :left_arm; device = 2 :right_arm;
	ImpendanceControl(const int method, const int device);

	void initPose(const float init_x[6], const float init_dx[6]);

	// 显示当前的参数
	void displayParameter();

	void getCurrentParameter(float *m_M, float *m_B, float *m_K);

	// 获取当前实际位姿
	void getRealPose(const float ddxd1[6], const float dx0[6], const float dxd1[6], const float x0[6], const float xd1[6],
					 const float desried_f[6], const float real_f[6], float dx1[6], float x1[6]);

	
	// 针对B修改获取当前的实际位姿
	void getRealPoseImproveB(const float ddxd1[6], const float dx0[6], const float dxd1[6], const float x0[6],
		const float xd1[6], const float desried_f[6], const float real_f[6], const float fei0[6],
			  float dx1[6], float x1[6], float fei1[6]);

	
	// 针对K修改获取当前的实际位姿
	void getRealPoseImproveK(const float ddxd1[6], const float dx0[6], const float dxd1[6], const float x0[6],
		const float xd1[6], const float desried_f[6], const float real_f[6], const float fei0[6], const float update[6],
		float dx1[6], float x1[6], float fei1[6]);

	// 同时修改BK
	void getRealPoseImproveBK(const float ddxd1[6], const float dx0[6], const float dxd1[6], const float x0[6],
		const float xd1[6], const float desried_f[6], const float real_f[6], const float fei_B0[6], const float fei_K0[6],
		float dx1[6], float x1[6], float fei_B1[6], float fei_K1[6]);


	// 旋转为位置控制；其他为力控
	void getRealPosePostion(const float ddxd1[6], const float dx0[6], const float dxd1[6], const float x0[6], const float xd1[6],
		const float desried_f[6], const float real_f[6], float dx1[6], float x1[6]);

	void getTeachPose(const float real_f[6], float x1[6]);

	// 获取当前实际机械臂关节值(暂定)
	void getRealJoint(const float ddxd1[6], const float dx0[6], const float dxd1[6], const float x0[6], const float xd1[6],
		const float desried_f[6], const float real_f[6], float dx1[6], float x1[6]);

private:

	float K[6];
	float B[6];
	float M[6];

	float x0[6];
	float dx0[6];

	// 控制是否使用改进方法
	int s[6] = { 1, 1, 1, 0, 0, 0 };

};



