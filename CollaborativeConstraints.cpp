#include "CollaborativeConstraints.h"



void calculateTrajectory(const double(*Tw_o)[16], const int n,
	float(*xd)[6], float(*dxd)[6], float(*ddxd)[6],
	float(*l_xd)[6], float(*l_dxd)[6], float(*l_ddxd)[6],
	float(*r_xd)[6], float(*r_dxd)[6], float(*r_ddxd)[6])
{
	double Tb1_w[16] = { 1, 0, 0, 0, 0, 0, -1, 0, 0,  1, 0, -0.075, 0, 0, 0, 1 };
	double Tb2_w[16] = { 1, 0, 0, 0, 0, 0,  1, 0, 0, -1, 0, -0.075, 0, 0, 0, 1 };

	double To_e1[16] = { 0, 0, -1,  0.073, 1, 0, 0, -0.08435,  0, -1, 0, -0.059, 0, 0, 0, 1 };
	double To_e2[16] = { 0, 0,  1, -0.102, 0, 1, 0,    0.145, -1,  0, 0, -0.084, 0, 0, 0, 1 };

	double(*l_T)[16] = new double[10000][16];
	double(*r_T)[16] = new double[10000][16];

	// 0.02
	float period_t = 0.01;

	for (int i = 0; i < n; i++)
	{
		transform2Pose(Tw_o[i], xd[i]);

		double Tb1_o[16] = { 0 };
		double Tb2_o[16] = { 0 };

		// 左臂计算
		T1_X_T2_T3(Tb1_w, Tw_o[i], Tb1_o);
		T1_X_T2_T3(Tb1_o, To_e1, l_T[i]);
		transform2Pose(l_T[i], l_xd[i]);

		// 右臂计算
		T1_X_T2_T3(Tb2_w, Tw_o[i], Tb2_o);
		T1_X_T2_T3(Tb2_o, To_e2, r_T[i]);
		transform2Pose(r_T[i], r_xd[i]);
	}
	//// 解决机械臂欧拉角（+-3.14抖动问题）
	//int left_sud_change_value[3] = { 0 };
	//int right_sud_change_value[3] = { 0 };

	//for (int i = 1; i < 405; i++) {
	//	for (int j = 3; j < 6; j++) {
	//		if (l_xd[i][j] - l_xd[i - 1][j] > 6.0 || l_xd[i][j] - l_xd[i - 1][j] < -6.0)
	//			left_sud_change_value[j - 3] = i;
	//	}
	//}

	//for (int j = 0; j < 3; j++) {
	//	if (left_sud_change_value[j] != 0) {
	//		for (int i = 0; i < left_sud_change_value[j]; i++)
	//			l_xd[i][j + 3] = -l_xd[i][j + 3];
	//	}
	//}

	//for (int i = 1; i < 405; i++) {
	//	for (int j = 3; j < 6; j++) {
	//		if (r_xd[i][j] - r_xd[i - 1][j] > 6.00 || r_xd[i][j] - r_xd[i - 1][j] < -6.00) {
	//			right_sud_change_value[j - 3] = i;
	//		}
	//	}
	//}

	//for (int j = 0; j < 3; j++) {
	//	if (right_sud_change_value[j] != 0) {
	//		for (int i = 0; i < right_sud_change_value[j]; i++)
	//			r_xd[i][j + 3] = -r_xd[i][j + 3];
	//	}
	//}

	//// 解决机械臂欧拉角（+-3.14抖动问题）
	//int left_sud_change_value1[3] = { 0 };
	//int right_sud_change_value1[3] = { 0 };

	//for (int i = 1590; i < n; i++) {
	//	for (int j = 3; j < 6; j++) {
	//		if (l_xd[i][j] - l_xd[i - 1][j] > 6.00 || l_xd[i][j] - l_xd[i - 1][j] < -6.00)
	//			left_sud_change_value1[j - 3] = i;
	//		if (r_xd[i][j] - r_xd[i - 1][j] > 6.00 || r_xd[i][j] - r_xd[i - 1][j] < -6.00)
	//			right_sud_change_value1[j - 3] = i;
	//	}
	//}

	//for (int j = 0; j < 3; j++) {
	//	if (left_sud_change_value1[j] != 0) {
	//		for (int i = left_sud_change_value1[j]; i < n; i++) {
	//			l_xd[i][j + 3] = -l_xd[i][j + 3];
	//		}
	//	}
	//}

	//for (int j = 0; j < 3; j++) {
	//	if (right_sud_change_value1[j] != 0) {
	//		for (int i = right_sud_change_value1[j]; i < n; i++) {
	//			r_xd[i][j + 3] = -r_xd[i][j + 3];
	//		}
	//	}
	//}

	delete[]l_T;
	delete[]r_T;

	// 计算速度(姿态求解可能有问题)
	for (int i = 0; i < n; i++) {
		for (int j = 0; j < 6; j++) {
			if (i == n - 1) {
				dxd[i][j] = 0;
				l_dxd[i][j] = 0;
				r_dxd[i][j] = 0;
			}
			else {
				dxd[i][j] = (xd[i + 1][j] - xd[i][j]) / period_t;

				l_dxd[i][j] = (l_xd[i + 1][j] - l_xd[i][j]) / period_t;
				r_dxd[i][j] = (r_xd[i + 1][j] - r_xd[i][j]) / period_t;
			}
		}
	}

	// 计算加速度
	for (int i = 0; i < n; i++) {
		for (int j = 0; j < 6; j++) {
			if (i == n - 1) {
				ddxd[i][j] = 0;
				l_ddxd[i][j] = 0;
				r_ddxd[i][j] = 0;
			}
			else {
				ddxd[i][j] = (dxd[i + 1][j] - dxd[i][j]) / period_t;
				l_ddxd[i][j] = (l_dxd[i + 1][j] - l_dxd[i][j]) / period_t;
				r_ddxd[i][j] = (r_dxd[i + 1][j] - r_dxd[i][j]) / period_t;
			}
		}
	}
}


void closedChain(const float x[6], float l_x[6], float r_x[6]) 
{
	double Tw_o[16] = { 0 };

	pose2Transform(x, Tw_o);

	double Tb1_w[16] = { 1, 0, 0, 0, 0, 0, -1, 0, 0,  1, 0, -0.075, 0, 0, 0, 1 };
	double Tb2_w[16] = { 1, 0, 0, 0, 0, 0,  1, 0, 0, -1, 0, -0.075, 0, 0, 0, 1 };

	// double To_e1[16] = { 0, 0, -1,  0.073, 1, 0, 0, -0.08435,  0, -1, 0, -0.059, 0, 0, 0, 1 };
	// double To_e2[16] = { 0, 0,  1, -0.102, 0,  1, 0,    0.145, -1, 0, 0, -0.084, 0, 0, 0, 1 };

	// 新
	double To_e1[16] = { 0, 0, -1,  0.068, 1,  0, 0,    -0.08,  0, -1, 0, -0.068, 0, 0, 0, 1 };
	double To_e2[16] = { 0, 0,  1, -0.102, 0,  1, 0,    0.145, -1,  0, 0, -0.098, 0, 0, 0, 1 };

	double Tb1_e1[16] = { 0 };
	double Tb2_e2[16] = { 0 };

	double Tb1_o[16] = { 0 };
	double Tb2_o[16] = { 0 };

	// 左臂计算
	T1_X_T2_T3(Tb1_w, Tw_o, Tb1_o);
	T1_X_T2_T3(Tb1_o, To_e1, Tb1_e1);
	transform2Pose(Tb1_e1, l_x);

	// 右臂计算
	T1_X_T2_T3(Tb2_w, Tw_o, Tb2_o);
	T1_X_T2_T3(Tb2_o, To_e2, Tb2_e2);
	transform2Pose(Tb2_e2, r_x);
}


void calculateObjectTrajectory(const double(*Tw_o)[16], const int n, float(*xd)[6], float(*dxd)[6], float(*ddxd)[6]) 
{
	for (int i = 0; i < n; i++)
		transform2Pose(Tw_o[i], xd[i]);

	// 7.6 加入时间
	float period_t = 0.01; // 10.18修改时间

	for (int i = 0; i < n; i++) {
		for (int j = 0; j < 6; j++) {
			if (i == n - 1)
				dxd[i][j] = 0;
			else
				dxd[i][j] = (xd[i + 1][j] - xd[i][j]) / period_t;
		}
	}

	// 计算加速度
	for (int i = 0; i < n; i++) {
		for (int j = 0; j < 6; j++) {
			if (i == n - 1)
				ddxd[i][j] = 0;
			else
				ddxd[i][j] = (dxd[i + 1][j] - dxd[i][j]) / period_t;
		}
	}
}

void calculateDualArmTraj(const float xd1[6], const float xd0[6], const float dxd0[6], float dxd1[6], float ddxd1[6]) 
{
	// 7.6 加入时间
	float period_t = 0.01;   // 10.18修改时间
	for (int i = 0; i < 6; i++) { //前向差分
		dxd1[i] = (xd1[i] - xd0[i]) / period_t;
		ddxd1[i] = (dxd1[i] - dxd0[i]) / period_t;
	}
}

// 力的分解
//参数说明：
//输入：object_f[6]（物体需要的期望力 / 力矩，6 维：3 个力分量 + 3 个力矩分量）；l_totalf[6]（左臂采集到的总力 / 力矩）；r_totalf[6]（右臂采集到的总力 / 力矩）。
//输出：l_intf[6] / r_intf[6]（左臂 / 右臂的内力）；object_desriedf[6] / object_realf[6]（物体的期望总力 / 实际总力）；l_def[6] / r_def[6]（左臂 / 右臂的期望外力）；l_ref[6] / r_ref[6]（左臂 / 右臂的实际外力）。
void forceDecompose(const float object_f[6], const float l_totalf[6], const float r_totalf[6],
	float l_intf[6], float r_intf[6], float object_desriedf[6], float object_realf[6],
	float l_def[6], float r_def[6], float l_ref[6], float r_ref[6]) 
{
	double grisp[12][12] = { 0 };//抓取矩阵（grasp matrix），描述 “双臂力” 与 “物体力” 的映射关系（物体力 = g × 双臂力）。
	double inv_g[12][6] = { 0 };//抓取矩阵的广义逆，用于从 “物体期望力” 反推 “双臂需要的期望力”（双臂期望力 = inv_g × 物体期望力）。
	double g[6][12] = { 0 };//外力投影矩阵，用于从 “双臂总力” 中提取 “影响物体的外力”（外力 = grisp × 总力）。
	double v[12][6] = { 0 };//内力基矩阵（可选，用于描述内力的正交基，此处未直接参与计算）。

	graspMatrix_result(g, inv_g, grisp, v);

	// 分解物体需要力的期望力 存储双臂的期望外力（12 维：左臂 6 维 + 右臂 6 维）
	float o_df[12] = { 0 };

	//计算双臂的期望外力（用于实现物体期望运动）
	//物理意义：通过抓取矩阵的广义逆inv_g，将物体的期望力object_f分解到左右臂，得到双臂各自需要输出的期望外力（o_df[0-5]为左臂，o_df[6-11]为右臂）。
	for (int i = 0; i < 12; i++) {
		float object_f_temp = 0;

		for (int j = 0; j < 6; j++) {
			object_f_temp = object_f_temp + inv_g[i][j] * object_f[j];
		}

		o_df[i] = object_f_temp;

	}

	// 将采集到的力整到一起
	// 定义数组total_f[12]，整合左臂和右臂采集到的总力（总力 = 外力 + 内力，包含影响物体和不影响物体的分量）。
	float total_f[12] = { 0 };

	for (int i = 0; i < 6; i++) {
		total_f[i] = l_totalf[i];
		total_f[i + 6] = r_totalf[i];
	}

	// 双臂的外力相加
	//计算双臂的实际外力（影响物体的力）
	float ext_f[12] = { 0 };
	for (int i = 0; i < 12; i++) {
		float ext_temp = 0;

		for (int j = 0; j < 12; j++) {
			ext_temp = ext_temp + grisp[i][j] * total_f[j];
		}
		// 实际外力计算
		ext_f[i] = ext_temp;
	}
	// 求解物体期望外力和双臂的实际外力
	for (int j = 0; j < 6; j++) {
		object_realf[j] = ext_f[j] + ext_f[j + 6];
		object_desriedf[j] = o_df[j] + o_df[j + 6];
	}

	// 计算内力
	// 定义内力投影矩阵（计算不影响物体的力）
	// 定义矩阵e_grisp[12][12]，用于从总力中提取 “内力”（内力是双臂间的相互作用力，不影响物体运动）。
	double e_grisp[12][12] = { 0 };

	for (int i = 0; i < 12; i++) {

		for (int j = 0; j < 12; j++) {
			if (i == j)
				e_grisp[i][j] = 1.00 - grisp[i][j];
			else
				e_grisp[i][j] = -grisp[i][j];

		}
	}

	// 计算双臂的期望内力
	//float l_int_desried_f[6] = { 0 };
	//float r_int_desried_f[6] = { 0 };

	// 计算双臂的实际内力
	float int_f[12] = { 0 };

	for (int i = 0; i < 12; i++) {
		float int_temp = 0;

		for (int j = 0; j < 12; j++) {
			int_temp = int_temp + e_grisp[i][j] * total_f[j];
		}

		int_f[i] = int_temp;
	}

	for (int i = 0; i < 6; i++) {
		l_intf[i] = int_f[i];// 左臂内力 = int_f前6位
		r_intf[i] = int_f[i + 6];// 右臂内力 = int_f后6位

		// 使物体沿期望力运动每个臂所需的期望外力
		l_def[i] = o_df[i];// 左臂期望外力 = o_df前6位
		r_def[i] = o_df[i + 6];

		l_ref[i] = ext_f[i]; // 左臂实际外力 = ext_f前6位
		r_ref[i] = ext_f[i + 6];
	}

}

void safetyMotionConstraint(const float init_x[6], const float current_x[6], float x1[6])
{
	// 初始化
	float r = 0.05;  // 位置安全约束的球体半径（单位：米） 定义位置安全范围为 “以init_x为球心、半径 0.05 米的球体”。机械臂运动时，位置不得超出这个球体（防止移动过远导致碰撞或超出工作空间）。
	float scale_v[3] = { 0 }; // 位置偏移的缩放因子（用于x、y、z三个方向）后续当位置超出球体时，通过缩放将其拉回安全范围。

	float max_rad = 40 / 180.0 * M_PI;  // 姿态最大允许偏差（弧度）40 度
	float temp_rad[3] = { 0 };// 临时存储姿态偏差（用于rx、ry、rz三个方向）

	// 基于球体对位置空间进行约束
	// 通过三维空间两点间距离公式，计算当前位置current_x（x/y/z 为current_x[0]~[2]）与初始位置init_x（x/y/z 为init_x[0]~[2]）的直线距离real_r。
	// 公式：real_r = √[(x_current - x_init)² + (y_current - y_init)² + (z_current - z_init)²]
	float real_r = sqrt(pow((current_x[0] - init_x[0]), 2) + 
						pow((current_x[1] - init_x[1]), 2) + pow((current_x[2] - init_x[2]), 2));

	//若位置超出安全球体，进行缩放约束
	if (real_r > r) {
		for (int i = 0; i < 3; i++) { // 处理x、y、z三个位置自由度
			// 这个公式的本质是将超出安全球体的点P_current沿 “球心到P_current的连线方向” 投影到安全球面上：
			// 计算缩放后的位置偏移：将超出的偏移按比例缩小到安全范围内
			scale_v[i] = (r / real_r) * (current_x[i] - init_x[i]);
			// 约束后的位置 = 初始位置 + 缩放后的偏移（确保在安全球面上）
			x1[i] = init_x[i] + scale_v[i];
		}
	}
	else{
		for (int i = 0; i < 3; i++)
			x1[i] = current_x[i];
	}


	//for (int i = 3; i < 6; i++)
	//	x1[i] = current_x[i];

	// 针对姿态进行约束
	// 姿态安全约束（基于最大角度偏差）
	for (int i = 3; i < 6; i++) { // 处理rx、ry、rz三个姿态自由度（索引3、4、5）
		 // 计算当前姿态与初始姿态的偏差（弧度）
		temp_rad[i - 3] = current_x[i] - init_x[i];// i-3将索引转为0、1、2（对应rx、ry、rz）

		 // 若偏差绝对值超过最大允许值max_rad，进行约束
		if (abs(temp_rad[i - 3]) > max_rad) {
			if (temp_rad[i - 3] > 0)
				x1[i] = init_x[i] + max_rad; // 约束到最大正向偏差
			else
				x1[i] = init_x[i] - max_rad; // 约束到最大负向偏差
		}
		else // 偏差在安全范围内，直接使用当前姿态
			x1[i] = current_x[i];
	}

}
