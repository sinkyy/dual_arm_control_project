#include "ImpendanceControl.h"

// 7.14修改
// ************************ 类成员函数的定义 ***************************** //

ImpendanceControl::ImpendanceControl(const int method, const int device)
{
	if (method == 0) {
		switch (device) {
		//踝关节
		case 0: {
			for (int i = 0; i < 3; i++) {

				if (s[i] == 1) {
					B[i] = 280; // 变K参数

					M[i] = 1.6; // 变K参数
					// 变B参数
					//B[i] = 280; 
					//M[i] = 5;

					// 会议
					//B[i] = 30;
					//M[i] = 0.9; // 0.95
				}
				else {
					B[i] = 30;
					M[i] = 0.9; // 0.95  9
				}

				// 位置
				K[i] = 1200;

				// 姿态
				M[i + 3] = 0.6;
				B[i + 3] = 30;  // 30
				K[i + 3] = 800;
			}
			break;
		}
			  // 左臂
		case 1: {
			for (int i = 0; i < 3; i++) {

				//if (s[i] == 1) {

				//	B[i] = 360; // 变K参数
				//	M[i] = 2.5; // 0.98
				//	K[i] = 1500;
				//}
				//else {}
				//	// 位置

				
				M[i] = 0.6;
				B[i] = 35;  // 30
				K[i] = 3000;

				// 姿态
				M[i + 3] = 0.6;
				B[i + 3] = 30;
				K[i + 3] = 800;
			}
			break;
		}
			  // 右臂
		default: {
			for (int i = 0; i < 3; i++) {
				//if (s[i] == 1) {
				//	B[i] = 360; // 变K参数
				//	M[i] = 2.5; // 0.98
				//	K[i] = 1500;
				//}
				//else {

				//}

				// 位置
				M[i] = 0.6;
				B[i] = 35;  // 30
				K[i] = 3000;

				// 姿态
				M[i + 3] = 0.6;
				B[i + 3] = 25;
				K[i + 3] = 800;
			}
			break;
		}
		}
	}
	// 内环阻抗参数
	else if (method == 1) {
		switch (device) {
		case 1: {
			for (int i = 0; i < 3; i++) {

				// 位置
				M[i] = 0.5;
				B[i] = 35; // 40
				K[i] = 3000; // 2100 效果不错 

				// 姿态
				M[i + 3] = 0.6;
				B[i + 3] = 35;
				K[i + 3] = 600;
			}
			break;
		}

		case 2: {
			for (int i = 0; i < 3; i++) {
				// 位置
				M[i] = 0.9;
				B[i] = 35; // 40
				K[i] = 3000;

				// 姿态
				M[i + 3] = 0.6;
				B[i + 3] = 35;
				K[i + 3] = 600;
			}
			break;
		}
		}
	}
	// 拖动示教
	else if (method == 2){

		switch (device) {
			case 1: {
				M[0] = 2.5; M[1] = 2.5; M[2] = 2.5;
				M[3] = 0.2; M[4] = 0.2; M[5] = 0.01; // 若添加末端工具则参数为0.2；不加为0.01；

				for (int i = 0; i < 3; i++) {
					// 仅看M
					B[i] = 50;
					K[i] = 1200;

					B[i + 3] = 30;
					K[i + 3] = 500;

				}
				break;
			}

			case 2: {
				M[0] = 2.5; M[1] = 2.5; M[2] = 2.5;
				M[3] = 0.05; M[4] = 0.05; M[5] = 0.05;// 若添加末端工具则参数为0.2；不加为0.05；

				for (int i = 0; i < 3; i++) {
					// 仅看M
					B[i] = 50;
					K[i] = 1200;

					B[i + 3] = 30;
					K[i + 3] = 500;

				}
				break;
			}
		}

	}
	// 单臂测试
	else if (method == 3) {
		for (int i = 0; i < 3; i++) {

			// 位置
			if (s[i] == 1) {
				M[i] = 1.6; // 变K参数 (5 250)
				B[i] = 150; // 变K参数 280 


				// 变B参数
				//B[i] = 280; 
				//M[i] = 5;
			}
			else {
				M[i] = 0.8; // 0.95  9
				B[i] = 30;
			}
			//M[i] = 0.9;
			//B[i] = 35; // 40
			//K[i] = 3000;
			K[i] = 100;
			// 姿态
			M[i + 3] = 0.6;
			B[i + 3] = 30;  // 30
			K[i + 3] = 800;
		}
	}

}

void ImpendanceControl::initPose(const float init_x[6], const float init_dx[6])
{
	for (int i = 0; i < 6; i++) {
		x0[i] = init_x[i];
		dx0[i] = init_dx[i];
	}
}

void ImpendanceControl::displayParameter()
{
	std::cout << M[0] << " " << B[0] << " " << K[0] << std::endl;
}


void ImpendanceControl::getCurrentParameter(float *m_M, float *m_B, float *m_K)
{
	std::memcpy(m_M, M, 6 * sizeof(float));//将类内部维护的质量参数数组 M（共 6 个 float 元素）的全部数据，完整复制到外部传入的指针 m_M 指向的内存空间中。
	std::memcpy(m_B, B, 6 * sizeof(float));
	std::memcpy(m_K, K, 6 * sizeof(float));
}


void ImpendanceControl::getRealPose(const float ddxd1[6], const float dx0[6], const float dxd1[6], const float x0[6], const float xd1[6],
									const float desried_f[6], const float real_f[6], 
										  float dx1[6], float x1[6])
{
	float ddx1[6] = { 0 };
	float InvM[6] = { 0 };
	float period_t = 0.01;
	
	for (int j = 0; j < 6; j++) {
		InvM[j] = 1.00 / M[j];
		// 阻抗控制核心公式：计算加速度ddx1
	   // 公式来源：M*(ddx1 - ddxd1) + B*(dx0 - dxd1) + K*(x0 - xd1) = (real_f - desried_f)
	   // 整理得：ddx1 = ddxd1 + (B/M)*(dxd1 - dx0) + (K/M)*(xd1 - x0) + (real_f - desried_f)/M
		ddx1[j] = ddxd1[j] + InvM[j] * B[j] * (dxd1[j] - dx0[j]) + InvM[j] * K[j] * (xd1[j] - x0[j]) + InvM[j] * (real_f[j] - desried_f[j]);
		// 由加速度积分得速度（欧拉积分：dx1 = 初始速度 + 加速度*时间）
		dx1[j] = dx0[j] + ddx1[j] * period_t;
		// 由速度积分得位置（欧拉积分：x1 = 初始位置 + 速度*时间）
		x1[j] = x0[j] + dx1[j] * period_t;

	}
}

void ImpendanceControl::getRealPoseImproveB(const float ddxd1[6], const float dx0[6], const float dxd1[6], const float x0[6],
						const float xd1[6], const float desried_f[6], const float real_f[6], const float fei0[6],
							  float dx1[6], float x1[6], float fei1[6])
{
	float ddx1[6] = { 0 };
	float InvM[6] = { 0 };
	float period_t = 0.01;//10ms

	float update = 0.0001; //效果不错
	// float a = 0.0000001;
	
	for (int j = 0; j < 6; j++) {
		//仅对激活的维度x y z 位置和力（s[j] = 1）调整阻尼
		if (s[j] == 1) {
			// 速度差非零时更新阻尼
			if (dx0[j] - dxd1[j] != 0) {
				// 计算辅助变量fei1（用于阻尼调整，基于力误差）
				fei1[j] = fei0[j] + update * (desried_f[j] - real_f[j]) / B[j];
				// 更新阻尼B[j]（基于速度差和fei1）
				B[j] = B[j] / ((dx0[j] - dxd1[j])) * fei1[j] + B[j];
			}
			else {
				fei1[j] = 0;// 速度差为零时不更新
			}
				
			InvM[j] = 1.00 / M[j];

			// ********************* 安全保护 ***************** // 
			//if (B[j] > 160)
			//	B[j] = 160;

			//if (B[j] < 80)
			//	B[j] = 80;
			// ************************************************** // 

			ddx1[j] = ddxd1[j] + InvM[j] * B[j] * (dxd1[j] - dx0[j]) + InvM[j] * (real_f[j] - desried_f[j]);
			dx1[j] = dx0[j] + ddx1[j] * period_t;
			x1[j] = x0[j] + dx1[j] * period_t;

			if (j == 0) {
			//	//std::cout << "  实际力：" << real_f[j] << std::endl;

			//	//std::cout << "速度差值：" << dx0[j] - dxd1[j] << std::endl;
			//	//std::cout << "   fei值：" << fei1[j] << std::endl;
				std::cout << " B的值：" << B[j] << std::endl;
			}
		}
		//仅对激活的维度x y z 旋转角和力矩（s[j] = 0）调整阻尼
		else
		{
			InvM[j] = 1.00 / M[j];

			ddx1[j] = ddxd1[j] + InvM[j] * B[j] * (dxd1[j] - dx0[j]) + InvM[j] * K[j] * (xd1[j] - x0[j]) + InvM[j] * (real_f[j] - desried_f[j]);
			dx1[j] = dx0[j] + ddx1[j] * period_t;
			x1[j] = x0[j] + dx1[j] * period_t;
		}

	}
}

void ImpendanceControl::getRealPoseImproveK(const float ddxd1[6], const float dx0[6], const float dxd1[6], const float x0[6],
	const float xd1[6], const float desried_f[6], const float real_f[6], const float fei0[6], const float update[6],
	float dx1[6], float x1[6], float fei1[6])
{
	float ddx1[6] = { 0 };
	float InvM[6] = { 0 };
	float period_t = 0.02; // 20ms

	// 修改成针对K改进的(K有突变值)
	for (int j = 0; j < 6; j++) {

		if (s[j] == 1) {
			// 位置差足够大时更新刚度
			if (abs(xd1[j] - x0[j]) > 0.0000005) {
				// 计算辅助变量fei1（基于力误差）
				fei1[j] = fei0[j] + update[j] * (real_f[j] - desried_f[j]) / B[j];
				// 更新刚度K[j]（基于位置差和fei1）
				K[j] = fei1[j] / (xd1[j] - x0[j]);
				// K[j] = B[j] * fei1[j] / (xd1[j] - x0[j]);
				// K[j] = fei1[j] / (xd1[j] - x0[j]) / B[j];
			}
			else { // 位置差过小时仅更新fei1，不调整K
				fei1[j] = fei0[j] + update[j] * (real_f[j] - desried_f[j]) / B[j];
			}

			// ******************** 安全保护 *************************** //
			if (K[j] > 1200)
				K[j] = 1200;
			else if (K[j] < -1200)
				K[j] = -1200;

			// ********************************************************* //

			InvM[j] = 1.00 / M[j];

			ddx1[j] = ddxd1[j] + InvM[j] * B[j] * (dxd1[j] - dx0[j]) + InvM[j] * K[j] * (xd1[j] - x0[j]) + InvM[j] * (real_f[j] - desried_f[j]);
			dx1[j] = dx0[j] + ddx1[j] * period_t;
			x1[j] = x0[j] + dx1[j] * period_t;

		}
		else
		{
			InvM[j] = 1.00 / M[j];

			ddx1[j] = ddxd1[j] + InvM[j] * B[j] * (dxd1[j] - dx0[j]) + InvM[j] * K[j] * (xd1[j] - x0[j]) + InvM[j] * (real_f[j] - desried_f[j]);
			dx1[j] = dx0[j] + ddx1[j] * period_t;
			x1[j] = x0[j] + dx1[j] * period_t;
		}

	}
}

void ImpendanceControl::getRealPoseImproveBK(const float ddxd1[6], const float dx0[6], const float dxd1[6], const float x0[6],
	const float xd1[6], const float desried_f[6], const float real_f[6], const float fei_B0[6], const float fei_K0[6],
	float dx1[6], float x1[6], float fei_B1[6], float fei_K1[6])
{
	float ddx1[6] = { 0 };
	float InvM[6] = { 0 };
	float period_t = 0.01; // 10ms

	float update_K = 0.15;// 刚度更新步长
	float update_B = 0.0005;// 阻尼更新步长

	for (int j = 0; j < 6; j++) {
		// 激活维度同时调整B和K
		if (s[j] == 1) {
			// 位置差非零时更新
			if (xd1[j] - x0[j] != 0) {
				// 更新刚度相关的fei_K1和K
				fei_K1[j] = fei_K0[j] + update_K * (real_f[j] - desried_f[j]) / B[j];
				//由于fei_K1已包含fei_K0的历史增量（即已包含K[j]的历史贡献），叠加后会造成 “调整量重复累加”，
				//导致K快速超过阈值（代码中K[j]的阈值是 ±1200），引发系统震荡（刚度突变会导致力的突变）。
				//update_K 已包含与 B[j] 相关的比例系数，无需再显式相乘。
				//K[j]乘以B[j]会超过阈值 ±1200，保证同量级。公式中只是保证同量级
				K[j] = fei_K1[j] / (xd1[j] - x0[j]);
				// K[j] = fei_K1[j] / (xd1[j] - x0[j]) / B[j];

				// 更新阻尼相关的fei_B1和B
				fei_B1[j] = fei_B0[j] + update_B * (desried_f[j] - real_f[j]) / B[j];
				//将fei_B1对应的阻尼调整量，叠加到旧的B[j]上
				//这种设计可能是因为阻尼B对系统稳定性更敏感，需要更平滑的调整（在旧值基础上微调），
				//避免突变。而fei_B1本身是增量（而非累积的绝对值），因此需要与旧值叠加才能得到新的阻尼。
				B[j] = B[j] / ((dx0[j] - dxd1[j])) * fei_B1[j] + B[j];

			}
			// 位置差为零时不更新
			else {
				fei_B1[j] = 0;
				fei_K1[j] = 0;
			}

			// 给K设置阈值(防止出现突变)  运动过程中出现突变问题
			if (K[j] > 1200)
				K[j] = 1200;
			else if (K[j] < -1200)
				K[j] = -1200;

			if (B[j] > 350)
				B[j] = 350;

			if (B[j] < 270)
				B[j] = 270;

			// **************************************** // 

			InvM[j] = 1.00 / M[j];

			ddx1[j] = ddxd1[j] + InvM[j] * B[j] * (dxd1[j] - dx0[j]) + InvM[j] * K[j] * (xd1[j] - x0[j]) + InvM[j] * (real_f[j] - desried_f[j]);
			dx1[j] = dx0[j] + ddx1[j] * period_t;
			x1[j] = x0[j] + dx1[j] * period_t;

		}
		else
		{
			InvM[j] = 1.00 / M[j];

			ddx1[j] = ddxd1[j] + InvM[j] * B[j] * (dxd1[j] - dx0[j]) + InvM[j] * K[j] * (xd1[j] - x0[j]) + InvM[j] * (real_f[j] - desried_f[j]);
			dx1[j] = dx0[j] + ddx1[j] * period_t;
			x1[j] = x0[j] + dx1[j] * period_t;
		}


		if (j == 0) {
			std::cout << " B的值：" << B[j] << std::endl;
		}


	}
}


void ImpendanceControl::getRealPosePostion(const float ddxd1[6], const float dx0[6], const float dxd1[6], const float x0[6], const float xd1[6],
	const float desried_f[6], const float real_f[6], float dx1[6], float x1[6])
{
	float ddx1[6] = { 0 };
	float InvM[6] = { 0 };
	float period_t = 0.01;


	for (int j = 0; j < 6; j++) {
		if (s[j] == 1) {
			InvM[j] = 1.00 / M[j];

			ddx1[j] = ddxd1[j] + InvM[j] * B[j] * (dxd1[j] - dx0[j]) + InvM[j] * K[j] * (xd1[j] - x0[j]) + InvM[j] * (real_f[j] - desried_f[j]);
			dx1[j] = dx0[j] + ddx1[j] * period_t;
			x1[j] = x0[j] + dx1[j] * period_t;
		}
		else 
		{
			x1[j] = xd1[j];
		}

	}
}


void ImpendanceControl::getTeachPose(const float real_f[6], float x1[6])
{
	float ddx1[6] = { 0 };
	float dx1[6] = { 0 };
	float InvM[6] = { 0 };
	float period = 0.02;

	for (int j = 0; j < 6; j++) {

		InvM[j] = 1.00 / M[j];

		ddx1[j] = InvM[j] * real_f[j];//物理意义：根据牛顿第二定律F = ma（力 = 质量 × 加速度），变形得a = F/m。
		//dx1[j] = dx0[j] + ddx1[j] * period;
		//x1[j] = x0[j] + dx1[j] * period;

		dx1[j] = ddx1[j] * period;//用加速度ddx1[j]乘以控制周期period，得到速度变化量（简化版速度计算，未累加历史速度）。
		x1[j] = x0[j] + dx1[j] * period;//计算逻辑是 “当前姿态 = 上一时刻姿态 + 速度 × 时间”（符合运动学公式x = x0 + v*t）。


		if (j == 1) {
			//std::cout << "fy：" << real_f[j] << std::endl;
		}

		// 给本次结果赋值
		x0[j] = x1[j];
		dx0[j] = dx1[j];
	}
}


void ImpendanceControl::getRealJoint(const float ddxd1[6], const float dx0[6], const float dxd1[6], const float x0[6], const float xd1[6],
	const float desried_f[6], const float real_f[6], float dx1[6], float x1[6])
{
	float ddx1[6] = { 0 };
	float InvM[6] = { 0 };
	float period_t = 0.01;

	for (int j = 0; j < 6; j++) {
		InvM[j] = 1.00 / M[j];

		ddx1[j] = ddxd1[j] + InvM[j] * B[j] * (dxd1[j] - dx0[j]) + InvM[j] * K[j] * (xd1[j] - x0[j]) + InvM[j] * (real_f[j] - desried_f[j]);
		dx1[j] = dx0[j] + ddx1[j] * period_t;
		x1[j] = x0[j] + dx1[j] * period_t;

		//if (s[j] == 1) {
		//	ddx1[j] = ddxd1[j] + InvM[j] * B[j] * (dxd1[j] - dx0[j]) + InvM[j] * K[j] * (xd1[j] - x0[j]) + InvM[j] * (real_f[j] - desried_f[j]);
		//	dx1[j] = dx0[j] + ddx1[j] * period_t;
		//	x1[j] = x0[j] + dx1[j] * period_t;
		//}
		//else
		//	x1[j] = xd1[j];

	}
}

// ****************************************************************** //

