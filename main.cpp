#include <iostream>

#include "MyThread.h"
#include "RobotOperation.h"

int main()
{ 
	// *****************************************  文档参数调整  ************************************** //
	// strFilePathT ： 表示踝关节正骨运动轨迹； 其txt格式为：16 * n； 其中16为齐次矩阵（从左到右依次排列）， n为点位个数;
	// strFilePathForce : 表示踝关节正骨期望力； 其txt格式为： 6 * n; 其中6为x,y,z,rx,ry,rz; n为点位个数；
	// controlType：表示控制类型； 0：位置控制； 1：内环导纳控制；2：内外环导纳控制； 3：拖动示教模式； 4：算法验证；
	
	// ****************************** 以下参数仅在controlType = 2时才有效 **************************** //  2 0 
	// inner_type: 内环控制模式； 0: 定导纳控制; 1: 变k导纳控制； 2：变b导纳控制；(机械臂与物体之间)  m b k 
	// outer_type: 外环控制模式； 0: 定导纳控制; 1: 变k导纳控制； 2：模糊变k导纳控制； 3：变b变k导纳控制； 4 :变b导纳控制；（整体与环境之间）

	// 运行数据保存在data文件下；

	// 导纳参数在ImpendanceControl.cpp文件下修改；
	
	const char* strFilePathT = "A:\\dualarmcontrol\\control\\RobotControl\\RobotControl\\traj_data\\object_traj.txt";
	const char* strFilePathForce = "A:\\dualarmcontrol\\control\\RobotControl\\RobotControl\\traj_data\\object_desried_force.txt";
	
	int controlType = 0;
	int innerType = 0;
	int outerType = 2;
	dualArmMotion(strFilePathForce, strFilePathT, controlType, innerType, outerType);

	//testSpaceConstraint();
	//test();
	return 0;
}
