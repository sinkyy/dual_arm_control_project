#include "FuzzyControl.h"


//max_e（误差最大值）、max_de（误差变化率最大值）、max_u（控制量最大值）
//target(0)：目标值初始化为 0。
//actual(0)：实际值初始化为 0。
//e_max(max_e)：用参数max_e初始化误差最大值成员。
//de_max(max_de)：用参数max_de初始化误差变化率最大值成员。
//u_max(max_u)：用参数max_u初始化控制量最大值成员。
FuzzyControl::FuzzyControl(float max_e, float max_de, float max_u) :
	target(0), actual(0), e_max(max_e), de_max(max_de), u_max(max_u)
{
	e1 = target - actual;//计算初始误差e1（当前误差）
	e0 = 0;//初始化上一时刻误差e0为 0
	de = e1 - e0;//计算初始误差变化率de
	
	// 量化因子的系数计算问题是取N还是取范围的最大值
	//初始化量化因子Ke（误差量化因子）、Kde（误差变化率量化因子）、Ku（控制量量化因子）为 1
	Ke = 1;
	Kde = 1;
	Ku = 1;

	//初始化隶属度函数类型
	mf_type_e = "triangular";
	mf_type_de = "triangular";
	mf_type_u = "triangular";

	//初始化隶属度函数参数的指针为nullptr
	mf_para_e = nullptr;
	mf_para_de = nullptr;
	mf_para_u = nullptr;
}

FuzzyControl::~FuzzyControl()
{
	delete[] mf_para_e;
	delete[] mf_para_de;
	delete[] mf_para_u;
}

//功能：将外部传入的模糊规则表ruler复制到类的成员变量mf_ruler中，用于后续模糊推理。
void FuzzyControl::setRule(const float ruler[N][N])
{
	for (int i = 0; i < N; i++) {
		for (int j = 0; j < N; j++)
			mf_ruler[i][j] = ruler[i][j];
	}
}

//功能：计算输入x在三角形隶属度函数中的隶属度y
//参数：a（三角形左顶点）、b（三角形顶点）、c（三角形右顶点）、x（输入值）、y（输出的隶属度，引用传递）。
void FuzzyControl::triangularMF(const float a, const float b, const float c, const float x, float &y)
{
	if (x > a && x <= b)
		y = (x - a) / (b - a);
	else if (x > b && x <= c)
		y = (c - x) / (c - b);
	else
		y = 0;

	int aaa = 0;
}

//功能：计算输入x在高斯隶属度函数中的隶属度y。
//参数：a（高斯函数的均值 / 中心）、b（高斯函数的标准差相关参数）、x（输入值）、y（输出的隶属度，引用传递）。
//逻辑：高斯隶属度函数公式为y = e^(-(x-a)^b)，其中(x-a)是输入与中心的偏差，b控制函数的宽窄（值越大，函数越窄）。
void FuzzyControl::gaussMF(const float a, const float b, const float x, float &y)
{
	// exp 表示 e的多少次幂；  pow （x - a）/ b
	y = exp(-pow((x - a), b));
}

//功能：计算输入x在梯形隶属度函数中的隶属度y。
//参数：a（梯形左底点）、b（梯形左顶点）、c（梯形右顶点）、d（梯形右底点）、x（输入值）、y（输出的隶属度，引用传递）。
void FuzzyControl::trapezoidMF(const float a, const float b, const float c, const float d, const float x, float &y)
{
	if (x >= a && x < b)
		y = (x - a) / (b - a);
	else if (x >= b && x < c)
		y = 1;
	else if (x >= c && x < d)
		y = (d - x) / (d - c);
	else
		y = 0;
}

//功能：设置误差（e）、误差变化率（de）、控制量（u）的隶属度函数类型和参数。
//参数：str_e / str_de / str_u（隶属度函数类型字符串）；e_para / de_para / u_para（对应类型的参数数组）。
void FuzzyControl::setParameterMF(const std::string& str_e, const std::string& str_de, const std::string& str_u,
	const float* e_para, const float* de_para, const float* u_para)
{
	// 对mf_type_e赋值
	if (str_e == "triangular" || str_e == "gauss" || str_e == "trapezoid") 
		mf_type_e = str_e;	
	else
		std::cout << "类型为 triangular or gauss or trapezoid" << std::endl;

	// 对mf_type_de赋值
	if (str_de == "triangular" || str_de == "gauss" || str_de == "trapezoid")
		mf_type_de = str_de;
	else
		std::cout << "类型为 triangular or gauss or trapezoid" << std::endl;

	// 对mf_type_u赋值
	if (str_u == "triangular" || str_u == "gauss" || str_u == "trapezoid")
		mf_type_u = str_u;
	else
		std::cout << "类型为 triangular or gauss or trapezoid" << std::endl;	

	//功能：定义变量para_value，用于存储每个隶属度函数所需的参数个数。
	int para_value = 0;

	//逻辑：根据误差的隶属度函数类型，设置para_value（三角形需 3 个参数，高斯需 2 个，梯形需 4 个）。
	//说明：此处假设e、de、u的隶属度函数类型相同（否则需分别计算，但代码中未体现，可能是设计简化）。
	if (mf_type_e == "triangular")
		para_value = 3;
	else if (mf_type_e == "gauss")
		para_value = 2;
	else if (mf_type_e == "trapezoid")
		para_value = 4;

	//功能：为隶属度函数参数数组动态分配内存。
	//内存大小：N × para_value（N个模糊集合，每个集合需para_value个参数）。
	mf_para_e  = new float[N * para_value];
	mf_para_de = new float[N * para_value];
	mf_para_u  = new float[N * para_value];

	// 对参数赋值

    // 系数
	float c = 1;

	//逻辑：将外部传入的参数数组e_para、de_para、u_para乘以系数c后，分别存入类的成员参数数组中，完成参数初始化。
	for (int j = 0; j < N * para_value; j++) {
		mf_para_e[j] = e_para[j] * c;
		mf_para_de[j] = de_para[j] * c;
		mf_para_u[j] = u_para[j] * c;
	}
}

//功能：实现模糊控制的完整流程（误差计算→模糊化→规则推理→去模糊化→输出限制），返回最终控制量。
//参数：des_value（目标值）、rea_value（实际值）。
float FuzzyControl::fuzzyControlRealize(const float des_value, const float rea_value)
{
	// 定义结果
	float result = 0;
	
	// 对目标值和实际值赋值
	target = des_value;
	actual = rea_value;

	// 对e和de初始化
	//功能：计算当前误差e1
	e1 = target - actual;

	//功能：限制误差e1的范围在[-10, 10]之间，避免误差过大导致控制不稳定。
	if (e1 > 10.0)
		e1 = 10.0;
	else if (e1 < -10.0)
		e1 = -10.0;

	//功能：计算当前误差变化率de（当前误差减去上一时刻误差e0）
	de = e1 - e0;
	//功能：更新上一时刻误差e0为当前误差（供下一周期计算de使用）
	e0 = target - actual;

	//功能：用量化因子Ke和Kde分别对误差e1和误差变化率de进行量化（将实际范围映射到模糊集合的论域）
	e1 = Ke * e1;
	de = Kde * de;

	//功能：定义变量function_para，用于临时存储当前处理的隶属度函数的参数个数。
	int function_para = 0;

	//功能：定义数组存储隶属度计算结果：
	//	y_e[N]：误差e1在每个模糊集合的隶属度。
	//	y_de[N]：误差变化率de在每个模糊集合的隶属度。
	//	y_u[N]：预留的控制量隶属度数组（当前代码未使用）。
	float y_e[N] = { 0 }, y_de[N] = { 0 }, y_u[N] = { 0 }; // 计算结果值

	//功能：定义数组存储 “被激活的模糊集合索引”（隶属度不为 0 的集合）：
	//	y_e_index[5]：误差的激活集合索引（假设最多激活 5 个）。
	//	y_de_index[5]：误差变化率的激活集合索引。
	//	y_u_index[5]：预留的控制量激活集合索引（未使用）。
	int y_e_index[5] = { 0 }, y_de_index[5] = { 0 }, y_u_index[5] = { 0 }; // 保存计算时被激活函数的下标

	// 将e模糊化计算出结果
	if (mf_type_e == "triangular") {
		function_para = 3;
		int j = 0;
		// 将三角函数的参数模糊化
		for (int i = 0; i < N; i++) {
			triangularMF(mf_para_e[i * function_para], mf_para_e[i * function_para + 1], mf_para_e[i * function_para + 2], e1, y_e[i]);
			//mf_para_e[i * function_para]：第i个模糊集合的第一个参数（左顶点a）。mf_para_e是存储误差e所有模糊集合参数的数组，每个集合占function_para（3）个位置，因此第i个集合的起始索引为i*3。
			
			//std::cout << y_e[i] << std::endl;

			//逻辑目的：检查当前第i个模糊集合的隶属度y_e[i]是否不为 0。若不为 0，说明误差e1落在该集合的隶属度函数范围内（即该集合被 “激活”）。
			if (y_e[i] != 0) {
				//逻辑目的：将当前激活集合的索引i存入y_e_index的第j个位置，后续模糊推理时只需处理这些激活的集合（减少无效计算）。
				y_e_index[j] = i;
				j++;
			}
		}
	}
	else if (mf_type_e == "gauss") {
		function_para = 2;
		int j = 0;
		// 将高斯函数的参数个数定下
		for (int i = 0; i < N; i++) {
			gaussMF(mf_para_e[i * function_para], mf_para_e[i * function_para + 1], e1, y_e[i]);
			if (y_e[i] != 0) {
				y_e_index[j] = i;
				j++;
			}
		}
	}
	else if (mf_type_e == "trapezoid") {
		function_para = 4;
		int j = 0;
		// 将梯形函数的参数个数定下
		for (int i = 0; i < N; i++) {
			trapezoidMF(mf_para_e[i * function_para], mf_para_e[i * function_para + 1], mf_para_e[i * function_para + 2], mf_para_e[i * function_para + 3], e1, y_e[i]);
			// 记录被激活的参数项（减小计算量）
			if (y_e[i] != 0) {
				y_e_index[j] = i;
				j++;
			}
		}
	}
		
	// 将de模糊化计算出结果
	if (mf_type_de == "triangular") {
		function_para = 3;
		int j = 0; 
		// 将三角函数的参数模糊化
		for (int i = 0; i < N; i++) {
			triangularMF(mf_para_de[i * function_para], mf_para_de[i * function_para + 1], mf_para_de[i * function_para + 2], de, y_de[i]);
			// 记录被激活的参数项（减小计算量）
			if (y_de[i] != 0) {
				y_de_index[j] = i;
				j++;
			}
		}
	}
	else if (mf_type_de == "gauss") {
		function_para = 2;
		int j = 0;
		// 将高斯函数的参数个数定下
		for (int i = 0; i < N; i++) {
			gaussMF(mf_para_de[i * function_para], mf_para_de[i * function_para + 1], de, y_de[i]);
			// 记录被激活的参数项（减小计算量）
			if (y_de[i] != 0) {
				y_de_index[j] = i;
				j++;
			}
		}
	}
	else if (mf_type_de == "trapezoid") {
		function_para = 4;
		int j = 0;
		// 将梯形函数的参数个数定下
		for (int i = 0; i < N; i++) {
			trapezoidMF(mf_para_de[i * function_para], mf_para_de[i * function_para + 1], mf_para_de[i * function_para + 2], mf_para_de[i * function_para + 3], de, y_de[i]);
			// 记录被激活的参数项（减小计算量）
			if (y_de[i] != 0) {
				y_de_index[j] = i;
				j++;
			}
		}
	}

	// 模糊推理与去模糊化（加权平均法）
	// 使用加权平权值来计算模糊后的输出 

	//功能：定义分子（numerator）和分母（denominator），用于计算加权平均。
	float numerator = 0, denominator = 0;

	//逻辑：遍历误差和误差变化率的激活集合（假设最多 3 个激活集合，m和n范围为 0~2），计算加权平均：
	//	分子：激活集合的隶属度乘积 × 规则表中对应的控制量（mf_ruler）的累加和。
	//	分母：激活集合的隶属度乘积的累加和。
	for (int m = 0; m < 3; m++) {
		for (int n = 0; n < 3; n++) {
			numerator += y_e[y_e_index[m]] * y_de[y_de_index[n]] * mf_ruler[y_e_index[m]][y_de_index[n]]; // 分子
			denominator += y_e[y_e_index[m]] * y_de[y_de_index[n]]; // 分母
		}
	}

	//逻辑：避免分母为 0（或接近 0）导致的计算错误，若分母过小则输出 0，否则计算加权平均结果（分子 / 分母）
	if (denominator <= 1e-6)
		result = 0;
	else
		result = numerator / denominator;

	//功能：用控制量量化因子Ku对去模糊化结果进行量化（映射回实际控制量范围）。
	result = Ku * result;

	
	// 对输出进行范围限制
	//逻辑：将控制量result限制在[0, u_max]范围内（避免控制量超出执行器能力）。
	if (result >= u_max)
		result = u_max;
	else if (result <= 0)
		result = 0;
	
	//std::cout << result << std::endl;

	return result;
}
