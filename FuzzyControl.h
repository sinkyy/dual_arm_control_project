#pragma once
#include <string>
#include <cmath>
#include <iostream>

// 通用性写法
class FuzzyControl 
{
public:
	// 规则数量参数
	const static int N = 7;

private:
	// 控制参数
	float target; // 目标值
	float actual; // 实际值
	float e1; // 当前误差值
	float e0; // 上次误差值
	float de; // 误差变化率

	float e_max; // 误差最大值
	float de_max; // 误差率最大值
	float u_max; // 输出最大值

	// 量化因子
	float Ke;
	float Kde;
	float Ku;

	std::string mf_type_e;  // 误差隶属度函数类型
	std::string mf_type_de; // 误差率隶属度函数类型
	std::string mf_type_u;  // 输出隶属度函数类型

	float* mf_para_e;  // 误差隶属度函数参数（N=7的话 使用三角函数则每一条轨迹都有3个参数）
	float* mf_para_de; // 误差率隶属度函数参数
	float* mf_para_u;  // 输出隶属度函数参数

	// 模糊规则表
	float mf_ruler[N][N];

public:
	// 构造函数(默认采用三角隶属度函数)
	FuzzyControl(float max_e, float max_de, float max_u);

	// 析构函数
	~FuzzyControl();

	// 设置模糊规则
	void setRule(const float ruler[N][N]);

	// 三角隶属度函数
	void triangularMF(const float a, const float b, const float c, const float x, float &y);

	// 正态隶属度函数
	void gaussMF(const float a, const float b, const float x, float &y);

	// 梯形隶属度函数
	void trapezoidMF(const float a, const float b, const float c, const float d, const float x, float &y);

	// 设置每个输入输出的mf函数
	void setParameterMF(const std::string& str_e, const std::string& str_de, const std::string& str_u, 
						const float* e_para, const float* de_para, const float* u_para);

	// 模糊控制输出
	float fuzzyControlRealize(const float target_value, const float real_value);


};	
