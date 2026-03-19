#pragma once
#include <iostream>
#include <vector>
#include <math.h>


#include "rm_base.h"

// 两个4*4矩阵相乘
void T1_X_T2_T3(const double T1[16], const double T2[16], double T3[16]);

void T_X_T_T(const double T1[4][4], const double T2[4][4], double T3[4][4]);


void R1_X_R2_R3(const double R1[9], const double R2[9], double R3[9]);


// 矩阵转欧拉角
void transform2Pose(const double t[16], float p[6]);

void pose2Transform(const float p[6], double t[16]);


// 反对称矩阵
void antisymmetricMatrix(const double p[3], double m[9]);

// 转置矩阵
void trans3Matrix(const double m1[9], double m2[9]);

// 单位矩阵3*3
void eye3Matrix(double e[9]);

// 3*3矩阵的行列式
void det3Matrix(const double R[9], double det);

// 求逆
void inv3Matrix(const double R1[9], double R2[9]);

// 利用LU方式求逆； 根据所需修改矩阵参数
void LU_decomposition(const double arr[6][6], double W_n[6][6]);

// 矩阵相加
void R1_R2_R3(const double R1[9], const double R2[9], double R3[9]);

// 抓握矩阵
// g : 抓握矩阵
// grisp : g * inv_g 
void graspMatrix(double g[6][12], double grisp[12][12]);

// 求逆修改其他没变
// g : 抓握矩阵
// grisp : g * inv_g 
void graspMatrix_new(double g[6][12], double grisp[12][12]);

void graspMatrix_result(double g[6][12], double inv_g[12][6], double grisp[12][12], double v[12][6]);

// 向量叉乘
void crossProduct(const double v1[3], const double v2[3], double v3[3]);

// 向量点乘
double pointProduct(const double v1[3], const double v2[3]);

/************************ 雅可比矩阵求解 **************************/

// 工具雅可比矩阵转化为基座标雅可比矩阵
void jacToolTransWorld(const double tool_jac[6][7], const double r[3][3], double jac[6][7]);

// 雅可比矩阵转置
void transJacMatrix(const double jac[6][7], double  trans_jac[7][6]);

// 获取雅可比伪逆矩阵
// 公式：j_+ = j_T * (j * j_T)_-1
void getInvJacobian(const double jac[6][7], double inv_jac[7][6]);

void getDotJoint(const double inv_jac[7][6], const float dx[6], float dq[7]);