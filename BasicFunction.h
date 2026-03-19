#pragma once
#include <iostream>
#include <stdio.h>
#include <Windows.h>

// 导入期望矩阵T
int getDesiredTransformTxt(const char* strFilePath, double(*t)[16]);

// 导入力
int getDesiredForceTxt(const char* strFilePath, float(*f)[6]);

// 保存双臂数据

// 0: 左臂期望   1: 左臂实际
// 2: 右臂期望   3: 右臂实际
// 4: 物体期望   5: 物体实际
int SavePoseTxt(const int b_pose, const float(*p)[6], const int n);

// 0: 左臂实际       1: 右臂实际
// 2: 左臂内力       3: 右臂内力
// 4: 左臂期望外力   5: 左臂实际外力
// 6: 右臂期望外力   7: 右臂实际外力
int SaveForceTxt(const int b_force, const float(*p)[6], const int n);

int saveDataTxt(const float(*data)[6], const char* strFilePath, const int n);


