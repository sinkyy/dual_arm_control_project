#include "BasicFunction.h"


int getDesiredTransformTxt(const char* strFilePath, double(*t)[16])
{
	FILE* pFile = NULL;
	fopen_s(&pFile, strFilePath, "rt");

	if (!pFile)
	{
		return -1;
	}

	int num_points = 0;

	while (!feof(pFile))
	{
		char strLine[1024] = "";
		fgets(strLine, 1024, pFile);

		// 取地址 （存入的为地址）
		int n = sscanf_s(strLine, "%lf%lf%lf%lf%lf%lf%lf%lf%lf%lf%lf%lf%lf%lf%lf%lf",
			&t[num_points][0], &t[num_points][1], &t[num_points][2], &t[num_points][3],
			&t[num_points][4], &t[num_points][5], &t[num_points][6], &t[num_points][7],
			&t[num_points][8], &t[num_points][9], &t[num_points][10], &t[num_points][11],
			&t[num_points][12], &t[num_points][13], &t[num_points][14], &t[num_points][15]);

		//int n = sscanf_s(strLine, "%lf%lf%lf%lf%lf%lf%lf%lf%lf%lf%lf%lf%lf%lf%lf%lf",
		//	&t[num_points][0], &t[num_points][4], &t[num_points][8], &t[num_points][12],
		//	&t[num_points][1], &t[num_points][5], &t[num_points][9], &t[num_points][13],
		//	&t[num_points][2], &t[num_points][6], &t[num_points][10], &t[num_points][14],
		//	&t[num_points][3], &t[num_points][7], &t[num_points][11], &t[num_points][15]);

		if (n == 16)
		{
			num_points++;
		}
	}

	fclose(pFile);

	return num_points;
}

int getDesiredForceTxt(const char* strFilePath, float(*f)[6])
{
	FILE* pFile_force = NULL;
	fopen_s(&pFile_force, strFilePath, "rt");

	if (!pFile_force)
	{
		return -1;
	}

	int num_points = 0;

	while (!feof(pFile_force))
	{
		char strLine[1024] = "";
		fgets(strLine, 1024, pFile_force);

		// 取地址 （存入的为地址）
		int n = sscanf_s(strLine, "%f%f%f%f%f%f", &f[num_points][0], &f[num_points][1], &f[num_points][2], &f[num_points][3], &f[num_points][4], &f[num_points][5]);

		if (n == 6)
		{
			num_points++;
		}
	}

	fclose(pFile_force);

	return num_points;
}

int SavePoseTxt(const int b_pose, const float(*p)[6], const int n){
	SYSTEMTIME sys_time;

	GetLocalTime(&sys_time);

	char strFilePath[MAX_PATH];
	char strTime[50];
	char strFilePathDir[MAX_PATH];

	sprintf_s(strTime, sizeof(strTime), "%04d%02d%02d_%02d%02d", sys_time.wYear, sys_time.wMonth, sys_time.wDay, sys_time.wHour, sys_time.wMinute);
	sprintf_s(strFilePathDir, sizeof(strFilePathDir), "A:\\dualarmcontrol\\control\\RobotControl\\RobotControl\\data\\Pose\\%s", strTime);
	CreateDirectoryA(strFilePathDir, NULL);

	if (b_pose == 0)
		sprintf_s(strFilePath, "%s\\%s", strFilePathDir, "LeftDesriedPose.txt");
	else if (b_pose == 1)
		sprintf_s(strFilePath, "%s\\%s", strFilePathDir, "LeftRealPose.txt");
	else if (b_pose == 2)
		sprintf_s(strFilePath, "%s\\%s", strFilePathDir, "RightDesriedPose.txt");
	else if (b_pose == 3)
		sprintf_s(strFilePath, "%s\\%s", strFilePathDir, "RightRealPose.txt");
	else if (b_pose == 4)
		sprintf_s(strFilePath, "%s\\%s", strFilePathDir, "ObjcetDesriedPose.txt");
	else
		sprintf_s(strFilePath, "%s\\%s", strFilePathDir, "ObjectRealPose.txt");

	FILE* pFile = NULL;
	fopen_s(&pFile, strFilePath, "wt");

	if (!pFile)
		return -1;

	if (!p){
		fclose(pFile);
		return 0;
	}

	for (int i = 0; i < n; i++)
		fprintf_s(pFile, "%15.6f%15.6f%15.6f%15.6f%15.6f%15.6f\n", p[i][0], p[i][1], p[i][2], p[i][3], p[i][4], p[i][5]);

	fclose(pFile);
	return n;
}


int SaveForceTxt(const int b_force, const float(*f)[6], const int n){
	SYSTEMTIME sys_time;

	GetLocalTime(&sys_time);

	char strFilePath[MAX_PATH];
	char strTime[50];
	char strFilePathDir[MAX_PATH];

	sprintf_s(strTime, sizeof(strTime), "%04d%02d%02d_%02d%02d", sys_time.wYear, sys_time.wMonth, sys_time.wDay, sys_time.wHour, sys_time.wMinute);
	sprintf_s(strFilePathDir, sizeof(strFilePathDir), "A:\\dualarmcontrol\\control\\RobotControl\\RobotControl\\data\\Force\\%s", strTime);
	CreateDirectoryA(strFilePathDir, NULL);

	if (b_force == 0)
		sprintf_s(strFilePath,  "%s\\%s", strFilePathDir, "LeftRealForce.txt");
	else if (b_force == 1)
		sprintf_s(strFilePath, "%s\\%s", strFilePathDir, "RightRealForce.txt");
	else if (b_force == 2)
		sprintf_s(strFilePath, "%s\\%s", strFilePathDir, "LeftIntForce.txt");
	else if (b_force == 3)
		sprintf_s(strFilePath, "%s\\%s", strFilePathDir, "RightIntForce.txt");
	else if (b_force == 4)
		sprintf_s(strFilePath, "%s\\%s", strFilePathDir, "LeftDesriedExtForce.txt");
	else if (b_force == 5)
		sprintf_s(strFilePath, "%s\\%s", strFilePathDir, "LeftRealExtForce.txt");
	else if (b_force == 6)
		sprintf_s(strFilePath, "%s\\%s", strFilePathDir, "RightDesriedExtForce.txt");
	else
		sprintf_s(strFilePath, "%s\\%s", strFilePathDir, "RightRealExtForce.txt");
	FILE* pFile = NULL;
	fopen_s(&pFile, strFilePath, "wt");

	if (!pFile)
		return -1;

	if (!f){
		fclose(pFile);
		return 0;
	}

	for (int i = 0; i < n; i++)
		fprintf_s(pFile, "%15.6f%15.6f%15.6f%15.6f%15.6f%15.6f\n", f[i][0], f[i][1], f[i][2], f[i][3], f[i][4], f[i][5]);

	fclose(pFile);
	return n;
}


int saveDataTxt(const float(*data)[6], const char* strFilePath, const int n)
{

	FILE* pFile = NULL;

	fopen_s(&pFile, strFilePath, "wt");

	if (!pFile)
		return -1;

	if (!data) {
		fclose(pFile);
		return -2;
	}

	for (int i = 0; i < n; i++)
		fprintf(pFile, "%15.6f%15.6f%15.6f%15.6f%15.6f%15.6f\n", data[i][0], data[i][1], data[i][2], data[i][3], data[i][4], data[i][5]);

	fclose(pFile);
	return n;
}