#include "MatrixComputation.h"


void T1_X_T2_T3(const double T1[16], const double T2[16], double T3[16])
{
    T3[0] = T1[0] * T2[0] + T1[1] * T2[4] + T1[2] * T2[8] + T1[3] * T2[12];
    T3[1] = T1[0] * T2[1] + T1[1] * T2[5] + T1[2] * T2[9] + T1[3] * T2[13];
    T3[2] = T1[0] * T2[2] + T1[1] * T2[6] + T1[2] * T2[10] + T1[3] * T2[14];
    T3[3] = T1[0] * T2[3] + T1[1] * T2[7] + T1[2] * T2[11] + T1[3] * T2[15];

    T3[4] = T1[4] * T2[0] + T1[5] * T2[4] + T1[6] * T2[8] + T1[7] * T2[12];
    T3[5] = T1[4] * T2[1] + T1[5] * T2[5] + T1[6] * T2[9] + T1[7] * T2[13];
    T3[6] = T1[4] * T2[2] + T1[5] * T2[6] + T1[6] * T2[10] + T1[7] * T2[14];
    T3[7] = T1[4] * T2[3] + T1[5] * T2[7] + T1[6] * T2[11] + T1[7] * T2[15];

    T3[8] = T1[8] * T2[0] + T1[9] * T2[4] + T1[10] * T2[8] + T1[11] * T2[12];
    T3[9] = T1[8] * T2[1] + T1[9] * T2[5] + T1[10] * T2[9] + T1[11] * T2[13];
    T3[10] = T1[8] * T2[2] + T1[9] * T2[6] + T1[10] * T2[10] + T1[11] * T2[14];
    T3[11] = T1[8] * T2[3] + T1[9] * T2[7] + T1[10] * T2[11] + T1[11] * T2[15];

    T3[12] = T1[12] * T2[0] + T1[13] * T2[4] + T1[14] * T2[8] + T1[15] * T2[12];
    T3[13] = T1[12] * T2[1] + T1[13] * T2[5] + T1[14] * T2[9] + T1[15] * T2[13];
    T3[14] = T1[12] * T2[2] + T1[13] * T2[6] + T1[14] * T2[10] + T1[15] * T2[14];
    T3[15] = T1[12] * T2[3] + T1[13] * T2[7] + T1[14] * T2[11] + T1[15] * T2[15];

}

void T_X_T_T(const double T1[4][4], const double T2[4][4], double T3[4][4])
{
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            T3[i][j] = T1[i][0] * T2[0][j] + T1[i][1] * T2[1][j] + T1[i][2] * T2[2][j] + T1[i][3] * T2[3][j];
        }
    }
}

void transform2Pose(const double t[16], float p[6]) {
    Matrix m;

    int k = 0;
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            m.data[i][j] = t[k];
            k++;
        }
    }

    Pose pose;

    pose = Algo_Matrix2Pos(m);
    p[0] = pose.position.x;
    p[1] = pose.position.y;
    p[2] = pose.position.z;
    p[3] = pose.euler.rx;
    p[4] = pose.euler.ry;
    p[5] = pose.euler.rz;
}

void pose2Transform(const float p[6], double t[16]) {
    Pose pose;
    pose.position.x = p[0];
    pose.position.y = p[1];
    pose.position.z = p[2];

    pose.euler.rx = p[3];
    pose.euler.ry = p[4];
    pose.euler.rz = p[5];

    Matrix m;

    m = Algo_Pos2Matrix(pose);

    int k = 0;
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            t[k] = m.data[i][j];
            k++;
        }
    }
}


void eye3Matrix(double e[9])
{
   
    e[0] = 1; e[1] = 0; e[2] = 0;
    e[3] = 0; e[4] = 1; e[5] = 0;
    e[6] = 0; e[7] = 0; e[8] = 1;

}

void det3Matrix(const double R[9], double det)
{
    det = R[0] * R[4] * R[8] + R[1] * R[5] * R[6] + R[2] * R[3] * R[7]
        - R[2] * R[4] * R[6] - R[5] * R[7] * R[0] - R[8] * R[1] * R[3];
}

void inv3Matrix(const double R1[9], double R2[9])
{
    // 求行列式
    double det = 0;
    det3Matrix(R1, det);

    // 求伴随矩阵
    double  b[9] = { 0 };
    double bT[9] = { 0 };

    b[0] = R1[4] * R1[8] - R1[5] * R1[6]; b[1] = R1[5] * R1[6] - R1[3] * R1[8]; b[2] = R1[3] * R1[7] - R1[4] * R1[6];
    b[3] = R1[2] * R1[7] - R1[1] * R1[8]; b[4] = R1[0] * R1[8] - R1[2] * R1[6]; b[5] = R1[1] * R1[6] - R1[0] * R1[7];
    b[6] = R1[1] * R1[5] - R1[2] * R1[4]; b[7] = R1[2] * R1[3] - R1[0] * R1[5]; b[8] = R1[0] * R1[4] - R1[1] * R1[3];

    // 对矩阵转置
    trans3Matrix(b, bT);
    
    for (int i = 0; i < 9; i++)
    {
        R2[i] = (1.0 / det) * bT[i];
    }

}

void LU_decomposition(const double arr[6][6], double W_n[6][6]) {
    const int N = 6;

    double W[N][N], L[N][N], U[N][N], L_n[N][N], U_n[N][N];
    int i, j, k, d;
    float s;

    // 赋初值
    for (i = 0; i < N; i++) {
        for (j = 0; j < N; j++) {
            W[i][j] = (float)arr[i][j];
            L[i][j] = 0;
            U[i][j] = 0;
            L_n[i][j] = 0;
            U_n[i][j] = 0;
            W_n[i][j] = 0;
        }
    }

    for (i = 0; i < N; i++)  // L对角置1
        L[i][i] = 1.0;

    for (j = 0; j < N; j++)
        U[0][j] = W[0][j];

    for (i = 1; i < N; i++)
        L[i][0] = W[i][0] / U[0][0];

    for (i = 1; i < N; i++)
    {
        for (j = i; j < N; j++) // 求U
        {
            s = 0;
            for (k = 0; k < i; k++)
            {
                s += L[i][k] * U[k][j];
            }
            U[i][j] = W[i][j] - s;
        }

        for (d = i; d < N; d++) // 求L
        {
            s = 0;
            for (k = 0; k < i; k++)
            {
                s += L[d][k] * U[k][i];
            }
            L[d][i] = (W[d][i] - s) / U[i][i];
        }
    }

    for (j = 0; j < N; j++)  //求L的逆
    {
        for (i = j; i < N; i++)
        {
            if (i == j)
                L_n[i][j] = 1 / L[i][j];
            else if (i < j)
                L_n[i][j] = 0;
            else
            {
                s = 0.;
                for (k = j; k < i; k++)
                {
                    s += L[i][k] * L_n[k][j];
                }
                L_n[i][j] = -L_n[j][j] * s;
            }
        }
    }

    for (i = 0; i < N; i++)  //求U的逆
    {
        for (j = i; j >= 0; j--)
        {
            if (i == j)
                U_n[j][i] = 1 / U[j][i];
            else if (j > i)
                U_n[j][i] = 0;
            else
            {
                s = 0.;
                for (k = j + 1; k <= i; k++)
                {
                    s += U[j][k] * U_n[k][i];
                }
                U_n[j][i] = -1 / U[j][j] * s;
            }
        }
    }


    for (i = 0; i < N; i++)
    {
        for (j = 0; j < N; j++)
        {
            for (k = 0; k < N; k++)
            {
                W_n[i][j] += U_n[i][k] * L_n[k][j];
            }
        }
    }
}


void R1_R2_R3(const double R1[9], const double R2[9], double R3[9])
{
    for (int i = 0; i < 9; i++)
    {
        R3[i] = R1[i] + R2[i];
    }

}

void antisymmetricMatrix(const double p[3], double m[9])
{

    m[0] =     0; m[1] = -p[2]; m[2] =  p[1];
    m[3] =  p[2]; m[4] =     0; m[5] = -p[0];
    m[6] = -p[1]; m[7] =  p[0]; m[8] =     0;

}

void trans3Matrix(const double m1[9], double m2[9])
{
   
    m2[0] = m1[0]; m2[1] = m1[3]; m2[2] = m1[6];
    m2[3] = m1[1]; m2[4] = m1[4]; m2[5] = m1[7];
    m2[6] = m1[2]; m2[7] = m1[5]; m2[8] = m1[8];
 
}

void transJacMatrix(const double jac[6][7], double  trans_jac[7][6])
{
    for (int i = 0; i < 7; i++) {
        for (int j = 0; j < 6; j++) {
            trans_jac[i][j] = jac[j][i];
        }
    }
}

void R1_X_R2_R3(const double R1[9], const double R2[9], double R3[9])
{

    R3[0] = R1[0] * R2[0] + R1[1] * R2[3] + R1[2] * R2[6];
    R3[1] = R1[0] * R2[1] + R1[1] * R2[4] + R1[2] * R2[7];
    R3[2] = R1[0] * R2[2] + R1[1] * R2[5] + R1[2] * R2[8];

    R3[3] = R1[3] * R2[0] + R1[4] * R2[3] + R1[5] * R2[6];
    R3[4] = R1[3] * R2[1] + R1[4] * R2[4] + R1[5] * R2[7];
    R3[5] = R1[3] * R2[2] + R1[4] * R2[5] + R1[5] * R2[8];

    R3[6] = R1[6] * R2[0] + R1[7] * R2[3] + R1[8] * R2[6];
    R3[7] = R1[6] * R2[1] + R1[7] * R2[4] + R1[8] * R2[7];
    R3[8] = R1[6] * R2[2] + R1[7] * R2[5] + R1[8] * R2[8];

}


void graspMatrix(double g[6][12], double grisp[12][12])
{
   
    double r1[3] = { 0.08435, -0.059, 0.073 };
    double r2[3] = { 0.084, -0.145, 0.102 };
    
    double(*inv_g)[6] = new double[12][6];

    double m_r1[9] = { 0 };
    double m_r2[9] = { 0 };

    antisymmetricMatrix(r1, m_r1);
    antisymmetricMatrix(r2, m_r2);

    g[0][0] = 1; g[0][1] = 0; g[0][2] = 0; g[0][3] = 0; g[0][4] = 0; g[0][5] = 0; g[0][6] = 1; g[0][7] = 0; g[0][8] = 0; g[0][9] = 0; g[0][10] = 0; g[0][11] = 0;
    g[1][0] = 0; g[1][1] = 1; g[1][2] = 0; g[1][3] = 0; g[1][4] = 0; g[1][5] = 0; g[1][6] = 0; g[1][7] = 1; g[1][8] = 0; g[1][9] = 0; g[1][10] = 0; g[1][11] = 0;
    g[2][0] = 0; g[2][1] = 0; g[2][2] = 1; g[2][3] = 0; g[2][4] = 0; g[2][5] = 0; g[2][6] = 0; g[2][7] = 0; g[2][8] = 1; g[2][9] = 0; g[2][10] = 0; g[2][11] = 0;

    g[3][0] = m_r1[0]; g[3][1] = m_r1[1]; g[3][2] = m_r1[2]; g[3][3] = 1; g[3][4] = 0; g[3][5] = 0; g[3][6] = m_r2[0]; g[3][7] = m_r2[1]; g[3][8] = m_r2[2]; g[3][9] = 1; g[3][10] = 0; g[3][11] = 0;
    g[4][0] = m_r1[3]; g[4][1] = m_r1[4]; g[4][2] = m_r1[5]; g[4][3] = 0; g[4][4] = 1; g[4][5] = 0; g[4][6] = m_r2[3]; g[4][7] = m_r2[4]; g[4][8] = m_r2[5]; g[4][9] = 0; g[4][10] = 1; g[4][11] = 0;
    g[5][0] = m_r1[6]; g[5][1] = m_r1[7]; g[5][2] = m_r1[8]; g[5][3] = 0; g[5][4] = 0; g[5][5] = 1; g[5][6] = m_r2[6]; g[5][7] = m_r2[7]; g[5][8] = m_r2[8]; g[5][9] = 0; g[5][10] = 0; g[5][11] = 1;
    
    // 求抓握矩阵的转置
    double(*g_T)[6] = new double[12][6];

    // 6*12 转置
    for (int i = 0; i < 6; i++)
    {
        for (int j = 0; j < 12; j++)
        {
            g_T[j][i] = g[i][j];
        }

    }

    double m_r1T[9] = { 0 };
    double m_r2T[9] = { 0 };

    // 转置矩阵
    trans3Matrix(m_r1, m_r1T);
    trans3Matrix(m_r2, m_r2T);

    double m1[9] = { 0 };
    double m2[9] = { 0 };

    R1_X_R2_R3(m_r1, m_r1T, m1);
    R1_X_R2_R3(m_r2, m_r2T, m2);

    double m[9] = { 0 };
    double e[9] = { 0 };

    eye3Matrix(e);
    R1_R2_R3(m1, m2, m);

    for (int i = 0; i < 9; i++)
    {
        m[i] = m[i] * 0.5;
    }

    R1_R2_R3(m, e, m);

    // 求逆
    double inv_m[9] = { 0 };
    inv3Matrix(m, inv_m);

    // 组成S 6*6
    double(*s)[6] = new double[6][6];

    s[0][0] = 1; s[0][1] = 0; s[0][2] = 0; s[0][3] = 0; s[0][4] = 0; s[0][5] = 0;
    s[1][0] = 0; s[1][1] = 1; s[1][2] = 0; s[1][3] = 0; s[1][4] = 0; s[1][5] = 0;
    s[2][0] = 0; s[2][1] = 0; s[2][2] = 1; s[2][3] = 0; s[2][4] = 0; s[2][5] = 0;

    s[3][0] = 0; s[3][1] = 0; s[3][2] = 0; s[3][3] = inv_m[0]; s[3][4] = inv_m[1]; s[3][5] = inv_m[2];
    s[4][0] = 0; s[4][1] = 0; s[4][2] = 0; s[4][3] = inv_m[3]; s[4][4] = inv_m[4]; s[4][5] = inv_m[5];
    s[5][0] = 0; s[5][1] = 0; s[5][2] = 0; s[5][3] = inv_m[6]; s[5][4] = inv_m[7]; s[5][5] = inv_m[8];

    // 少乘了0.5（修改6.12）
    for (int i = 0; i < 6; i++)
    {
        for (int j = 0; j < 6; j++)
        {
            s[i][j] = 0.5 * s[i][j];
        }
    }

    // 12*6矩阵
    for (int i = 0; i < 12; i++)
    {
        for (int j = 0; j < 6; j++)
        {
            inv_g[i][j] = g_T[i][0] * s[0][j] + g_T[i][1] * s[1][j] + g_T[i][2] * s[2][j] + g_T[i][3] * s[3][j] + g_T[i][4] * s[4][j] + g_T[i][5] * s[5][j];
        }
    }


    for (int i = 0; i < 12; i++)
    {
        for (int j = 0; j < 12; j++)
        {
            grisp[i][j] = inv_g[i][0] * g[0][j] + inv_g[i][1] * g[1][j] + inv_g[i][2] * g[2][j] + inv_g[i][3] * g[3][j] + inv_g[i][4] * g[4][j] + inv_g[i][5] * g[5][j];
        }
    }

}

void graspMatrix_new(double g[6][12], double grisp[12][12]) {
    // 物体运动中心到末端坐标系的相对位姿
    double r1[3] = { 0.08435, -0.059, 0.073 };
    double r2[3] = { 0.084, -0.145, 0.102 };

    //double(*inv_g)[6] = new double[12][6];

    double m_r1[9] = { 0 };
    double m_r2[9] = { 0 };

    antisymmetricMatrix(r1, m_r1);
    antisymmetricMatrix(r2, m_r2);

    // 抓握矩阵
    g[0][0] = 1; g[0][1] = 0; g[0][2] = 0; g[0][3] = 0; g[0][4] = 0; g[0][5] = 0; g[0][6] = 1; g[0][7] = 0; g[0][8] = 0; g[0][9] = 0; g[0][10] = 0; g[0][11] = 0;
    g[1][0] = 0; g[1][1] = 1; g[1][2] = 0; g[1][3] = 0; g[1][4] = 0; g[1][5] = 0; g[1][6] = 0; g[1][7] = 1; g[1][8] = 0; g[1][9] = 0; g[1][10] = 0; g[1][11] = 0;
    g[2][0] = 0; g[2][1] = 0; g[2][2] = 1; g[2][3] = 0; g[2][4] = 0; g[2][5] = 0; g[2][6] = 0; g[2][7] = 0; g[2][8] = 1; g[2][9] = 0; g[2][10] = 0; g[2][11] = 0;

    g[3][0] = m_r1[0]; g[3][1] = m_r1[1]; g[3][2] = m_r1[2]; g[3][3] = 1; g[3][4] = 0; g[3][5] = 0; g[3][6] = m_r2[0]; g[3][7] = m_r2[1]; g[3][8] = m_r2[2]; g[3][9] = 1; g[3][10] = 0; g[3][11] = 0;
    g[4][0] = m_r1[3]; g[4][1] = m_r1[4]; g[4][2] = m_r1[5]; g[4][3] = 0; g[4][4] = 1; g[4][5] = 0; g[4][6] = m_r2[3]; g[4][7] = m_r2[4]; g[4][8] = m_r2[5]; g[4][9] = 0; g[4][10] = 1; g[4][11] = 0;
    g[5][0] = m_r1[6]; g[5][1] = m_r1[7]; g[5][2] = m_r1[8]; g[5][3] = 0; g[5][4] = 0; g[5][5] = 1; g[5][6] = m_r2[6]; g[5][7] = m_r2[7]; g[5][8] = m_r2[8]; g[5][9] = 0; g[5][10] = 0; g[5][11] = 1;
    
    // 求抓握矩阵的转置
    double(*g_T)[6] = new double[12][6];

    // 6*12 转置
    for (int i = 0; i < 6; i++){
        for (int j = 0; j < 12; j++)
            g_T[j][i] = g[i][j];
    }

    // 求伪逆的delta
    double delta[12][12] = { 0 };
    delta[0][0]  = 0; delta[0][1]  = 0; delta[0][2]  = 0; delta[0][3]  = 1; delta[0][4]  = 0; delta[0][5]  = 0; delta[0][6]  = 0; delta[0][7]  = 0; delta[0][8]  = 0; delta[0][9]  = 0; delta[0][10]  = 0; delta[0][11]  = 0;
    delta[1][0]  = 0; delta[1][1]  = 0; delta[1][2]  = 0; delta[1][3]  = 0; delta[1][4]  = 1; delta[1][5]  = 0; delta[1][6]  = 0; delta[1][7]  = 0; delta[1][8]  = 0; delta[1][9]  = 0; delta[1][10]  = 0; delta[1][11]  = 0;
    delta[2][0]  = 0; delta[2][1]  = 0; delta[2][2]  = 0; delta[2][3]  = 0; delta[2][4]  = 0; delta[2][5]  = 1; delta[2][6]  = 0; delta[2][7]  = 0; delta[2][8]  = 0; delta[2][9]  = 0; delta[2][10]  = 0; delta[2][11]  = 0;

    delta[3][0]  = 1; delta[3][1]  = 0; delta[3][2]  = 0; delta[3][3]  = 0; delta[3][4]  = 0; delta[3][5]  = 0; delta[3][6]  = 0; delta[3][7]  = 0; delta[3][8]  = 0; delta[3][9]  = 0; delta[3][10]  = 0; delta[3][11]  = 0;
    delta[4][0]  = 0; delta[4][1]  = 1; delta[4][2]  = 0; delta[4][3]  = 0; delta[4][4]  = 0; delta[4][5]  = 0; delta[4][6]  = 0; delta[4][7]  = 0; delta[4][8]  = 0; delta[4][9]  = 0; delta[4][10]  = 0; delta[4][11]  = 0;
    delta[5][0]  = 0; delta[5][1]  = 0; delta[5][2]  = 1; delta[5][3]  = 0; delta[5][4]  = 0; delta[5][5]  = 0; delta[5][6]  = 0; delta[5][7]  = 0; delta[5][8]  = 0; delta[5][9]  = 0; delta[5][10]  = 0; delta[5][11]  = 0;

    delta[6][0]  = 0; delta[6][1]  = 0; delta[6][2]  = 0; delta[6][3]  = 0; delta[6][4]  = 0; delta[6][5]  = 0; delta[6][6]  = 0; delta[6][7]  = 0; delta[6][8]  = 0; delta[6][9]  = 1; delta[6][10]  = 0; delta[6][11]  = 0;
    delta[7][0]  = 0; delta[7][1]  = 0; delta[7][2]  = 0; delta[7][3]  = 0; delta[7][4]  = 0; delta[7][5]  = 0; delta[7][6]  = 0; delta[7][7]  = 0; delta[7][8]  = 0; delta[7][9]  = 0; delta[7][10]  = 1; delta[7][11]  = 0;
    delta[8][0]  = 0; delta[8][1]  = 0; delta[8][2]  = 0; delta[8][3]  = 0; delta[8][4]  = 0; delta[8][5]  = 0; delta[8][6]  = 0; delta[8][7]  = 0; delta[8][8]  = 0; delta[8][9]  = 0; delta[8][10]  = 0; delta[8][11]  = 1;

    delta[9][0]  = 0; delta[9][1]  = 0; delta[9][2]  = 0; delta[9][3]  = 0; delta[9][4]  = 0; delta[9][5]  = 0; delta[9][6]  = 1; delta[9][7]  = 0; delta[9][8]  = 0; delta[9][9]  = 0; delta[9][10]  = 0; delta[9][11]  = 0;
    delta[10][0] = 0; delta[10][1] = 0; delta[10][2] = 0; delta[10][3] = 0; delta[10][4] = 0; delta[10][5] = 0; delta[10][6] = 0; delta[10][7] = 1; delta[10][8] = 0; delta[10][9] = 0; delta[10][10] = 0; delta[10][11] = 0;
    delta[11][0] = 0; delta[11][1] = 0; delta[11][2] = 0; delta[11][3] = 0; delta[11][4] = 0; delta[11][5] = 0; delta[11][6] = 0; delta[11][7] = 0; delta[11][8] = 1; delta[11][9] = 0; delta[11][10] = 0; delta[11][11] = 0;

    // g * delta
    double g1[6][12] = { 0 };
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 12; j++) {
            g1[i][j] = g[i][0] * delta[0][j] + g[i][1] * delta[1][j] + g[i][2] * delta[2][j] + g[i][3] * delta[3][j] + 
                       g[i][4] * delta[4][j] + g[i][5] * delta[5][j] + g[i][6] * delta[6][j] + g[i][7] * delta[7][j] + 
                       g[i][8] * delta[8][j] + g[i][9] * delta[9][j] * g[i][10] * delta[10][j] + g[i][11] * delta[11][j];
        }
    }

    // delta * g'
    double g2[12][6] = { 0 };
    for (int i = 0; i < 12; i++) {
        for (int j = 0; j < 6; j++) {
            g2[i][j] = delta[i][0] * g_T[0][j] + delta[i][1] * g_T[1][j] + delta[i][2] * g_T[2][j] +
                       delta[i][3] * g_T[3][j] + delta[i][4] * g_T[4][j] + delta[i][5] * g_T[5][j];
        }
    }

    // g1(g * delta) * g' 
    double g3[6][6] = { 0 };
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            g3[i][j] = g1[i][0] * g_T[0][j] + g1[i][1] * g_T[1][j] + g1[i][2] * g_T[2][j] +
                       g1[i][3] * g_T[3][j] + g1[i][4] * g_T[4][j] + g1[i][5] * g_T[5][j];
        }
    }

    // 对g3(g * delta * g')求逆
    double g4[6][6] = { 0 };
    LU_decomposition(g3, g4);

    // g2 * g4 = g5
    double inv_g[12][6] = { 0 };
    for (int i = 0; i < 12; i++) {
        for (int j = 0; j < 6; j++) {
            inv_g[i][j] = g2[i][0] * g4[0][j] + g2[i][1] * g4[1][j] + g2[i][2] * g4[2][j] +
                              g2[i][3] * g4[3][j] + g2[i][4] * g4[4][j] + g2[i][5] * g4[5][j];
        }
    }

    for (int i = 0; i < 12; i++)
    {
        for (int j = 0; j < 12; j++)
        {
            grisp[i][j] = inv_g[i][0] * g[0][j] + inv_g[i][1] * g[1][j] + inv_g[i][2] * g[2][j] + inv_g[i][3] * g[3][j] + inv_g[i][4] * g[4][j] + inv_g[i][5] * g[5][j];
        }
    }


}

void graspMatrix_result(double g[6][12], double inv_g[12][6], double grisp[12][12], double v[12][6]) {

    
    g[0][0] =     1; g[0][1] =      0; g[0][2] =       0; g[0][3] = 0; g[0][4] = 0; g[0][5] = 0; g[0][6] =     1; g[0][7] =      0; g[0][8] =      0; g[0][9] = 0; g[0][10] = 0; g[0][11] = 0;
    g[1][0] =     0; g[1][1] =      1; g[1][2] =       0; g[1][3] = 0; g[1][4] = 0; g[1][5] = 0; g[1][6] =     0; g[1][7] =      1; g[1][8] =      0; g[1][9] = 0; g[1][10] = 0; g[1][11] = 0;
    g[2][0] =     0; g[2][1] =      0; g[2][2] =       1; g[2][3] = 0; g[2][4] = 0; g[2][5] = 0; g[2][6] =     0; g[2][7] =      0; g[2][8] =      1; g[2][9] = 0; g[2][10] = 0; g[2][11] = 0;
    g[3][0] =     0; g[3][1] = -0.073; g[3][2] = -0.0590; g[3][3] = 1; g[3][4] = 0; g[3][5] = 0; g[3][6] =     0; g[3][7] = -0.102; g[3][8] = -0.145; g[3][9] = 1; g[3][10] = 0; g[3][11] = 0;
    g[4][0] = 0.073; g[4][1] =      0; g[4][2] = -0.0843; g[4][3] = 0; g[4][4] = 1; g[4][5] = 0; g[4][6] = 0.102; g[4][7] =      0; g[4][8] =  0.084; g[4][9] = 0; g[4][10] = 1; g[4][11] = 0;
    g[5][0] = 0.059; g[5][1] = 0.0843; g[5][2] =       0; g[5][3] = 0; g[5][4] = 0; g[5][5] = 1; g[5][6] = 0.145; g[5][7] = -0.084; g[5][8] =      0; g[5][9] = 0; g[5][10] = 0; g[5][11] = 1;
    

    inv_g[0][0]  =     0.5; inv_g[0][1]  =        0; inv_g[0][2]  =       0; inv_g[0][3]  =   0; inv_g[0][4]  =   0; inv_g[0][5]  =   0;
    inv_g[1][0]  =       0; inv_g[1][1]  =      0.5; inv_g[1][2]  =       0; inv_g[1][3]  =   0; inv_g[1][4]  =   0; inv_g[1][5]  =   0;
    inv_g[2][0]  =       0; inv_g[2][1]  =        0; inv_g[2][2]  =     0.5; inv_g[2][3]  =   0; inv_g[2][4]  =   0; inv_g[2][5]  =   0;
    inv_g[3][0]  =       0; inv_g[3][1]  =   0.0365; inv_g[3][2]  =  0.0295; inv_g[3][3]  = 0.5; inv_g[3][4]  =   0; inv_g[3][5]  =   0;
    inv_g[4][0]  = -0.0365; inv_g[4][1]  =        0; inv_g[4][2]  = 0.04217; inv_g[4][3]  =   0; inv_g[4][4]  = 0.5; inv_g[4][5]  =   0;
    inv_g[5][0]  = -0.0295; inv_g[5][1]  = -0.04217; inv_g[5][2]  =       0; inv_g[5][3]  =   0; inv_g[5][4]  =   0; inv_g[5][5]  = 0.5;
    inv_g[6][0]  =     0.5; inv_g[6][1]  =        0; inv_g[6][2]  =       0; inv_g[0][3]  =   0; inv_g[6][4]  =   0; inv_g[6][5]  =   0;
    inv_g[7][0]  =       0; inv_g[7][1]  =      0.5; inv_g[7][2]  =       0; inv_g[1][3]  =   0; inv_g[7][4]  =   0; inv_g[7][5]  =   0;
    inv_g[8][0]  =       0; inv_g[8][1]  =        0; inv_g[8][2]  =     0.5; inv_g[2][3]  =   0; inv_g[8][4]  =   0; inv_g[8][5]  =   0;
    inv_g[9][0]  =       0; inv_g[9][1]  =    0.051; inv_g[9][2]  =  0.0725; inv_g[9][3]  = 0.5; inv_g[9][4]  =   0; inv_g[9][5]  =   0;
    inv_g[10][0] =  -0.051; inv_g[10][1] =        0; inv_g[10][2] =  -0.042; inv_g[10][3] =   0; inv_g[10][4] = 0.5; inv_g[10][5] =   0;
    inv_g[11][0] = -0.0725; inv_g[11][1] =    0.042; inv_g[11][2] =       0; inv_g[11][3] =   0; inv_g[11][4] =   0; inv_g[11][5] = 0.5;


    grisp[0][0]  =     0.5; grisp[0][1]  =      0; grisp[0][2]  =       0; grisp[0][3]  =   0; grisp[0][4]  =   0; grisp[0][5]  =   0; grisp[0][6]  =    0.5; grisp[0][7]  =       0; grisp[0][8]  =       0; grisp[0][9]  =   0; grisp[0][10]  =   0; grisp[0][11]  =   0;
    grisp[1][0]  =       0; grisp[1][1]  =    0.5; grisp[1][2]  =       0; grisp[1][3]  =   0; grisp[1][4]  =   0; grisp[1][5]  =   0; grisp[1][6]  =      0; grisp[1][7]  =     0.5; grisp[1][8]  =       0; grisp[1][9]  =   0; grisp[1][10]  =   0; grisp[1][11]  =   0;
    grisp[2][0]  =       0; grisp[2][1]  =      0; grisp[2][2]  =     0.5; grisp[2][3]  =   0; grisp[2][4]  =   0; grisp[2][5]  =   0; grisp[2][6]  =      0; grisp[2][7]  =       0; grisp[2][8]  =     0.5; grisp[2][9]  =   0; grisp[2][10]  =   0; grisp[2][11]  =   0;
    grisp[3][0]  =       0; grisp[3][1]  =      0; grisp[3][2]  =       0; grisp[3][3]  = 0.5; grisp[3][4]  =   0; grisp[3][5]  =   0; grisp[3][6]  =      0; grisp[3][7]  = -0.0145; grisp[3][8]  = -0.0430; grisp[3][9]  = 0.5; grisp[3][10]  =   0; grisp[3][11]  =   0;
    grisp[4][0]  =       0; grisp[4][1]  =      0; grisp[4][2]  =       0; grisp[4][3]  =   0; grisp[4][4]  = 0.5; grisp[4][5]  =   0; grisp[4][6]  = 0.0145; grisp[4][7]  =       0; grisp[4][8]  =  0.0842; grisp[4][9]  =   0; grisp[4][10]  = 0.5; grisp[4][11]  =   0;
    grisp[5][0]  =       0; grisp[5][1]  =      0; grisp[5][2]  =       0; grisp[5][3]  =   0; grisp[5][4]  =   0; grisp[5][5]  = 0.5; grisp[5][6]  = 0.0430; grisp[5][7]  = -0.0842; grisp[5][8]  =       0; grisp[5][9]  =   0; grisp[5][10]  =   0; grisp[5][11]  = 0.5;
    grisp[6][0]  =     0.5; grisp[6][1]  =      0; grisp[6][2]  =       0; grisp[6][3]  =   0; grisp[6][4]  =   0; grisp[6][5]  =   0; grisp[6][6]  =    0.5; grisp[6][7]  =       0; grisp[6][8]  =       0; grisp[6][9]  =   0; grisp[6][10]  =   0; grisp[6][11]  =   0;
    grisp[7][0]  =       0; grisp[7][1]  =    0.5; grisp[7][2]  =       0; grisp[7][3]  =   0; grisp[7][4]  =   0; grisp[7][5]  =   0; grisp[7][6]  =      0; grisp[7][7]  =  0.5000; grisp[7][8]  =       0; grisp[7][9]  =   0; grisp[7][10]  =   0; grisp[7][11]  =   0;
    grisp[8][0]  =       0; grisp[8][1]  =      0; grisp[8][2]  =     0.5; grisp[8][3]  =   0; grisp[8][4]  =   0; grisp[8][5]  =   0; grisp[8][6]  =      0; grisp[8][7]  =       0; grisp[8][8]  =     0.5; grisp[8][9]  =   0; grisp[8][10]  =   0; grisp[8][11]  =   0;
    grisp[9][0]  =       0; grisp[9][1]  = 0.0145; grisp[9][2]  =  0.0430; grisp[9][3]  = 0.5; grisp[9][4]  =   0; grisp[9][5]  =   0; grisp[9][6]  =      0; grisp[9][7]  =       0; grisp[9][8]  =       0; grisp[9][9]  = 0.5; grisp[9][10]  =   0; grisp[9][11]  =   0;
    grisp[10][0] = -0.0145; grisp[10][1] =      0; grisp[10][2] = -0.0842; grisp[10][3] =   0; grisp[10][4] = 0.5; grisp[10][5] =   0; grisp[10][6] =      0; grisp[10][7] =       0; grisp[10][8] =       0; grisp[10][9] =   0; grisp[10][10] = 0.5; grisp[10][11] =   0;
    grisp[11][0] = -0.0403; grisp[11][1] = 0.0842; grisp[11][2] =       0; grisp[11][3] =   0; grisp[11][4] =   0; grisp[11][5] = 0.5; grisp[11][6] =      0; grisp[11][7] =       0; grisp[11][8] =       0; grisp[11][9] =   0; grisp[11][10] =   0; grisp[11][11] = 0.5;


    v[0][0]  =      1; v[0][1]  =        0; v[0][2]  =       0; v[0][3]  =  0; v[0][4]  =  0; v[0][5]  =  0;
    v[1][0]  =      0; v[1][1]  =        1; v[1][2]  =       0; v[1][3]  =  0; v[1][4]  =  0; v[1][5]  =  0;
    v[2][0]  =      0; v[2][1]  =        0; v[2][2]  =       1; v[2][3]  =  0; v[2][4]  =  0; v[2][5]  =  0;
    v[3][0]  =      0; v[3][1]  =    0.073; v[3][2]  =   0.059; v[3][3]  =  1; v[3][4]  =  0; v[3][5]  =  0;
    v[4][0]  = -0.073; v[4][1]  =        0; v[4][2]  = 0.08435; v[4][3]  =  0; v[4][4]  =  1; v[4][5]  =  0;
    v[5][0]  = -0.059; v[5][1]  = -0.08435; v[5][2]  =       0; v[5][3]  =  0; v[5][4]  =  0; v[5][5]  =  1;
    v[6][0]  =     -1; v[6][1]  =        0; v[6][2]  =       0; v[0][3]  =  0; v[6][4]  =  0; v[6][5]  =  0;
    v[7][0]  =      0; v[7][1]  =       -1; v[7][2]  =       0; v[1][3]  =  0; v[7][4]  =  0; v[7][5]  =  0;
    v[8][0]  =      0; v[8][1]  =        0; v[8][2]  =      -1; v[2][3]  =  0; v[8][4]  =  0; v[8][5]  =  0;
    v[9][0]  =      0; v[9][1]  =   -0.102; v[9][2]  =  -0.145; v[9][3]  = -1; v[9][4]  =  0; v[9][5]  =  0;
    v[10][0] = -0.102; v[10][1] =        0; v[10][2] =   0.084; v[10][3] =  0; v[10][4] = -1; v[10][5] =  0;
    v[11][0] = -0.145; v[11][1] =   -0.084; v[11][2] =       0; v[11][3] =  0; v[11][4] =  0; v[11][5] = -1;

}

void crossProduct(const double v1[3], const double v2[3], double v3[3])
{
    v3[0] = v1[1] * v2[2] - v1[2] * v2[1];
    v3[1] = v1[2] * v2[0] - v1[0] * v2[2];
    v3[2] = v1[0] * v2[1] - v1[1] * v2[0];
}

double pointProduct(const double v1[3], const double v2[3])
{
    double result = 0;
    
    result = v1[0] * v2[0] + v1[1] * v2[1] + v1[2] * v2[2];

    return result;
}

void jacToolTransWorld(const double tool_jac[6][7], const double r[3][3], double jac[6][7])
{
    double temp[6][6] = { 0 };
    
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            temp[i][j] = r[i][j];
            temp[i + 3][j + 3] = r[i][j];
        }
    }

    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 7; j++) {
            jac[i][j] = temp[i][0] * tool_jac[0][j] + temp[i][1] * tool_jac[1][j] + temp[i][2] * tool_jac[2][j] +
                        temp[i][3] * tool_jac[3][j] + temp[i][4] * tool_jac[4][j] + temp[i][5] * tool_jac[5][j];
        }
    }
}

void getInvJacobian(const double jac[6][7], double inv_jac[7][6]) 
{
    // 计算转置雅可比矩阵
    double trans_jac[7][6] = { 0 };

    transJacMatrix(jac, trans_jac);

    // 计算 j * j_T
    double temp[6][6] = { 0 };
    
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            temp[i][j] = jac[i][0] * trans_jac[0][j] + jac[i][1] * trans_jac[1][j] + jac[i][2] * trans_jac[2][j] +
                jac[i][3] * trans_jac[3][j] + jac[i][4] * trans_jac[4][j] + jac[i][5] * trans_jac[5][j] + jac[i][6] * trans_jac[6][j];
        }

    }

    // 计算 （j * j_T）_-1
    double inv_temp[6][6] = { 0 };

    LU_decomposition(temp, inv_temp);

    // 计算j_+
    for (int i = 0; i < 7; i++) {
        for (int j = 0; j < 6; j++) {
            inv_jac[i][j] = trans_jac[i][0] * inv_temp[0][j] + trans_jac[i][1] * inv_temp[1][j] + trans_jac[i][2] * inv_temp[2][j] +
                trans_jac[i][3] * inv_temp[3][j] + trans_jac[i][4] * inv_temp[4][j] + trans_jac[i][5] * inv_temp[5][j];
        }
    }
}

void getDotJoint(const double inv_jac[7][6], const float dx[6], float dq[7])
{
    for (int i = 0; i < 7; i++) {
        dq[i] = inv_jac[i][0] * dx[0] + inv_jac[i][1] * dx[1] + inv_jac[i][2] * dx[2] +
            inv_jac[i][3] * dx[3] + inv_jac[i][4] * dx[4] + inv_jac[i][5] * dx[5];
    }
}