#include "FOC_math.h"

//三角函数
float FOC_Sin(float theta) 
{ return sinf(theta); }
float FOC_Cos(float theta) 
{ return cosf(theta); }

//角度归一到0~2pai
float FOC_NormalizeAngle(float theta)
{
	while (theta >= FOC_2Pai)
	{
		theta -= FOC_2Pai;
	}
	while (theta < 0.0f)
	{
		theta += FOC_2Pai;
	}
	return theta;
}

//克拉克变换等幅值形式
alphabeta_t FOC_Clarke(abc_t in)
{
	alphabeta_t out;
	out.alpha=(2.0f/3.0f)*(in.a-0.5f*in.b-0.5f*in.c );
	out.beta=(in.b-in.c)*FOC_1_SQRT3;
	return out;
}

//克拉克变换等幅值形式逆变换
abc_t FOC_Rev_Clarke(alphabeta_t in)
{
	abc_t out;
	out.a=in.alpha;
	out.b=(FOC_SQRT3*in.beta-in.alpha)/2.0f;
	out.c=(in.alpha+FOC_SQRT3*in.beta)/(-2.0f);
	return out;
}

//帕克变换
qd_t FOC_Park(alphabeta_t in, float theta_e)
{
	qd_t out;
	out.d=in.alpha*FOC_Cos(theta_e)+in.beta*FOC_Sin(theta_e);
	out.q =in.beta*FOC_Cos(theta_e)-in.alpha*FOC_Sin(theta_e);
	return out;
}

//帕克逆变换
alphabeta_t FOC_Rev_Park(qd_t in,float theta_e)
{
	alphabeta_t out;
	out.alpha=in.d*FOC_Cos(theta_e)-in.q*FOC_Sin(theta_e);
	out.beta=in.d*FOC_Sin(theta_e)+in.q*FOC_Cos(theta_e);
	return out;
}


//自检ref(dq) ──> (αβ) ──> (abc) ──> (αβ) ──>back (αβ)                 
float FOC_Math_SelfTest(void)
{
    int   i;
    float err = 0.0f;
    float e1, e2, th;
    qd_t  ref;
    qd_t  back;
    abc_t abc;

	//自己取非0验证
    ref.d = 0.3f;
    ref.q = 1.0f;

    for (i = 0; i < 8; i++) {
        th   = FOC_2Pai * (float)i / 8.0f;
        abc  = FOC_Rev_Clarke(FOC_Rev_Park(ref, th));
        back = FOC_Park(FOC_Clarke(abc), th);

        e1 = fabsf(back.d - ref.d);
        e2 = fabsf(back.q - ref.q);
        if (e1 > err) { err = e1; }
        if (e2 > err) { err = e2; }
    }
    return err;
}
