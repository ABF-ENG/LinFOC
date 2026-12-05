#ifndef FOC_math_h
#define FOC_math_h

#include <math.h>

#define FOC_Pai        3.14159265358979f
#define FOC_2Pai       6.28318530717959f
#define FOC_SQRT3     1.73205080756888f     //根号3
#define FOC_1_SQRT3   0.57735026918963f   /* 1/√3 */

typedef struct { float a, b, c; }          abc_t;        /* 初始三相静止 */
typedef struct { float alpha, beta; }      alphabeta_t;  /* 降维两相静止 */
typedef struct { float d, q; }             qd_t;         /* 帕克两相旋转 */

float FOC_NormalizeAngle(float theta);
alphabeta_t FOC_Clarke(abc_t in);
abc_t FOC_Rev_Clarke(alphabeta_t in);
qd_t FOC_Park(alphabeta_t in, float theta_e);
alphabeta_t FOC_Rev_Park(qd_t in,float theta_e);               
float FOC_Math_SelfTest(void);
	
#endif