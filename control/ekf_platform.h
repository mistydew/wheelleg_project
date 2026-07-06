#ifndef EKF_PLATFORM_H
#define EKF_PLATFORM_H

#include "arm_math.h"
#include "zf_common_typedef.h"

#include <math.h>

#define mat arm_matrix_instance_f32
#define Matrix_Init arm_mat_init_f32
#define Matrix_Add arm_mat_add_f32
#define Matrix_Subtract arm_mat_sub_f32
#define Matrix_Multiply arm_mat_mult_f32
#define Matrix_Transpose arm_mat_trans_f32
#define Matrix_Inverse arm_mat_inverse_f32

#define arm_cos_f32 cosf

#endif
