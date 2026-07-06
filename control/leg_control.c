#include "leg_control.h"

#include "control_config.h"
#include "control_menu.h"
#include "servo_adapter.h"

#include <math.h>

#define LEG_L1                         (60.0f)
#define LEG_L2                         (100.0f)
#define LEG_L3                         (100.0f)
#define LEG_L4                         (60.0f)
#define LEG_L5                         (37.0f)
#define LEG_PI                         (3.14159265358979323846f)
#define LEG_TWO_PI                     (6.28318530717958647692f)
#define LEG_TWO_PI_OLD_APPROX          (6.28f)
#define LEG_IK_EPSILON                 (1.0e-6f)

#define LEG_SERVO_PWM1_ID              (0u)
#define LEG_SERVO_PWM2_ID              (1u)
#define LEG_SERVO_PWM3_ID              (2u)
#define LEG_SERVO_PWM4_ID              (3u)

LegIKParam_t IKParam;

static LegRuntime_t leg_runtime;
static float leg_servo_current[SERVO_COUNT];
static uint8 leg_servo_pwm_initialized = 0;

static float leg_limit_float(float value, float low, float high)
{
    if(value < low)
    {
        return low;
    }
    if(value > high)
    {
        return high;
    }
    return value;
}

static float leg_positive_or_default(float value, float default_value)
{
    if(isfinite(value) && (value > 0.0f))
    {
        return value;
    }

    return default_value;
}

static float leg_step_toward(float current, float target)
{
    float step = LEG_SERVO_STEP_DEG;
    float delta;

    if(!isfinite(current))
    {
        current = LEG_SERVO_START_ANGLE_DEG;
    }
    if(!isfinite(target))
    {
        return current;
    }
    if(step <= 0.0f)
    {
        return target;
    }

    delta = target - current;
    if(delta > step)
    {
        return current + step;
    }
    if(delta < -step)
    {
        return current - step;
    }

    return target;
}

static void leg_reset_servo_current(void)
{
    for(uint8 i = 0u; i < SERVO_COUNT; i++)
    {
        leg_servo_current[i] = LEG_SERVO_START_ANGLE_DEG;
    }
}

static void leg_set_servo_angle_smooth(uint8 id, float target_angle)
{
    if(id >= SERVO_COUNT)
    {
        return;
    }

    leg_servo_current[id] = leg_step_toward(leg_servo_current[id], target_angle);
    servo_set_angle(id, leg_servo_current[id]);
}

static void leg_set_servo_angle_smooth_limited(uint8 id,
                                               float target_angle,
                                               float min_angle,
                                               float max_angle)
{
    if(min_angle > max_angle)
    {
        float temp = min_angle;
        min_angle = max_angle;
        max_angle = temp;
    }

    target_angle = leg_limit_float(target_angle, min_angle, max_angle);
    leg_set_servo_angle_smooth(id, target_angle);
}

static void leg_reset_roll_pid(void)
{
    leg_runtime.roll_error = 0.0f;
    leg_runtime.roll_integral = 0.0f;
    leg_runtime.roll_p = 0.0f;
    leg_runtime.roll_i = 0.0f;
    leg_runtime.roll_d = 0.0f;
    leg_runtime.roll_out = 0.0f;
}

static float leg_update_roll_pid(const LegControlState_t *input)
{
    if((0 == input) ||
       !input->balance_enable ||
       (input->bridge <= LEG_ROLL_PID_BRIDGE_MIN) ||
       !isfinite(input->rollAngle) ||
       !isfinite(input->rollGyroX))
    {
        float external_output = 0.0f;

        leg_reset_roll_pid();
        if((0 != input) && isfinite(input->rollCompensateOutput))
        {
            external_output = input->rollCompensateOutput;
        }
        return external_output;
    }

    leg_runtime.roll_error = LEG_ROLL_EXPECT_DEG - input->rollAngle;
    leg_runtime.roll_integral += leg_runtime.roll_error * LEG_ROLL_PID_DT_SEC;
    leg_runtime.roll_integral = leg_limit_float(leg_runtime.roll_integral,
                                                -LEG_ROLL_INTEGRAL_LIMIT,
                                                LEG_ROLL_INTEGRAL_LIMIT);
    leg_runtime.roll_p = LEG_ROLL_KP * leg_runtime.roll_error;
    leg_runtime.roll_i = LEG_ROLL_KI * leg_runtime.roll_integral;
    leg_runtime.roll_d = LEG_ROLL_KD * (0.0f - input->rollGyroX);
    leg_runtime.roll_out = leg_limit_float(leg_runtime.roll_p +
                                           leg_runtime.roll_i +
                                           leg_runtime.roll_d,
                                           -LEG_ROLL_OUTPUT_LIMIT,
                                           LEG_ROLL_OUTPUT_LIMIT);
    return leg_runtime.roll_out;
}

static uint8 leg_solve_one_side(float x,
                                float y,
                                float *alpha,
                                float *beta)
{
    float alpha1;
    float alpha2;
    float beta1;
    float beta2;
    float alpha_den;
    float beta_den;
    float alpha_sqrt_arg;
    float beta_sqrt_arg;
    float alpha_sqrt;
    float beta_sqrt;
    float a = 2.0f * x * LEG_L1;
    float b = 2.0f * y * LEG_L1;
    float c = (x * x) + (y * y) + (LEG_L1 * LEG_L1) - (LEG_L2 * LEG_L2);
    float d = 2.0f * LEG_L4 * (x - LEG_L5);
    float e = 2.0f * LEG_L4 * y;
    float f = ((x - LEG_L5) * (x - LEG_L5)) +
              (LEG_L4 * LEG_L4) +
              (y * y) -
              (LEG_L3 * LEG_L3);

    if((0 == alpha) || (0 == beta) || !isfinite(x) || !isfinite(y))
    {
        return 0;
    }

    alpha_den = a + c;
    beta_den = d + f;
    alpha_sqrt_arg = (a * a) + (b * b) - (c * c);
    beta_sqrt_arg = (d * d) + (e * e) - (f * f);

    if((fabsf(alpha_den) < LEG_IK_EPSILON) ||
       (fabsf(beta_den) < LEG_IK_EPSILON) ||
       (alpha_sqrt_arg < 0.0f) ||
       (beta_sqrt_arg < 0.0f))
    {
        return 0;
    }

    alpha_sqrt = sqrtf(alpha_sqrt_arg);
    beta_sqrt = sqrtf(beta_sqrt_arg);

    alpha1 = 2.0f * atanf((b + alpha_sqrt) / alpha_den);
    alpha2 = 2.0f * atanf((b - alpha_sqrt) / alpha_den);
    beta1 = 2.0f * atanf((e + beta_sqrt) / beta_den);
    beta2 = 2.0f * atanf((e - beta_sqrt) / beta_den);

    alpha1 = (alpha1 >= 0.0f) ? alpha1 : (alpha1 + LEG_TWO_PI);
    alpha2 = (alpha2 >= 0.0f) ? alpha2 : (alpha2 + LEG_TWO_PI);

    if(alpha1 >= (LEG_PI / 4.0f))
    {
        *alpha = alpha1;
    }
    else
    {
        *alpha = alpha2;
    }

    if((beta1 >= 0.0f) && (beta1 <= (LEG_PI / 4.0f)))
    {
        *beta = beta1;
    }
    else
    {
        *beta = beta2;
    }

    if(!isfinite(*alpha) || !isfinite(*beta))
    {
        return 0;
    }

    return 1;
}

static float leg_rad_to_old_angle(float rad)
{
    return (rad / LEG_TWO_PI_OLD_APPROX) * 360.0f;
}

static void leg_apply_servo_angles(void)
{
#if LEG_ENABLE_SERVO_OUTPUT && LEG_INIT_SERVO_PWM
    const Control_Menu_t *menu = control_menu_get_const();
    const Control_Menu_Servo_Limit_t *limit = &menu->servo_limit;

    if(!leg_runtime.servo_output_enabled)
    {
        return;
    }

    if(!leg_servo_pwm_initialized)
    {
        servo_adapter_init();
        leg_servo_pwm_initialized = 1;
    }

    leg_set_servo_angle_smooth_limited(LEG_SERVO_PWM1_ID,
                                       leg_runtime.servoRightRear + 7.0f,
                                       limit->right_rear_min_deg,
                                       limit->right_rear_max_deg);
    leg_set_servo_angle_smooth_limited(LEG_SERVO_PWM2_ID,
                                       leg_runtime.servoRightFront - 3.0f,
                                       limit->right_front_min_deg,
                                       limit->right_front_max_deg);
    leg_set_servo_angle_smooth_limited(LEG_SERVO_PWM3_ID,
                                       leg_runtime.servoLeftRear,
                                       limit->left_rear_min_deg,
                                       limit->left_rear_max_deg);
    leg_set_servo_angle_smooth_limited(LEG_SERVO_PWM4_ID,
                                       leg_runtime.servoLeftFront - 7.0f,
                                       limit->left_front_min_deg,
                                       limit->left_front_max_deg);
#endif
}

void Leg_Init(void)
{
    IKParam.alphaLeft = 0.0f;
    IKParam.betaLeft = 0.0f;
    IKParam.alphaRight = 0.0f;
    IKParam.betaRight = 0.0f;
    IKParam.XLeft = LEG_ZERO_X;
    IKParam.XRight = LEG_ZERO_X;
    IKParam.YLeft = LEG_BASE_Y;
    IKParam.YRight = LEG_BASE_Y;

    leg_runtime.servoLeftFront = 90.0f;
    leg_runtime.servoLeftRear = 90.0f;
    leg_runtime.servoRightFront = 90.0f;
    leg_runtime.servoRightRear = 90.0f;
    leg_runtime.ik_valid = 0;
#if LEG_ENABLE_SERVO_OUTPUT
    leg_runtime.servo_output_enabled = 1;
#else
    leg_runtime.servo_output_enabled = 0;
#endif
    leg_runtime.balance_enabled = 1;
    leg_runtime.update_count = 0;
    leg_runtime.ik_count = 0;
    leg_runtime.ik_invalid_count = 0;
    leg_runtime.leg_time = 0;
    leg_runtime.leg_time2 = 0;
    leg_runtime.jump_time = 0;
    leg_runtime.bridge_latched = 0;
    leg_runtime.bridge_recovering = 0;
    leg_runtime.jump_active = 0;
    leg_servo_pwm_initialized = 0;
    leg_reset_roll_pid();
    leg_reset_servo_current();

#if LEG_INIT_SERVO_PWM && !LEG_DELAY_SERVO_PWM_INIT
    servo_adapter_init();
    leg_servo_pwm_initialized = 1;
#endif
}

void Leg_UpdateTarget(const LegControlState_t *state)
{
    float last_x_left;
    float last_x_right;
    float raw_x;
    float x_max;
    float bridge_y;
    float ramp_y;
    float roll_compensate_output;
    uint16 jump_raise_end_ticks;
    LegControlState_t zero_state;
    const LegControlState_t *input = state;

    if(0 == input)
    {
        zero_state.bridge = 0;
        zero_state.ramp = 0;
        zero_state.hengduanroad = 0;
        zero_state.n1 = 0;
        zero_state.jump_flag = 0;
        zero_state.balance_enable = 0;
        zero_state.speedControlOutput = 0.0f;
        zero_state.rollCompensateOutput = 0.0f;
        zero_state.rollAngle = 0.0f;
        zero_state.rollGyroX = 0.0f;
        zero_state.bridgeBaseY = LEG_BRIDGE_BASE_Y;
        zero_state.rampY = LEG_RAMP_Y;
        zero_state.jumpRaiseEndTicks = LEG_JUMP_RAISE_END_TICKS;
        input = &zero_state;
    }

    leg_runtime.update_count++;
    leg_runtime.balance_enabled = input->balance_enable ? 1u : 0u;

    if(input->jump_flag && !leg_runtime.jump_active)
    {
        leg_runtime.jump_active = 1;
        leg_runtime.jump_time = 0;
    }

    if(!leg_runtime.jump_active)
    {
        if(input->bridge && !leg_runtime.bridge_latched)
        {
            leg_runtime.bridge_latched = 1;
        }

        if(leg_runtime.bridge_latched && (input->bridge > 1u))
        {
            if(leg_runtime.leg_time < 1000u)
            {
                leg_runtime.leg_time++;
            }
        }

        if(leg_runtime.bridge_latched && !input->bridge)
        {
            IKParam.YLeft = LEG_BASE_Y;
            IKParam.YRight = LEG_BASE_Y;
            leg_runtime.bridge_latched = 0;
            leg_runtime.leg_time = 0;
            leg_runtime.bridge_recovering = 1;
            leg_runtime.leg_time2 = 0;
            leg_reset_roll_pid();
        }

        if(leg_runtime.bridge_recovering)
        {
            if(leg_runtime.leg_time2 < 1100u)
            {
                leg_runtime.leg_time2++;
            }
            else
            {
                leg_runtime.bridge_recovering = 0;
            }
        }

        last_x_left = IKParam.XLeft;
        last_x_right = IKParam.XRight;
        raw_x = LEG_ZERO_X;

        if(input->balance_enable && isfinite(input->speedControlOutput))
        {
            raw_x += input->speedControlOutput * LEG_SPEED_TO_X_GAIN;
        }

        IKParam.XLeft = (raw_x * LEG_X_SMOOTH_NEW) +
                        (last_x_left * LEG_X_SMOOTH_OLD);
        IKParam.XRight = (raw_x * LEG_X_SMOOTH_NEW) +
                         (last_x_right * LEG_X_SMOOTH_OLD);

        bridge_y = leg_positive_or_default(input->bridgeBaseY, LEG_BRIDGE_BASE_Y);
        ramp_y = leg_positive_or_default(input->rampY, LEG_RAMP_Y);
        roll_compensate_output = leg_update_roll_pid(input);

        if(input->bridge > 1u)
        {
            IKParam.YLeft = bridge_y - roll_compensate_output;
            IKParam.YRight = bridge_y + roll_compensate_output;
        }
        else if(input->n1)
        {
            IKParam.YLeft = LEG_N1_Y;
            IKParam.YRight = LEG_N1_Y;
        }
        else if(input->ramp)
        {
            IKParam.YLeft = ramp_y;
            IKParam.YRight = ramp_y;
        }
        else
        {
            IKParam.YLeft = LEG_BASE_Y;
            IKParam.YRight = LEG_BASE_Y;
        }

        IKParam.YLeft = leg_limit_float(IKParam.YLeft, LEG_Y_MIN, LEG_Y_MAX);
        IKParam.YRight = leg_limit_float(IKParam.YRight, LEG_Y_MIN, LEG_Y_MAX);

        if((2u == input->bridge) || input->n1)
        {
            x_max = LEG_X_MAX_BRIDGE_N1;
        }
        else
        {
            x_max = LEG_X_MAX_NORMAL;
        }

        IKParam.XLeft = leg_limit_float(IKParam.XLeft, LEG_X_MIN, x_max);
        IKParam.XRight = leg_limit_float(IKParam.XRight, LEG_X_MIN, x_max);
    }
    else
    {
        IKParam.XLeft = LEG_ZERO_X;
        IKParam.XRight = LEG_ZERO_X;
        leg_runtime.jump_time++;

        jump_raise_end_ticks = input->jumpRaiseEndTicks;
        if(jump_raise_end_ticks <= LEG_JUMP_RAISE_START_TICKS)
        {
            jump_raise_end_ticks = LEG_JUMP_RAISE_END_TICKS;
        }

        if((leg_runtime.jump_time > LEG_JUMP_RAISE_START_TICKS) &&
           (leg_runtime.jump_time < jump_raise_end_ticks))
        {
            IKParam.YLeft = LEG_JUMP_Y;
            IKParam.YRight = LEG_JUMP_Y;
        }
        else
        {
            IKParam.YLeft = LEG_BASE_Y;
            IKParam.YRight = LEG_BASE_Y;
        }

        if(leg_runtime.jump_time > LEG_JUMP_DONE_TICKS)
        {
            IKParam.YLeft = LEG_BASE_Y;
            IKParam.YRight = LEG_BASE_Y;
            leg_runtime.jump_time = 0;
            leg_runtime.jump_active = 0;
        }
    }

    (void)input->hengduanroad;
}

uint8 Leg_ApplyIK(void)
{
    float alpha_left_angle;
    float beta_left_angle;
    float alpha_right_angle;
    float beta_right_angle;

    leg_runtime.ik_count++;

    if(!leg_solve_one_side(IKParam.XLeft,
                           IKParam.YLeft,
                           &IKParam.alphaLeft,
                           &IKParam.betaLeft) ||
       !leg_solve_one_side(IKParam.XRight,
                           IKParam.YRight,
                           &IKParam.alphaRight,
                           &IKParam.betaRight))
    {
        leg_runtime.ik_valid = 0;
        leg_runtime.ik_invalid_count++;
        return 0;
    }

    alpha_left_angle = leg_rad_to_old_angle(IKParam.alphaLeft);
    beta_left_angle = leg_rad_to_old_angle(IKParam.betaLeft);
    alpha_right_angle = leg_rad_to_old_angle(IKParam.alphaRight);
    beta_right_angle = leg_rad_to_old_angle(IKParam.betaRight);

    leg_runtime.servoLeftFront = 90.0f + beta_left_angle;
    leg_runtime.servoLeftRear = alpha_left_angle - 90.0f;
    leg_runtime.servoRightFront = 90.0f - beta_right_angle;
    leg_runtime.servoRightRear = 270.0f - alpha_right_angle;

    if(!isfinite(leg_runtime.servoLeftFront) ||
       !isfinite(leg_runtime.servoLeftRear) ||
       !isfinite(leg_runtime.servoRightFront) ||
       !isfinite(leg_runtime.servoRightRear))
    {
        leg_runtime.ik_valid = 0;
        leg_runtime.ik_invalid_count++;
        return 0;
    }

    leg_runtime.ik_valid = 1;
    leg_apply_servo_angles();
    return 1;
}

const LegIKParam_t *Leg_GetIKParam(void)
{
    return &IKParam;
}

const LegRuntime_t *Leg_GetRuntime(void)
{
    return &leg_runtime;
}
