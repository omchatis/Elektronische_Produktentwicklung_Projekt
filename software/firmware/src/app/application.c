#include "app/application.h"

#include "app/encoder_control.h"
#include "app/laser_control.h"
#include "app/motor_control.h"
#include "app/motor_profile.h"
#include "board/motor_board.h"
#include "board/encoder_board.h"
#include "board/laser_board.h"
#include "board/timebase.h"

/* Each device owns its controller and diagnostic state. A failed device
 * can stop or retry without changing the other device's state. */
static motor_control_t motor1;
static motor_control_t motor2;
static encoder_control_t encoder1;
static encoder_control_t encoder2;
static laser_control_t laser1;

volatile laser_debug_t laser1_debug = {
    .state = LASER_INITIALIZING,
};

volatile encoder_debug_t encoder1_debug = {
    .state = ENCODER_INITIALIZING,
};

volatile encoder_debug_t encoder2_debug = {
    .state = ENCODER_INITIALIZING,
};

volatile motor_debug_t motor1_debug = {
    .state = MOTOR_INITIALIZING,
    .current_raw_min = UINT16_MAX,
};

volatile motor_debug_t motor2_debug = {
    .state = MOTOR_INITIALIZING,
    .current_raw_min = UINT16_MAX,
};

bool application_initialize(void)
{
    /* Establish low output levels even if the timebase cannot start. */
    laser_board_initialize();
    laser_control_begin(&laser1, &board_laser1, &laser1_debug);
    motor_board_initialize_outputs();

    bool clock_ready = timebase_initialize();
    if (!clock_ready)
    {
        /* Without SysTick neither bus can enforce its deadlines. */
        motor1_debug.state = MOTOR_TIMING_ERROR;
        motor2_debug.state = MOTOR_TIMING_ERROR;
        encoder1_debug.state = ENCODER_TIMING_ERROR;
        encoder2_debug.state = ENCODER_TIMING_ERROR;
        return false;
    }

    motor_board_initialize();
    encoder_board_initialize();
    motor_control_begin(&motor1, &board_motor1, &motor1_profile, &motor1_debug);
    motor_control_begin(&motor2, &board_motor2, &motor2_profile, &motor2_debug);
    encoder_control_begin(&encoder1, &board_encoder1, &encoder1_debug);
    encoder_control_begin(&encoder2, &board_encoder2, &encoder2_debug);
    return true;
}

void application_service(void)
{
    /* Apply laser requests before the synchronous motor/encoder transfers. */
    laser_control_service(&laser1);
    motor_control_service(&motor1);
    encoder_control_service(&encoder1);
    motor_control_service(&motor2);
    encoder_control_service(&encoder2);
}
