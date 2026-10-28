/* User wiring checklist, not a ready-to-flash pin allocation.
   Resolve pin/timer conflicts in CubeMX before defining these handles and signs.
   Sensor orientation signs and motor/encoder signs must be verified independently. */
#ifndef ROVER_BOARD_MAP_H
#define ROVER_BOARD_MAP_H
/* Fill this AFTER choosing CubeMX resources; no pin assignments are assumed.
   This header is the only place that binds timer handles and GPIO labels.
   ROVER_BOARD_BOUND=0 intentionally makes rover_board_make return false. */
#define ROVER_BOARD_BOUND 0
#define ROVER_IMU_BOUND 0

/* Also define these before setting ROVER_IMU_BOUND=1:
   ROVER_IMU_SPI               <actual CubeMX SPI handle, e.g. hspi1>
   ROVER_IMU_ACCEL_CS_PORT     <GPIO port for accelerometer CSB1>
   ROVER_IMU_ACCEL_CS_PIN      <single GPIO pin for accelerometer CSB1>
   ROVER_IMU_GYRO_CS_PORT      <GPIO port for gyroscope CSB2>
   ROVER_IMU_GYRO_CS_PIN       <single GPIO pin for gyroscope CSB2>
   ROVER_IMU_FORWARD_AXIS       0/1/2 for X/Y/Z
   ROVER_IMU_UP_AXIS            0/1/2
   ROVER_IMU_GYRO_AXIS          remaining pitch axis
   ROVER_IMU_FORWARD_SIGN      +1 or -1
   ROVER_IMU_UP_SIGN           +1 or -1
   ROVER_IMU_GYRO_SIGN         +1 or -1
   Confirm signs by hand-tilting before arming. Mount is not assumed.
   SPI: master, full duplex, 8 bits, MSB first, software NSS, mode 0 or 3.
   CS GPIOs: push-pull outputs initially HIGH. Set sensor PS to SPI on breakout.
   GPIO choices must not conflict with encoder, PWM, LED, UART or debug pins.
*/

/* Define the following names before setting ROVER_BOARD_BOUND to 1:
   ROVER_LEFT_ENCODER_TIMER     htim2
   ROVER_RIGHT_ENCODER_TIMER    <your other encoder timer handle>
   ROVER_LEFT_PWM_TIMER         <your PWM timer handle>
   ROVER_RIGHT_PWM_TIMER        <your PWM timer handle; may share LEFT>
   ROVER_LEFT_PWM_CHANNEL       TIM_CHANNEL_1 (or selected channel)
   ROVER_RIGHT_PWM_CHANNEL      TIM_CHANNEL_2 (or selected channel)
   ROVER_LEFT_DIR_PORT          <CubeMX GPIO port macro>
   ROVER_LEFT_DIR_PIN           <CubeMX GPIO pin macro>
   ROVER_RIGHT_DIR_PORT         <CubeMX GPIO port macro>
   ROVER_RIGHT_DIR_PIN          <CubeMX GPIO pin macro>
   ROVER_LEFT_ENCODER_SIGN      1 or -1, measured mechanical forward
   ROVER_RIGHT_ENCODER_SIGN     1 or -1
   ROVER_LEFT_MOTOR_SIGN        1 or -1, high DIR = forward if +1
   ROVER_RIGHT_MOTOR_SIGN       1 or -1
   Use actual #define lines, without angle-bracket placeholders.
*/
#endif
