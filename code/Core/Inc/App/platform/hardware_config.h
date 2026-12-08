#ifndef HARDWARE_CONFIG_H_
#define HARDWARE_CONFIG_H_

/*

*/


/*
  STM PA2 -> TX   ESP -> 16 (RX)  
  STM PA3 -> RX   ESP -> 17 (TX) (czarne)
*/
#define MOT1_UART huart2 // for  comm. with motor driver

#define IMU_I2C   hi2c2  // i2c for imu readings (PB3 SDA; PB10 SCL)

#define LOOP_TIMER htim3

#define BUTTON_PIN_PORT GPIOA
#define BUTTON_PIN_NUM  GPIO_PIN_0

// pull up config: pressed = reset; idle = set;
#define BUTTON_PRESSED  GPIO_PIN_RESET
#define BUTTON_IDLE     GPIO_PIN_SET


#define TIM_PERIOD_REG_VAL ((htim3.Init.Period+1)/1000) // ms

#endif /* HARDWARE_CONFIG_H_ */
