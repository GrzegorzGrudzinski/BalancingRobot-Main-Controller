#ifndef DUALFOC_COMMUNICATION_H
#define DUALFOC_COMMUNICATION_H

#include "main.h"
#include "motor_frames.h" // frames, commands, errors, MotorLinkInfo_t

extern FeedbackPacket_t motor_feedback_data;
extern uint8_t rxRawBuffer[];

// Atomic snapshot of the last feedback frame
void MotorFeedbackSnapshot(FeedbackPacket_t *dst, MotorLinkInfo_t *link);

MotorPacket_t create_motor_packet(uint8_t command, float value1, float value2, uint16_t seq);
void send_motor_command(UART_HandleTypeDef *huart, uint8_t command, float mot1_value, float mot2_value);
void processRxPacket (UART_HandleTypeDef *huart);
void processRxReset(void);

#endif // DUALFOC_COMMUNICATION_H