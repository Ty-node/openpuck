#pragma once

#include <stdbool.h>
#include <stdint.h>

void switch2WakeInit();
void switch2WakeTrigger();
void switch2WakeCancel();
void switch2WakeTask();
bool switch2WakeLearned();
extern volatile uint8_t g_switch2ScanWindows;
extern volatile uint8_t g_switch2ScanPackets;
extern volatile uint8_t g_switch2ScanCrc;
extern volatile uint8_t g_switch2ScanNintendo;
extern volatile uint8_t g_switch2ScanPdu;
extern volatile uint8_t g_switch2ScanLen;
