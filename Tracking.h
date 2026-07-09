#ifndef TRACKING_H
#define TRACKING_H

#include <stdint.h>

/*
 * Yabo 8-channel grayscale sensor wiring:
 *   AD0 -> PA24
 *   AD1 -> PA26
 *   AD2 -> PA27
 *   OUT -> PA25
 *
 * The module exposes one digital OUT pin selected by AD0/AD1/AD2.
 */
#define TRACKING_VALUE_MAX          100U
#define TRACKING_CHANNEL_COUNT      8U

/*
 * Set this to the raw OUT level when the selected channel sees the black line.
 * Yabo examples use ACTIVE_LEVEL = 1. If your module reads the opposite on the
 * real track, change this single macro to 0.
 */
#define TRACKING_LINE_ACTIVE_LEVEL  0U

/* With digital inputs, 100 means active and 0 means inactive. */
#define TRACKING_LINE_THRESHOLD     50U

/* Line-following base speed and PD parameters. */
#define TRACKING_BASE_SPEED         2000
#define TRACKING_KP_NUM             60
#define TRACKING_KP_DEN             100
#define TRACKING_KD_NUM             0
#define TRACKING_KD_DEN             10

/* Latest normalized sensor values, 0 or 100 for each of the 8 channels. */
extern unsigned char LQ_Tracking_Value[TRACKING_CHANNEL_COUNT];

/* Negative means the line is left of center; positive means right of center. */
extern volatile int16_t Tracking_Error;

/* Latest PD correction applied to the two wheel speeds. */
extern volatile int16_t Tracking_Correction;

/* Nonzero when at least one Yabo channel sees the line. */
extern volatile uint8_t Tracking_LineDetected;

void Tracking_Init(void);
void Tracking_Adc_Init(void);

/* Select one Yabo channel through AD2/AD1/AD0. */
void Tracking_IO_Set(unsigned char ad2, unsigned char ad1, unsigned char ad0);

/* Compatibility helper: returns raw OUT level, 0 or 1. */
uint16_t Tracking_Adc_once(void);

/* Read channel 1..8 and return normalized value: 100=line, 0=no line. */
unsigned int Tracking_Value_once(unsigned char ch);

void Tracking_Value_Acquire(void);
int16_t Tracking_CalcError(void);
void Tracking_LineFollowStep(void);

#endif
