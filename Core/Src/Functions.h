/*
 * Functions.h
 *
 *  Created on: Oct 6, 2025
 *      Author: salon
 */

#ifndef SRC_FUNCTIONS_H_
#define SRC_FUNCTIONS_H_
#include "main.h"     // ensures UART handles are visible
extern UART_HandleTypeDef huart7;

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

extern uint8_t received[100];
extern char memory[100];
extern char *start;

extern char latitude[8];
extern char longitude[9];
extern char altitude[3];
//extern char speed[6];
//extern char course[6];

extern char time[10];       // HHMMSS
extern char NOS[2];        // Number of satellites

//extern char Checksum[3];
//extern char NSIndicator[1];
//extern char EWIndicator[1];
//extern char FixQuality[1];
//extern char AltUnit[1];
//extern char HDOP[3];
//extern char GeoidSeparation[4];
//extern char DGPSAge[4];
//extern char DGPSStationID[4];
//extern char GeoidUnit[1];

void Readgps();
void splitsentence();


#endif /* SRC_FUNCTIONS_H_ */
