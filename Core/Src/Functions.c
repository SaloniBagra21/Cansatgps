/*
 * Functions.c
 *
 *  Created on: Oct 6, 2025
 *      Author: salon
 */
#include "main.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include "Functions.h"

void Readgps(){

    HAL_StatusTypeDef status;

   //rEading the gpgga sentencez
    status = HAL_UART_Receive(&huart7, received, sizeof(received) - 1, 1000);
    if (status != HAL_OK) {
        return; // if no data then continue:(
    }
    char *start = NULL;

}

void splitsentence(){

	if ((start = strstr((char*)received, "$GPGGA")) != NULL)//look for gpgga string
	      {
	          char *end = strchr(start, '*');//look for * (char using str function)
	          size_t length = (end ? (end - start + 3) : strcspn(start, "\r\n"));
	          if (length >= sizeof(memory)) length = sizeof(memory) - 1;
	          strncpy(memory, start, length);//copy the string
	          memory[length] = '\0';

	          // Tokenize
	          char *fields[20];
	          int i = 0;
	          char *token = strtok(memory, ",");//pointer 'token' pointing to split up memory memory

	          while (token && i < 20)//passing the split memory using the token pointer to copy it into fields.
	          {
	              fields[i++] = token;
	              token = strtok(NULL, ",");//token is starting where it last ended. strtok() returns the next token.
	          }

	          // copying all the fieldsdsds
	          if (i > 1)  strcpy(time, fields[1]);
	          if (i > 9)  strcpy(altitude, fields[9]);
	          if (i > 2)  strcpy(latitude, fields[2]);
	          if (i > 4)  strcpy(longitude, fields[4]);
	          if (i > 7)  strcpy(NOS, fields[7]);
//	          if (i > 3)  strcpy(NSIndicator, fields[3]);
//	          if (i > 5)  strcpy(EWIndicator, fields[5]);
//	          if (i > 6)  strcpy(FixQuality, fields[6]);
//	          if (i > 8)  strcpy(HDOP, fields[8]);
//	          if (i > 10) strcpy(AltUnit, fields[10]);
//	          if (i > 11) strcpy(GeoidSeparation, fields[11]);
//	          if (i > 12) strcpy(GeoidUnit, fields[12]);
//	          if (i > 13) strcpy(DGPSAge, fields[13]);
//	          if (i > 14) strcpy(DGPSStationID, fields[14]);

//	          char *checksumPtr = strchr(fields[i-1], '*');
//	          if (checksumPtr) strcpy(Checksum, checksumPtr + 1);
	      }

}
