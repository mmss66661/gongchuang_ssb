#ifndef SPI_H
#define SPI_H

#include "main.h"

extern SPI_HandleTypeDef hspi1;
extern SPI_HandleTypeDef hspi3;

void MX_SPI1_Init(void);
void MX_SPI3_Init(void);

#endif
