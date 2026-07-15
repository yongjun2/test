#include "main.h"
#include "Common.h"
#include "i2cm.h"
//#include "stm32l4xx_hal.h"

#include "dw9834_reg.h"
#include "controller.h"


I2C_HandleTypeDef hi2c1;

uint8_t i2cm_SAddr = 0x1c;
uint8_t i2cm_Addr  = 0;
uint8_t i2cm_pData[16] = {0,};
uint32_t i2cmTestCmd[2] = {0,};

//jeff : DMA code
static volatile uint8_t rxBusy    = 0;
static volatile uint8_t txBusy    = 0;
static volatile uint8_t txPending = 0;   // TX ?? ???
//volatile uint16_t cnt_txBusy    = 0;
//volatile uint16_t tx_cnt    = 0;
static volatile uint8_t hall_rx_buf[4];   // DMA ?? ?? (SRAM)
static volatile uint8_t Dac_tx_buf[2];
static volatile uint8_t temp1, temp2;

// https://kalapiinfotech.in/stm32-peripherals-i2c-dma-mode/
void i2cm_test_loop(void)
{
	uint8_t i;
	
	//i2cmTestCmd[0] = 1;
	
	if( i2cmTestCmd[0] )
	{
		if( i2cmTestCmd[1] == 1 )		//write
		{
			I2C_Write(i2cm_SAddr, i2cm_Addr, i2cm_pData, 1);
		}
		else if( i2cmTestCmd[1] == 2 )		//read
		{
			I2C_Read(i2cm_SAddr, i2cm_Addr, i2cm_pData, 1);
		}
		else if( i2cmTestCmd[1] == 3 )
		{
			I2C_Write(i2cm_SAddr, i2cm_Addr, i2cm_pData, 2);
		}
		else if( i2cmTestCmd[1] == 4 )
		{
			I2C_Read(i2cm_SAddr, i2cm_Addr, i2cm_pData, 4);
		}
		else if( i2cmTestCmd[1] == 7 )	// READ data reset
		{
			for(i=0; i<16; i++)
			i2cm_pData[i]= 0;
		}
		
		i2cmTestCmd[0] = 0;
	}
}

uint32_t I2C_Write(uint8_t SAddr, uint8_t Addr, uint8_t* pData, uint8_t Size)
{
	uint32_t ret = I2C_NACK;
	//ret = I2C_Mem_Write_IT(&hi2c1, SAddr, Addr, 1, pData, Size);
	//GPIOA->BSRR = 0x0010;
	ret = HAL_I2C_Mem_Write_IT(&hi2c1, SAddr, Addr, 1, pData, Size);
	//GPIOA->BRR = 0x0010;
	return ret;	
}

uint32_t I2C_Read(uint8_t SAddr, uint8_t Addr, uint8_t* pData, uint8_t Size)
{
	uint32_t ret = I2C_NACK;
	//GPIOA->BSRR = 0x0008;		// pin high
	//ret = I2C_Mem_Read_IT(&hi2c1, SAddr, Addr, 1, pData, Size);
	ret = HAL_I2C_Mem_Read_IT(&hi2c1, SAddr, Addr, 1, pData, Size);
	//GPIOA->BRR = 0x0008;		// pin low
	return ret;	
	
}

//jeff lee : I2C1 DMA operation 
void I2C_StartStream_rx(void)
{

	  if (rxBusy) return; 
	  
	  if ((HAL_I2C_Mem_Read_DMA(&hi2c1, 0x1c, 0x08,1, (uint8_t *)hall_rx_buf, 4) == HAL_OK))	
    //if ((HAL_I2C_Mem_Read_DMA(&hi2c1, 0x1c, 0x08,1, &HALLA_H, 4) == HAL_OK)) 
		{
      rxBusy = 1;
			
		}	
}

void I2C_StartStream_tx(void)
{
		
    if (txBusy) 
		{ 
			//cnt_txBusy++;
			return;
		}
		
		if (HAL_I2C_GetState(&hi2c1) == HAL_I2C_STATE_READY) {  
			if ((HAL_I2C_Mem_Write_DMA(&hi2c1, 0x1c, 0x00,1, &VDAC_H, 2) == HAL_OK))			
			{
				//tx_cnt++;
				txBusy = 1;
			}
		}
}

void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
	int16_t cal_temp=0;
	// after calibration, DMA start. workaround. 
	if(start_dma_flag==0)
		return;
	
	if (hi2c->Instance == I2C1)
	{	
			rxBusy = 0;
		
			HALLA_H = hall_rx_buf[0];
			HALLA_L = hall_rx_buf[1];
			HALLB_H = hall_rx_buf[2];
			HALLB_L = hall_rx_buf[3];
			
			cal_temp = ((int16_t)((uint16_t)MAKEWORD(HALLA_L, HALLA_H)>>3) - 4096)<<3;
			HALLA_H = MSB(cal_temp);
			HALLA_L = LSB(cal_temp);
			cal_temp = ((int16_t)((uint16_t)MAKEWORD(HALLB_L, HALLB_H)>>3) - 4096)<<3;
			HALLB_H = MSB(cal_temp);
			HALLB_L = LSB(cal_temp);
		
		if(hi2c->Instance == I2C1)
		{
					if (txPending && (HAL_I2C_GetState(&hi2c1) == HAL_I2C_STATE_READY)) {
					txPending = 0;
					I2C_StartStream_tx();
					}
					else {
					I2C_StartStream_rx(); 
					}
		}
	}
}

void HAL_I2C_MemTxCpltCallback(I2C_HandleTypeDef *hi2c)
{

	if(start_dma_flag==0)
		return;
	
	if (hi2c->Instance != I2C1) return;

    txBusy = 0;
	
	  if(!rxBusy)
		{
			 I2C_StartStream_rx();
		}
	
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
	if (hi2c->Instance == I2C1)
	{
			rxBusy = 0;
			txBusy = 0;
			
	    I2C_StartStream_tx();
	    I2C_StartStream_rx(); 
	}
    
}

void I2C_dma_process()
{
	   //
    if (!rxBusy) {
        I2C_StartStream_rx(); //restart
    }
	
		if (!txBusy) {
        txPending = 1; 
    }
}
//end



