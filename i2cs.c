
#include "main.h"
#include "comp_config.h"
#include "i2cm.h"
#include "i2cs.h"

#include "Common.h"
#include "controller.h"
#include "servoCon.h"
#include "hallCal.h"
#include "dw9834_reg.h"

// 1byte address

I2C_HandleTypeDef 	hi2c3;
i2c_irq_buff_t	  	I2C_Buf;

uint8_t i2csAddr, i2csData;			// access addrss, data
uint32_t i2cCtrlRegAddr;			// reg_addr

void I2C_Callback(I2C_HandleTypeDef* hi2c)
{
	uint32_t tmp1 = 0, tmp2 = 0, tmp3 = 0;	//, tmp4 = 0;
	
	tmp1 = __HAL_I2C_GET_FLAG(hi2c, I2C_FLAG_ADDR); 		//read ADDR bit 
	tmp2 = __HAL_I2C_GET_FLAG(hi2c, I2C_FLAG_STOPF);
	tmp3 = __HAL_I2C_GET_FLAG(hi2c, I2C_FLAG_DIR);	//tmp3 = __HAL_I2C_GET_FLAG(hi2c, I2C_FLAG_TRA);

	//i2c_ISR[i2c_int_seq_num++]=hi2c->Instance->ISR;
	if(tmp1 == SET)
	{
		__HAL_I2C_CLEAR_FLAG(hi2c, I2C_FLAG_ADDR);	 // Clear ADDR flag			hi2c->Instance->ICR &= 0x00000080;	// clear ADDR 
		if(tmp3 == SET)
			__HAL_I2C_CLEAR_FLAG(hi2c, I2C_FLAG_TXE);
		
		// 1byte addr + 1byte data
		I2C_Buf.RxCnt = 0;
		I2C_Buf.TxCnt = 0;
	}
	// stopf set
	else if(tmp2 == SET)
	{
		// clear stop flag
		__HAL_I2C_CLEAR_FLAG(hi2c, I2C_FLAG_STOPF);
		
		if(I2C_Buf.RxCnt > 2)		// i2c read update
		{
			*((volatile uint8_t *)(i2cCtrlRegAddr+I2C_Buf.RxCnt-3)) = I2C_Buf.RxBuf[I2C_Buf.RxCnt-2];
			*((volatile uint8_t *)(i2cCtrlRegAddr+I2C_Buf.RxCnt-2)) = I2C_Buf.RxBuf[I2C_Buf.RxCnt-1];
		}
		else if(I2C_Buf.RxCnt > 1)
			*((volatile uint8_t *)(i2cCtrlRegAddr+I2C_Buf.RxCnt-2)) = I2C_Buf.RxBuf[I2C_Buf.RxCnt-1];
			
		//1byte addr + 1byte data
		I2C_Buf.RxCnt = 0;
		I2C_Buf.TxCnt = 0;
	}
	else if(tmp3 == SET)		// transmit (i2c read)
	{
		tmp1 = __HAL_I2C_GET_FLAG(hi2c, I2C_FLAG_TXIS);
		if(tmp1 == SET)
		{
			I2C_Buf.TxBuf[I2C_Buf.TxCnt]   =  *((volatile uint8_t *)(i2cCtrlRegAddr + I2C_Buf.TxCnt));
			hi2c->Instance->TXDR = I2C_Buf.TxBuf[I2C_Buf.TxCnt++];
		}
		else
		{
		}
	}
	else	//receive	(i2c write)
	{
		tmp1 = __HAL_I2C_GET_FLAG(hi2c, I2C_FLAG_RXNE);
		// RXNE set 
		if(tmp1 == SET)
		{
			I2C_Buf.RxBuf[I2C_Buf.RxCnt++] = hi2c->Instance->RXDR;
			
			if(I2C_Buf.RxCnt < 1 )
			{
				
			}
			else if(I2C_Buf.RxCnt == 1)		// get address
			{
				i2csAddr = I2C_Buf.RxBuf[0];
				if( i2csAddr < 0xFF )
				{
					i2cCtrlRegAddr = (uint32_t)i2csAddr + (uint32_t )&TARGET_H;		// pctrlreg -> Register map, 240219
				}
				else
				{
					i2cCtrlRegAddr = 0; 	// invalid address
				}
			}
		}
		else
		{
		}
	}
}
void I2C_Err_Callback(I2C_HandleTypeDef* hi2c)
{
	i2cs_init();
}
void i2cs_init(void)
{	
	// i2c init, start
	if(HAL_I2C_Slave_Receive_IT(&hi2c3, I2C_Buf.RxBuf, I2CS_BUFF_SIZE+1) != HAL_OK)
	{
		Error_Handler();
	}
	__HAL_I2C_ENABLE_IT(&hi2c3, I2C_IT_TXI);	 	// set I2C_IT_TXI
	__HAL_I2C_DISABLE_IT(&hi2c3, I2C_IT_NACKI);	 	// set I2C_IT_TXI
}



/*
// 2byte address
I2C_HandleTypeDef 	hi2c3;
i2c_irq_buff_t	  	I2C_Buf;

uint16_t i2csAddr, i2csData;		// access addrss, data
uint32_t ctrlRegAddr;				// reg_addr

void I2C_Callback(I2C_HandleTypeDef* hi2c)
{
	uint32_t tmp1 = 0, tmp2 = 0, tmp3 = 0;	//, tmp4 = 0;
	
	tmp1 = __HAL_I2C_GET_FLAG(hi2c, I2C_FLAG_ADDR); 		//read ADDR bit 
	tmp2 = __HAL_I2C_GET_FLAG(hi2c, I2C_FLAG_STOPF);
	tmp3 = __HAL_I2C_GET_FLAG(hi2c, I2C_FLAG_DIR);	//tmp3 = __HAL_I2C_GET_FLAG(hi2c, I2C_FLAG_TRA);

	//i2c_ISR[i2c_int_seq_num++]=hi2c->Instance->ISR;
	if(tmp1 == SET)
	{
		__HAL_I2C_CLEAR_FLAG(hi2c, I2C_FLAG_ADDR);	 // Clear ADDR flag			hi2c->Instance->ICR &= 0x00000080;	// clear ADDR 
		if(tmp3 == SET)
			__HAL_I2C_CLEAR_FLAG(hi2c, I2C_FLAG_TXE);
		
		// 2byte addr + 2byte data
		I2C_Buf.RxCnt = 0;
		I2C_Buf.TxCnt = 0;
	}
	// stopf set
	else if(tmp2 == SET)
	{
		// clear stop flag
		__HAL_I2C_CLEAR_FLAG(hi2c, I2C_FLAG_STOPF);
		
		//2byte addr + 2byte data
		I2C_Buf.RxCnt = 0;
		I2C_Buf.TxCnt = 0;
	}
	else if(tmp3 == SET)		// transmit (i2c read)
	{
		tmp1 = __HAL_I2C_GET_FLAG(hi2c, I2C_FLAG_TXIS);
		if(tmp1 == SET)
		{
			if((I2C_Buf.TxCnt%2) == 0)
			{
				if(ctrlRegAddr==0)		// wrong address access
				{
					I2C_Buf.TxBuf[0] = 0xcc;		// 0xcc
					I2C_Buf.TxBuf[1] = 0xcc;
				}
				else if ( ctrlRegAddr == 0xE000)	// reset cmd  address
				{
					I2C_Buf.TxBuf[I2C_Buf.TxCnt]   =   0xE0;
					I2C_Buf.TxBuf[I2C_Buf.TxCnt+1] =   0xE0;
				}
				else
				{
					I2C_Buf.TxBuf[I2C_Buf.TxCnt]   =   MSB(*((volatile uint16_t *)(ctrlRegAddr+ I2C_Buf.TxCnt)));
					I2C_Buf.TxBuf[I2C_Buf.TxCnt+1] =   LSB(*((volatile uint16_t *)(ctrlRegAddr+ I2C_Buf.TxCnt)));
				}
			}
			hi2c->Instance->TXDR = I2C_Buf.TxBuf[I2C_Buf.TxCnt++];
		}
		else
		{
		}
	}
	else	//receive	(i2c write)
	{
		tmp1 = __HAL_I2C_GET_FLAG(hi2c, I2C_FLAG_RXNE);
		// RXNE set 
		if(tmp1 == SET)
		{
			I2C_Buf.RxBuf[I2C_Buf.RxCnt++] = hi2c->Instance->RXDR;
			
			if(I2C_Buf.RxCnt < 2 )
			{
				
			}
			else if(I2C_Buf.RxCnt == 2)		// get address
			{
				i2csAddr = MAKEWORD(I2C_Buf.RxBuf[1], I2C_Buf.RxBuf[0]);
				if( i2csAddr >= 0x9800 && i2csAddr < 0xA000)
				{
					ctrlRegAddr = (uint32_t)i2csAddr + (uint32_t)0x20000000;
				}
				else if( i2csAddr >= 0xB000 && i2csAddr < 0xB800)
				{
					ctrlRegAddr = (uint32_t)i2csAddr + (uint32_t)0x20000000;
				}
				else if( i2csAddr == 0xE000 )	// reset cmd  address
				{	
					ctrlRegAddr = i2csAddr;
				}
				else
				{
					ctrlRegAddr = 0; 	// wrong address
				}
			}
			else if((I2C_Buf.RxCnt % 2) == 0)
			{
				if( ctrlRegAddr == 0 )	// wrong address access
				{
					
				}
				else if( ctrlRegAddr == 0xE000)
				{
					i2csData = MAKEWORD(I2C_Buf.RxBuf[I2C_Buf.RxCnt-1], I2C_Buf.RxBuf[I2C_Buf.RxCnt-2]);
					if ( i2csData == 0x0001 )
					{
						pCmd->control_mode = SYS_RESET;
					}
					
				}
				else
				{
					i2csData = MAKEWORD(I2C_Buf.RxBuf[I2C_Buf.RxCnt-1], I2C_Buf.RxBuf[I2C_Buf.RxCnt-2]);
					*((volatile uint16_t *)(ctrlRegAddr+I2C_Buf.RxCnt-4)) = i2csData;
				}
			}
		}
		else
		{
		}
	}
}
void I2C_Err_Callback(I2C_HandleTypeDef* hi2c)
{
	i2cs_init();
}
void i2cs_init(void)
{	
	// i2c init, start
	if(HAL_I2C_Slave_Receive_IT(&hi2c3, I2C_Buf.RxBuf, I2CS_BUFF_SIZE+2) != HAL_OK)
	{
		Error_Handler();
	}
	__HAL_I2C_ENABLE_IT(&hi2c3, I2C_IT_TXI);	 	// set I2C_IT_TXI
	__HAL_I2C_DISABLE_IT(&hi2c3, I2C_IT_NACKI);	 	// set I2C_IT_TXI
}

*/

