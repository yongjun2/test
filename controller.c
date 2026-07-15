#ifdef PROTO_G431
#include "main.h"
#include "i2cm.h"
#include "const_params.h"
#endif

#include <math.h>
#include "Common.h"
#include "dw9834_reg.h"
#include "plant.h"
#include "servoCon.h"
#include "hallCal.h"
#include "controller.h"


const info_t Info_9834 = 
{
	FW_CHIP_INFO,
	FW_VER_H,
	FW_VER_L,
	FW_DATE,
	ALG_INFO_H, ALG_INFO_L,
	0,0
};

volatile uint8_t scheduler_tick;
uint8_t act_mode_past = CMD_OUTDIS;	// Boot StandBy
uint8_t act_mode = CMD_OUTDIS;	
uint8_t	dw9828_tick;
uint8_t mode_test = 0;


void init_cmd_ctrl(void)
{
	init_zero_reg();
	plant_init();
	reg.data[2] = CMD_OUTDIS;		// Not used, address not fixed, 240220
	MODE = CMD_OUTDIS;
	dw9828_mode_ctrl();		// DW9828 Open Loop
}
uint8_t start_dma_flag=0;
void cmd_ctrl_loop(void)
{
	static uint8_t first_done =0;
	switch(act_mode)
	{			
	case CMD_OUTDIS:			// 0x02 = 0x40	// standby
		outdis_loop();//
		break;
	
	case CMD_PID:				// 0x02 = 0x00
		sv_mode_check();
		Plant_FRA_Init();
		ex_epa();		
		hall_scale();
		sv_ctrl_25kHz();
		break;
	
	case CMD_HCAL:				// 0x02 = 0x04 or 0x05
	case CMD_HCAL_REVERSE:
		//get_adc_from_plant();
		hcal_loop();
	  start_dma_flag = 1;
		//set_vdac_2_plant();
		break;
	
	case CMD_OL:
		open_loop();
		break;
	
	case CMD_FRA:
		sv_mode_check();
		Plant_FRA_Init();
		ex_epa();
		hall_scale();
		sv_ctrl_25kHz();
		break;
	
	default:
		// no operation
		break;
	}
	
	update_data();
	
	// act mode
	
	act_mode = MODE;	// control mode check, 240219
	
	if(act_mode != act_mode_past)		// control mode changed
	{	
		if(( act_mode == CMD_PID ) || ( act_mode == CMD_FRA ))
		{
			init_zero_reg();
			//sv_con_init_0();
			dw9834_test_load();		// test시 주석 해제
		}
		
		else if( act_mode == CMD_OUTDIS )
		{
			VDAC_H = 0x00;
			VDAC_L = 0x00;
			init_zero_reg();
		}
		
		else if( act_mode == CMD_OL)
			init_zero_reg();
		
		if((act_mode == CMD_HCAL)||(act_mode == CMD_HCAL_REVERSE))
			hcal_state = 1;
	
		act_mode_past = act_mode;
	}
	else if( SWRST )
	{
		init_cmd_ctrl();
		SWRST = 0x00;
		MODE = 0x40;
	}
}
void dw9828_mode_ctrl(void)
{
	uint8_t data[1];
	
	data[0] = CMD_OL;
	I2C_Write(I2C_SLAVE_ID_X, 0x02, data, 1);
}

void dw9828_ctrl_6_25kHz(void)
{
	scheduler_tick = 0;
	
	dw9828_tick++;
	switch(dw9828_tick)
	{
		case 1 :		
		get_hall();
		break;
		
		case 2 :
		set_vdac();
		dw9828_tick = 0;
		break;
	}
	
}
void get_hall(void)
{
	int16_t cal_temp;
	I2C_Read(I2C_SLAVE_ID_X, 0x08, &HALLA_H, 4);	// Read HALL A
	cal_temp = ((int16_t)((uint16_t)MAKEWORD(HALLA_L, HALLA_H)>>3) - 4096)<<3;
	HALLA_H = MSB(cal_temp);
	HALLA_L = LSB(cal_temp);
	cal_temp = ((int16_t)((uint16_t)MAKEWORD(HALLB_L, HALLB_H)>>3) - 4096)<<3;
	HALLB_H = MSB(cal_temp);
	HALLB_L = LSB(cal_temp);
} 
	
void set_vdac(void)
{
	int16_t cal_temp;
	I2C_Write(I2C_SLAVE_ID_X, 0x00, &VDAC_H, 2);	// Write VDAC Result
}

/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////



void cal_load(void)
{ 

}

void ctrl_info_load(void)
{
}

void params_load_standard(void)
{

}


void cmd_cal_store(void)
{

}

void cmd_cal_erase(void)
{

}

void cmd_cal_load(void)
{

}
/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

