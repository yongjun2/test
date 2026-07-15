#ifdef PROTO_G431
#include "main.h"
#include "i2cs.h"
#include "i2cm.h"
#endif

#include "Common.h"
#include "ctrl_reg.h"
//#include "controller.h"
#include "dw9834_reg.h"
#include "servoCon.h"
#include "hallCal.h"

uint16_t hcal_state=0;

int16_t hcal_dacbuffer; // dacbuffer
int16_t hcal_init_volt; // initvolt
uint16_t hcal_slope;	// hcal slope
uint16_t hcal_hold_cycles;	// hcal_hold_cycle
uint16_t hcal_slope_cycles; // hcal_slope_cycle
int16_t hcal_pcal_a, hcal_pcal_b, hcal_ncal_a, hcal_ncal_b; // pcal a, pcal b, ncal a, ncal b
int16_t hcal_p_cf_a, hcal_p_cf_b, hcal_n_cf_a, hcal_n_cf_b; // pcal a cf, pcal b cf, ncal a cf, ncal b cf
uint16_t hcal_cycle_n;	// timer(25khz)
int32_t hcal_adc_a, hcal_adc_b; // 64cycles sum
int16_t hcal_multi_buffer;

void cal_state_change(void)
{
	/*
	if(act_mode == 0x05)
	{
		if(hcal_state == 1) hcal_state = 7;
		else if(hcal_state == 6) hcal_state = 12;
		else if(hcal_state == 11) hcal_state = 2;
		else hcal_state++;
	}
	else 
	*/
		hcal_state++;
}

void hcal_loop(void)
{
	switch( hcal_state )
	{
	case 1:	
		HCAL_Init();
		break;
	case 2:	
		DAC_Init_Top();
		break;
	case 3:	
		DAC_Up();
		break;
	case 4:	
		ADC_Top();
		break;
	case 5:	
		DAC_CF_Top();
		break;
	case 6:	
		ADC_CF_Top();
		break;
	
	case 7:
		DAC_Init_Bot();
		break;
	case 8:	
		DAC_Down();
		break;
	case 9:	
		ADC_Bot();
		break;
	case 10:	
		DAC_CF_Bot();
		break;	
	case 11:
		ADC_CF_Bot();
		break;	
	
	case 12:	
		CalDataSave();
		break;
	}
}

void HCAL_Init(void)
{
	CAL_FLAG = 0x00;
	
	hcal_adc_a = 0; hcal_adc_b = 0;
	hcal_pcal_a = 0; hcal_pcal_b = 0; hcal_ncal_a = 0; hcal_ncal_b = 0;
	hcal_p_cf_a = 0; hcal_p_cf_b = 0; hcal_n_cf_a = 0; hcal_n_cf_b = 0;
	hcal_cycle_n = 0;
	hcal_multi_buffer = 0;
	MHSUM_GAIN = 0;
	
	hcal_slope = (HCAL_SETTING & 0x18) >> 3;					// slope
	hcal_init_volt = (((HCAL_SETTING & 0xE0)>>5) + 1) * 512;	// init volt

	if( hcal_init_volt > 0x0FFF)	hcal_init_volt = 0x0FFF;
	
	hcal_hold_cycles = 160 * (HCAL_SETTING & 0x07) + 800;					// hold cycles
	hcal_slope_cycles = hcal_hold_cycles * 2;					// slope cycles = hold cycles * 2
	
	cal_state_change();
}

void DAC_Init_Top(void)
{
	hcal_dacbuffer = hcal_init_volt;
	
	VDAC_H = MSB(hcal_dacbuffer << 3);
	VDAC_L = LSB(hcal_dacbuffer << 3);
	pctrlreg->cal_current_max = (int16_t)(((uint16_t)CAL_CURRENT_LIMIT<<4)+0x0F);
	cal_state_change();
}

void DAC_Up(void)
{
	hcal_cycle_n++;
	hcal_dacbuffer += hcal_slope;
	if(hcal_dacbuffer > pctrlreg->cal_current_max )	hcal_dacbuffer =pctrlreg->cal_current_max;
	VDAC_H = MSB(hcal_dacbuffer << 3);
	VDAC_L = LSB(hcal_dacbuffer << 3);
	if(hcal_cycle_n == hcal_slope_cycles)
	{
		cal_state_change();
		hcal_cycle_n = 0;
		VDAC_H = MSB(pctrlreg->cal_current_max << 3);
		VDAC_L = LSB(pctrlreg->cal_current_max << 3);
	}
}

void ADC_Top(void)
{
	hcal_cycle_n++;
	
	if( hcal_cycle_n < 65 )	// 64번 연산
	{
		hcal_adc_a += (MAKEWORD(HALLA_L, HALLA_H) >> 3);
		hcal_adc_b += (MAKEWORD(HALLB_L, HALLB_H) >> 3);
	}
	else if( hcal_cycle_n == 65 )								// 64번 연산
	{
		hcal_pcal_a = (hcal_adc_a>>6);	
		hcal_pcal_b = (hcal_adc_b>>6);
		
		hcal_adc_a = 0;
		hcal_adc_b = 0;
	}
	if(hcal_cycle_n > hcal_hold_cycles)
	{
		hcal_cycle_n = 0;
		cal_state_change();
		hcal_adc_a = 0;
		hcal_adc_b = 0;
	}
}

void DAC_CF_Top(void)
{
	int16_t cal_current_half;
	
	if((SV_FUNC_EN & 0x01) == 0x01)
	{
		cal_current_half = (int16_t)((((uint16_t)CAL_CURRENT_LIMIT<<4)+0x0F) >> 1);
		
		VDAC_H = MSB(cal_current_half << 3);
		VDAC_L = LSB(cal_current_half << 3);
	}
	cal_state_change();
}

void ADC_CF_Top(void)
{
	hcal_cycle_n++;
	if((SV_FUNC_EN & 0x01) == 0x00)
	{
		VDAC_H = MSB(0x0000);
		VDAC_L = LSB(0x0000);
		hcal_cycle_n = 0;
		cal_state_change();
		return;
	}
	else if( hcal_cycle_n < 65)					// 64 cycles, 2.56ms
	{
		hcal_adc_a += (MAKEWORD(HALLA_L, HALLA_H) >> 3);
		hcal_adc_b += (MAKEWORD(HALLB_L, HALLB_H) >> 3);
	}	
	else if( hcal_cycle_n == 65 )
	{
		hcal_p_cf_a =  (hcal_adc_a>>6);
		hcal_p_cf_b =  (hcal_adc_b>>6);
		
		hcal_p_cf_a = ((hcal_pcal_a - hcal_p_cf_a) << 1);
		hcal_p_cf_b = ((hcal_pcal_b - hcal_p_cf_b) << 1);
		
		if(hcal_p_cf_a > 127) hcal_p_cf_a = 127;
		else if((int16_t)hcal_p_cf_a < -127) hcal_p_cf_a = -127;
		if(hcal_p_cf_b > 127) hcal_p_cf_b = 127;
		else if((int16_t)hcal_p_cf_b < -127) hcal_p_cf_b = -127;
		
		hcal_pcal_a = hcal_pcal_a - hcal_p_cf_a;
		hcal_pcal_b = hcal_pcal_b - hcal_p_cf_b;
		
		hcal_adc_a = 0;
		hcal_adc_b = 0;
		
		VDAC_H = MSB(0x0000);
		VDAC_L = LSB(0x0000);
		
		hcal_cycle_n = 0;
		cal_state_change();
	}
}

void DAC_Init_Bot(void)
{
	hcal_dacbuffer = -hcal_init_volt;
	
	VDAC_H = MSB(hcal_dacbuffer << 3);
	VDAC_L = LSB(hcal_dacbuffer << 3);
	cal_state_change();
	pctrlreg->cal_current_max = -(int16_t)(((uint16_t)CAL_CURRENT_LIMIT<<4)+0x0F);
	cal_state_change();
	return;
}

void DAC_Down(void)
{
	hcal_cycle_n++;
	hcal_dacbuffer -= hcal_slope;
	if(hcal_dacbuffer < pctrlreg->cal_current_max )	hcal_dacbuffer = pctrlreg->cal_current_max;
	VDAC_H = MSB(hcal_dacbuffer << 3);
	VDAC_L = LSB(hcal_dacbuffer << 3);
	if(hcal_cycle_n == hcal_slope_cycles)
	{
		cal_state_change();
		hcal_cycle_n = 0;
		VDAC_H = MSB(pctrlreg->cal_current_max << 3);
		VDAC_L = LSB(pctrlreg->cal_current_max << 3);
	}
}

void ADC_Bot(void)
{
	hcal_cycle_n++;
	if( hcal_cycle_n < 65 )
	{
		hcal_adc_a += ((int16_t)MAKEWORD(HALLA_L, HALLA_H) >> 3);
		hcal_adc_b += ((int16_t)MAKEWORD(HALLB_L, HALLB_H) >> 3);
	}
	else if( hcal_cycle_n == 65 )
	{
		hcal_ncal_a =  (hcal_adc_a>>6);
		hcal_ncal_b =  (hcal_adc_b>>6);
		
		hcal_adc_a = 0;
		hcal_adc_b = 0;
		
	}
	if(hcal_cycle_n > hcal_hold_cycles)
	{
		hcal_cycle_n = 0;
		cal_state_change();
		hcal_adc_a = 0;
		hcal_adc_b = 0;
	}
}

void DAC_CF_Bot(void)
{
	int16_t cal_current_half;
	if((SV_FUNC_EN & 0x01) == 0x01)
	{
		cal_current_half = -(int16_t)((((uint16_t)CAL_CURRENT_LIMIT<<4)+0x0F) >> 1);
		
		VDAC_H = MSB(cal_current_half << 3);
		VDAC_L = LSB(cal_current_half << 3);
	}
	cal_state_change();
}

void ADC_CF_Bot(void)
{
	hcal_cycle_n++;
	if((SV_FUNC_EN & 0x01) == 0x00)
	{
		VDAC_H = MSB(0x0000);
		VDAC_L = LSB(0x0000);
		hcal_cycle_n = 0;
		cal_state_change();
		return;
	}		
	else if( hcal_cycle_n < 65 )		// 64 Cycles
	{
		hcal_adc_a += ((int16_t)MAKEWORD(HALLA_L, HALLA_H) >> 3);
		hcal_adc_b += ((int16_t)MAKEWORD(HALLB_L, HALLB_H) >> 3);
	}	
	else if( hcal_cycle_n == 65)	// 64 Cycles
	{
		hcal_n_cf_a = (hcal_adc_a>>6);
		hcal_n_cf_b = (hcal_adc_b>>6);
		
		hcal_adc_a = 0;
		hcal_adc_b = 0;
		
		hcal_n_cf_a = ((hcal_n_cf_a - hcal_ncal_a) << 1);
		hcal_n_cf_b = ((hcal_n_cf_b - hcal_ncal_b) << 1);
		if(hcal_n_cf_a > 127) hcal_n_cf_a = 127;
		else if((int16_t)hcal_n_cf_a < -127) hcal_n_cf_a = -127;
		if(hcal_n_cf_b > 127) hcal_n_cf_b = 127;
		else if((int16_t)hcal_n_cf_b < -127) hcal_n_cf_b = -127;
			 
		hcal_ncal_a = hcal_ncal_a + hcal_n_cf_a;
		hcal_ncal_b = hcal_ncal_b + hcal_n_cf_b;
		
		hcal_cycle_n = 0;
		cal_state_change();
		
		VDAC_H = MSB(0x0000);
		VDAC_L = LSB(0x0000);
	}
}

void slave_id_sel(void)
{
	uint16_t temp_buffer;
	if(ID_AUTO_SELECT == 0x01)
	{
		temp_buffer = MAKEWORD(PCAL_L, PCAL_H);		//swap pcal ncal
		PCAL_L = NCAL_L;
		PCAL_H = NCAL_H;
		NCAL_L = LSB(temp_buffer);
		NCAL_H = MSB(temp_buffer);
	}
}

void CalDataSave(void)
{
	int16_t cal_range;
	
	
	hcal_multi_buffer = (int16_t)(((((int32_t)hcal_pcal_a) - ((int32_t)hcal_ncal_a))) * 4096 / ((((int32_t)hcal_pcal_b) - ((int32_t)hcal_ncal_b))));
	
	MHSUM_GAIN = MHSUM_GAIN + 4;
		
	hcal_multi_buffer = (int16_t)(((int32_t)MHSUM_GAIN * ((int32_t)((hcal_pcal_a - hcal_ncal_a) + ((int32_t)(hcal_pcal_b - hcal_ncal_b))) >> 1)) >> 7);
	if(abs(hcal_multi_buffer) > ((int16_t)HALL_RATIO << 4))
		MHSUM_GAIN = MHSUM_GAIN - 4;
	else
	{
		CAL_FLAG = 0x03;
		return;
	}
	
	if(HALL_MODE == 1)
	{				
		hcal_multi_buffer = (int16_t)((int32_t)2048 * 4096 / (((int32_t)(hcal_pcal_a + hcal_ncal_a) - ((int32_t)(hcal_pcal_b + hcal_ncal_b))) >> 1));
		MHDIFF_GAIN_H = MSB(hcal_multi_buffer);
		MHDIFF_GAIN_L = LSB(hcal_multi_buffer);
		
		hcal_multi_buffer = (int16_t)((((int32_t)hcal_pcal_a + ((int32_t)hcal_pcal_b)) * MHSUM_GAIN) >> 7);
		hcal_multi_buffer = (int16_t)((((int32_t)hcal_multi_buffer * 4096 / (int16_t)((((int32_t)hcal_pcal_a - ((int32_t)hcal_pcal_b)) * MAKEWORD(MHDIFF_GAIN_L, MHDIFF_GAIN_H)) >> 12))) << 3);
		PCAL_H = MSB(hcal_multi_buffer);
		PCAL_L = LSB(hcal_multi_buffer);
		
		hcal_multi_buffer = (int16_t)((((int32_t)hcal_ncal_a + ((int32_t)hcal_ncal_b)) * MHSUM_GAIN) >> 7);
		hcal_multi_buffer = (int16_t)((((int32_t)hcal_multi_buffer * 4096 / (int16_t)((((int32_t)hcal_ncal_a - (int32_t)hcal_ncal_b) * MAKEWORD(MHDIFF_GAIN_L, MHDIFF_GAIN_H)) >> 12))) << 3);
		NCAL_H = MSB(hcal_multi_buffer);
		NCAL_L = LSB(hcal_multi_buffer);
		
		hcal_multi_buffer = (int8_t)(hcal_p_cf_a);
		CF_TOP = LSB(hcal_multi_buffer);
		
		hcal_multi_buffer = (int8_t)(hcal_p_cf_b);
		CF_TOP_B = LSB(hcal_multi_buffer);
		
		hcal_multi_buffer = (int8_t)(hcal_n_cf_a);
		CF_BOT = LSB(hcal_multi_buffer);
		
		hcal_multi_buffer = (int8_t)(hcal_n_cf_b);
		CF_BOT_B = LSB(hcal_multi_buffer);						
	}
	else						// weighted hall
	{
		hcal_multi_buffer = (int16_t)(((((int32_t)HALL_RATIO*(int32_t)hcal_pcal_a) + (((int32_t)0x80 - (int32_t)HALL_RATIO)*(int32_t)hcal_pcal_b))>>7) << 3);

		PCAL_H = MSB(hcal_multi_buffer);
		PCAL_L = LSB(hcal_multi_buffer);

		hcal_multi_buffer = (uint16_t)(((((int32_t)HALL_RATIO*(int32_t)hcal_ncal_a) + (((int32_t)0x80 - (int32_t)HALL_RATIO)*(int32_t)hcal_ncal_b))>>7) << 3);
		
		NCAL_H = MSB(hcal_multi_buffer);
		NCAL_L = LSB(hcal_multi_buffer);
		
		hcal_multi_buffer = (int16_t)((((int32_t)HALL_RATIO*(int32_t)hcal_p_cf_a) + (((int32_t)0x80 - (int32_t)HALL_RATIO)*(int32_t)hcal_p_cf_b))>>7);
		hcal_multi_buffer = (int8_t)(hcal_multi_buffer);
		CF_TOP = LSB(hcal_multi_buffer);
		
		hcal_multi_buffer = (int16_t)((((int32_t)HALL_RATIO*(int32_t)hcal_n_cf_a) + (((int32_t)0x80 - (int32_t)HALL_RATIO)*(int32_t)hcal_n_cf_b))>>7);			
		hcal_multi_buffer = (int8_t)(hcal_multi_buffer);
		CF_BOT = LSB(hcal_multi_buffer);
	}
	
	cal_range = ((int16_t)MAKEWORD(PCAL_L, PCAL_H) >> 3) - ((int16_t)MAKEWORD(NCAL_L, NCAL_H) >> 3);

	if(( ((int16_t)MAKEWORD(PCAL_L, PCAL_H) >> 3)> 4004) || ( ((int16_t)MAKEWORD(NCAL_L, NCAL_H) >> 3)< -4005) )
	{
		CAL_FLAG = 0x02;
	}
	else if( cal_range < 950 ) 
	{
		CAL_FLAG = 0x03;
	}
	else
	{
		CAL_FLAG = 0x01;
	}
	hcal_state = 0xFF;
	slave_id_sel();
}
