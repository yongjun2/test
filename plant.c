
#ifdef PROTO_G431
#include "main.h"
#include "i2cm.h"
#include "math.h"
#endif

#include <stdint.h>
#include "Common.h"
#include "controller.h"
#include "const_params.h"
#include "servoCon.h"
#include "hallCal.h"
#include "dw9834_reg.h"
#include "plant.h"

dw9834_plant_t  Plant;
dw9834_plant_t *pPlant = &Plant;


int16_t plant_gain_cal(int16_t magnitude)
{
	int16_t gain_result;
	float cal_temp;
	
	cal_temp = (float)(magnitude) / 20;
	gain_result = (int16_t)(pow(10,cal_temp) * 2048);
	
	return gain_result;
}

void plant_init(void)
{
	//uint32_t reg_size;
	//reg_size = (uint8_t*)(&(pPlant->plant_z[4])) - (uint8_t*)(&pPlant->adc_output);
	memset((uint8_t*)(&pPlant->adc_output), 0, (uint32_t)sizeof(Plant));
	
	pPlant->coeff[0] = 0x001FADD4;
	pPlant->coeff[1] = 0xFFF05189;
	pPlant->coeff[2] = 0x00000028;
	pPlant->coeff[3] = 0x00000051;
	pPlant->coeff[4] = 0x00000028;
	
	pPlant->pcal = 2500;
	pPlant->ncal = -2500;
	
	pPlant->adc_output = 0;
	
	pPlant->cf_max = 10;
	pPlant->cf_min = -10;
	pPlant->cf_bias_x = 100;
	pPlant->cf_bias_y = 10;
	
	pPlant->plant_gain = plant_gain_cal(4);//4db gain Q11
	pPlant->plant_offset = 0;
}

int16_t plant_cf_gen(int16_t dac, int16_t cf_max, int16_t cf_min, int16_t bias_x, int16_t bias_y)
{
	int16_t cf_out;
	if(dac <= bias_x)
	{
		cf_out = (int16_t)((float)(bias_y - cf_min)/(float)(bias_x + 4096) * (float)(dac + 4096) + (float)cf_min);
	}
	else
	{
		cf_out = (int16_t)((float)(cf_max - bias_y)/(float)(4096 - bias_x) * (float)(dac - 4096) + (float)cf_max);
	}
	return cf_out;
}

void get_adc_from_plant(void)
{
	HALLA_H = MSB(pPlant->adc_output << 3);
	HALLA_L = LSB(pPlant->adc_output << 3);
	HALLB_H = HALLA_H;
	HALLB_L = HALLA_L;
}

void set_vdac_2_plant(void)
{
	int32_t s32_tmp;
	int16_t plant_input;
	int16_t plant_output;
	double fhall_scale;
	
	s32_tmp = (int32_t)(((int16_t)MAKEWORD(VDAC_L, VDAC_H))>>3);
	
	if(s32_tmp > 4095) pPlant->dac_input = 4095;
	else if(s32_tmp < -4096) pPlant->dac_input = -4096;
	else pPlant->dac_input = (int16_t)s32_tmp;
	pPlant->dac_input = pPlant->dac_input *8;
	
	//dac_input = -4096 ~ 4095 scale
	plant_input = pPlant->dac_input + pPlant->plant_offset;


	s32_tmp = (int32_t)((((int64_t)pPlant->plant_z[1] * (int64_t)pPlant->coeff[0])
			+ ((int64_t)pPlant->plant_z[2] * (int64_t)pPlant->coeff[1]))+524288 >> 20);
	pPlant->plant_z[0] = plant_input + s32_tmp;

	s32_tmp  = (int32_t)((((int64_t)pPlant->coeff[2] * (int64_t)pPlant->plant_z[0])
					   + ((int64_t)pPlant->coeff[3] * (int64_t)pPlant->plant_z[1])
					   + ((int64_t)pPlant->coeff[4] * (int64_t)pPlant->plant_z[2]))+524288 >> 20);
	pPlant->plant_out = s32_tmp;//output
	
	
	
	pPlant->plant_z[2] = pPlant->plant_z[1];
	pPlant->plant_z[1] = pPlant->plant_z[0];
	
	s32_tmp = (int32_t)(((int64_t)pPlant->plant_gain * (int64_t)pPlant->plant_out)>>11);
	if(s32_tmp > 8191) s32_tmp = 8191;
	else if(s32_tmp < -8192) s32_tmp = -8192;
	
	
	fhall_scale = (double)(pPlant->pcal - pPlant->ncal) / (double)16383;
	plant_output = (int16_t)(((double)s32_tmp * fhall_scale) + (((double)pPlant->pcal+(double)pPlant->ncal)/2));
	
	//output limit : ncal ~ pcal
	if(plant_output>pPlant->pcal) plant_output = pPlant->pcal;
	else if(plant_output<pPlant->ncal) plant_output = pPlant->ncal;
	//cf gen
	pPlant->cf_out = plant_cf_gen(pPlant->dac_input>>3,pPlant->cf_max,pPlant->cf_min,pPlant->cf_bias_x,pPlant->cf_bias_y);
	pPlant->adc_output = plant_output + pPlant->cf_out;
}

void InintActModel(dw9834_plant_t *pHandle)
{
	memset((uint8_t*)(&pHandle), 0, (uint32_t)sizeof(dw9834_plant_t));
	
	pHandle->coeff[0] = 0x001F5C07;
	pHandle->coeff[1] = 0xFFF0A171;
	pHandle->coeff[2] = 0x000000A2;
	pHandle->coeff[3] = 0x00000144;
	pHandle->coeff[4] = 0x000000A2;
	
	pHandle->pcal = 7500;
	pHandle->ncal = 2500;
	
	pHandle->adc_output = 4096;
	
	pHandle->cf_max = 400;
	pHandle->cf_min = -300;
	pHandle->cf_bias_x = 100;
	pHandle->cf_bias_y = 10;
	
	pHandle->plant_gain = plant_gain_cal(4);//4db gain Q11
	pHandle->plant_offset = 0;
}	

void SpringActModel(dw9834_plant_t *pHandle, uint16_t *inputCurrent, int16_t *outputHall)
{
	int32_t s32_tmp;
	int16_t plant_input;
	int16_t plant_output;
	float fhall_scale;
	
	//s32_tmp = (int32_t)(MAKEWORD(VDAC_L, VDAC_H)>>3) - 4096;
	
	s32_tmp = (int32_t)((*inputCurrent)>>3) - 4096;
	
	//s32_tmp = (int32_t)(((int32_t*)input)>>3) - 4096;
	
	
	if(s32_tmp > 4095) pHandle->dac_input = 4095;
	else if(s32_tmp < -4096) pHandle->dac_input = -4096;
	else pHandle->dac_input = (int16_t)s32_tmp;

	//dac_input = -4096 ~ 4095 scale
	plant_input = pHandle->dac_input + pHandle->plant_offset;

	pHandle->plant_z[2] = pHandle->plant_z[1];
	pHandle->plant_z[1] = pHandle->plant_z[0];


	s32_tmp = (int32_t)((((int64_t)pHandle->plant_z[1] * (int64_t)pHandle->coeff[0])
			+ ((int64_t)pHandle->plant_z[2] * (int64_t)pHandle->coeff[1]))+524288 >> 20);
	pHandle->plant_z[0] = plant_input + s32_tmp;

	s32_tmp  = (int32_t)((((int64_t)pHandle->coeff[2] * (int64_t)pHandle->plant_z[0])
					    + ((int64_t)pHandle->coeff[3] * (int64_t)pHandle->plant_z[1])
					    + ((int64_t)pHandle->coeff[4] * (int64_t)pHandle->plant_z[2]))+524288 >> 20);
	
	s32_tmp = (int32_t)(((int64_t)pHandle->plant_gain * (int64_t)s32_tmp)>>11);
	
	fhall_scale = (float)(pHandle->pcal - pHandle->ncal) / 16383;
	plant_output = (int16_t)(((float)(s32_tmp+8191) * fhall_scale) + (float)pHandle->ncal);
	//output limit : ncal ~ pcal
	
	if(plant_output>pHandle->pcal) 			plant_output = pHandle->pcal;
	else if(plant_output < pHandle->ncal) 	plant_output = pHandle->ncal;
	
	//cf gen
	pHandle->cf_out = plant_cf_gen(pHandle->dac_input+4096,pHandle->cf_max, pHandle->cf_min, pHandle->cf_bias_x, pHandle->cf_bias_y);

	pHandle->adc_output = plant_output + pHandle->cf_out;
	
	*outputHall = pHandle->adc_output;
}



