#ifdef PROTO_G431
#include "main.h"
#include "i2cs.h"
#include "i2cm.h"
#endif

#include "Common.h"
#include "ctrl_reg.h"
//#include "controller.h"
#include "servoCon.h"
#include "hallCal.h"
#include "dw9834_reg.h"
#include "plant.h"


#ifdef PROTO_G431
uint8_t *REG_BASE = (uint8_t *)0x20007E00;
dw9834reg_t reg __attribute__((section(".dw9834reg_sect")));
#else 
uint8_t *REG_BASE;
dw9834reg_t reg;
#endif

dw9834_ctrl_reg_t  ctrlreg;
dw9834_ctrl_reg_t *pctrlreg = &ctrlreg;

uint16_t ctrl_loop_tick;

/*
int16_t vect_in1[6000];
uint16_t vect_cnt = 0;

int16_t sin_Test(int16_t index)
{
	float sinOut;
	//1kHz control Freq  10Hz	sinIndex -->
	sinOut = sinf(2.*3.141593*2.*(float)index/60.)*2000. + 4096.;
	
	return (int16_t)sinOut;
}
*/

void dw9834_test_load(void)
{	
	LLF_A1_H = 0x3E;		// 200 Zero, 300 Pole
	LLF_A1_L = 0xC1;
	LLF_B0_H = 0x63;
	LLF_B0_L = 0xA6;
	LLF_B1_H = 0x9D;
	LLF_B1_L = 0x99;
	HALL_RATIO = 0x40;
	POS_LPF_A1_H = 0x0F;	// 600Hz
	POS_LPF_A1_L = 0xC0;
	
	PREF_A1_H = 0x7F;		// 800Hz, 50Hz, 0.1
	PREF_A1_L = 0x00;
	PREF_A2_H = 0xC0;
	PREF_A2_L = 0xFF;
	PREF_B0_H = 0x00;
	PREF_B0_L = 0x00;
	PREF_B1_H = 0x00;
	PREF_B1_L = 0x01;
	PREF_B2_H = 0x00;
	PREF_B2_L = 0x00;

	BIQF1_A1_H = 0x7A;		// 800Hz, 50Hz, 0.1
	BIQF1_A1_L = 0x17;
	BIQF1_A2_H = 0xC1;
	BIQF1_A2_L = 0xF3;
	BIQF1_B0_H = 0x3F;
	BIQF1_B0_L = 0x1F;
	BIQF1_B1_H = 0x85;
	BIQF1_B1_L = 0xE9;
	BIQF1_B2_H = 0x3E;
	BIQF1_B2_L = 0xEE;
	
	BIQF2_A1_H = 0x77;		// LPF 2차, 100Hz, Zeta 1
	BIQF2_A1_L = 0xE6;
	BIQF2_A2_H = 0xC1;
	BIQF2_A2_L = 0xEF;
	BIQF2_B0_H = 0x3F;
	BIQF2_B0_L = 0x21;
	BIQF2_B1_H = 0x88;
	BIQF2_B1_L = 0x1A;
	BIQF2_B2_H = 0x3E;
	BIQF2_B2_L = 0xF0;
	
	PGAIN1_H = 0x03;
	PGAIN1_L = 0x20;
	IGAIN1_H = 0x00;
	IGAIN1_L = 0x28;
	DGAIN1_H = 0x07;
	DGAIN1_L = 0xD0;
	DLPF1 = 0x64;
	PID_SEL1 = 0x00;
	
	PGAIN2_H = 0x01;
	PGAIN2_L = 0x80;
	IGAIN2_H = 0x00;
	IGAIN2_L = 0x1B;
	DGAIN2_H = 0x02;
	DGAIN2_L = 0x50;
	DLPF2 = 0x63;
	PID_SEL2 = 0x01;
	
	LGACOMP_H = 0x10;
	LGACOMP_L = 0x00;
	LPF1_A1_H = 0x0D;		// 600Hz
	LPF1_A1_L = 0xD4;		// 600Hz
	LPF2_A1_H = 0x0D;		// 600Hz
	LPF2_A1_L = 0xD4;		// 600Hz
	
	lfgu_loop_gain_H = 0x10;
	lfgu_loop_gain_L = 0x00;
	dd_loop_gain_H = 0x10;
	dd_loop_gain_L = 0x00;
	CF_LPF_A1_H = 0x0F;
	CF_LPF_A1_L = 0xE0;
	CF_RATIO_TOP = 80;
	CF_RATIO_BOT = 80;
	
	LIN0 = -110;
	LIN1 = -90;
	LIN2 = -80;
	LIN3 = -60;
	LIN4 = -40;
  LIN5 = -30;
  LIN6 = -10;
  LIN7 = 0;
	LIN8 = 10;
  LIN9 = 30;
  LIN10 = 40;
  LIN11 = 60;
	LIN12 = 80;
	LIN13 = 90;
  LIN14 = 110;
	
	DD_MODE = 0x00;
	DD_TH = 0x05;
	DD_CNT_LIMIT = 0x05;
	DD_GAIN_RATIO = 0x64;
	DD_TIMESET = 0x10;
	DD_CNT_LIMIT = 5;
	
	AGC_MODE = 0x00;
	AGC_TH = 0x50;
	AGC_CNT_TH = 0x10;
	
	PCAL_ADJ= 0x0;
	NCAL_ADJ = 0x0;
	
	SV_FUNC_EN = 0xFF;
	CAL_CURRENT_LIMIT = 0xFF;
	HCAL_SETTING = 0xFF;
	
	SV_DAC_LIMIT_H = 0x0F;
	SV_DAC_LIMIT_L = 0xFF;
	ANTI_WIND_GAIN = 0x10;
	
	/*
	PCAL_H = 0x4E;
	PCAL_L = 0x20;
	NCAL_H = 0xB1;
	NCAL_L = 0xE0;
	*/
	HALL_MODE = 0x00;
	HALL_RATIO = 0x40;
	
	AGC_MODE = 1;
	AGC_TH = 150;
	AGC_CNT_TH = 100;
	
	SV_FUNC_EN = 0x00;//lin, bqf, llf on, pref on  fd
	//SV_FUNC_EN = 0x60;//lin, bqf
	SL_CMD = 0;
	
	/*
	HALL_MODE = 0x01;
	PCAL_H = 0x6D;
	PCAL_L = 0x58;
	NCAL_H = 0xB8;
	NCAL_L = 0xC8;
	MHSUM_GAIN = 0x24;
	MHDIFF_GAIN_H = 0x15;
	MHDIFF_GAIN_L = 0xD8;
	CF_TOP = 0x9C;
	CF_BOT = 0xC4;
	CF_TOP_B = 0x81;
	CF_BOT_B = 0x7F;
	*/
}


void dw9834_cals_load(void)
{
	;
}

void dw9834_params_load(void)
{
	;
}

void update_data(void)
{
	sveparef_H = HIBYTE(pctrlreg->sveparef);
	sveparef_L = LOBYTE(pctrlreg->sveparef);
	
	hcal_scale_H = HIBYTE(pctrlreg->hcal_scale);
	hcal_scale_L = LOBYTE(pctrlreg->hcal_scale);
	
	llfout_H = HIBYTE(pctrlreg->llfout);
	llfout_L = LOBYTE(pctrlreg->llfout);
	
	svfb_H = HIBYTE(pctrlreg->svfb);
	svfb_L = LOBYTE(pctrlreg->svfb);
	
	svlinfb_H = HIBYTE(pctrlreg->svlinfb);
	svlinfb_L = LOBYTE(pctrlreg->svlinfb);
	
	svref_offs_H = HIBYTE(pctrlreg->svref_offs);
	svref_offs_L = LOBYTE(pctrlreg->svref_offs);
	
	sverr_H = HIBYTE(pctrlreg->sverr);
	sverr_L = LOBYTE(pctrlreg->sverr);
	
	pos_scale_H = HIBYTE(pctrlreg->pos_scale);
	pos_scale_L = LOBYTE(pctrlreg->pos_scale);
	
	pos_offs_H = HIBYTE(pctrlreg->pos_offs);
	pos_offs_L = LOBYTE(pctrlreg->pos_offs);
	
	svref_scale_H = HIBYTE(pctrlreg->svref_scale); 
	svref_scale_L = LOBYTE(pctrlreg->svref_scale);
	
//	lin_n_H = HIBYTE(pctrlreg->lin_n);
//	lin_n_L = LOBYTE(pctrlreg->lin_n);
	
	pidout_H = HIBYTE(pctrlreg->pidout);
	pidout_L = LOBYTE(pctrlreg->pidout);
/*	
	lpf1out_H = HIBYTE(pctrlreg->lpf1out);
	lpf1out_L = LOBYTE(pctrlreg->lpf1out);
	
	lpf2out_H = HIBYTE(pctrlreg->lpf2out);
	lpf2out_L = LOBYTE(pctrlreg->lpf2out);
	
	ctrlout_H = HIBYTE(pctrlreg->ctrlout);
	ctrlout_L = LOBYTE(pctrlreg->ctrlout);
*/	
	svref_H = HIBYTE(pctrlreg->svref);
	svref_L = LOBYTE(pctrlreg->svref);
	
	sverr_pd_H = HIBYTE(pctrlreg->sverr_pd);
	sverr_pd_L = LOBYTE(pctrlreg->sverr_pd);	
	
    cfout_H	= HIBYTE(pctrlreg->cfout);
    cfout_L	= LOBYTE(pctrlreg->cfout);
    
	cfoutb_H = HIBYTE(pctrlreg->cfoutb);
    cfoutb_L = LOBYTE(pctrlreg->cfoutb);
    
	awu_H = HIBYTE(pctrlreg->awu);
    awu_L = LOBYTE(pctrlreg->awu);
	
	//	llfp_H_H = HIBYTE(HIWORD(pctrlreg->llfp));
//    llfp_H_L = LOBYTE(HIWORD(pctrlreg->llfp));
//    llfp_L_H = HIBYTE(LOWORD(pctrlreg->llfp));
//    llfp_L_L = LOBYTE(LOWORD(pctrlreg->llfp));
//	
//    mafp_0_H = MSB(pctrlreg->mafp[0]);
//    mafp_0_L = LSB(pctrlreg->mafp[0]);
//    mafp_1_H = MSB(pctrlreg->mafp[1]);
//    mafp_1_L = LSB(pctrlreg->mafp[1]);
//    mafp_2_H = MSB(pctrlreg->mafp[2]);
//    mafp_2_L = LSB(pctrlreg->mafp[2]);
//    mafp_3_H = MSB(pctrlreg->mafp[3]);
//    mafp_3_L = LSB(pctrlreg->mafp[3]);
//	
//    poslpfnp_H_H = HIBYTE(HIWORD(pctrlreg->poslpfnp));
//    poslpfnp_H_L = LOBYTE(HIWORD(pctrlreg->poslpfnp));
//    poslpfnp_L_H = HIBYTE(LOWORD(pctrlreg->poslpfnp));
//    poslpfnp_L_L = LOBYTE(LOWORD(pctrlreg->poslpfnp));
//	
//    dnp_H_H = HIBYTE(HIWORD(pctrlreg->dnp));
//    dnp_H_L	= LOBYTE(HIWORD(pctrlreg->dnp));
//    dnp_L_H	= HIBYTE(LOWORD(pctrlreg->dnp));
//    dnp_L_L	= LOBYTE(LOWORD(pctrlreg->dnp));
//	
//    inp_H_H	= HIBYTE(HIWORD(pctrlreg->inp));
//    inp_H_L	= LOBYTE(HIWORD(pctrlreg->inp));
//    inp_L_H	= HIBYTE(LOWORD(pctrlreg->inp));
//    inp_L_L	= LOBYTE(LOWORD(pctrlreg->inp));
//	
//    lpf1np_H_H = HIBYTE(HIWORD(pctrlreg->lpf1np));
//    lpf1np_H_L = LOBYTE(HIWORD(pctrlreg->lpf1np));
//    lpf1np_L_H = HIBYTE(LOWORD(pctrlreg->lpf1np));
//    lpf1np_L_L = LOBYTE(LOWORD(pctrlreg->lpf1np));
//	
//    lpf2np_H_H = HIBYTE(HIWORD(pctrlreg->lpf2np));
//    lpf2np_H_L = LOBYTE(HIWORD(pctrlreg->lpf2np));
//    lpf2np_L_H = HIBYTE(LOWORD(pctrlreg->lpf2np));
//    lpf2np_L_L = LOBYTE(LOWORD(pctrlreg->lpf2np));
//	
//    biqfp_0_H_H	    = HIBYTE(HIWORD(pctrlreg->biqfp[0]));
//    biqfp_0_H_L	    = LOBYTE(HIWORD(pctrlreg->biqfp[0]));
//    biqfp_0_L_H	    = HIBYTE(LOWORD(pctrlreg->biqfp[0]));
//    biqfp_0_L_L	    = LOBYTE(LOWORD(pctrlreg->biqfp[0]));
//	
//    biqfp_1_H_H		= HIBYTE(HIWORD(pctrlreg->biqfp[1]));
//    biqfp_1_H_L	    = LOBYTE(HIWORD(pctrlreg->biqfp[1]));
//    biqfp_1_L_H	    = HIBYTE(LOWORD(pctrlreg->biqfp[1]));
//    biqfp_1_L_L	    = LOBYTE(LOWORD(pctrlreg->biqfp[1]));
//	
//    cflpfp_H_H	    = HIBYTE(HIWORD(pctrlreg->cflpfp));
//    cflpfp_H_L	    = LOBYTE(HIWORD(pctrlreg->cflpfp));
//    cflpfp_L_H	    = HIBYTE(LOWORD(pctrlreg->cflpfp));
//    cflpfp_L_L	    = LOBYTE(LOWORD(pctrlreg->cflpfp));

//	lvgu_lpfnp_H_H = HIBYTE(HIWORD(pctrlreg->lvgu_lpfnp));
//	lvgu_lpfnp_H_L = LOBYTE(HIWORD(pctrlreg->lvgu_lpfnp));
//	lvgu_lpfnp_L_H = HIBYTE(LOWORD(pctrlreg->lvgu_lpfnp));
//	lvgu_lpfnp_L_L = LOBYTE(LOWORD(pctrlreg->lvgu_lpfnp));
	
	pcal_adj_p = pctrlreg->pcal_adj_p_B;
	ncal_adj_p = pctrlreg->ncal_adj_p_B;
}

void svon_mode_loop(void)
{
	
	
}

void outdis_loop(void)
{
	//VDAC Disable
	//get_adc_from_plant();
	ex_epa();
	hall_scale();
	hall2svfb();
	pctrlreg->svlinfb = pctrlreg->svfb;
	calc_pos();
	//set_vdac_2_plant();
}

void open_loop(void)
{
	//get_adc_from_plant();
	VDAC_H = TARGET_H;
	VDAC_L = TARGET_L;
	pctrlreg->sveparef = 0x0000;
	ex_epa();
	hall_scale();
	coil_flux();
	hall2svfb();
	pctrlreg->svlinfb = pctrlreg->svfb;
	calc_pos();
	//set_vdac_2_plant();
}

void Plant_FRA_Init(void)
{
	if((MODE == 0x02) && (PLANT_FRA_SET == 1))
	{
		PCAL_ADJ = 0x00;
		NCAL_ADJ = 0x00;
		SV_FUNC_EN = 0x00;
		FRA_FUNC_EN = 0x00;
		PGAIN1_H = 0x00;
		PGAIN1_L = 0x00;
		IGAIN1_H = 0x00;
		IGAIN1_L = 0x00;
		DGAIN1_H = 0x00;
		DGAIN1_L = 0x00;
		DLPF1 = 0x00;
		PID_SEL1 = 0x00;
		PGAIN2_H = 0x00;
		PGAIN2_L = 0x00;
		IGAIN2_H = 0x00;
		IGAIN2_L = 0x00;
		DGAIN2_H = 0x00;
		DGAIN2_L = 0x00;
		DLPF2 = 0x00;
		PID_SEL2 = 0x00;
		LLF_A1_H = 0x00;
		LLF_A1_L = 0x00;
		LLF_B0_H = 0x10;
		LLF_B0_L = 0x00;
		LLF_B1_H = 0x00;
		LLF_B1_L = 0x00;
		AGC_PI_RATIO = 0x33;
		AGC_D_RATIO = 0x33;
		AGC_PI_APPLIED = 0x33;
		AGC_D_APPLIED = 0x33;
		LPF1_A1_H = 0x00;
		LPF1_A1_L = 0x00;
		LPF2_A1_H = 0x00;
		LPF2_A1_L = 0x00;
		PREF_A1_H = 0x00;
		PREF_A1_L = 0x00;
		PREF_A2_H = 0x00;
		PREF_A2_L = 0x00;
		PREF_B0_H = 0x10;
		PREF_B0_L = 0x00;
		PREF_B1_H = 0x00;
		PREF_B1_L = 0x00;
		PREF_B2_H = 0x00;
		PREF_B2_L = 0x00;
		BIQF1_A1_H = 0x00;
		BIQF1_A1_L = 0x00;
		BIQF1_A2_H = 0x00;
		BIQF1_A2_L = 0x00;
		BIQF1_B0_H = 0x40;
		BIQF1_B0_L = 0x00;
		BIQF1_B1_H = 0x00;
		BIQF1_B1_L = 0x00;
		BIQF1_B2_H = 0x00;
		BIQF1_B2_L = 0x00;
		BIQF2_A1_H = 0x00;
		BIQF2_A1_L = 0x00;
		BIQF2_A2_H = 0x00;
		BIQF2_A2_L = 0x00;
		BIQF2_B0_H = 0x40;
		BIQF2_B0_L = 0x00;
		BIQF2_B1_H = 0x00;
		BIQF2_B1_L = 0x00;
		BIQF2_B2_H = 0x00;
		BIQF2_B2_L = 0x00;
		ANTI_WIND_GAIN = 0x10;
	}
}

void sv_en_func(void)
{
	if((MODE & 0x02) == 0x00)
		pctrlreg->en_llf = (SV_FUNC_EN & 0x04) >> 2;
	else
		pctrlreg->en_llf = 0;
	
	pctrlreg->func_en_llf = pctrlreg->en_llf;
	if((MODE & 0x02) == 0x00)
		pctrlreg->en_pref = (SV_FUNC_EN & 0x08) >> 3;
	else
		pctrlreg->en_pref = 0;
	pctrlreg->func_en_pref = pctrlreg->en_pref;

	if((MODE & 0x02) == 0x00)
		pctrlreg->en_sl = SL_CMD & 0x01;
	else
		pctrlreg->en_sl = 0;
	pctrlreg->func_en_sl = pctrlreg->en_sl;
	
	if((MODE & 0x02) == 0x00)
		pctrlreg->en_dd = (SV_FUNC_EN & 0x10) >> 4;
	else
		pctrlreg->en_dd = 0;
	pctrlreg->func_en_dd = pctrlreg->en_dd;
	
	if((MODE & 0x02) == 0x00)
		pctrlreg->en_agc = (SV_FUNC_EN & 0x02) >> 1;
	else
		pctrlreg->en_agc = (FRA_FUNC_EN & 0x02) >> 1;
	pctrlreg->func_en_agc = pctrlreg->en_agc;
}


void init_sv_ctrl(void)
{
	ctrl_loop_tick = 0;
	init_zero_reg();
	hall_scale();
	ex_epa();
}
void sv_ctrl_25kHz(void)
{
	sv_en_func();
	llf();
	pref();
	pid_err_lin();
	sv_ctrl();
	biqf_awu();
	
	
	sv_ctrl_5kHz();
	//set_vdac_2_plant();
	//get_adc_from_plant();
	coil_flux();
	hall2svfb();
	calc_pos();
}

void sv_mode_check(void)
{
	int16_t target_diff, target_diff_1;
	uint8_t target_diff_en;
	uint16_t target_diff_th;
	
	target_diff_en = SV_MODE_TH;
	if(target_diff_en != 0x00)
	{
		if((MAKEWORD(TARGET_L, TARGET_H) >> 3) != MAKEWORD(target_p_L, target_p_H))
		{
			target_diff_1 = (MAKEWORD(TARGET_L, TARGET_H) >> 3) - MAKEWORD(target_p_L, target_p_H);
			if(target_diff_1 < 0)	target_diff = -target_diff_1;
			else	target_diff = target_diff_1;
			
			target_diff_th = 250 * SV_MODE_TH;		// 0 ~ 3750
			if(target_diff > target_diff_th)	SV_MODE |= 0x01;
			else	SV_MODE &= 0xFE;
		}
	}

	if(SV_MODE_p != (SV_MODE & 0x01))
	{
		if((PID_SEL1 == 1)&&(PID_SEL2 == 1))
		{
			sv_con_init_1();
		}
		else if(PID_SEL1!=PID_SEL2)
		{
			sv_con_init_2();
		}
		SV_MODE_p = (SV_MODE & 0x01);
	}
}


void sv_con_init_1(void)
{
	int16_t coeff;
	
	if ((SV_MODE & 0x01) == 0)
	{
		coeff = (int16_t)((((float)0x40/((float)DLPF1-0x80) * 4096)*((float)MAKEWORD(DGAIN1_L,DGAIN1_H))) / (float)4096);
		pctrlreg->inp = (int32_t)(pctrlreg->inp - (uint32_t)(wrap_around((uint32_t)wrap_around(pctrlreg->sveparef,14) * MAKEWORD(PGAIN2_L, PGAIN2_H),29) * 8 ) + (uint32_t)(wrap_around((uint32_t)wrap_around(pctrlreg->sveparef,14) * MAKEWORD(PGAIN1_L, PGAIN1_H),29) * 8));
		pctrlreg->dnp = (int32_t)(((int32_t)wrap_around(pctrlreg->sveparef,14) * MAKEWORD(DGAIN1_L, DGAIN1_H))*coeff);
	}
	else
	{
		coeff = (int16_t)((((float)0x40/((float)DLPF2-0x80) * 4096)*((float)MAKEWORD(DGAIN2_L,DGAIN2_H))) / (float)4096);
		pctrlreg->inp = (int32_t)(pctrlreg->inp - (uint32_t)(wrap_around((uint32_t)wrap_around(pctrlreg->sveparef,14) * MAKEWORD(PGAIN1_L, PGAIN1_H),29) * 8) + (uint32_t)(wrap_around((uint32_t)wrap_around(pctrlreg->sveparef,14) * MAKEWORD(PGAIN2_L, PGAIN2_H),29) * 8));
		pctrlreg->dnp = (int32_t)(((int32_t)wrap_around(pctrlreg->sveparef,14) * MAKEWORD(DGAIN2_L, DGAIN2_H))*coeff);
	}
}

void sv_con_init_2(void)
{
	int16_t coeff;

	if ((SV_MODE & 0x01) == 0)
	{
		if(PID_SEL1 == 1)
		{
	      coeff = (int16_t)((((float)0x40/((float)DLPF1-0x80) * 4096)*((float)MAKEWORD(DGAIN1_L,DGAIN1_H))) / (float)4096);
		  pctrlreg->inp = (int32_t)(pctrlreg->inp + (int32_t)(wrap_around((uint32_t)wrap_around(pctrlreg->sveparef,14) * MAKEWORD(PGAIN1_L, PGAIN1_H),29) * 8));
		  pctrlreg->dnp = (int32_t)(((int32_t)wrap_around(pctrlreg->sveparef,14) * MAKEWORD(DGAIN1_L, DGAIN1_H))*coeff);
		}
		else
		{
		  pctrlreg->inp = (int32_t)(pctrlreg->inp - (int32_t)(wrap_around((uint32_t)wrap_around(pctrlreg->sveparef,14) * MAKEWORD(PGAIN2_L, PGAIN2_H),29) * 8));
		  pctrlreg->dnp = 0;
		}
	}
	else
	{
		if(PID_SEL2 == 1)
		{
		  coeff = (int16_t)((((float)0x40/((float)DLPF2-0x80) * 4096)*((float)MAKEWORD(DGAIN2_L,DGAIN2_H))) / (float)4096);
		  pctrlreg->inp = (int32_t)(pctrlreg->inp + (int32_t)(wrap_around((uint32_t)wrap_around(pctrlreg->sveparef,14) * MAKEWORD(PGAIN2_L, PGAIN2_H),29) * 8));
		  pctrlreg->dnp = (int32_t)(((int32_t)wrap_around(pctrlreg->sveparef,14) * MAKEWORD(DGAIN2_L, DGAIN2_H))*coeff);
		}
		else
		{
		  pctrlreg->inp = (int32_t)(pctrlreg->inp - (int32_t)(wrap_around((uint32_t)wrap_around(pctrlreg->sveparef,14) * MAKEWORD(PGAIN1_L, PGAIN1_H),29) * 8));
		  pctrlreg->dnp = 0;
		}
		
		
		
	}
}

void sv_ctrl_5kHz(void)
{
	ctrl_loop_tick++;

	switch(ctrl_loop_tick)
	{
		case 1:
			break;
			
		case 2:
			break;
			
		case 3:
			dd();
			break;
		
		case 4:
			agc();
			ctrl_loop_tick = 0;
			break;
		
//		case 5:
//			ctrl_loop_tick = 0;
//			break;
	}
}

void init_zero_reg(void)
{
	uint32_t reg_size;
	
	reg_size = (uint8_t*)(&(pctrlreg->ncal_adj_p_B)) - (uint8_t*)(&pctrlreg->llfnp);
	memset((uint8_t*)(&pctrlreg->llfnp), 0, (uint32_t)reg_size);

	reg_size = (uint8_t*)(&llfnp_L_L) - (uint8_t*)(&pcal_adj_p);
	memset((uint8_t*)(&pcal_adj_p), 0, (uint32_t)reg_size);
	
	if(HALL_MODE == 0)
	{
		pctrlreg->cfout = 0;
		cfout_H = 0;
		cfout_L = 0;
		
		pctrlreg->cfoutb = 0;
		cfoutb_H = 0;
		cfoutb_L = 0;
	}
	
	else if(HALL_MODE == 1)
	{
		pctrlreg->cfout = 0;
		cfout_H = 0;
		cfout_L = 0;
		
		pctrlreg->cfoutb = 0;
		cfoutb_H = 0;
		cfoutb_L = 0;
	}
	pctrlreg->awu = 0;
	pctrlreg->dd_cnt_B = 0;
	pctrlreg->dd_flag_B = 0;
	pctrlreg->dd_recovery_step_B = 0;
	dd_recovery_cnt_H = 0;
	dd_recovery_cnt_L = 0;
	pctrlreg->agc_cnt = 5000;
	pctrlreg->lfgu_lpfnp = 0;
	pctrlreg->lfgu_hpfnp = 0;
	pctrlreg->pcal_adj_p_B = 0xFF;
	pctrlreg->ncal_adj_p_B = 0xFF;
	pcal_adj_p = 0xFF;
	ncal_adj_p = 0xFF;
	SV_MODE = SV_MODE & 0xFE;			// 상위 7bit save
	SV_MODE_p = 0;
}

void hall2svfb(void) 
{
	int16_t ha, hb;
	int16_t hsum, hdiff;
	int16_t hallraw;
	
	if ( HALL_MODE == 1)	// multi hall
	{
		ha = wrap_around(((int16_t)MAKEWORD(HALLA_L, HALLA_H)>>3) - wrap_around(pctrlreg->cfout,11),13);

		hb = (int16_t)((int32_t)wrap_around(((int16_t)MAKEWORD(HALLB_L, HALLB_H)>>3) - wrap_around(pctrlreg->cfoutb,11),13));
		
		hsum = (int16_t)wrap_around((wrap_around((int32_t)ha + (int32_t)hb,13) * (int32_t)MHSUM_GAIN)>>7,14);
		
		hdiff = (int16_t)wrap_around(((int32_t)wrap_around(ha - hb,13) * (int32_t)MAKEWORD(MHDIFF_GAIN_L, MHDIFF_GAIN_H) + (int32_t)2048)>>12,13);

		hallraw = (int16_t)wrap_around((int32_t)hsum*(int32_t)4096/(int32_t)hdiff,13);
	}
	else 	//weighted hall
	{
		hallraw = (int16_t)wrap_around((int16_t)wrap_around(((int32_t)(((int16_t)MAKEWORD(HALLA_L, HALLA_H)>>3) * (int8_t)HALL_RATIO )
						+  (int32_t)(((int16_t)MAKEWORD(HALLB_L, HALLB_H)>>3) * ((int32_t)(128) - (int8_t)HALL_RATIO )))>>7,13) - wrap_around(pctrlreg->cfout,11),13);
	}
	
	HALL_ADC_H = MSB(hallraw << 3);
	HALL_ADC_L = LSB(hallraw << 3);
	pctrlreg->svfb =  (int16_t)wrap_around((int32_t)wrap_around(hallraw - (((int16_t)MAKEWORD(PCAL_L, PCAL_H) + (int16_t)MAKEWORD(NCAL_L, NCAL_H))>>4),13) * (int32_t)pctrlreg->hcal_scale>>12,14);
}

void linearity(void)
{
	uint16_t i;
	int16_t lin[17];
	int16_t lin_input;
	int16_t lin_a, lin_b, lin_c;
	
	if(pctrlreg->sveparef > 4095) lin_input = 4095;
	else if(pctrlreg->sveparef < -4096) lin_input = -4096;
	else lin_input = pctrlreg->sveparef;
		
	lin_input = lin_input + 4096;
	
	int8_t *pCoeff;
	
	uint8_t func_en_lin;
	

	if((MODE & 0x02) == 0x00)
		func_en_lin = (SV_FUNC_EN & 0x80) >> 7;
	else
		func_en_lin = (FRA_FUNC_EN & 0x10) >> 4;

	
	func_en_lin = 1;
	if(func_en_lin)
	{
		pCoeff = (int8_t *)(&LIN0);
		
		lin[0]  = 0xFF80;
		lin[16] = 0x007F;
		
		for(i = 0; i < 15; i++ ) // Lin 15 수정, 240202
		{
			lin[i+1] = *(pCoeff+i) ;
		}
		pctrlreg->lin_n = wrap_around((lin_input) >> 9,5);
		
		lin_a = wrap_around(lin_input - ( 512 * pctrlreg->lin_n ),13);	
	
		lin_b = (int16_t)wrap_around(((int32_t)(lin[pctrlreg->lin_n+1] - lin[pctrlreg->lin_n]) * (int32_t)lin_a) >> 4,18);		// linearity Q 14bit -> 8bit, 240507

		lin_c = wrap_around(pctrlreg->sveparef - (lin[pctrlreg->lin_n] << 5) - lin_b,13);		// linearity Q 14bit -> 8bit, 240507
		
		pctrlreg->svlinfb = wrap_around(pctrlreg->svfb,14) + lin_c;
	}
	else
		pctrlreg->svlinfb = wrap_around(pctrlreg->svfb,14);
}

void pid_err_lin(void)
{
	int16_t err_tmp;
	
	pctrlreg->sveparef = (int16_t)wrap_around((((int32_t)wrap_around(pctrlreg->svref,13) * (int32_t)pctrlreg->svref_scale)>>12 )  + pctrlreg->svref_offs,14);
	linearity();
	err_tmp = (int16_t)wrap_around((int32_t)pctrlreg->sveparef - (int32_t)pctrlreg->svlinfb,14);	// 240423
	pctrlreg->sverr = (int16_t)wrap_around(((int32_t)err_tmp * MAKEWORD(dd_loop_gain_L, dd_loop_gain_H)) >> 12,14);	// 240423
	pctrlreg->sverr_pd = pctrlreg->sverr - (pctrlreg->sveparef >> 1);		// 240423
}

void calc_pos(void)
{
	int32_t lpf_dn;
	int16_t lpf_out;
	int32_t pos_out;
	uint16_t position;
	int16_t lpfb0 = 4096 - MAKEWORD(POS_LPF_A1_L, POS_LPF_A1_H);

	if(MODE == 0x02)
	pos_out = (int16_t)((wrap_around(((int32_t)(pctrlreg->svlinfb) + (int32_t)pctrlreg->pos_offs) * (int32_t)pctrlreg->pos_scale,27) + 1024)>>11) ;
	else
	{
		lpf_dn = (((int32_t)MAKEWORD(POS_LPF_A1_L, POS_LPF_A1_H)*pctrlreg->poslpfnp + 2048)>>12) + pctrlreg->svlinfb;
		lpf_out = (int16_t)((lpf_dn * (int32_t)lpfb0 + 2048)>>12) ;
		pctrlreg->poslpfnp = wrap_around(lpf_dn,24);
		pos_out = (int16_t)((wrap_around(((int32_t)lpf_out + (int32_t)pctrlreg->pos_offs) * (int32_t)pctrlreg->pos_scale,27) + 1024)>>11) ;
	}

	if ( pos_out > 8191 ) 			pos_out = 8191;
	else if ( pos_out < -8192 ) 	pos_out = -8192;
	
	position = (int16_t)((pos_out)<<2);

	POSITION_H = MSB(position);
	POSITION_L = LSB(position);
}

int32_t mul_32(int32_t a, int16_t b, int16_t mul_q)
{
    int32_t a_low = (int32_t)((uint32_t)a & 0xFFFF);
    int32_t a_high = a >> 16;

    int32_t mul_lsb = (a_low * b + (1 << (mul_q - 1))) >> mul_q;
    int32_t mul_msb = (a_high * b) << (16 - mul_q);

    return mul_lsb + mul_msb;
}

void sv_ctrl(void)
{
	int32_t in, dn;
	int32_t pout, iout, dout, pid;
	
	int32_t lpfn;
	
	int16_t lgacomp_in;	// lgacomp 관련 변수 추가, 240126 // 240404 err_pd 추가
	int16_t lpfb0;
	
	uint16_t pgain, igain, dgain, dlpf;
	uint8_t pid_sel;
	
	int16_t error_p, error_i, error_d, ref_add;
	
	if((PLANT_FRA_SET) && (MODE == 0x02))
	{
		pgain = 0x0800;
		igain = 0x0000;
		dgain = 0x0000;
		dlpf = 0x0000;
		pid_sel = 0;
	}
	else
	{
		if(SV_MODE_p == 1)
		{
			pgain = MAKEWORD(PGAIN2_L, PGAIN2_H);
			igain = MAKEWORD(IGAIN2_L, IGAIN2_H);
			dgain = MAKEWORD(DGAIN2_L, DGAIN2_H);
			dlpf = DLPF2;
			pid_sel = PID_SEL2;
		}
		else
		{
			pgain = MAKEWORD(PGAIN1_L, PGAIN1_H);
			igain = MAKEWORD(IGAIN1_L, IGAIN1_H);
			dgain = MAKEWORD(DGAIN1_L, DGAIN1_H);
			dlpf = DLPF1;
			pid_sel = PID_SEL1;
		}
	}
	if(pid_sel == 1)
		ref_add = (int16_t)(pctrlreg->sveparef >> 1);
	else
		ref_add = 0;
	
	error_p = pctrlreg->sverr - ref_add;
	error_i = pctrlreg->sverr;
	error_d = pctrlreg->sverr - ref_add;
		
	pout = wrap_around((int32_t)pgain * (int32_t)error_p,29)>>11;
	dn = wrap_around((int32_t)dgain * (int32_t)error_d + wrap_around(mul_32(pctrlreg->dnp, (int16_t)dlpf, 7),29),29);
	dout = wrap_around((dn - pctrlreg->dnp)>>8,21);
	pctrlreg->dnp = dn;
	in = ((int32_t)igain * ((int32_t)error_i - (int32_t)pctrlreg->awu)) + pctrlreg->inp;	// I Gain 수정, 240124
	iout = wrap_around((in)>>13,19);
	pctrlreg->inp = in;
	
	pid = wrap_around(pout + iout + dout,21);
	
	if(pid>32767)		lgacomp_in = 32767;
	else if(pid<-32768)	lgacomp_in = -32768;
	else 				lgacomp_in = pid;
	
	if((PLANT_FRA_SET) && (MODE == 0x02))		// Plant FRA Bypass, 240529
		pid = lgacomp_in;
	else
		pid = (int32_t)(((int32_t)lgacomp_in * MAKEWORD(LGACOMP_L, LGACOMP_H)) >> 12);				// lgacomp 추가, 240126
	
	if(pid>32767)		pctrlreg->pidout = 32767;
	else if(pid<-32768)	pctrlreg->pidout = -32768;
	else 				pctrlreg->pidout = pid;
	
	if((PLANT_FRA_SET) && (MODE == 0x02))		// Plant FRA Bypass, 240529
	{
		pctrlreg->lpf2out = pctrlreg->pidout;
	}
	else
	{
		lpfb0 = 0x1000 - MAKEWORD(LPF1_A1_L, LPF1_A1_H);
		
		lpfn = wrap_around((int32_t)((pctrlreg->lpf1np * (int32_t)MAKEWORD(LPF1_A1_L, LPF1_A1_H))>>12) + pctrlreg->pidout,24);	// 형 변환 오류 수정, 240125
		pctrlreg->lpf1np = lpfn;
		pctrlreg->lpf1out = (int16_t)(wrap_around(lpfn * (int32_t)lpfb0,28)>>12);
		
		lpfb0 = 0x1000 - MAKEWORD(LPF2_A1_L, LPF2_A1_H);
		
		lpfn = wrap_around((int32_t)((pctrlreg->lpf2np * (int32_t)MAKEWORD(LPF2_A1_L, LPF2_A1_H))>>12) + pctrlreg->lpf1out,24);	// 형 변환 오류 수정, 240125
		pctrlreg->lpf2np = lpfn;
		pctrlreg->lpf2out = (int16_t)(wrap_around(lpfn * (int32_t)lpfb0,28)>>12);
	}
}

void biqf_awu(void)
{
	int32_t biqfdn;
	int32_t aout[2], bout[3];
	int16_t vout;
	int16_t sv_limit;
	int32_t awu_temp;
	int16_t vdac;
	
	uint8_t func_en_biqf;
	uint8_t func_en_biqf2;
	
	if((PLANT_FRA_SET) && (MODE == 0x02))
	{
		func_en_biqf = 0;
		func_en_biqf2 = 0;
	}
	else
	{	
		func_en_biqf = SV_FUNC_EN & 0x20;
		func_en_biqf2 = SV_FUNC_EN & 0x40;
	}
	if(func_en_biqf == 0x20)
	{
		aout[0] = mul_32(pctrlreg->biqfnp1[0], (int16_t)MAKEWORD(BIQF1_A1_L, BIQF1_A1_H), 14);
		aout[1] = mul_32(pctrlreg->biqfnp1[1], (int16_t)MAKEWORD(BIQF1_A2_L, BIQF1_A2_H), 14);
		biqfdn =  aout[0] + aout[1] + pctrlreg->lpf2out;
		bout[0] = mul_32(biqfdn, (int16_t)MAKEWORD(BIQF1_B0_L, BIQF1_B0_H), 14); 
		bout[1] = mul_32(pctrlreg->biqfnp1[0], (int16_t)MAKEWORD(BIQF1_B1_L, BIQF1_B1_H), 14);
		bout[2] = mul_32(pctrlreg->biqfnp1[1], (int16_t)MAKEWORD(BIQF1_B2_L, BIQF1_B2_H), 14);
		pctrlreg->ctrlout1 = (int16_t)(bout[0]+bout[1]+bout[2]);
		pctrlreg->biqfnp1[1] = pctrlreg->biqfnp1[0];
		pctrlreg->biqfnp1[0] = biqfdn;
	}
	else
		pctrlreg->ctrlout1 = pctrlreg->lpf2out;

	if(func_en_biqf2 == 0x40)
	{
		aout[0] = mul_32(pctrlreg->biqfnp2[0], (int16_t)MAKEWORD(BIQF2_A1_L, BIQF2_A1_H), 14);
		aout[1] = mul_32(pctrlreg->biqfnp2[1], (int16_t)MAKEWORD(BIQF2_A2_L, BIQF2_A2_H), 14);
		biqfdn =  aout[0] + aout[1] + pctrlreg->ctrlout1;
		bout[0] = mul_32(biqfdn, (int16_t)MAKEWORD(BIQF2_B0_L, BIQF2_B0_H), 14); 
		bout[1] = mul_32(pctrlreg->biqfnp2[0], (int16_t)MAKEWORD(BIQF2_B1_L, BIQF2_B1_H), 14);
		bout[2] = mul_32(pctrlreg->biqfnp2[1], (int16_t)MAKEWORD(BIQF2_B2_L, BIQF2_B2_H), 14);
		pctrlreg->ctrlout2 = (int16_t)(bout[0]+bout[1]+bout[2]);
		pctrlreg->biqfnp2[1] = pctrlreg->biqfnp2[0];
		pctrlreg->biqfnp2[0] = biqfdn;
	}
	else
		pctrlreg->ctrlout2 = pctrlreg->ctrlout1;

	
	sv_limit = (int16_t)MAKEWORD(SV_DAC_LIMIT_L, SV_DAC_LIMIT_H);
	if(pctrlreg->ctrlout2 > sv_limit )	
	{
		vout = sv_limit;
	}
	else if(pctrlreg->ctrlout2 < -(sv_limit + 1) )
	{
		vout = -sv_limit;
	}
	else 
	{
		vout = pctrlreg->ctrlout2;
	}
	
	
	vdac = (vout + 4096) << 3;	// offset binary format, 3 shift 추가, 240202
	VDAC_H = MSB(vdac);
	VDAC_L = LSB(vdac);
	
	
	awu_temp = wrap_around((int32_t)(pctrlreg->ctrlout2 - vout) * ANTI_WIND_GAIN,24)>>4;
	if(awu_temp > 32767) pctrlreg->awu = 32767;
	else if(awu_temp < -32768) pctrlreg->awu = -32768;
	else pctrlreg->awu = (int16_t)awu_temp;
}

void coil_flux(void)	// Multi Hall Coil Flux 연산 추가, 240123
{
	int32_t cflpfn; 			// cf lpf n
	int16_t cv_in, cv_out; 		// cf lpf in, out
	int16_t cfslopea, cfslopeb, cfslope; // cf slope					
	int16_t hcf, hcfb; 			// hall by coil flux		
	int16_t cflpfb0; 			// coil flux lpf b0 coeff
	
	uint8_t func_en_cf;
	
	if(MODE == 0x02)
		func_en_cf = FRA_FUNC_EN & 0x01;
	else
		func_en_cf = SV_FUNC_EN & 0x01;
	
	if(func_en_cf)
	{
		cflpfb0 = 4096 - MAKEWORD(CF_LPF_A1_L, CF_LPF_A1_H);
		cv_in = (int16_t)(wrap_around((int16_t)MAKEWORD(VDAC_L, VDAC_H) >> 3,13));
		cflpfn = wrap_around((int32_t)((pctrlreg->cflpfnp * MAKEWORD(CF_LPF_A1_L, CF_LPF_A1_H))>>12) + cv_in,24);	// 16bit -> 32bit 형 변환 추가, 240123
		cv_out = (int16_t)wrap_around((cflpfn*(int32_t)cflpfb0)>>12,13);
		pctrlreg->cflpfnp = cflpfn;
		
		if(HALL_MODE == 1)	// Multi Hall Mode
		{
			cfslopea = (int16_t)((int16_t)(int8_t)CF_RATIO_TOP * (int16_t)((int8_t)CF_TOP));
			cfslopeb = (int16_t)((int16_t)(int8_t)CF_RATIO_BOT * (int16_t)((int8_t)CF_BOT));
			cfslope = (int16_t)(wrap_around(((int32_t)(cfslopea -  cfslopeb) * wrap_around(pctrlreg->sveparef,14)),29)>>13);
			hcf = cfslope + cfslopeb;
			hcf = wrap_around(hcf >> 7,9);
	
			cfslopea = (int16_t)((int16_t)(int8_t)CF_RATIO_TOP * (int16_t)((int8_t)CF_TOP_B));
			cfslopeb = (int16_t)((int16_t)(int8_t)CF_RATIO_BOT * (int16_t)((int8_t)CF_BOT_B));
			cfslope = (int16_t)(wrap_around(((int32_t)(cfslopea -  cfslopeb) * wrap_around(pctrlreg->sveparef,14)),29)>>13);
			hcfb = cfslope + cfslopeb;
			hcfb = wrap_around(hcfb >> 7,9);
			
			pctrlreg->cfout =  (int16_t)wrap_around(wrap_around((int32_t)hcf * (int32_t)cv_out,22)>>12,10);
			pctrlreg->cfoutb = (int16_t)wrap_around(wrap_around((int32_t)hcfb * (int32_t)cv_out,22)>>12,10);
		}
		else				// Weighted Hall Mode
		{
			cfslopea = (int16_t)((int16_t)(int8_t)CF_RATIO_TOP * (int16_t)((int8_t)CF_TOP));
			cfslopeb = (int16_t)((int16_t)(int8_t)CF_RATIO_BOT * (int16_t)((int8_t)CF_BOT));
			cfslope = (int16_t)(wrap_around((int32_t)(cfslopea -  cfslopeb) * wrap_around(pctrlreg->sveparef,14),29)>>13);
			hcf = cfslope + cfslopeb;
			hcf = wrap_around(hcf >> 7,9);
			pctrlreg->cfout = (int16_t)wrap_around(wrap_around((int32_t)hcf * (int32_t)cv_out,22)>>12,10);
		}
	}
	else
	{
		pctrlreg->cfout = 0;
		pctrlreg->cfoutb = 0;
	}
}

void ex_epa(void)
{
	int16_t epa_dn;

	if((PCAL_ADJ != pctrlreg->pcal_adj_p_B) || (NCAL_ADJ != pctrlreg->ncal_adj_p_B))
	{
		run_epa = 1;
		pctrlreg->pcal_adj_p_B = PCAL_ADJ;
		pctrlreg->ncal_adj_p_B = NCAL_ADJ;
	}
	else
		run_epa = 0;
	
	if(MODE == 0x02)
		if((FRA_FUNC_EN & 0x04) == 0x00)
			run_epa = 0;
	
	if(run_epa == 1)
	{
		epa_dn = (int16_t)(256-(int8_t)PCAL_ADJ -(int8_t)NCAL_ADJ) * 16;	// ex_epa 구조 간소화 진행, 240131
		
		pctrlreg->svref_scale = (int16_t)(epa_dn);
		pctrlreg->svref_offs =  ((int16_t)((int8_t)NCAL_ADJ - (int8_t)PCAL_ADJ) * 16);
	
		pctrlreg->pos_scale =   (int16_t)(4096 * 4096 / epa_dn);
		pctrlreg->pos_offs  = (((int16_t)((int8_t)PCAL_ADJ - (int8_t)NCAL_ADJ)) * 16);	
	}
}

void hall_scale(void)
{
	pctrlreg->hcal_scale = (uint16_t)(((int32_t)4096*(int32_t)4096 / (int32_t)(((int16_t)MAKEWORD(PCAL_L, PCAL_H)>>3) - ((int16_t)MAKEWORD(NCAL_L, NCAL_H)>>3))) << 1);
}


void llf(void)
{
	int16_t llf_b0;
	int32_t llf_dn;
	int16_t llf_in;
	int16_t llf_out;
	int16_t llf_out_limit;	
	int16_t target;
	
	
	llf_b0 = SL_SLOPE;
		
	target = (int16_t)MAKEWORD(TARGET_L, TARGET_H);
	llf_in = (int16_t)(target >> 2);
	
	if((llf_in != (int16_t)MAKEWORD(target_p_L, target_p_H)))
	//if((llf_in != (int16_t)MAKEWORD(target_p_L, target_p_H))&&(pctrlreg->func_en_sl == 1))
	{
		if(pctrlreg->func_en_sl)
		{
			if(pctrlreg->sl_status == 0)
			{
				pctrlreg->llfnp = (int32_t)((((int32_t)pctrlreg->llfout*4096) / ((int32_t)llf_b0*32))<<6);
			}
			pctrlreg->sl_status = 1;
		}
		target_p_L = LSB(llf_in);
		target_p_H = MSB(llf_in);
	}

	if((pctrlreg->sl_status == 1)&&(pctrlreg->func_en_sl == 1))
	{
		llf_dn = (int32_t)(llf_in>>1) + mul_32(pctrlreg->llfnp, (16384-llf_b0), 14);	// int32_t -> int16_t, 240226
		llf_out = (int16_t)mul_32(llf_dn, llf_b0, 13);	// int32_t -> int16_t, 240226
		pctrlreg->llfnp = llf_dn;
		if ( llf_out > 8191 ) 		llf_out_limit = 8191;
		else if ( llf_out < -8192 ) llf_out_limit = -8192;
		else 						llf_out_limit = llf_out;
		
		pctrlreg->llfout = llf_out_limit;
	
		if(((llf_in - 5) < pctrlreg->llfout)&&((llf_in + 5) > pctrlreg->llfout)) pctrlreg->sl_status = 0;
		
	}
	else
	{
		if(pctrlreg->func_en_llf == 1)
		{
			llf_dn = (int32_t)(llf_in>>1) + mul_32(pctrlreg->llfnp, (int16_t)MAKEWORD(LLF_A1_L, LLF_A1_H), 14);	// int32_t -> int16_t, 240226
			llf_out = (int16_t)(mul_32(llf_dn, (int16_t)MAKEWORD(LLF_B0_L, LLF_B0_H), 13) + mul_32(pctrlreg->llfnp, (int16_t)MAKEWORD(LLF_B1_L, LLF_B1_H), 13));	// int32_t -> int16_t, 240226
			pctrlreg->llfnp = llf_dn;	
			if ( llf_out > 8191 ) 		llf_out_limit = 8191;
			else if ( llf_out < -8192 ) llf_out_limit = -8192;
			else 						llf_out_limit = llf_out;
			
			pctrlreg->llfout = llf_out_limit;
		}
	else
		pctrlreg->llfout = llf_in;
	}
}

void pref(void)
{
	int32_t aout[2], bout[3];
	int32_t pref_dn;
		
	if(pctrlreg->func_en_pref == 1)
	{
		aout[0] = mul_32(pctrlreg->prefnp[0], (int16_t)MAKEWORD(PREF_A1_L, PREF_A1_H), 14); 
		aout[1] = mul_32(pctrlreg->prefnp[1], (int16_t)MAKEWORD(PREF_A2_L, PREF_A2_H), 14); 
		pref_dn =  aout[0] + aout[1] + ((int32_t)pctrlreg->llfout>>1);
		bout[0] = mul_32((int32_t)pref_dn, (int16_t)MAKEWORD(PREF_B0_L, PREF_B0_H), 13); 
		bout[1] = mul_32(pctrlreg->prefnp[0], (int16_t)MAKEWORD(PREF_B1_L, PREF_B1_H), 13); 
		bout[2] = mul_32(pctrlreg->prefnp[1], (int16_t)MAKEWORD(PREF_B2_L, PREF_B2_H), 13); 
		pctrlreg->prefilterout = (int16_t)(bout[0]+bout[1]+bout[2]);
		pctrlreg->prefnp[1] = pctrlreg->prefnp[0];
		pctrlreg->prefnp[0] = pref_dn;	
	}
	else pctrlreg->prefilterout = pctrlreg->llfout;

	pctrlreg->svref = (int16_t)(wrap_around(pctrlreg->prefilterout>>1,13));
	SERVO_REF_H = MSB((pctrlreg->prefilterout << 1) & 0xBFFC);
	SERVO_REF_L = LSB((pctrlreg->prefilterout << 1) & 0xBFFC);
}


int16_t position;
void dd(void)
{		
	if(pctrlreg->func_en_dd)
		dd_detection();
	else
	{
		dd_cnt = 0;
		pctrlreg->dd_dir_B = 0;
		dd_recovery_cnt_H = 0;
		dd_recovery_cnt_L = 0;
		pctrlreg->dd_recovery_step_B = 0;
		dd_flag = 0;
	}
}

void dd_detection(void)						//setting + flag : 1byte * 6
{
	position = ((int16_t)MAKEWORD(POSITION_L, POSITION_H) >> 3);
	if((dd_flag != 0x01)&&(DD_MODE == 0x00))		//dd not detected
	{
		pctrlreg->dd_recovery_step_B = 0;
		dd_recovery_cnt_H = 0;
		dd_recovery_cnt_L = 0;
		if(pctrlreg->sverr < 0) 
		{
			error_less_than_zero();
		}
		else 
		{
			error_more_than_zero();
		}
		dd_cnt_compare();
	}
	else					//dd detected loop gain recover
	{						//osc loop gain
		if(DD_MODE == 0x00) loop_gain_recover_0();
		else 
		{
			pctrlreg->dd_recovery_step_B = 0;
			dd_recovery_cnt_H = 0;
			dd_recovery_cnt_L = 0;
			if(pctrlreg->sverr < 0) 
			{
				error_less_than_zero();
			}
			else 
			{
				error_more_than_zero();
			}
			dd_cnt_compare();
			loop_gain_recover_1();
		}
	}
}

void error_less_than_zero(void)
{
	int16_t diff;
	int16_t dd_th;
	
	dd_th = wrap_around((int16_t)DD_TH << 3,11);
	diff = wrap_around(-pctrlreg->sverr,13);
	
	if(diff >= dd_th)
	{
		if(pctrlreg->dd_dir_B == 0)
		{
			dd_cnt = dd_cnt + 1;
			pctrlreg->dd_dir_B = 1;
			pctrlreg->dd_clear_timer = 0;
		}
	}
	else if(position >= 4090)
	{
		if(pctrlreg->dd_dir_B == 0)
		{
			dd_cnt = dd_cnt + 1;
			pctrlreg->dd_dir_B = 1;
			pctrlreg->dd_clear_timer = 0;
		}
	}
}

void error_more_than_zero(void)
{
	int16_t diff;
	int16_t dd_th;
	
	dd_th = wrap_around((int16_t)DD_TH << 3,11);
	diff = wrap_around(pctrlreg->sverr,13);
	
	if(diff >= dd_th)
	{
		if(pctrlreg->dd_dir_B == 1)
		{
			dd_cnt = dd_cnt + 1;
			pctrlreg->dd_dir_B = 0;
			pctrlreg->dd_clear_timer = 0;
		}
	}
	else if(position <= -4090)
	{
		if(pctrlreg->dd_dir_B == 1)
		{
			dd_cnt = dd_cnt + 1;
			pctrlreg->dd_dir_B = 0;
			pctrlreg->dd_clear_timer = 0;
		}
	}
}

void dd_cnt_compare(void)
{
	uint16_t loop_gain;
	
	if(pctrlreg->dd_clear_timer++ < 1250)	//250ms 	// dd 250ms check
	{
		if(dd_cnt >= DD_CNT_LIMIT)		//dd detected
		{
			dd_cnt = 0;
			pctrlreg->dd_dir_B = 0;
			pctrlreg->dd_clear_timer = 0;
			if(DD_MODE == 0x00)
			{
				loop_gain = (int16_t)(((int32_t)DD_GAIN_RATIO * 4096) >> 7);
				dd_flag = 1;
				dd_loop_gain_H = MSB(loop_gain);
				dd_loop_gain_L = LSB(loop_gain);
			}
			else  
			{
				if(dd_flag < 3) dd_flag = dd_flag + 1;
			}
		}
	}
	else
	{
		dd_cnt = 0;
		pctrlreg->dd_dir_B = 0;
		pctrlreg->dd_clear_timer = 0;
	}
}

void loop_gain_recover_0(void)
{
	uint16_t loop_gain;
	uint16_t dd_recovery_cnt;
	int16_t gain_set;
	
	dd_recovery_cnt = MAKEWORD(dd_recovery_cnt_L, dd_recovery_cnt_H);
	dd_recovery_cnt++;
	
	if(dd_recovery_cnt >= (int16_t)DD_TIMESET*5)	//set time 1code = 1ms
	{
		pctrlreg->dd_recovery_step_B++;
		dd_recovery_cnt = 0;
		gain_set = wrap_around((int16_t)(((int32_t)DD_GAIN_RATIO * 4096) >> 7),14);
		
		
		if(pctrlreg->dd_recovery_step_B == 1)
		{
			loop_gain = gain_set + ((4096 - gain_set) >> 2);
		}
		else if(pctrlreg->dd_recovery_step_B == 2)
		{
			loop_gain = gain_set + ((4096 - gain_set) >> 1);
		}
		else if(pctrlreg->dd_recovery_step_B == 3)
		{
			loop_gain = gain_set + (((4096 - gain_set) >> 2) * 3);
		}
		else
		{
			loop_gain = 0x1000;
			dd_recovery_cnt = 0;
			pctrlreg->dd_recovery_step_B = 0;
			dd_flag = 0;
		}
		dd_loop_gain_H = MSB(loop_gain);
		dd_loop_gain_L = LSB(loop_gain);
	}
	dd_recovery_cnt_H = MSB(dd_recovery_cnt);
	dd_recovery_cnt_L = LSB(dd_recovery_cnt);
}

void loop_gain_recover_1(void)
{
	uint16_t loop_gain;

	if(dd_flag == 0)
	{
		loop_gain = 4096;
	}
	else if(dd_flag == 1)
	{
		loop_gain = 2048;
	}
	else if(dd_flag == 2)
	{
		loop_gain = 1453;
	}
	else
	{
		loop_gain = 0;
	}
	dd_loop_gain_H = MSB(loop_gain);
	dd_loop_gain_L = LSB(loop_gain);
}

void apgc(void)
{
	int16_t cal_temp_buffer;

	if(pctrlreg->lfgu_input_p != pctrlreg->svref)
	{
		pctrlreg->agc_cnt = 0;
		cal_temp_buffer = wrap_around((int16_t)abs(pctrlreg->lfgu_input_p - pctrlreg->svref),13);
		
		if(cal_temp_buffer < ((int16_t)AGC_TH))
		{
			SV_MODE = 1;
		}
		else
		{
			SV_MODE = 0;
		}
		pctrlreg->lfgu_input_p = pctrlreg->svref;
	}
	else 
	{
		pctrlreg->agc_cnt++;
		cal_temp_buffer = (int16_t)AGC_CNT_TH * 25;
		if(pctrlreg->agc_cnt >= cal_temp_buffer)
		{
			SV_MODE = 0;
		}
	}
	if(pctrlreg->agc_cnt > 5000) pctrlreg->agc_cnt = 5000;

}
void lfgu(void)
{
	int32_t hpf_node_out, lpf_node_out;
	int16_t	hpf_out, lpf_out;
	int16_t cal_temp;
	
	hpf_node_out = wrap_around(((int32_t)pctrlreg->svref) + ((2045*(int32_t)pctrlreg->lfgu_hpfnp)>>11),24);
	hpf_out = (int16_t)(((int32_t)pctrlreg->svref) - ((3*hpf_node_out)>>11));
	pctrlreg->lfgu_hpfnp = hpf_node_out;
	pctrlreg->lfgu_hpf_out = wrap_around(hpf_out,13);
	
	lpf_node_out = wrap_around((int32_t)hpf_out + ((1861*(int32_t)pctrlreg->lfgu_lpfnp)>>11),24);
	lpf_out = (int16_t)((187*lpf_node_out)>>11);
	pctrlreg->lfgu_lpfnp = lpf_node_out;
	pctrlreg->lfgu_lpf_out = wrap_around(lpf_out,13);
	
	cal_temp = (int16_t)(((int32_t)pctrlreg->lfgu_input_p * lpf_out)>>15);
	if(cal_temp < 0)
	{
		pctrlreg->agc_cnt = 0;
		pctrlreg->lfgu_input_p = lpf_out;
	}
	else if(lpf_out == 0)
	{
		pctrlreg->agc_cnt = 0;
	}
	else
	{
		pctrlreg->lfgu_input_p = lpf_out;
		pctrlreg->agc_cnt++;
	}
	
	if(pctrlreg->agc_cnt > 0x1FFF) pctrlreg->agc_cnt = 0x1FFF;
	
	if(pctrlreg->agc_cnt < 2)
	{
		pctrlreg->agc_cnt_max = pctrlreg->agc_cnt_p;
	}
	else
	{
		pctrlreg->agc_cnt_p = pctrlreg->agc_cnt;
	}
	
	
	if(pctrlreg->agc_cnt_max > (int16_t)AGC_TH)
	{
		SV_MODE = 1;
	}
	else
	{
		SV_MODE = 0;
	}
}

void agc(void)										//setting : 1byte * 3, 2byte * 2
{	
		
	if(pctrlreg->func_en_agc)
	{
		if(AGC_MODE == 0) apgc();
		else lfgu();
	}
}
	


