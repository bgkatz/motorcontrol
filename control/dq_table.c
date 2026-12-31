/*
 * dq_table.c - the generated d/q table, if this build has one
 *
 * The only file that includes the generated header (see dq_table.h).
 */
#include "dq_table.h"

#ifdef DQ_TABLE_HEADER
#include DQ_TABLE_HEADER

int dq_table_present(void){return 1;}
float dq_table_i_max(void){return DQ_PSI_I_MAX;}
float dq_table_r_phase(void){return DQ_PSI_R_PHASE;}

void dq_table_lookup(float v_phase_max, float speed, float pct, float r_phase, DqTableOut *out){
	/* The generated lookup takes the bus voltage and applies the voltage
	 * fraction the table was made with: Vm = VOLTAGE_FRACTION * vdc / sqrt(3).
	 * Give it the bus voltage that makes Vm the limit asked for */
	dq_psi_out_t o;
	dq_psi_lookup(v_phase_max*(1.7320508f/DQ_PSI_VOLTAGE_FRACTION), speed, pct, r_phase, &o);
	out->i_d = o.id;
	out->i_q = o.iq;
	out->torque = o.torque;
	out->torque_envelope = o.torque_envelope;
}

#else

int dq_table_present(void){return 0;}
float dq_table_i_max(void){return 0.0f;}
float dq_table_r_phase(void){return 0.0f;}

void dq_table_lookup(float v_phase_max, float speed, float pct, float r_phase, DqTableOut *out){
	out->i_d = 0.0f;
	out->i_q = 0.0f;
	out->torque = 0.0f;
	out->torque_envelope = 0.0f;
}

#endif
