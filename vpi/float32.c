// SPDX-License-Identifier: MIT
// Copyright (c) 2011-2013, 2026 Alexey Panteleev

#include <vpi_user.h>
#include <math.h>

static void error_message(vpiHandle callh, const char* msg)
{
    vpi_printf("ERROR: %s:%d: ", vpi_get_str(vpiFile, callh),
               (int)vpi_get(vpiLineNo, callh));
    vpi_printf(msg, vpi_get_str(vpiName, callh));
    vpi_control(vpiFinish, 1);
}

static void usage_error(vpiHandle callh) {
	error_message(callh, "%s requires 2 32-bit arguments.\n");
	return;
}

static int flop_compiletf(char*)
{
    vpiHandle callh = vpi_handle(vpiSysTfCall, 0);
    vpiHandle argv = vpi_iterate(vpiArgument, callh);
    vpiHandle arg;
	
	int nargs = 0;
	
	while(0 != (arg = vpi_scan(argv))) {
		nargs ++;
		if (vpi_get(vpiSize, arg) != 32) {
	        usage_error(callh);
            vpi_printf("(previous) argument %d is %d bits wide\n", nargs, vpi_get(vpiSize, arg));
			return 0;
		}
		
		vpi_put_userdata(callh, (void*) arg);
	}
	
	if(nargs != 2) {
		usage_error(callh);
		return 0;
	}
	
	return 0;
}

typedef float (*floatfunc)(float, float);

static float fadd_impl(float a, float b) {
	return a + b;
}

static float fsub_impl(float a, float b) {
	return a - b;
}

static float fmul_impl(float a, float b) {
	return a * b;
}

static float fmin_impl(float a, float b) {
	// IEEE 754 minimum (Std 5.3.1): the numerically smaller operand,
	// treating -0 as smaller than +0.  Matches the RTL's canonical zero
	// sign (MIN of +0/-0 -> -0); on a +0/-0 tie the old operand-2
	// tie-break returned +0 for MIN(-0, +0), a genuine RTL-vs-VPI
	// divergence.  NaN handling is unchanged: the non-NaN operand wins,
	// both-NaN -> operand 1.
	if (isnan(b)) return a;
	if (isnan(a)) return b;
	if (a < b) return a;
	if (a > b) return b;
	// a == b: only +0 vs -0 can carry distinct bit patterns; IEEE -> -0
	return signbit(a) ? a : b;
}

static float fmax_impl(float a, float b) {
	// IEEE 754 maximum (Std 5.3.1): the numerically greater operand,
	// treating +0 as greater than -0.  Matches the RTL's canonical zero
	// sign (MAX of +0/-0 -> +0); on a +0/-0 tie the old operand-2
	// tie-break returned -0 for MAX(+0, -0), a genuine RTL-vs-VPI
	// divergence.  NaN handling is unchanged: the non-NaN operand wins,
	// both-NaN -> operand 1.
	if (isnan(b)) return a;
	if (isnan(a)) return b;
	if (a > b) return a;
	if (a < b) return b;
	// a == b: only +0 vs -0 can carry distinct bit patterns; IEEE -> +0
	return signbit(a) ? b : a;
}

typedef union {
    unsigned long intval;
    float floatval;
} floatconv;

static int calltf_generic(floatfunc f) {
	vpiHandle callh = vpi_handle(vpiSysTfCall, 0);
    vpiHandle argv  = vpi_iterate(vpiArgument, callh);
	vpiHandle arg;
    s_vpi_value value;
	
	float arg1;
	float arg2;
	int bmask = 0;
	floatconv conv;
	
	arg = vpi_scan(argv);
	value.format = vpiVectorVal;
	vpi_get_value(arg, &value);
	conv.intval = value.value.vector->aval;
	arg1 = conv.floatval;
	bmask |= value.value.vector->bval;
	
	arg = vpi_scan(argv);
	value.format = vpiVectorVal;
	vpi_get_value(arg, &value);
	conv.intval = value.value.vector->aval;
	arg2 = conv.floatval;
	bmask |= value.value.vector->bval;
	
	//vpi_printf("fadd called with args %f and %f\n", arg1, arg2);
	
	if(bmask)
	{
		// propagate any X or Z to {32{1'bX}}
		value.value.vector->aval = 0xffffffff;
		value.value.vector->bval = 0xffffffff;
		//vpi_printf("propagating X\n");
	}
	else
	{
		float result = f(arg1, arg2);
		conv.floatval = result;
		value.value.vector->aval = conv.intval;
		//vpi_printf("saving result = %f\n", result);
	}
	
	vpi_put_value(callh, &value, 0, vpiNoDelay);
	
	return 0;
	
}

static int fadd_calltf(char*)
{
	return calltf_generic(fadd_impl);
}

static int fsub_calltf(char*)
{
	return calltf_generic(fsub_impl);
}

static int fmul_calltf(char*)
{
	return calltf_generic(fmul_impl);
}

static int fmin_calltf(char*)
{
	return calltf_generic(fmin_impl);
}

static int fmax_calltf(char*)
{
	return calltf_generic(fmax_impl);
}

void fadd_register()
{
	s_vpi_systf_data tf_data;
	
	tf_data.type      = vpiSysFunc;
	tf_data.sysfunctype = vpiSizedFunc;
	tf_data.tfname    = "$fadd";
	tf_data.calltf    = fadd_calltf;
	tf_data.compiletf = flop_compiletf;
	tf_data.sizetf    = 0;
	tf_data.user_data = 0;
	vpi_register_systf(&tf_data);
}

void fsub_register()
{
	s_vpi_systf_data tf_data;
	
	tf_data.type      = vpiSysFunc;
	tf_data.sysfunctype = vpiSizedFunc;
	tf_data.tfname    = "$fsub";
	tf_data.calltf    = fsub_calltf;
	tf_data.compiletf = flop_compiletf;
	tf_data.sizetf    = 0;
	tf_data.user_data = 0;
	vpi_register_systf(&tf_data);
}

void fmul_register()
{
	s_vpi_systf_data tf_data;
	
	tf_data.type      = vpiSysFunc;
	tf_data.sysfunctype = vpiSizedFunc;
	tf_data.tfname    = "$fmul";
	tf_data.calltf    = fmul_calltf;
	tf_data.compiletf = flop_compiletf;
	tf_data.sizetf    = 0;
	tf_data.user_data = 0;
	vpi_register_systf(&tf_data);
}

void fmin_register()
{
	s_vpi_systf_data tf_data;
	
	tf_data.type      = vpiSysFunc;
	tf_data.sysfunctype = vpiSizedFunc;
	tf_data.tfname    = "$fmin";
	tf_data.calltf    = fmin_calltf;
	tf_data.compiletf = flop_compiletf;
	tf_data.sizetf    = 0;
	tf_data.user_data = 0;
	vpi_register_systf(&tf_data);
}

void fmax_register()
{
	s_vpi_systf_data tf_data;
	
	tf_data.type      = vpiSysFunc;
	tf_data.sysfunctype = vpiSizedFunc;
	tf_data.tfname    = "$fmax";
	tf_data.calltf    = fmax_calltf;
	tf_data.compiletf = flop_compiletf;
	tf_data.sizetf    = 0;
	tf_data.user_data = 0;
	vpi_register_systf(&tf_data);
}

void (*vlog_startup_routines[])() = {
    fadd_register,
    fsub_register,
	fmul_register,
	fmin_register,
	fmax_register,
    0
};
