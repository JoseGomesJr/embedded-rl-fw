/*
 * Ponte RLtools (C++17, header-only) -> ABI C de policy.h. Único arquivo que inclui o RLtools.
 *
 * Adaptado de embedded-rl-quantized/app/src/policy.cpp, com o mesmo device (arm::OPT: laços C++
 * sem intrínsecas, que também servem no Xtensa) e as mesmas flags (-O3 -ffast-math), as do
 * reference.h. O artefato (checkpoint.h + reference.h) vem de POLICY_ARTIFACT (CMakeLists.txt);
 * com POLICY_W8A32 a densa usa o kernel int8 do fork no lugar do opt.h.
 */
#include <rl_tools/operations/arm.h>
#include <rl_tools/nn/layers/dense/operations_arm/opt.h>
#ifdef POLICY_W8A32
#include <rl_tools/nn/layers/dense/operations_w8a32.h>
#endif
#include <rl_tools/nn/layers/td3_sampling/operations_generic.h>
#include <rl_tools/nn_models/mlp/operations_generic.h>
#include <rl_tools/nn_models/sequential/operations_generic.h>

#ifndef RL_TOOLS_NAMESPACE_WRAPPER
#define RL_TOOLS_NAMESPACE_WRAPPER
#endif

#include "checkpoint.h"
#include "reference.h"

#include "policy.h"

namespace rlt = rl_tools;
namespace ref = balancer_reference;

using DEVICE = rlt::devices::arm::OPT<rlt::devices::DefaultARMSpecification>;
using TI = typename DEVICE::index_t;
using RNG = typename DEVICE::SPEC::RANDOM::ENGINE<>;
using ACTOR = policy::TYPE;
using T = typename ACTOR::SPEC::TYPE_POLICY::DEFAULT;

static_assert(ACTOR::INPUT_SHAPE::LAST == ref::OBS_DIM, "dimensão da observação");
static_assert(ACTOR::OUTPUT_SHAPE::LAST == ref::ACTION_DIM, "dimensão da ação");

static DEVICE device;
static RNG rng;
static ACTOR::template Buffer<false> buffer;
static rlt::Tensor<rlt::tensor::Specification<T, TI, ACTOR::INPUT_SHAPE, false>> input;
static rlt::Tensor<rlt::tensor::Specification<T, TI, ACTOR::OUTPUT_SHAPE, false>> output;
static rlt::Mode<rlt::mode::Evaluation<>> mode; /* sem o ruído de exploração da td3_sampling */

extern "C" unsigned int policy_input_dim(void)
{
	return (unsigned int)ACTOR::INPUT_SHAPE::LAST;
}

extern "C" unsigned int policy_output_dim(void)
{
	return (unsigned int)ACTOR::OUTPUT_SHAPE::LAST;
}

extern "C" const char *policy_checkpoint_name(void)
{
	return ref::run;
}

extern "C" const char *policy_artifact(void)
{
	return ref::artifact;
}

extern "C" unsigned int policy_selftest_num_pairs(void)
{
	return ref::N;
}

extern "C" void policy_init(void)
{
	rlt::init(device, rng, /*seed=*/0);
	rlt::malloc(device, buffer); /* no-ops com alocação estática */
	rlt::malloc(device, input);
	rlt::malloc(device, output);
}

extern "C" void policy_eval(const float *obs, float *act)
{
	for (TI i = 0; i < ref::OBS_DIM; i++) {
		rlt::set(device, input, (T)obs[i], 0, 0, i);
	}
	rlt::evaluate(device, policy::module, input, output, buffer, rng, mode);
	for (TI j = 0; j < ref::ACTION_DIM; j++) {
		act[j] = (float)rlt::get(device, output, 0, 0, j);
	}
}

extern "C" float policy_selftest(float *max_abs_diff)
{
	float act[ref::ACTION_DIM], sum = 0, max_d = 0;

	for (TI n = 0; n < ref::N; n++) {
		policy_eval(&ref::input[n * ref::OBS_DIM], act);
		for (TI j = 0; j < ref::ACTION_DIM; j++) {
			float d = act[j] - ref::output[n * ref::ACTION_DIM + j];

			d = d < 0 ? -d : d;
			sum += d;
			max_d = d > max_d ? d : max_d;
		}
	}
	if (max_abs_diff != nullptr) {
		*max_abs_diff = max_d;
	}
	return sum / (float)(ref::N * ref::ACTION_DIM);
}
