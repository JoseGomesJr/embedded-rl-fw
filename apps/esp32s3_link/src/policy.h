/* ABI C da política RLtools embarcada (ator TD3 do balancer_s2, float ou W8A32).
 * Adaptado de embedded-rl-quantized/app/src/policy.h: todo o C++ fica em policy.cpp. */
#ifndef POLICY_H
#define POLICY_H

#ifdef __cplusplus
extern "C" {
#endif

unsigned int policy_input_dim(void);
unsigned int policy_output_dim(void);

/* Rastreabilidade: run de origem e id do artefato (quantizacao/artefatos/<id>). */
const char *policy_checkpoint_name(void);
const char *policy_artifact(void);

/* Inicializa device, RNG e buffers. Chamar uma vez antes de policy_eval/policy_selftest. */
void policy_init(void);

/* Uma inferência em modo Evaluation (sem ruído): obs[input_dim] -> act[output_dim].
 * Não é reentrante (buffers estáticos): chamar de uma thread só. */
void policy_eval(const float *obs, float *act);

/* Erro absoluto médio contra o reference.h do artefato; max_abs_diff recebe o maior |Δ|.
 * Aceite: 1e-5 (contrato §6). */
float policy_selftest(float *max_abs_diff);
unsigned int policy_selftest_num_pairs(void);

#ifdef __cplusplus
}
#endif

#endif /* POLICY_H */
