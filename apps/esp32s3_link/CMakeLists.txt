cmake_minimum_required(VERSION 3.20.0)

# RLtools (header-only) do embedded-rl-quantized, registrado antes do find_package(Zephyr).
set(RLQ_DIR ${CMAKE_CURRENT_LIST_DIR}/../../../embedded-rl-quantized)
list(APPEND ZEPHYR_EXTRA_MODULES ${RLQ_DIR}/rltools-module)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(esp32s3_link)

target_sources(app PRIVATE src/main.c src/stm32_link.c src/shell_cmds.c src/imu.c src/imu_shell.c
			   src/policy.cpp src/rl_ctrl.c)

# Artefato da política (contrato §7 do embedded-rl-quantized): o diretório entra no include path
# (checkpoint.h, reference.h) e o "define" do artefato.json vira -D.
#   west build ... -- -DPOLICY_ARTIFACT=<...>/quantizacao/artefatos/s2_float
set(POLICY_ARTIFACT ${RLQ_DIR}/quantizacao/artefatos/s2_w8a32_b8_row_gptq CACHE PATH "artefato da política")
file(READ ${POLICY_ARTIFACT}/artefato.json POLICY_MANIFEST)
string(JSON POLICY_DEFINE GET "${POLICY_MANIFEST}" define)  # entre aspas: um ";" no JSON partiria a lista
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${POLICY_ARTIFACT}/artefato.json)
target_include_directories(app PRIVATE ${POLICY_ARTIFACT})
if(POLICY_DEFINE)
  target_compile_definitions(app PRIVATE ${POLICY_DEFINE})
endif()
message(STATUS "política: ${POLICY_ARTIFACT} (define: ${POLICY_DEFINE})")

# Limite de taxa da ação (rl_ctrl.c): 0 = desligado. Só para políticas treinadas com --max-da.
set(RL_MAX_DA 0.0 CACHE STRING "limite de taxa da ação por passo (0 = desligado)")
target_compile_definitions(app PRIVATE RL_MAX_DA=${RL_MAX_DA})
# 1: a malha RL liga sozinha no boot (calibra o gyro com o robô parado e liga; KEY1 inicia), para testar
# sem o cabo USB. `rl off` volta ao PID da STM32. 0: só com `rl cal` + `rl on`, como antes.
set(RL_AUTOSTART 1 CACHE STRING "liga a malha RL no boot (1) ou só pelo shell (0)")
target_compile_definitions(app PRIVATE RL_AUTOSTART=${RL_AUTOSTART})

# Nada no RLtools deve alocar; com este define, uma tentativa vira erro de compilação.
zephyr_compile_definitions(RL_TOOLS_DISABLE_DYNAMIC_MEMORY_ALLOCATIONS)
# As mesmas flags do reference.h (CheckpointPolicy arm_opt=True), só na inferência.
set_source_files_properties(src/policy.cpp PROPERTIES COMPILE_OPTIONS
  "-O3;-ffast-math;-Wno-unused-local-typedefs;-Wno-unused-variable") # avisos só dos headers do RLtools
