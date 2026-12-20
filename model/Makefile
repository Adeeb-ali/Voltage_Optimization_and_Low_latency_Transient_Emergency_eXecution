# VOLTE reference model and studies (plain C++17 + OpenMP, no Xilinx tools needed).
#   make            build every program
#   make check      Stage 1: reference-model convergence + virtual-motor port check
#   make results    oracle for all conditions, then the final evaluation
#                   (writes ../results/simulation_results.md and ../jupyter/volte/volte_cases.json)
CXX      ?= g++
CXXFLAGS ?= -O3 -march=native -std=c++17 -fopenmp
PROGS    = check_model check_vm oracle study mpc_eval export_cases headroom closed_table literature safety fault_study worstcase probe_worst motor_fev
CONDS    = nominal hot_magnets L_minus20 hot_and_L unusual_currents angle_error_3deg unbalanced combined

all: $(PROGS)

%: %.cpp $(wildcard *.hpp) $(wildcard ../hls/src/*.hpp)
	$(CXX) $(CXXFLAGS) -o $@ $<

check: check_model check_vm
	./check_model
	./check_vm

results: oracle export_cases
	./oracle nominal train
	for c in $(CONDS); do ./oracle $$c test; done
	./export_cases

clean:
	rm -f $(PROGS)

.PHONY: all check results clean
