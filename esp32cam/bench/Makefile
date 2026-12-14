# Desktop bench: compiles the SAME model library and the SAME tin_verifier.h
# the ESP32-CAM runs, so photos can be replayed through the real pipeline.
#   make            -> ./bench
LIB  = ../lib/stanleytan-coaster-demo_inferencing/src
SDK  = $(LIB)/edge-impulse-sdk
CXX ?= clang++
FLAGS = -O2 -w -std=c++14 -I$(LIB) -I../src \
  -I$(SDK)/third_party/flatbuffers/include -I$(SDK)/third_party/gemmlowp -I$(SDK)/third_party/ruy \
  -DTF_LITE_DISABLE_X86_NEON=1 -DEI_CLASSIFIER_TFLITE_ENABLE_CMSIS_NN=0 -DEIDSP_USE_CMSIS_DSP=0 \
  -DEIDSP_LOAD_CMSIS_DSP_SOURCES=0 -DEI_CLASSIFIER_TFLITE_ENABLE_ESP_NN=0 -DTF_LITE_STATIC_MEMORY
SRC = $(shell find $(SDK)/tensorflow -name "*.cpp") $(wildcard $(LIB)/tflite-model/*.cpp) \
  $(wildcard $(SDK)/dsp/kissfft/*.cpp) $(wildcard $(SDK)/dsp/dct/*.cpp) $(wildcard $(SDK)/dsp/image/*.cpp) \
  $(SDK)/dsp/memory.cpp
CSRC = $(wildcard $(SDK)/tensorflow/lite/c/*.c)
OBJ = $(patsubst $(LIB)/%.cpp,build/%.o,$(SRC)) $(patsubst $(LIB)/%.c,build/%.o,$(CSRC)) build/porting.o

bench: build/bench.o $(OBJ)
	$(CXX) $^ -o $@ -lm
build/bench.o: bench.cpp ../src/tin_verifier.h
	@mkdir -p $(dir $@)
	$(CXX) $(FLAGS) -c $< -o $@
build/porting.o: porting.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(FLAGS) -c $< -o $@
build/%.o: $(LIB)/%.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(FLAGS) -c $< -o $@
build/%.o: $(LIB)/%.c
	@mkdir -p $(dir $@)
	$(CC) -O2 -w -I$(LIB) -c $< -o $@
clean:
	rm -rf build bench
