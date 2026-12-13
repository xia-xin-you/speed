# CubeMX owns Makefile. Preserve the application when it regenerates the file.
include Makefile

# STM32 startup already supplies Reset_Handler. Keep only the newlib init/fini
# prologue and epilogue, without the hosted crt0 entry and its stdio syscalls.
LDFLAGS += -nostartfiles -l:crti.o -l:crtn.o
$(BUILD_DIR)/$(TARGET).elf: GNUmakefile $(LDSCRIPT)

ifeq ($(filter application/motor_control.c,$(C_SOURCES)),)
APP_DIRS := application application/motor application/pid application/remote_control
APP_SRC := $(foreach dir,$(APP_DIRS),$(wildcard $(dir)/*.c))
APP_OBJ := $(addprefix $(BUILD_DIR)/,$(notdir $(APP_SRC:.c=.o)))
C_INCLUDES += $(addprefix -I,$(APP_DIRS))
OBJECTS += $(APP_OBJ)
vpath %.c $(APP_DIRS)
$(BUILD_DIR)/$(TARGET).elf: $(APP_OBJ)
endif
