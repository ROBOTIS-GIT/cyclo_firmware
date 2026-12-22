# Use the toolchain's speed-optimized memcpy/memset with the same CPU and
# float ABI as the app. Keep the rest of Newlib Nano and all bootloaders.
ifneq ($(MAKECMDGOALS),print-app-bin)
SPEED_MEMORY_LIBC := $(shell $(CC) $(MEMORY_CPU_FLAGS) -print-file-name=libc.a)
SPEED_MEMORY_AR := $(shell $(CC) -print-prog-name=ar)
endif
SPEED_MEMORY_OBJECTS := $(BUILD_DIR)/newlib-memcpy.o $(BUILD_DIR)/newlib-memset.o

$(BUILD_DIR)/newlib-%.o: $(SPEED_MEMORY_LIBC) Makefile ../../newlib-memory.mk
	@mkdir -p $(@D)
	$(SPEED_MEMORY_AR) p "$<" "libc_a-$*.o" > "$@.tmp" && test -s "$@.tmp" && mv "$@.tmp" "$@"
