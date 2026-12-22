# Shared by the three app Makefiles. Classify before selecting the object
# directory so a measurement build cannot replace an ordinary application.
app_flags := $(APP_PROFILE_FLAGS) $(APP_EXPERIMENT_FLAGS) $(APP_OPTION_FLAGS)
app_valid_flag = $(and $(filter 1,$(words $($(1)))),$(filter 0 1,$($(1))))
$(foreach f,$(app_flags),$(if $(call app_valid_flag,$f),,$(error $(f) must be 0 or 1)))
app_enabled = $(filter 1,$(foreach f,$(1),$($f)))
APP_VARIANT := $(if $(call app_enabled,$(APP_EXPERIMENT_FLAGS)),experiment/)
APP_VARIANT := $(APP_VARIANT)$(if $(call app_enabled,$(APP_PROFILE_FLAGS)),profile/)

ifeq ($(CYCLO_PRODUCT_BUILD),1)
ifneq ($(strip $(APP_VARIANT) $(BUILD_DIR)),)
$(error Product images require the default output path and disabled instrumentation. Use the app target for custom builds)
endif
endif
