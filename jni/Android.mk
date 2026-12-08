LOCAL_PATH := $(call my-dir)

include $(CLEAR_VARS)
LOCAL_MODULE    := retro
LOCAL_SRC_FILES := ../varvara_libretro.c
LOCAL_C_INCLUDES := $(LOCAL_PATH)/..
LOCAL_CFLAGS    := -O2 -DANDROID -fvisibility=hidden -Wall
LOCAL_LDLIBS    := -lm
include $(BUILD_SHARED_LIBRARY)
