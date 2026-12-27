#include <jni.h>

#include <string>

#include "duet/version.h"

extern "C" JNIEXPORT jstring JNICALL
Java_dev_duet_emulator_MainActivity_nativeVersion(JNIEnv* env, jobject /* activity */) {
    const std::string value(duet::version());
    return env->NewStringUTF(value.c_str());
}
