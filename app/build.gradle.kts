plugins {
    id("com.android.application")
    id("org.jetbrains.kotlin.android")
}

val duetVersion = providers.gradleProperty("duet.version").get()
val duetVersionCode = providers.gradleProperty("duet.versionCode").get().toInt()

android {
    namespace = "dev.duet.emulator"
    compileSdk = 35
    ndkVersion = "27.0.12077973"

    defaultConfig {
        applicationId = "dev.duet.emulator"
        minSdk = 26
        targetSdk = 35
        versionCode = duetVersionCode
        versionName = duetVersion

        ndk {
            abiFilters += "arm64-v8a"
        }

        externalNativeBuild {
            cmake {
                arguments += listOf("-DDUET_VERSION=$duetVersion")
                cppFlags += "-std=c++17"
            }
        }
    }

    externalNativeBuild {
        cmake {
            path = file("../native/CMakeLists.txt")
            version = "3.22.1"
        }
    }

    buildTypes {
        debug {
            isJniDebuggable = true
        }
        release {
            isMinifyEnabled = false
        }
    }

    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_17
        targetCompatibility = JavaVersion.VERSION_17
    }

    kotlinOptions {
        jvmTarget = "17"
    }
}
