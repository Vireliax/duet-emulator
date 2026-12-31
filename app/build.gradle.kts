plugins {
    id("com.android.application")
    id("org.jetbrains.kotlin.android")
}

val duetVersion = providers.gradleProperty("duet.version").get()
val duetVersionCode = providers.gradleProperty("duet.versionCode").get().toInt()

// Release signing comes from environment variables (CI secrets) or Gradle
// properties (local maintainer runs), never from the repository. Debug builds
// do not need these; release tasks fail clearly when they are missing.
val secret: (String) -> String? = { name ->
    providers.environmentVariable(name).orNull?.takeIf { it.isNotBlank() }
        ?: providers.gradleProperty(name).orNull?.takeIf { it.isNotBlank() }
}
val releaseStoreFile = secret("DUET_RELEASE_STORE_FILE")
val releaseStorePassword = secret("DUET_RELEASE_STORE_PASSWORD")
val releaseKeyAlias = secret("DUET_RELEASE_KEY_ALIAS")
val releaseKeyPassword = secret("DUET_RELEASE_KEY_PASSWORD")
val hasReleaseSigning = releaseStoreFile != null &&
    releaseStorePassword != null &&
    releaseKeyAlias != null &&
    releaseKeyPassword != null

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

    signingConfigs {
        if (hasReleaseSigning) {
            create("release") {
                storeFile = rootProject.file(releaseStoreFile!!)
                storePassword = releaseStorePassword
                keyAlias = releaseKeyAlias
                keyPassword = releaseKeyPassword
            }
        }
    }

    buildTypes {
        debug {
            isJniDebuggable = true
        }
        release {
            isMinifyEnabled = false
            if (hasReleaseSigning) {
                signingConfig = signingConfigs.getByName("release")
            }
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

val releaseTaskRequested = gradle.startParameter.taskNames.any {
    it.contains("release", ignoreCase = true)
}
if (releaseTaskRequested && !hasReleaseSigning) {
    throw GradleException(
        "Release signing is not configured. Set DUET_RELEASE_STORE_FILE, " +
            "DUET_RELEASE_STORE_PASSWORD, DUET_RELEASE_KEY_ALIAS, and " +
            "DUET_RELEASE_KEY_PASSWORD as environment variables or Gradle properties."
    )
}
