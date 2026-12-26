plugins {
    id("com.android.application")
    id("org.jetbrains.kotlin.android")
}

android {
    namespace = "com.isdc2027.gcs"
    compileSdk = 34

    defaultConfig {
        applicationId = "com.isdc2027.gcs"
        minSdk = 26
        targetSdk = 34
        versionCode = 301
        versionName = "0.3.1"

        ndk {
            abiFilters += listOf("arm64-v8a")
        }
    }

    signingConfigs {
        create("release") {
            val ksPath = System.getenv("ISDC_ANDROID_KEYSTORE")
            if (!ksPath.isNullOrBlank() && file(ksPath).exists()) {
                storeFile = file(ksPath)
                storePassword = System.getenv("ISDC_ANDROID_STORE_PASSWORD") ?: ""
                keyAlias = System.getenv("ISDC_ANDROID_KEY_ALIAS") ?: ""
                keyPassword = System.getenv("ISDC_ANDROID_KEY_PASSWORD") ?: ""
            }
        }
    }

    buildTypes {
        release {
            isMinifyEnabled = false
            val hasCustomKeystore = !System.getenv("ISDC_ANDROID_KEYSTORE").isNullOrBlank()
            signingConfig = if (hasCustomKeystore) {
                signingConfigs.getByName("release")
            } else {
                signingConfigs.getByName("debug")
            }
        }
        debug {
            isDebuggable = true
        }
    }

    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_17
        targetCompatibility = JavaVersion.VERSION_17
    }

    kotlinOptions {
        jvmTarget = "17"
    }

    packaging {
        jniLibs {
            useLegacyPackaging = true
        }
    }
}

dependencies {
    implementation("androidx.core:core-ktx:1.13.1")
    implementation("androidx.appcompat:appcompat:1.7.0")
    implementation("com.github.mik3y:usb-serial-for-android:3.8.0")
}
