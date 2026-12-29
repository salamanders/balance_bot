plugins {
    alias(libs.plugins.android.application)
    alias(libs.plugins.kotlin.android)
    alias(libs.plugins.kotlin.compose)
}

android {
    namespace = "info.benjaminhill.balancescooter"
    compileSdk = 35

    defaultConfig {
        applicationId = "info.benjaminhill.balancescooter"
        // minSdk 31 supports stock Pixel 4 (Android 13 / API 33) and newer custom ROMs
        minSdk = 31
        targetSdk = 35
        versionCode = 1
        versionName = "0.1.0"
    }

    buildTypes {
        release {
            isMinifyEnabled = false
            proguardFiles(
                getDefaultProguardFile("proguard-android-optimize.txt"),
                "proguard-rules.pro",
            )
        }
    }

    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_17
        targetCompatibility = JavaVersion.VERSION_17
    }

    kotlinOptions {
        jvmTarget = "17"
    }

    buildFeatures {
        compose = true
    }

    androidResources {
        noCompress += "tflite"
    }
}

dependencies {
    implementation(libs.androidx.core.ktx)
    implementation(libs.androidx.lifecycle.runtime.ktx)
    implementation(libs.androidx.activity.compose)
    implementation(platform(libs.androidx.compose.bom))
    implementation(libs.androidx.compose.ui)
    implementation(libs.androidx.compose.ui.graphics)
    implementation(libs.androidx.compose.material3)
    implementation(libs.kotlinx.coroutines.android)

    // Hardware USB CDC serial to Pico W
    implementation(libs.usb.serial.android)
    // NEXT ROUND (3.a & 3.b): Uncomment ARCore 6-DoF VIO/Depth and YOLOE-11s TFLite once balancing is tuned
    // implementation(libs.google.arcore)
    // implementation(libs.tensorflow.lite)

    testImplementation(libs.junit)
}
