plugins {
    alias(libs.plugins.android.application)
    alias(libs.plugins.kotlin.compose)
    alias(libs.plugins.kotlin.serialization)
}

val ktlintCli: Configuration = configurations.create("ktlintCli")

android {
    namespace = "info.benjaminhill.balancescooter"
    compileSdk {
        version = release(37) {
            minorApiLevel = 1
        }
    }

    defaultConfig {
        applicationId = "info.benjaminhill.balancescooter"
        // minSdk 31 supports stock Pixel 4 (Android 13 / API 33) and newer custom ROMs
        minSdk = 31
        targetSdk = 36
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

    buildFeatures {
        compose = true
    }

    androidResources {
        noCompress += "tflite"
    }

    sourceSets {
        getByName("test").resources.directories.add(rootProject.file("../protocol").path)
    }
}

kotlin {
    compilerOptions {
        // jvmTarget defaults to android.compileOptions.targetCompatibility under AGP 9 built-in Kotlin
        allWarningsAsErrors.set(true)
    }
}

dependencies {
    implementation(libs.androidx.core.ktx)
    implementation(libs.androidx.lifecycle.runtime.ktx)
    implementation(libs.androidx.lifecycle.runtime.compose)
    implementation(libs.androidx.activity.compose)
    implementation(platform(libs.androidx.compose.bom))
    implementation(libs.androidx.compose.ui)
    implementation(libs.androidx.compose.ui.graphics)
    implementation(libs.androidx.compose.material3)
    implementation(libs.kotlinx.coroutines.android)
    implementation(libs.kotlinx.serialization.json)
    implementation(libs.nanohttpd)

    // Hardware USB CDC serial to Pico W
    implementation(libs.usb.serial.android)
    // NEXT ROUND (3.a & 3.b): Uncomment ARCore 6-DoF VIO/Depth and YOLOE-11s TFLite once balancing is tuned
    // implementation(libs.google.arcore)
    // implementation(libs.tensorflow.lite)

    ktlintCli(libs.ktlint.cli)
    testImplementation(libs.junit)
}

tasks.register<JavaExec>("ktlintCheck") {
    group = "verification"
    description = "Check Kotlin style using ktlint CLI (resolved via Maven mirror)"
    classpath = ktlintCli
    mainClass.set("com.pinterest.ktlint.Main")
    args("src/**/*.kt", "!src/**/vision/*.kt")
}

tasks.register<JavaExec>("ktlintFormat") {
    group = "formatting"
    description = "Auto-format active Kotlin files using ktlint CLI"
    classpath = ktlintCli
    mainClass.set("com.pinterest.ktlint.Main")
    args("-F", "src/**/*.kt", "!src/**/vision/*.kt")
}
