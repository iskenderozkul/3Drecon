import java.util.jar.JarOutputStream
import java.util.jar.Manifest

plugins {
    alias(libs.plugins.android.application)
    alias(libs.plugins.kotlin.android)
    alias(libs.plugins.compose.compiler)
}

android {
    namespace = "com.example"
    compileSdk = 35
    ndkVersion = "27.0.12077973"

    defaultConfig {
        applicationId = "com.example.mobile3drecon"
        minSdk = 26
        targetSdk = 35
        versionCode = 14
        versionName = "3.0"

        testInstrumentationRunner = "androidx.test.runner.AndroidJUnitRunner"
        vectorDrawables {
            useSupportLibrary = true
        }

        externalNativeBuild {
            cmake {
                cppFlags += listOf("-std=c++17", "-ffast-math", "-fno-exceptions", "-fno-rtti")
                arguments += listOf("-DANDROID_STL=c++_static")
            }
        }

        ndk {
            // The reconstruction core is the Apache-2.0 Tango 3DR library,
            // which ships only for these two ABIs. x86_64 is dropped so the
            // APK cannot end up without a working native core on a phone.
            abiFilters += listOf("arm64-v8a", "armeabi-v7a")
            // The headless synthetic mesh check can also run on the emulator,
            // which is x86_64. Only a dev build asks for it:
            //   gradle assembleDebug -PreconEmulator=true
            // The shipped APK stays arm-only either way.
            if (project.providers.gradleProperty("reconEmulator").isPresent) {
                abiFilters.clear()
                abiFilters += "x86_64"
            }
        }
    }

    externalNativeBuild {
        cmake {
            path = file("src/main/cpp/CMakeLists.txt")
            version = "3.22.1"
        }
    }

    buildTypes {
        debug {
            isJniDebuggable = true
        }
        release {
            // The published APK. Debuggable builds run Compose and the frame
            // loop several times slower, so the debug type is not shipped.
            // It keeps the local debug key: there is no store release.
            signingConfig = signingConfigs.getByName("debug")
            isMinifyEnabled = false
            proguardFiles(
                getDefaultProguardFile("proguard-android-optimize.txt"),
                "proguard-rules.pro"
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
    packaging {
        resources {
            excludes += "/META-INF/{AL2.0,LGPL2.1}"
        }
        jniLibs {
            useLegacyPackaging = false
        }
    }
}

dependencies {
    implementation(libs.androidx.core.ktx)
    implementation(libs.androidx.lifecycle.runtime.ktx)
    implementation(libs.androidx.lifecycle.runtime.compose)
    implementation(libs.androidx.lifecycle.viewmodel.compose)
    implementation(libs.androidx.activity.compose)
    implementation(platform(libs.androidx.compose.bom))
    implementation(libs.androidx.ui)
    implementation(libs.androidx.ui.graphics)
    implementation(libs.androidx.ui.tooling.preview)
    implementation(libs.androidx.material3)
    implementation(libs.androidx.material.icons.extended)
    implementation(libs.kotlinx.coroutines.android)

    // Google ARCore: live 6DoF tracking, intrinsics, camera frames, world anchors.
    implementation(libs.arcore)

    debugImplementation(libs.androidx.ui.tooling)
    testImplementation(libs.junit)
}

// Gradle 8 writes UTF-8 worker argument files but the Windows Java launcher
// reads the native code page. Keep non-ASCII paths in URI form for JVM tests
// without changing the UTF-8 encoding required by CMake/Ninja.
if (File.separatorChar == '\\' && projectDir.path.any { it.code > 127 }) {
    tasks.withType<Test>().configureEach {
        val launcherClasspath = objects.fileCollection()
        doFirst {
            val paths = classpath.files.joinToString(" ") { it.toURI().toASCIIString() }
            val manifest = Manifest().apply {
                mainAttributes.putValue("Manifest-Version", "1.0")
                mainAttributes.putValue("Class-Path", paths)
            }
            val jar = File.createTempFile("recon-test-classpath-", ".jar")
            jar.deleteOnExit()
            JarOutputStream(jar.outputStream(), manifest).close()
            classpath = launcherClasspath.from(jar)
        }
    }
}
