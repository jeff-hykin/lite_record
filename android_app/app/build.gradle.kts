plugins {
    id("com.android.application")
}

android {
    namespace = "com.dimensional.literecord"
    compileSdk = 36

    defaultConfig {
        applicationId = "com.dimensional.literecord"
        // joining a Wi-Fi Direct group by name and passphrase needs Android 10
        minSdk = 29
        targetSdk = 36
        versionCode = 1
        versionName = "0.1.0"
    }

    buildTypes {
        release {
            isMinifyEnabled = true
            isShrinkResources = true
            proguardFiles(getDefaultProguardFile("proguard-android-optimize.txt"))
            // signed with this machine's debug key so it installs as-is; not a Play upload
            signingConfig = signingConfigs.getByName("debug")
        }
    }

    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_17
        targetCompatibility = JavaVersion.VERSION_17
    }
}
