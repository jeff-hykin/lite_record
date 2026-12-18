{
    # lite_record's Android app: `nix develop ./android_app -c ./android_app/build_apk.sh` builds the APK from a clean checkout.
    # Same nixpkgs pin as dimensional-droid, so the Android SDK pieces are shared in the nix store.
    description = "lite_record Android app: JDK 17 and the Android SDK";

    inputs.nixpkgs.url = "github:NixOS/nixpkgs/nixpkgs-26.05-darwin";

    outputs = { self, nixpkgs }:
        let
            lib = nixpkgs.lib;
            systems = [ "aarch64-darwin" "x86_64-darwin" "x86_64-linux" "aarch64-linux" ];
            forAllSystems = f: lib.genAttrs systems (system: f (import nixpkgs {
                inherit system;
                config = { allowUnfree = true; android_sdk.accept_license = true; };
            }));
        in {
            devShells = forAllSystems (pkgs:
                let
                    buildTools = "36.0.0";
                    android = pkgs.androidenv.composeAndroidPackages {
                        platformVersions = [ "36" ];
                        buildToolsVersions = [ buildTools ];
                        includeNDK = false;
                        includeEmulator = false;
                        includeSystemImages = false;
                    };
                    sdk = "${android.androidsdk}/libexec/android-sdk";
                in {
                    default = pkgs.mkShell {
                        packages = [ pkgs.jdk17 android.androidsdk ];
                        JAVA_HOME = pkgs.jdk17.home;
                        ANDROID_HOME = sdk;
                        ANDROID_SDK_ROOT = sdk;
                        # gradle can't write into the nix store, so on Linux point it at the SDK's own aapt2
                        GRADLE_OPTS = lib.optionalString pkgs.stdenv.isLinux "-Dorg.gradle.project.android.aapt2FromMavenOverride=${sdk}/build-tools/${buildTools}/aapt2";
                    };
                });
        };
}
